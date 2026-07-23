#pragma once
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>
#include <string>
#include <csignal>

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>

// 復号した VICS メッセージを JSON Lines (1 行 1 JSON) で配信する簡易 TCP サーバ。
// 接続してきた全クライアントへ、確定メッセージを push 配信する。
// POSIX ソケットのみ使用 (Ubuntu / macOS 対応)。
class JsonlTcpServer {
public:
    ~JsonlTcpServer() { stop(); }

    bool running() const { return running_; }
    int port() const { return port_; }
    int clientCount() {
        std::lock_guard<std::mutex> lck(mtx_);
        return (int)clients_.size();
    }

    // 指定ポートで待受開始。成功時 true。
    bool start(int port) {
        if (running_) { stop(); }

        // SIGPIPE で落ちないように無視 (切断済みクライアントへの send 対策)
        std::signal(SIGPIPE, SIG_IGN);

        listenFd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (listenFd_ < 0) { return false; }

        int yes = 1;
        setsockopt(listenFd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons((uint16_t)port);

        if (bind(listenFd_, (sockaddr*)&addr, sizeof(addr)) < 0) {
            ::close(listenFd_);
            listenFd_ = -1;
            return false;
        }
        if (listen(listenFd_, 8) < 0) {
            ::close(listenFd_);
            listenFd_ = -1;
            return false;
        }

        port_ = port;
        running_ = true;
        acceptThread_ = std::thread(&JsonlTcpServer::acceptLoop, this);
        return true;
    }

    void stop() {
        if (!running_) { return; }
        running_ = false;

        // accept をアンブロックするため待受ソケットを閉じる
        if (listenFd_ >= 0) {
            ::shutdown(listenFd_, SHUT_RDWR);
            ::close(listenFd_);
            listenFd_ = -1;
        }
        if (acceptThread_.joinable()) { acceptThread_.join(); }

        std::lock_guard<std::mutex> lck(mtx_);
        for (int fd : clients_) { ::close(fd); }
        clients_.clear();
    }

    // 全クライアントへ 1 行配信 (末尾に改行を付与)。
    void broadcast(const std::string& jsonLine) {
        if (!running_) { return; }
        std::string payload = jsonLine;
        payload.push_back('\n');

        std::lock_guard<std::mutex> lck(mtx_);
        for (auto it = clients_.begin(); it != clients_.end();) {
            ssize_t n = ::send(*it, payload.data(), payload.size(), MSG_FLAG);
            if (n < 0) {
                ::close(*it);
                it = clients_.erase(it);
            } else {
                ++it;
            }
        }
    }

private:
#ifdef MSG_NOSIGNAL
    static constexpr int MSG_FLAG = MSG_NOSIGNAL;
#else
    static constexpr int MSG_FLAG = 0; // macOS: SIGPIPE は signal(SIG_IGN) で対処
#endif

    void acceptLoop() {
        while (running_) {
            sockaddr_in cli{};
            socklen_t len = sizeof(cli);
            int fd = ::accept(listenFd_, (sockaddr*)&cli, &len);
            if (fd < 0) {
                if (!running_) { break; }
                continue;
            }
#ifdef SO_NOSIGPIPE
            int yes = 1;
            setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
#endif
            std::lock_guard<std::mutex> lck(mtx_);
            clients_.push_back(fd);
        }
    }

    std::atomic<bool> running_{false};
    int listenFd_ = -1;
    int port_ = 0;
    std::thread acceptThread_;
    std::mutex mtx_;
    std::vector<int> clients_;
};

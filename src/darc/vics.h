#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "l2_decoder.h"
#include "datagroup.h"

namespace darc {

    // DARC の論理チャネル種別 (L2 情報ヘッダ先頭ニブル)。
    enum class Channel {
        DataGroup,     // 0x1 : データグループ (VICS 交通情報の主搬送路)
        ShortMessage,  // 0x9 : ショートメッセージチャネル
        LongMessage,   // 0x5 : ロングメッセージチャネル (L3/L4 ヘッダ付)
        BlockMessage,  // 0xD : ブロックメッセージチャネル
        Parity,        // BIC4 パリティブロック
        Unknown
    };

    const char* channelName(Channel c);

    // 上位層に渡す 1 メッセージ。
    struct VicsMessage {
        Channel channel = Channel::Unknown;
        uint16_t bic = 0;
        bool crcOk = false;

        // データグループ (0x1) のヘッダ復号値
        int cid = 0;         // Country Identification / 事業者識別
        int nid = 0;         // Network Identification
        int serviceId = 0;   // Service Identity
        int dataGroupType = 0;

        std::vector<uint8_t> payload; // 情報部ペイロード (バイト列)
        std::string text;             // 印字可能文字の抽出結果
        std::string summary;          // UI 表示用 1 行要約

        // 完全なデータグループが確定した場合のみ有効
        bool isDataGroup = false;
        bool dgCrcOk = false;
    };

    // Block を食わせると VICS メッセージへ組み立ててコールバックする。
    class VicsDecoder {
    public:
        using MessageHandler = std::function<void(const VicsMessage&)>;

        explicit VicsDecoder(MessageHandler handler) : handler_(std::move(handler)) {}

        void onBlock(const Block& blk);
        void reset();

        // 直近フレームの受信ブロック数 / CRC OK 数
        uint64_t framesSeen() const { return framesSeen_; }

    private:
        static std::vector<uint8_t> wordsToBytes(const Block& blk, int wordCount);
        static std::vector<uint8_t> payloadLsbFirst(const Block& blk, bool ext);
        static std::string extractText(const std::vector<uint8_t>& bytes);
        void emitDataGroup(const DataGroup& dg);

        MessageHandler handler_;
        uint64_t framesSeen_ = 0;
        DataGroupReassembler dgReasm_;
    };

} // namespace darc

#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <gui/tuner.h>
#include <gui/widgets/constellation_diagram.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>

#include <fstream>
#include <mutex>
#include <deque>
#include <string>
#include <ctime>
#include <cstdio>

#include "dsp/vics_dsp.h"
#include "darc/l2_decoder.h"
#include "darc/vics.h"
#include "darc/frame_assembler.h"
#include "vics_stations.h"
#include "net/jsonl_server.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "vics_decoder",
    /* Description:     */ "VICS FM-multiplex (DARC) decoder for SDR++",
    /* Author:          */ "sorahost",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

// 広帯域 FM を丸ごと取り込むための VFO サンプルレート。
#define INPUT_SAMPLE_RATE 192000.0

ConfigManager config;

class VICSDecoderModule : public ModuleManager::Instance {
public:
    VICSDecoderModule(std::string name)
        : l2(std::bind(&VICSDecoderModule::onBlock, this, std::placeholders::_1)),
          vics(std::bind(&VICSDecoderModule::onMessage, this, std::placeholders::_1)),
          frameAsm(std::bind(&VICSDecoderModule::onRecoveredBlock, this, std::placeholders::_1)) {
        this->name = name;

        // 設定読み込み
        config.acquire();
        if (config.conf.contains(name)) {
            auto& c = config.conf[name];
            if (c.contains("fileOutputEnabled")) { fileOutputEnabled = c["fileOutputEnabled"]; }
            if (c.contains("jsonlFileEnabled"))  { jsonlFileEnabled = c["jsonlFileEnabled"]; }
            if (c.contains("showAllBlocks"))     { showAllBlocks = c["showAllBlocks"]; }
            if (c.contains("omegaGain"))         { omegaGain = c["omegaGain"]; }
            if (c.contains("muGain"))            { muGain = c["muGain"]; }
            if (c.contains("stationIdx"))        { stationIdx = c["stationIdx"]; }
            if (c.contains("jsonlTcpEnabled"))   { jsonlTcpEnabled = c["jsonlTcpEnabled"]; }
            if (c.contains("jsonlTcpPort"))      { jsonlTcpPort = c["jsonlTcpPort"]; }
            if (c.contains("fecEnabled"))        { fecEnabled = c["fecEnabled"]; }
        }
        config.release();
        frameAsm.setEnabled(fecEnabled);

        // 起動時に JSONL TCP サーバを開始 (設定で有効なら)
        if (jsonlTcpEnabled) {
            if (!jsonlServer.start(jsonlTcpPort)) { jsonlTcpEnabled = false; }
        }

        // 選局コンボ用のラベルを連結 (NUL 区切り, ImGui::Combo 形式)
        for (int i = 0; i < vics::STATION_COUNT; ++i) {
            char lbl[96];
            std::snprintf(lbl, sizeof(lbl), "%s  %.1f MHz",
                          vics::STATIONS[i].pref, vics::STATIONS[i].freqHz / 1e6);
            stationList += lbl;
            stationList.push_back('\0');
        }
        stationList.push_back('\0');
        if (stationIdx < 0 || stationIdx >= vics::STATION_COUNT) { stationIdx = 12; }

        // DSP チェーン構築
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0,
                                            INPUT_SAMPLE_RATE, INPUT_SAMPLE_RATE,
                                            INPUT_SAMPLE_RATE, INPUT_SAMPLE_RATE, true);
        dsp.init(vfo->output, INPUT_SAMPLE_RATE);
        dsp.setMMGains(omegaGain, muGain);
        bitSink.init(&dsp.out, bitHandler, this);
        softSink.init(&dsp.soft, softHandler, this);

        dsp.start();
        bitSink.start();
        softSink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
    }

    ~VICSDecoderModule() {
        if (enabled) { disableInternal(); }
        gui::menu.removeEntry(name);
        closeOutputs();
    }

    void postInit() {}

    void enable() {
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0,
                                            INPUT_SAMPLE_RATE, INPUT_SAMPLE_RATE,
                                            INPUT_SAMPLE_RATE, INPUT_SAMPLE_RATE, true);
        dsp.setInput(vfo->output);
        dsp.start();
        bitSink.start();
        softSink.start();
        enabled = true;
    }

    void disable() { disableInternal(); }

    bool isEnabled() { return enabled; }

private:
    void disableInternal() {
        softSink.stop();
        bitSink.stop();
        dsp.stop();
        if (vfo) { sigpath::vfoManager.deleteVFO(vfo); vfo = NULL; }
        enabled = false;
    }

    // ---- DSP スレッドから呼ばれるハンドラ ----------------------------------
    static void bitHandler(uint8_t* data, int count, void* ctx) {
        VICSDecoderModule* _this = (VICSDecoderModule*)ctx;
        if (_this->rawCaptureEnabled) { _this->writeRawBits(data, count); }
        for (int i = 0; i < count; ++i) { _this->l2.pushBit(data[i] & 1u); }
    }

    // L2 手前の生ビットストリームを 8bit/byte (MSB first) でキャプチャ (復調診断用)。
    void writeRawBits(const uint8_t* data, int count) {
        std::lock_guard<std::mutex> lck(rawMtx);
        if (!rawFile.is_open()) { rawFile.open(outPath(".bits"), std::ios::app | std::ios::binary); }
        if (!rawFile.is_open()) { return; }
        for (int i = 0; i < count; ++i) {
            rawBitAccum_ = (uint8_t)((rawBitAccum_ << 1) | (data[i] & 1u));
            if (++rawBitN_ == 8) { rawFile.put((char)rawBitAccum_); rawBitAccum_ = 0; rawBitN_ = 0; }
        }
        rawFile.flush();
    }

    static void softHandler(float* data, int count, void* ctx) {
        VICSDecoderModule* _this = (VICSDecoderModule*)ctx;
        std::lock_guard<std::mutex> lck(_this->constMtx);
        for (int i = 0; i < count; ++i) {
            _this->constBuf[_this->constPos] = data[i];
            _this->constPos = (_this->constPos + 1) % kConstPoints;
        }
    }

    // L2 でブロックが確定 -> VICS 層へ + フレーム訂正器へ
    void onBlock(const darc::Block& blk) {
        vics.onBlock(blk);
        frameAsm.onBlock(blk);
    }

    // 縦 FEC で回収されたブロック -> VICS 層へ
    void onRecoveredBlock(const darc::Block& blk) { vics.onBlock(blk); }

    // VICS メッセージ確定 -> ログ / 出力
    void onMessage(const darc::VicsMessage& msg) {
        // CRC NG は既定で捨てる (showAllBlocks 時のみ表示)
        if (!msg.crcOk && !showAllBlocks) { return; }

        std::string line = timestamp() + "  " + msg.summary;
        {
            std::lock_guard<std::mutex> lck(logMtx);
            log.push_back(line);
            while (log.size() > kMaxLog) { log.pop_front(); }
            msgCount++;
            if (msg.crcOk) { msgCrcOk++; }
        }
        writeOutputs(msg, line);
    }

    // ---- 出力 --------------------------------------------------------------
    std::string buildJson(const darc::VicsMessage& msg) {
        std::string j = "{\"ts\":\"" + timestamp() + "\",\"ch\":\"" +
            darc::channelName(msg.channel) + "\",\"bic\":" + std::to_string(msg.bic) +
            ",\"crc\":" + (msg.crcOk ? "true" : "false") +
            ",\"sid\":" + std::to_string(msg.serviceId) +
            ",\"text\":\"" + jsonEscape(msg.text) + "\"}";
        return j;
    }

    void writeOutputs(const darc::VicsMessage& msg, const std::string& line) {
        std::string json;
        bool needJson = jsonlFileEnabled || jsonlServer.running();
        if (needJson) { json = buildJson(msg); }

        {
            std::lock_guard<std::mutex> lck(fileMtx);
            if (fileOutputEnabled) {
                if (!txtFile.is_open()) { txtFile.open(outPath(".log"), std::ios::app); }
                if (txtFile.is_open()) { txtFile << line << "\n"; txtFile.flush(); }
            }
            if (jsonlFileEnabled) {
                if (!jsonlFile.is_open()) { jsonlFile.open(outPath(".jsonl"), std::ios::app); }
                if (jsonlFile.is_open()) { jsonlFile << json << "\n"; jsonlFile.flush(); }
            }
        }

        // JSONL TCP サーバへ配信 (接続クライアント全員へ)
        if (jsonlServer.running()) { jsonlServer.broadcast(json); }
    }

    void closeOutputs() {
        std::lock_guard<std::mutex> lck(fileMtx);
        if (txtFile.is_open()) { txtFile.close(); }
        if (jsonlFile.is_open()) { jsonlFile.close(); }
        std::lock_guard<std::mutex> lr(rawMtx);
        if (rawFile.is_open()) { rawFile.close(); }
    }

    std::string outPath(const char* ext) {
        std::string root = (std::string)core::args["root"];
        return root + "/vics_" + name + ext;
    }

    static std::string jsonEscape(const std::string& s) {
        std::string o;
        for (char c : s) {
            if (c == '"' || c == '\\') { o.push_back('\\'); o.push_back(c); }
            else if (c >= 0x20) { o.push_back(c); }
        }
        return o;
    }

    static std::string timestamp() {
        std::time_t t = std::time(nullptr);
        char buf[32];
        std::strftime(buf, sizeof(buf), "%H:%M:%S", std::localtime(&t));
        return buf;
    }

    void saveConfig() {
        config.acquire();
        config.conf[name]["fileOutputEnabled"] = fileOutputEnabled;
        config.conf[name]["jsonlFileEnabled"] = jsonlFileEnabled;
        config.conf[name]["showAllBlocks"] = showAllBlocks;
        config.conf[name]["omegaGain"] = omegaGain;
        config.conf[name]["muGain"] = muGain;
        config.conf[name]["stationIdx"] = stationIdx;
        config.conf[name]["jsonlTcpEnabled"] = jsonlTcpEnabled;
        config.conf[name]["jsonlTcpPort"] = jsonlTcpPort;
        config.conf[name]["fecEnabled"] = fecEnabled;
        config.release(true);
    }

    // ---- UI ----------------------------------------------------------------
    static void menuHandler(void* ctx) {
        VICSDecoderModule* _this = (VICSDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        // 案内: NHK-FM 局に同調する
        ImGui::TextWrapped("Tune to an NHK-FM station (76 kHz DARC subcarrier).");

        // NHK-FM 親局 選局
        ImGui::SetNextItemWidth(menuWidth);
        if (ImGui::Combo(CONCAT("##vics_station_", _this->name), &_this->stationIdx,
                         _this->stationList.c_str())) {
            _this->saveConfig();
        }
        if (ImGui::Button(CONCAT("Tune to this station##", _this->name), ImVec2(menuWidth, 0))) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name,
                        vics::STATIONS[_this->stationIdx].freqHz);
        }

        // DARC 副搬送波レベル計 (76kHz が乗っているか / 強度)
        ImGui::Spacing();
        float snr = _this->dsp.darcSnrDb();
        ImGui::Text("DARC 76kHz level:");
        ImGui::SameLine();
        ImVec4 col = snr > 3.0f ? ImVec4(0.2f, 0.9f, 0.2f, 1.0f)
                   : snr > 1.0f ? ImVec4(0.9f, 0.8f, 0.2f, 1.0f)
                                : ImVec4(0.9f, 0.3f, 0.2f, 1.0f);
        ImGui::TextColored(col, "%+.1f dB %s", snr,
                           snr > 3.0f ? "(present)" : snr > 1.0f ? "(weak)" : "(none)");
        // バー表示 (0..15dB)
        float frac = snr / 15.0f; if (frac < 0) frac = 0; if (frac > 1) frac = 1;
        ImGui::ProgressBar(frac, ImVec2(menuWidth, 0), "");

        // ロック状態と統計
        ImGui::Spacing();
        bool locked = _this->l2.locked();
        ImGui::Text("Sync: ");
        ImGui::SameLine();
        if (locked) { ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.2f, 1.0f), "LOCKED"); }
        else        { ImGui::TextColored(ImVec4(0.9f, 0.4f, 0.2f, 1.0f), "searching..."); }

        uint64_t tot = _this->l2.blocksTotal();
        uint64_t ok = _this->l2.blocksCrcOk();
        double rate = tot ? (100.0 * (double)ok / (double)tot) : 0.0;
        ImGui::Text("Blocks: %llu  CRC OK: %llu (%.1f%%)",
                    (unsigned long long)tot, (unsigned long long)ok, rate);

        // 縦 (272,190) 消失訂正
        if (ImGui::Checkbox(CONCAT("Vertical FEC (272,190)##", _this->name), &_this->fecEnabled)) {
            _this->frameAsm.setEnabled(_this->fecEnabled);
            _this->saveConfig();
        }
        if (_this->fecEnabled) {
            ImGui::Text("  frames: %llu  recovered blocks: %llu",
                        (unsigned long long)_this->frameAsm.framesProcessed(),
                        (unsigned long long)_this->frameAsm.blocksRecovered());
        }

        // コンスタレーション / アイ (soft シンボル)
        ImGui::Spacing();
        {
            std::lock_guard<std::mutex> lck(_this->constMtx);
            dsp::complex_t* cbuf = _this->constDiagram.acquireBuffer();
            int n = 1024;
            for (int i = 0; i < n; ++i) {
                float s = _this->constBuf[i % kConstPoints];
                cbuf[i] = dsp::complex_t{ s, 0.0f };
            }
            _this->constDiagram.releaseBuffer();
        }
        _this->constDiagram.draw(ImVec2(menuWidth, menuWidth * 0.4f));

        // クロック復元の利得調整
        ImGui::Spacing();
        if (ImGui::SliderFloat(CONCAT("Omega gain##", _this->name), &_this->omegaGain, 1e-6f, 1e-2f, "%.6f", ImGuiSliderFlags_Logarithmic)) {
            _this->dsp.setMMGains(_this->omegaGain, _this->muGain);
            _this->saveConfig();
        }
        if (ImGui::SliderFloat(CONCAT("Mu gain##", _this->name), &_this->muGain, 1e-3f, 1.0f, "%.4f", ImGuiSliderFlags_Logarithmic)) {
            _this->dsp.setMMGains(_this->omegaGain, _this->muGain);
            _this->saveConfig();
        }

        // 出力オプション
        ImGui::Spacing();
        if (ImGui::Checkbox(CONCAT("Show CRC failures##", _this->name), &_this->showAllBlocks)) { _this->saveConfig(); }
        if (ImGui::Checkbox(CONCAT("Save text log##", _this->name), &_this->fileOutputEnabled)) { _this->saveConfig(); }
        if (ImGui::Checkbox(CONCAT("Save JSONL##", _this->name), &_this->jsonlFileEnabled)) { _this->saveConfig(); }
        if (ImGui::Checkbox(CONCAT("Raw bitstream capture (analysis)##", _this->name), &_this->rawCaptureEnabled)) { _this->saveConfig(); }
        if (ImGui::Checkbox(CONCAT("IQ capture (192kHz, analysis)##", _this->name), &_this->iqCaptureEnabled)) {
            if (_this->iqCaptureEnabled) { _this->dsp.openIqCapture(_this->outPath(".iq")); }
            else { _this->dsp.closeIqCapture(); }
        }
        if (_this->dsp.iqCapturing()) { ImGui::SameLine(); ImGui::TextColored(ImVec4(0.9f,0.6f,0.2f,1.0f), "REC"); }

        // JSONL TCP サーバ (接続クライアントへ JSON 行を push 配信)
        if (ImGui::Checkbox(CONCAT("JSONL TCP server##", _this->name), &_this->jsonlTcpEnabled)) {
            if (_this->jsonlTcpEnabled) {
                if (!_this->jsonlServer.start(_this->jsonlTcpPort)) { _this->jsonlTcpEnabled = false; }
            } else {
                _this->jsonlServer.stop();
            }
            _this->saveConfig();
        }
        {
            bool locked = _this->jsonlServer.running();
            if (locked) { style::beginDisabled(); }
            ImGui::SetNextItemWidth(menuWidth * 0.5f);
            if (ImGui::InputInt(CONCAT("Port##vics_tcp_", _this->name), &_this->jsonlTcpPort)) {
                if (_this->jsonlTcpPort < 1) { _this->jsonlTcpPort = 1; }
                if (_this->jsonlTcpPort > 65535) { _this->jsonlTcpPort = 65535; }
                _this->saveConfig();
            }
            if (locked) { style::endDisabled(); }
        }
        if (_this->jsonlServer.running()) {
            int nc = _this->jsonlServer.clientCount();
            ImGui::TextColored(ImVec4(0.2f, 0.9f, 0.2f, 1.0f),
                               "listening :%d  (%d client%s)",
                               _this->jsonlServer.port(), nc, nc == 1 ? "" : "s");
        }

        if (!_this->enabled) { style::endDisabled(); }

        // メッセージログ
        ImGui::Spacing();
        ImGui::Text("Messages:");
        ImGui::BeginChild(CONCAT("vicslog##", _this->name), ImVec2(menuWidth, 200.0f), true,
                          ImGuiWindowFlags_HorizontalScrollbar);
        {
            std::lock_guard<std::mutex> lck(_this->logMtx);
            for (auto it = _this->log.rbegin(); it != _this->log.rend(); ++it) {
                ImGui::TextUnformatted(it->c_str());
            }
        }
        ImGui::EndChild();
    }

    // ---- 状態 --------------------------------------------------------------
    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo = NULL;
    VicsDSP dsp;
    dsp::sink::Handler<uint8_t> bitSink;
    dsp::sink::Handler<float> softSink;

    darc::L2Decoder l2;
    darc::VicsDecoder vics;
    darc::FrameAssembler frameAsm;

    // コンスタレーション
    static constexpr int kConstPoints = 1024;
    std::mutex constMtx;
    float constBuf[kConstPoints] = {0};
    int constPos = 0;
    ImGui::ConstellationDiagram constDiagram;

    // ログ
    static constexpr size_t kMaxLog = 200;
    std::mutex logMtx;
    std::deque<std::string> log;
    uint64_t msgCount = 0, msgCrcOk = 0;

    // 出力
    std::mutex fileMtx;
    std::ofstream txtFile, jsonlFile;

    // 設定
    bool fileOutputEnabled = false;
    bool jsonlFileEnabled = false;
    bool showAllBlocks = false;
    float omegaGain = 1e-4f;
    float muGain = 0.05f;

    // 選局 (NHK-FM 親局テーブル)
    int stationIdx = 12; // 既定: 東京
    std::string stationList; // ImGui::Combo 用の NUL 区切りラベル

    // JSONL TCP サーバ
    JsonlTcpServer jsonlServer;
    bool jsonlTcpEnabled = false;
    int jsonlTcpPort = 7355;

    // 縦 (272,190) FEC
    bool fecEnabled = false;

    // 生ビットストリームキャプチャ (復調診断用)
    bool rawCaptureEnabled = false;
    std::mutex rawMtx;
    std::ofstream rawFile;
    uint8_t rawBitAccum_ = 0;
    int rawBitN_ = 0;

    // IQ キャプチャ (復調診断用)
    bool iqCaptureEnabled = false;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/vics_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new VICSDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (VICSDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}

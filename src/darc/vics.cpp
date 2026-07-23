#include "vics.h"
#include <cstdio>

namespace darc {

    const char* channelName(Channel c) {
        switch (c) {
            case Channel::DataGroup:    return "DataGroup";
            case Channel::ShortMessage: return "ShortMsg";
            case Channel::LongMessage:  return "LongMsg";
            case Channel::BlockMessage: return "BlockMsg";
            case Channel::Parity:       return "Parity";
            default:                    return "Unknown";
        }
    }

    std::vector<uint8_t> VicsDecoder::wordsToBytes(const Block& blk, int wordCount) {
        std::vector<uint8_t> out;
        out.reserve(wordCount * 2);
        for (int i = 0; i < wordCount; ++i) {
            out.push_back((uint8_t)((blk.words[i] >> 8) & 0xFF));
            out.push_back((uint8_t)(blk.words[i] & 0xFF));
        }
        return out;
    }

    // ロングメッセージのペイロードを LSB first バイト列で取り出す。
    // L3 ヘッダ(word0) + L4 ヘッダ(word1) の後、word2..10 がデータ。EXT 時は先頭 1 バイト(COM)を除く。
    std::vector<uint8_t> VicsDecoder::payloadLsbFirst(const Block& blk, bool ext) {
        auto rev = [](uint8_t b) -> uint8_t {
            b = (uint8_t)(((b & 0xF0) >> 4) | ((b & 0x0F) << 4));
            b = (uint8_t)(((b & 0xCC) >> 2) | ((b & 0x33) << 2));
            b = (uint8_t)(((b & 0xAA) >> 1) | ((b & 0x55) << 1));
            return b;
        };
        std::vector<uint8_t> pl;
        for (int wi = 2; wi < BLOCK_INFO_WORDS; ++wi) {
            pl.push_back(rev((uint8_t)((blk.words[wi] >> 8) & 0xFF)));
            pl.push_back(rev((uint8_t)(blk.words[wi] & 0xFF)));
        }
        if (ext && !pl.empty()) { pl.erase(pl.begin()); } // COM バイトを除去
        return pl;
    }

    void VicsDecoder::emitDataGroup(const DataGroup& dg) {
        VicsMessage m;
        m.channel = Channel::DataGroup;
        m.crcOk = true;
        m.isDataGroup = true;
        m.dgCrcOk = dg.crcOk;
        m.dataGroupType = dg.header.dataGroupType;
        m.payload = dg.bytes;
        m.text = extractText(dg.bytes);

        char sbuf[256];
        std::snprintf(sbuf, sizeof(sbuf),
            "== DataGroup type=%d(%s) CI=%d RI=%d len=%zu %s ==",
            dg.header.dataGroupType, dataGroupTypeName(dg.header.dataGroupType),
            dg.header.continuityIndex, dg.header.repetitionIndex, dg.bytes.size(),
            dg.crcChecked ? (dg.crcOk ? "CRC16:OK" : "CRC16:NG") : "noCRC");
        m.summary = sbuf;
        if (handler_) { handler_(m); }
    }

    std::string VicsDecoder::extractText(const std::vector<uint8_t>& bytes) {
        std::string s;
        for (uint8_t b : bytes) {
            if (b >= 0x20 && b <= 0x7E) { s.push_back((char)b); }
        }
        return s;
    }

    void VicsDecoder::reset() {
        framesSeen_ = 0;
    }

    void VicsDecoder::onBlock(const Block& blk) {
        // パリティブロックは縦方向 (272,190) RS 訂正専用。ここでは訂正未実装のため計数のみ。
        if (blk.isParity()) {
            if (blk.bic == BIC4) { framesSeen_++; } // 便宜的にパリティ先頭でフレーム境界を数える
            return;
        }

        VicsMessage msg;
        msg.bic = blk.bic;
        msg.crcOk = blk.crcOk;

        const uint16_t w0 = blk.words[0];
        const int hi = (w0 & 0xF000) >> 12;

        char sbuf[192];
        switch (hi) {
            case 0x1: { // データグループ
                msg.channel = Channel::DataGroup;
                msg.cid = (w0 & 0x00F0) >> 4;
                msg.nid = (blk.words[1] & 0xF000) >> 12;
                msg.dataGroupType = (w0 & 0x000F);
                msg.serviceId = (blk.words[3] & 0xFFFC) >> 2;
                // 情報部 11 word 中、ヘッダ以降をペイロードとして取り出す
                msg.payload = wordsToBytes(blk, BLOCK_INFO_WORDS);
                msg.text = extractText(msg.payload);
                std::snprintf(sbuf, sizeof(sbuf),
                    "DataGroup type=%d CID=%d NID=%d SID=%d %s%s",
                    msg.dataGroupType, msg.cid, msg.nid, msg.serviceId,
                    msg.crcOk ? "" : "[CRC!] ",
                    msg.text.empty() ? "" : ("\"" + msg.text + "\"").c_str());
                break;
            }
            case 0x9: { // ショートメッセージ
                msg.channel = Channel::ShortMessage;
                msg.payload = wordsToBytes(blk, BLOCK_INFO_WORDS);
                msg.text = extractText(msg.payload);
                std::snprintf(sbuf, sizeof(sbuf), "ShortMsg %s%s",
                    msg.crcOk ? "" : "[CRC!] ",
                    msg.text.empty() ? "" : ("\"" + msg.text + "\"").c_str());
                break;
            }
            case 0x5: { // ロングメッセージ (L3/L4 ヘッダ) — データグループ再組立の対象
                msg.channel = Channel::LongMessage;
                int di = (w0 & 0x0800) >> 11;
                int sc = (w0 & 0x03C0) >> 6;
                const uint16_t w1 = blk.words[1];
                int fl   = (w1 >> 10) & 0x3; // F/L: セグメント位置
                int ext  = (w1 >> 9) & 0x1;
                int addr = (w1 & 0x01FF);
                msg.payload = wordsToBytes(blk, BLOCK_INFO_WORDS);
                msg.text = extractText(msg.payload);
                std::snprintf(sbuf, sizeof(sbuf), "LongMsg DI=%d SC=%d addr=%d FL=%d %s%s",
                    di, sc, addr, fl, msg.crcOk ? "" : "[CRC!] ",
                    msg.text.empty() ? "" : ("\"" + msg.text + "\"").c_str());

                // CRC OK ブロックのみデータグループへ供給。ペイロードは LSB first。
                if (blk.crcOk) {
                    const bool first = (fl == 2 || fl == 3);
                    const bool last  = (fl == 1 || fl == 3);
                    if (first) { dgReasm_.clear(addr); }
                    std::vector<uint8_t> pl = payloadLsbFirst(blk, ext);
                    DataGroup dg;
                    if (dgReasm_.feed(addr, pl, last, dg)) { emitDataGroup(dg); }
                }
                break;
            }
            case 0xD: { // ブロックメッセージ (VICS 図形/地図情報が載ることが多い)
                msg.channel = Channel::BlockMessage;
                int di = (w0 & 0x0800) >> 11;
                int sch = (w0 & 0x0700) >> 8;
                msg.payload = wordsToBytes(blk, BLOCK_INFO_WORDS);
                msg.text = extractText(msg.payload);
                std::snprintf(sbuf, sizeof(sbuf), "BlockMsg DI=%d Sch=%d %s%s",
                    di, sch, msg.crcOk ? "" : "[CRC!] ",
                    msg.text.empty() ? "" : ("\"" + msg.text + "\"").c_str());
                break;
            }
            default: {
                msg.channel = Channel::Unknown;
                msg.payload = wordsToBytes(blk, BLOCK_INFO_WORDS);
                std::snprintf(sbuf, sizeof(sbuf), "Unknown hi=0x%X %s",
                    hi, msg.crcOk ? "" : "[CRC!]");
                break;
            }
        }
        msg.summary = sbuf;

        if (handler_) { handler_(msg); }
    }

} // namespace darc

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
            case 0x5: { // ロングメッセージ (L3/L4 ヘッダ)
                msg.channel = Channel::LongMessage;
                int di = (w0 & 0x0800) >> 11;
                int sc = (w0 & 0x03C0) >> 6;
                int addr = (blk.words[1] & 0x01FF);
                msg.payload = wordsToBytes(blk, BLOCK_INFO_WORDS);
                msg.text = extractText(msg.payload);
                std::snprintf(sbuf, sizeof(sbuf), "LongMsg DI=%d SC=%d addr=%d %s%s",
                    di, sc, addr, msg.crcOk ? "" : "[CRC!] ",
                    msg.text.empty() ? "" : ("\"" + msg.text + "\"").c_str());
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

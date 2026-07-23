#pragma once
#include <cstdint>
#include <vector>
#include <string>
#include <map>
#include "constants.h"

// ---------------------------------------------------------------------------
// DARC L5 データグループ層 (ETSI EN 300 751 clause 9.2, 11.2.5)。
//
// データは 1〜15 個のロングメッセージ (LMCh) に分割されてデータグループとして運ばれる。
// データグループ = グループヘッダ + データ + (任意) CRC-16。
//
// L5 CRC-16 は g(x)=x^16+x^12+x^5+1 (CCITT 0x1021)、init=0xFFFF, xorout=0xFFFF。
// 仕様の検証ベクタ (40 21 41 42 43 -> 87F5) と一致することを確認済み。
//
// 注意: VICS 固有の「データグループ番号 → 渋滞/旅行時間」の対応や、渋滞度・リンク列の
//        レコード形式は ARIB STD-B3 / VICS 仕様側で定義され、本層(DARC 伝送)には含まれない。
//        本モジュールは「検証済みの完全なデータグループ単位」を組み立てるところまでを担う。
// ---------------------------------------------------------------------------

namespace darc {

    // L5 データグループ CRC-16 (CCITT, init/xorout = 0xFFFF)。
    inline uint16_t crc16DataGroup(const uint8_t* data, size_t len) {
        uint16_t crc = 0xFFFF;
        for (size_t i = 0; i < len; ++i) {
            crc ^= (uint16_t)data[i] << 8;
            for (int b = 0; b < 8; ++b) {
                if (crc & 0x8000) { crc = (uint16_t)((crc << 1) ^ 0x1021); }
                else              { crc = (uint16_t)(crc << 1); }
            }
        }
        return (uint16_t)(crc ^ 0xFFFF);
    }

    inline uint16_t crc16DataGroup(const std::vector<uint8_t>& d) {
        return crc16DataGroup(d.data(), d.size());
    }

    // データグループ最小ヘッダ (先頭 16bit) の復号結果。
    struct DataGroupHeader {
        int dgcaFlag = 0;      // DGCA フィールドの有無
        int crcFlag = 0;       // 末尾 CRC-16 の有無
        int sessionFlag = 0;   // セグメント番号/last flag の有無
        int userAccessFlag = 0;
        int dataGroupType = 0; // Table 32
        int continuityIndex = 0;
        int repetitionIndex = 0;
    };

    // 先頭 2 バイト (MSB first) からヘッダを復号。
    inline DataGroupHeader parseDataGroupHeader(uint8_t b0, uint8_t b1) {
        DataGroupHeader h;
        h.dgcaFlag       = (b0 >> 7) & 1;
        h.crcFlag        = (b0 >> 6) & 1;
        h.sessionFlag    = (b0 >> 5) & 1;
        h.userAccessFlag = (b0 >> 4) & 1;
        h.dataGroupType  = b0 & 0x0F;
        h.continuityIndex = (b1 >> 4) & 0x0F;
        h.repetitionIndex = b1 & 0x0F;
        return h;
    }

    inline const char* dataGroupTypeName(int t) {
        switch (t) {
            case 0x0: return "General";                 // 一般データ (CA なし)
            case 0x1: return "CA-Message";              // 限定受信 (ECM/EMM)
            case 0x2: return "General+CA";              // 一般データ (CA あり得る)
            case 0x3: return "MOT-header";
            case 0x4: return "MOT-data";
            case 0x5: return "MOT-data+CA";
            case 0xC: return "FileTransferDesc";
            default:  return "reserved";
        }
    }

    // LMCh データグループ再組立。
    //   同一アドレスの L4 ペイロードを連結し、last セグメントで 1 データグループを確定。
    //   CRC フラグが立っていれば CRC-16 を検証し、通ったものだけ「有効」とする。
    struct DataGroup {
        int address = 0;
        DataGroupHeader header;
        std::vector<uint8_t> bytes;  // ヘッダ込みのデータグループ全体
        bool crcChecked = false;
        bool crcOk = false;
    };

    class DataGroupReassembler {
    public:
        // addr      : L4 パケットのアドレス (データグループを束ねる鍵)
        // payload   : この L4 パケットのデータ部 (バイト列, ビット順は呼び出し側で正規化済み)
        // last      : この L4 パケットがデータグループの最終セグメントか
        // 戻り値    : データグループが確定したら true (out に格納)
        bool feed(int addr, const std::vector<uint8_t>& payload, bool last, DataGroup& out) {
            auto& buf = buffers_[addr];
            buf.insert(buf.end(), payload.begin(), payload.end());

            // 上限: 15 ロングメッセージぶんを大きく超えたら破棄
            if (buf.size() > 4096) { buffers_.erase(addr); return false; }
            if (!last) { return false; }

            DataGroup dg;
            dg.address = addr;
            dg.bytes = buf;
            buffers_.erase(addr);

            if (dg.bytes.size() >= 2) {
                dg.header = parseDataGroupHeader(dg.bytes[0], dg.bytes[1]);
                if (dg.header.crcFlag && dg.bytes.size() >= 4) {
                    // 末尾 2 バイトが CRC-16
                    size_t n = dg.bytes.size();
                    uint16_t rx = (uint16_t)(dg.bytes[n - 2] << 8) | dg.bytes[n - 1];
                    uint16_t calc = crc16DataGroup(dg.bytes.data(), n - 2);
                    dg.crcChecked = true;
                    dg.crcOk = (rx == calc);
                }
            }
            out = dg;
            return true;
        }

        void clear(int addr) { buffers_.erase(addr); }
        void reset() { buffers_.clear(); }

    private:
        std::map<int, std::vector<uint8_t>> buffers_;
    };

} // namespace darc

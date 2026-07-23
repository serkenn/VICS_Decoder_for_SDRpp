#pragma once
#include <cstdint>

// ---------------------------------------------------------------------------
// DARC (Data Radio Channel) layer-2 constants.
//
// VICS FM 多重放送 は NHK が開発した DARC 方式で伝送される。
// 物理層: 76 kHz 副搬送波 / L-MSK / 16 kbit/s
// 規格   : ARIB STD-B3 (国内) / ETSI EN 300 751 (欧州、内容は同一)
//
// 本ヘッダの値は EN 300 751 V1.2.1 に準拠する。
// ---------------------------------------------------------------------------

namespace darc {

    // Block Identification Codes (16 bit). フレーム内でブロック種別を識別する同期語。
    //  BIC3: 情報ブロック (先頭 60 ブロック)
    //  BIC2: 情報ブロック (次 70 ブロック)
    //  BIC1: 情報ブロック (次 60 ブロック)   -> 情報 190 ブロック
    //  BIC4: パリティブロック (末尾 82 ブロック) -> 縦方向誤り訂正
    static constexpr uint16_t BIC1 = 0x135E;
    static constexpr uint16_t BIC2 = 0x74A6;
    static constexpr uint16_t BIC3 = 0xA791;
    static constexpr uint16_t BIC4 = 0xC875;

    // ブロック構成 (bit)
    static constexpr int BLOCK_LEN       = 288; // BIC(16) + データ(272)
    static constexpr int BLOCK_DLEN      = 272; // 情報(176) + CRC(14) + パリティ(82)
    static constexpr int BLOCK_INFO_LEN  = 176; // L2 情報部
    static constexpr int BLOCK_INFO_WORDS = BLOCK_INFO_LEN / 16; // 11 words

    // フレーム構成
    static constexpr int FRAME_ROWS      = 272; // 1 フレーム = 272 ブロック
    static constexpr int FRAME_INFO_ROWS = 190; // 情報ブロック数
    static constexpr int FRAME_PARITY_ROWS = 82; // (272,190) 縦 RS パリティ

    // ブロック CRC-14 生成多項式 (x^14 + x^11 + x^2 + 1 相当, 反映表現 0x4805)
    static constexpr uint16_t CRC14_POLY = 0x4805;

    // 副搬送波・変調パラメータ
    static constexpr double SUBCARRIER_HZ = 76000.0;   // 副搬送波周波数
    static constexpr double BITRATE       = 16000.0;   // ビットレート
    static constexpr double MSK_DEVIATION = 4000.0;    // ±4 kHz (1 = +4k, 0 = -4k)

    // ブロックのデスクランブル用系列 (272 bit を 16bit x 17語ぶん XOR、EN 300 751)。
    // 情報 272bit に対し先頭 17 語 (=272bit) を XOR する。
    static const uint16_t SCRAMBLE_TABLE[19] = {
        0xAFAA, 0x814A, 0xF2EE, 0x073A, 0x4F5D,
        0x4486, 0x70BD, 0xB343, 0xBC3F, 0xE0F7,
        0xC5CC, 0x8253, 0xB479, 0xF362, 0xA471,
        0xB571, 0x3110, 0x0846, 0x1390
    };

    inline const char* bicName(uint16_t bic) {
        switch (bic) {
            case BIC1: return "BIC1";
            case BIC2: return "BIC2";
            case BIC3: return "BIC3";
            case BIC4: return "BIC4";
            default:   return "----";
        }
    }

    inline bool isKnownBIC(uint16_t bic) {
        return bic == BIC1 || bic == BIC2 || bic == BIC3 || bic == BIC4;
    }

    inline bool isParityBIC(uint16_t bic) { return bic == BIC4; }

} // namespace darc

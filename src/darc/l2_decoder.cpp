#include "l2_decoder.h"
#include <bitset>

namespace darc {

    void L2Decoder::reset() {
        state_ = State::Acquire;
        locked_ = false;
        sync_ = 0;
        curBic_ = 0;
        invert_ = false;
        bitCount_ = 0;
        verifyBits_ = 0;
        for (auto& w : block_) { w = 0; }
    }

    // 16bit s と各 BIC のハミング距離が maxDist 以下なら正規 BIC を返す。
    uint16_t L2Decoder::bicMatch(uint16_t s, int maxDist, bool& inverted) {
        static const uint16_t bics[4] = { BIC1, BIC2, BIC3, BIC4 };
        for (uint16_t b : bics) {
            if (__builtin_popcount((unsigned)((uint16_t)(s ^ b))) <= maxDist) { inverted = false; return b; }
        }
        uint16_t si = (uint16_t)(~s);
        for (uint16_t b : bics) {
            if (__builtin_popcount((unsigned)((uint16_t)(si ^ b))) <= maxDist) { inverted = true; return b; }
        }
        return 0;
    }

    // CRC-14 (生成多項式 0x4805)。EN 300 751 の (272,190) 短縮巡回符号の検査。
    // 情報 176bit + CRC 14bit = 190bit を検査する。
    bool L2Decoder::crc14(const uint16_t words[12]) {
        std::bitset<190> data;
        for (int i = 0; i < 12; ++i) {
            int jmax = std::min(16, 190 - i * 16);
            for (int j = 0; j < jmax; ++j) {
                data[i * 16 + j] = ((words[i] << j) & 0x8000) != 0;
            }
        }
        std::bitset<15> pol(CRC14_POLY);
        for (int i = 0; i < 172; ++i) {
            if (!data[i]) { continue; }
            for (int j = 0; j < 15; ++j) {
                data[i + j] = data[i + j] ^ pol[j];
            }
        }
        for (int i = 0; i < 172; ++i) {
            if (data[i]) { return false; }
        }
        return true;
    }

    void L2Decoder::emitBlock() {
        Block blk;
        blk.bic = curBic_;
        blk.inverted = invert_;
        // デスクランブル (272bit = 17 word を SCRAMBLE_TABLE と XOR)
        for (int i = 0; i < 17; ++i) {
            blk.words[i] = block_[i] ^ SCRAMBLE_TABLE[i];
        }
        // CRC-14 は情報部先頭 12 word (176bit + 14bit CRC を含む領域) で検査
        blk.crcOk = crc14(blk.words);

        blocksTotal_++;
        if (blk.crcOk) { blocksCrcOk_++; }

        if (handler_) { handler_(blk); }
    }

    void L2Decoder::pushBit(uint8_t bit) {
        uint8_t b = invert_ ? (bit ^ 1u) : (bit & 1u);
        sync_ = (sync_ << 1) | (b & 1u);

        switch (state_) {
            case State::Acquire: {
                // 未ロック: 完全一致でのみ取得 (誤ロック防止)
                bool inv = false;
                uint16_t m = bicMatch((uint16_t)(sync_ & 0xFFFF), 0, inv);
                if (m) {
                    if (inv) { invert_ = !invert_; }
                    curBic_ = m;
                    startCollect();
                }
                break;
            }
            case State::Collect: {
                int wordIdx = bitCount_ / 16;
                block_[wordIdx] = (uint16_t)((block_[wordIdx] << 1) | (b & 1u));
                bitCount_++;
                if (bitCount_ >= BLOCK_DLEN) {
                    emitBlock();
                    state_ = State::VerifyBic;
                    verifyBits_ = 0;
                    sync_ = 0;
                }
                break;
            }
            case State::VerifyBic: {
                // ブロック境界: 次 16bit を集めて寛容照合 (ロック維持)
                verifyBits_++;
                if (verifyBits_ >= 16) {
                    bool inv = false;
                    uint16_t m = bicMatch((uint16_t)(sync_ & 0xFFFF), kTrackDist, inv);
                    if (m) {
                        if (inv) { invert_ = !invert_; }
                        curBic_ = m;
                        startCollect();
                    } else {
                        // ロック喪失 -> 完全一致の探索へ (sync_ はそのまま継続)
                        locked_ = false;
                        state_ = State::Acquire;
                    }
                }
                break;
            }
        }
    }

    void L2Decoder::startCollect() {
        state_ = State::Collect;
        locked_ = true;
        bitCount_ = 0;
        for (auto& w : block_) { w = 0; }
    }

} // namespace darc

#include "l2_decoder.h"
#include <bitset>

namespace darc {

    void L2Decoder::reset() {
        state_ = State::Search;
        sync_ = 0;
        curBic_ = 0;
        invert_ = false;
        bitCount_ = 0;
        for (auto& w : block_) { w = 0; }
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

        if (state_ == State::Search) {
            uint16_t s = (uint16_t)(sync_ & 0xFFFF);
            uint16_t sInv = (uint16_t)(~sync_ & 0xFFFF);
            if (isKnownBIC(s)) {
                curBic_ = s;
                state_ = State::Collect;
                bitCount_ = 0;
                for (auto& w : block_) { w = 0; }
            } else if (isKnownBIC(sInv)) {
                // 極性反転を検出 -> 以降のビットを反転して追従
                invert_ = !invert_;
                curBic_ = sInv;
                state_ = State::Collect;
                bitCount_ = 0;
                for (auto& w : block_) { w = 0; }
            }
            return;
        }

        // State::Collect — BIC の後続 272bit を収集
        int wordIdx = bitCount_ / 16;
        block_[wordIdx] = (uint16_t)((block_[wordIdx] << 1) | (b & 1u));
        bitCount_++;

        if (bitCount_ >= BLOCK_DLEN) {
            emitBlock();
            // 次ブロックの BIC を検証して同期維持を判定
            bitCount_ = 0;
            for (auto& w : block_) { w = 0; }
            sync_ = 0;
            // 次の 16bit を集めて BIC 照合するため一旦 Search に戻すが、
            // 同期はビット境界が揃っているので即再ロックされる。
            state_ = State::Search;
        }
    }

} // namespace darc

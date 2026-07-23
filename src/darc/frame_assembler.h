#pragma once
#include <array>
#include <bitset>
#include <functional>
#include "l2_decoder.h"
#include "frame_fec.h"

// ---------------------------------------------------------------------------
// DARC フレーム組立 + 縦 (272,190) 消失訂正。
//
// L2Decoder が出すブロックを順に受け取り、Frame B (NHK/VICS) の 190 情報ブロック +
// 82 縦パリティブロックにまとめる。CRC NG の情報ブロックを消失として VerticalFec で
// 復元し、復元後に CRC-14 が通ったブロックだけを「回収メッセージ」として再配信する。
//
// フレーム先頭は BIC1 の連続 (INFORMATION 1..13) で検出する。良好ブロックは従来どおり
// 即時に上位へ渡し (本器の外)、本器は「本来落ちていた消失ブロックの回収」だけを担う。
// ---------------------------------------------------------------------------

namespace darc {

    inline std::bitset<FEC_COLS> blockToBits(const Block& b) {
        std::bitset<FEC_COLS> bits;
        for (int w = 0; w < 17; ++w) {
            for (int k = 0; k < 16; ++k) {
                if ((b.words[w] >> (15 - k)) & 1) { bits.set(w * 16 + k); }
            }
        }
        return bits;
    }

    inline void bitsToWords(const std::bitset<FEC_COLS>& bits, uint16_t words[17]) {
        for (int w = 0; w < 17; ++w) {
            uint16_t v = 0;
            for (int k = 0; k < 16; ++k) {
                if (bits[w * 16 + k]) { v |= (1u << (15 - k)); }
            }
            words[w] = v;
        }
    }

    class FrameAssembler {
    public:
        // 復元に成功した (CRC-14 が通った) ブロックを配信するコールバック。
        using RecoverHandler = std::function<void(const Block&)>;

        explicit FrameAssembler(RecoverHandler handler) : handler_(std::move(handler)) {}

        void setEnabled(bool en) { enabled_ = en; if (!en) { resetFrame(); } }
        bool enabled() const { return enabled_; }

        uint64_t framesProcessed() const { return framesProcessed_; }
        uint64_t blocksRecovered() const { return blocksRecovered_; }

        void onBlock(const Block& blk) {
            if (!enabled_) { return; }

            const bool isParity = blk.isParity();
            const bool isBic1 = (blk.bic == BIC1);

            // フレーム先頭検出: BIC1 が「非 BIC1 の後に」現れたら新フレーム開始
            if (isBic1 && sawNonBic1_) {
                // 直前フレームが十分埋まっていれば処理
                finalizeFrame();
                resetFrame();
            }
            if (!isBic1) { sawNonBic1_ = true; }

            if (isParity) {
                if (parityCount_ < FEC_P) {
                    parity_[parityCount_] = blockToBits(blk);
                    parityCount_++;
                }
            } else {
                if (infoCount_ < FEC_K) {
                    info_[infoCount_] = blockToBits(blk);
                    infoErased_[infoCount_] = !blk.crcOk;
                    if (!blk.crcOk) { info_[infoCount_].reset(); } // 消失は 0 化
                    infoCount_++;
                }
            }

            // フレーム満杯なら処理
            if (infoCount_ >= FEC_K && parityCount_ >= FEC_P) {
                finalizeFrame();
                resetFrame();
            }
        }

        void reset() { resetFrame(); framesProcessed_ = 0; blocksRecovered_ = 0; }

    private:
        void resetFrame() {
            infoCount_ = 0;
            parityCount_ = 0;
            sawNonBic1_ = false;
            for (auto& e : infoErased_) { e = false; }
        }

        void finalizeFrame() {
            // 情報が全部揃い、パリティも揃っていなければ訂正不能
            if (infoCount_ < FEC_K || parityCount_ < FEC_P) { return; }
            framesProcessed_++;

            // 消失があるか
            bool any = false;
            for (int i = 0; i < FEC_K; ++i) { if (infoErased_[i]) { any = true; break; } }
            if (!any) { return; }

            std::array<bool, FEC_K> erased{};
            for (int i = 0; i < FEC_K; ++i) { erased[i] = infoErased_[i]; }

            int rec = fec_.correct(info_, parity_, erased);
            if (rec <= 0) { return; }

            // 復元された消失ブロックを CRC-14 で検証し、通ったものだけ配信
            for (int i = 0; i < FEC_K; ++i) {
                if (!erased[i]) { continue; }
                Block b;
                b.bic = BIC3;      // 情報ブロック扱い
                b.inverted = false;
                bitsToWords(info_[i], b.words);
                b.crcOk = L2Decoder::checkCrc14(b.words);
                if (b.crcOk) {
                    blocksRecovered_++;
                    if (handler_) { handler_(b); }
                }
            }
        }

        RecoverHandler handler_;
        bool enabled_ = false;

        std::array<std::bitset<FEC_COLS>, FEC_K> info_{};
        std::array<std::bitset<FEC_COLS>, FEC_P> parity_{};
        std::array<bool, FEC_K> infoErased_{};
        int infoCount_ = 0;
        int parityCount_ = 0;
        bool sawNonBic1_ = false;

        VerticalFec fec_;
        uint64_t framesProcessed_ = 0;
        uint64_t blocksRecovered_ = 0;
    };

} // namespace darc

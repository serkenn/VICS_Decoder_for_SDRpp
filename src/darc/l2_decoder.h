#pragma once
#include <cstdint>
#include <functional>
#include "constants.h"

namespace darc {

    // 1 ブロック分の L2 デコード結果。
    struct Block {
        uint16_t bic = 0;                       // 同期語
        uint16_t words[17] = {0};               // デスクランブル後の 272bit (17 word, MSB first)
        bool crcOk = false;                     // CRC-14 検査結果
        bool inverted = false;                  // ビット極性が反転していたか

        // 情報部 176bit の先頭 word へのアクセス補助
        uint16_t info(int i) const { return words[i]; }
        bool isParity() const { return isParityBIC(bic); }
    };

    // ハードビット (0/1) を 1 個ずつ食わせると、BIC 同期・デスクランブル・CRC を行い
    // ブロック単位でコールバックする。MSK 非同期検波によるビット反転は自動追従する。
    class L2Decoder {
    public:
        using BlockHandler = std::function<void(const Block&)>;

        explicit L2Decoder(BlockHandler handler) : handler_(std::move(handler)) {}

        // ビットを 1 個投入する。
        void pushBit(uint8_t bit);

        void reset();

        // 統計
        uint64_t blocksTotal() const { return blocksTotal_; }
        uint64_t blocksCrcOk() const { return blocksCrcOk_; }
        bool locked() const { return locked_; }

        // CRC-14 検査 (情報部先頭 12 word)。外部 (フレーム訂正後の再検証) からも使う。
        static bool checkCrc14(const uint16_t words[12]) { return crc14(words); }

    private:
        // Acquire  : 未ロック。BIC を完全一致で探す (誤ロック防止)。
        // Collect  : ロック中。BIC 後続 272bit を収集。
        // VerifyBic: ブロック境界。次 16bit を寛容照合してロック維持を判定。
        enum class State { Acquire, Collect, VerifyBic };

        void emitBlock();
        void startCollect();
        static bool crc14(const uint16_t words[12]);

        // ロック維持時の BIC 許容ハミング距離 (取得時は 0 = 完全一致)。
        static constexpr int kTrackDist = 3;
        // 16bit s が既知 BIC のいずれかとハミング距離 <= maxDist なら、その正規 BIC 値を返す。
        // なければ 0。inverted 出力で極性反転一致かどうかを返す。
        static uint16_t bicMatch(uint16_t s, int maxDist, bool& inverted);

        BlockHandler handler_;
        State state_ = State::Acquire;
        bool locked_ = false;

        uint32_t sync_ = 0;      // 直近ビットのシフトレジスタ (BIC 検出用)
        uint16_t curBic_ = 0;    // 収集中ブロックの BIC
        bool invert_ = false;    // 現在の極性

        uint16_t block_[17] = {0}; // 収集中の 272bit
        int bitCount_ = 0;         // 収集済みビット数 (0..272)
        int verifyBits_ = 0;       // VerifyBic で集めた 16bit のカウント

        uint64_t blocksTotal_ = 0;
        uint64_t blocksCrcOk_ = 0;
    };

} // namespace darc

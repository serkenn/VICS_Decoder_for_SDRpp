#pragma once
#include <cstdint>
#include <array>
#include <bitset>
#include <vector>
#include "constants.h"

// ---------------------------------------------------------------------------
// DARC 積符号の縦方向 (272,190) 消失訂正。
//
// 規格 (ETSI EN 300 751 V1.2.1, clause 11):
//   ブロックパリティ生成多項式 (次数 82)
//   g(x)= x^82 +x^77+x^76+x^71+x^67+x^66+x^56+x^52+x^48
//        +x^40+x^36+x^34+x^24+x^22+x^18+x^10+x^4 +1
//   (272,190) 短縮多数決復号可能 差集合巡回符号。
//
// フレーム (Frame B, NHK/VICS) は 190 情報ブロック + 82 縦パリティブロック。
// ブロック内の各「列」(同じビット位置) について、190 情報ビット + 82 パリティ
// ビットが (272,190) 系統符号の符号語を成す:  parity = Σ_i data_i · Gp[i]  (GF(2))。
//
// CRC-14 が NG の情報ブロックを「消失」とみなし、縦パリティから復元する消失訂正。
// 消失位置は全 272 列で共通なので、GF(2) 上で 1 フレーム 1 回だけ解いて全列へ適用。
// (パリティブロックは無誤りと仮定。水平方向の多数決訂正は本実装では未対応。)
// ---------------------------------------------------------------------------

namespace darc {

    static constexpr int FEC_K     = 190; // 情報ブロック数
    static constexpr int FEC_P     = 82;  // 縦パリティブロック数
    static constexpr int FEC_COLS  = 272; // ブロックのビット幅 (= 列数)

    // g(x) の下位 82bit (x^82 の項を除く)。bit k = x^k の係数。
    inline std::bitset<FEC_P> fecGenLow() {
        static const int exps[] = {77,76,71,67,66,56,52,48,40,36,34,24,22,18,10,4,0};
        std::bitset<FEC_P> g;
        for (int e : exps) { g.set(e); }
        return g;
    }

    // 系統符号化: 190 情報ビット -> 82 パリティビット。
    // parity(x) = (data(x)·x^82) mod g(x) を LFSR で計算 (data[0] を x^189 として MSB first)。
    inline std::bitset<FEC_P> fecEncode(const std::bitset<FEC_K>& data) {
        static const std::bitset<FEC_P> G = fecGenLow();
        std::bitset<FEC_P> reg;
        for (int i = 0; i < FEC_K; ++i) {
            bool top = reg[FEC_P - 1] ^ data[i];
            reg <<= 1;
            if (top) { reg ^= G; }
        }
        return reg;
    }

    // パリティ生成行列 Gp (190 x 82): Gp[i] = 単位データベクトル e_i の符号化。
    class FecMatrix {
    public:
        FecMatrix() {
            for (int i = 0; i < FEC_K; ++i) {
                std::bitset<FEC_K> e; e.set(i);
                rows_[i] = fecEncode(e);
            }
        }
        const std::bitset<FEC_P>& row(int i) const { return rows_[i]; }
    private:
        std::array<std::bitset<FEC_P>, FEC_K> rows_;
    };

    inline const FecMatrix& fecMatrix() {
        static const FecMatrix m;
        return m;
    }

    // 縦消失訂正器。
    class VerticalFec {
    public:
        // info[190]   : 情報ブロック (各 272bit)。erased[i]=true の行は復元対象。
        // parity[82]  : 縦パリティブロック (各 272bit)。無誤りと仮定。
        // erased[190] : 消失フラグ (CRC NG)。
        // 戻り値: 復元した消失ブロック数。解けない場合は 0 (info は不変)。
        int correct(std::array<std::bitset<FEC_COLS>, FEC_K>& info,
                    const std::array<std::bitset<FEC_COLS>, FEC_P>& parity,
                    const std::array<bool, FEC_K>& erased) {
            std::vector<int> E;
            for (int i = 0; i < FEC_K; ++i) { if (erased[i]) { E.push_back(i); } }
            const int m = (int)E.size();
            if (m == 0 || m > FEC_P) { return 0; }

            const FecMatrix& M = fecMatrix();

            // B x = s を解く。B は 82 x m、B[i][j] = Gp[E[j]][i]。
            // 拡大行列 aug[82]: 低 m bit = B 行、続く 82 bit = 単位 (どの s ビットか)。
            // 低 m 列をピボットにして掃き出し、各未知 x[j] を s の線形結合として得る。
            std::array<std::bitset<FEC_P + FEC_P>, FEC_P> aug{}; // 幅 m(<=82) + 82 <= 164, ここは <=164
            for (int i = 0; i < FEC_P; ++i) {
                for (int j = 0; j < m; ++j) {
                    if (M.row(E[j])[i]) { aug[i].set(j); }
                }
                aug[i].set(m + i); // s の i 番目
            }

            // 前進消去: 未知列 j=0..m-1 について、まだピボットでない行からピボットを選ぶ
            std::array<int, FEC_P> pivotRow; pivotRow.fill(-1);
            int usedMask = 0; (void)usedMask;
            std::vector<bool> rowUsed(FEC_P, false);
            for (int j = 0; j < m; ++j) {
                int pr = -1;
                for (int i = 0; i < FEC_P; ++i) {
                    if (!rowUsed[i] && aug[i][j]) { pr = i; break; }
                }
                if (pr < 0) { return 0; } // ランク不足 -> 一意に解けない
                rowUsed[pr] = true;
                pivotRow[j] = pr;
                for (int i = 0; i < FEC_P; ++i) {
                    if (i != pr && aug[i][j]) { aug[i] ^= aug[pr]; }
                }
            }
            // 掃き出し後、ピボット行 pivotRow[j] は低 m 部が bit j のみ。
            // x[j] = Σ_k aug[pivotRow[j]][m+k] · s[k]  -> solve[j] に s の係数を格納。
            std::vector<std::bitset<FEC_P>> solve(m);
            for (int j = 0; j < m; ++j) {
                for (int k = 0; k < FEC_P; ++k) {
                    if (aug[pivotRow[j]][m + k]) { solve[j].set(k); }
                }
            }

            // 各列で syndrome を計算し復元
            for (int col = 0; col < FEC_COLS; ++col) {
                std::bitset<FEC_P> s;
                for (int p = 0; p < FEC_P; ++p) { if (parity[p][col]) { s.set(p); } }
                for (int k = 0; k < FEC_K; ++k) {
                    if (erased[k]) { continue; }
                    if (info[k][col]) { s ^= M.row(k); }
                }
                for (int j = 0; j < m; ++j) {
                    // x[j] = パリティ( solve[j] & s )
                    bool bit = (solve[j] & s).count() & 1;
                    info[E[j]][col] = bit;
                }
            }
            return m;
        }
    };

} // namespace darc

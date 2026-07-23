# VICS Decoder for SDR++

SDR++ 向けの **VICS FM 多重放送 (DARC 方式) デコーダ** プラグインです。
NHK-FM 局に重畳される 76 kHz 副搬送波の DARC 信号を復調し、VICS の
交通情報メッセージをリアルタイムに表示・保存します。

> 対応 OS: **Ubuntu (x86_64)** / **macOS (Apple Silicon・Intel)**
> ビルド: **GitHub Actions** / 配布: **GitHub Release**

---

## 仕組み

VICS の FM 多重放送は NHK が開発した **DARC (Data Radio Channel)** 方式で
伝送されます。規格は ARIB STD-B3 (国内) / ETSI EN 300 751 (欧州、内容同一)。

| 層 | 内容 | 本プラグインの実装 |
|----|------|------------------|
| 物理層 | 76 kHz 副搬送波 / L-MSK / 16 kbit/s | ✅ FM 弁別 → 76 kHz シフト → MSK 弁別 → M&M クロック復元 |
| L2 (ブロック) | 288 bit ブロック (BIC16 + データ272) / デスクランブル / CRC-14 | ✅ BIC 同期・極性追従・CRC 検査 |
| フレーム | 272 ブロック (情報190 + パリティ82) の (272,190) 縦訂正 | ✅ Frame B 組立 + 縦 (272,190) **消失訂正** (CRC NG ブロックをパリティから復元) |
| L3/L4 | データグループ / 各論理チャネル | ✅ ヘッダ復号・チャネル分類・LMCh ペイロード抽出 (LSB first) |
| L5 (データグループ) | データグループ再組立 + CRC-16 検証 | ✅ LMCh 再組立・CRC-16 (`x^16+x^12+x^5+1`, 仕様検証ベクタ一致)・種別復号 |
| VICS 応用層 | 渋滞・旅行時間・事象規制の意味解釈 | ⚠️ 未対応 (内容形式は ARIB STD-B3/VICS 仕様で非公開。リンク→座標も解析中) |

### 復調チェーン

```
IQ (広帯域 FM, 192 kHz)
  → Quadrature (FM 弁別器)          … MPX コンポジット
  → RealToComplex
  → FrequencyXlator(-76 kHz)        … 副搬送波を DC へ
  → RationalResampler(192k → 64k)
  → FIR LowPass(±9 kHz)             … RDS(57k) 等の隣接副搬送波を除去
  → Quadrature (MSK 弁別器)         … +4k=1 / -4k=0
  → MM clock recovery (16 kbaud)    … soft シンボル
  → BinarySlicer                    … ハードビット
  → DARC L2 → VICS
```

DARC の L2 定数 (BIC / スクランブル系列 / CRC-14 生成多項式 0x4805) は
ETSI EN 300 751 V1.2.1 に準拠しています。

---

## 使い方

1. Release から自分の OS 用のバイナリを入手します。
   - Ubuntu: `vics_decoder-linux-x86_64.so`
   - macOS (Apple Silicon): `vics_decoder-macos-arm64.dylib`
   - macOS (Intel): `vics_decoder-macos-x86_64.dylib`
2. SDR++ のモジュールディレクトリに配置します。
   - Linux: `/usr/lib/sdrpp/plugins/` など
   - macOS: `SDR++.app/Contents/Plugins/`
3. SDR++ を起動し、**Module Manager** で `vics_decoder` を追加します。
4. **NHK-FM 局**に同調します。メニューの都道府県プルダウンから選んで
   「この局に同調」を押すと、その親局周波数へ自動で合わせます
   (例: 東京 82.5 MHz / 大阪 88.1 MHz / 名古屋 82.5 MHz)。
5. プラグインのメニューで同期状態・CRC 成功率・コンステレーションを確認し、
   受信が安定しない場合は Omega/Mu gain を微調整します。

### 出力

- **テキストログ保存**: `<SDR++設定>/vics_<インスタンス名>.log`
- **JSONL 保存**: `<SDR++設定>/vics_<インスタンス名>.jsonl`
  (1 行 1 メッセージ。`ts`, `ch`, `bic`, `crc`, `sid`, `text` を含む)
- **JSONL TCP サーバ**: 指定ポート (既定 7355) で待受け、接続してきた全クライアントへ
  復号メッセージを JSON Lines で push 配信します。外部ツール連携用。
  例: `nc localhost 7355` で受信できます。

---

## 自分でビルドする

このプラグインは SDR++ のツリー内 (out-of-tree module) としてビルドします。

```bash
# 依存 (Ubuntu)
sudo apt-get install -y build-essential cmake git \
  libfftw3-dev libglfw3-dev libvolk-dev libzstd-dev libspdlog-dev \
  libglew-dev libglu1-mesa-dev

# SDR++ を取得し、プラグインを組み込む
git clone https://github.com/AlexandreRouma/SDRPlusPlus.git
cd SDRPlusPlus
git checkout 8c9f5ee8fe405775bfcd62c8c8f8c0fc928a64af
cp -r /path/to/vics-sdr++-plugin decoder_modules/vics_decoder
echo 'add_subdirectory("decoder_modules/vics_decoder")' >> CMakeLists.txt

# コア + 本プラグインのみビルド
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DOPT_BUILD_AIRSPY_SOURCE=OFF -DOPT_BUILD_AIRSPYHF_SOURCE=OFF \
  -DOPT_BUILD_AUDIO_SOURCE=OFF -DOPT_BUILD_HACKRF_SOURCE=OFF \
  -DOPT_BUILD_PLUTOSDR_SOURCE=OFF -DOPT_BUILD_RTL_SDR_SOURCE=OFF \
  -DOPT_BUILD_AUDIO_SINK=OFF
cmake --build build --target vics_decoder -j$(nproc)

# 生成物
ls build/decoder_modules/vics_decoder/vics_decoder.so
```

macOS は Homebrew で依存を入れ、volk のみソースビルドします
(詳細は `.github/workflows/build.yml` 参照)。

### リリース

`v` 始まりのタグ (例 `v0.1.0`) を push すると、GitHub Actions が
Ubuntu / macOS(arm64, x86_64) 用バイナリをビルドし、GitHub Release に
自動添付します。

---

## 制限事項・今後の課題

- **縦 (272,190) 消失訂正を実装**しました (メニューの「Vertical FEC」で有効化)。
  Frame B を組み立て、CRC-14 が NG の情報ブロックを消失とみなし、82 個の縦パリティ
  ブロックから復元します (生成多項式は EN 300 751 clause 11 準拠、合成フレームで検証済)。
  ただし現状はパリティブロックを無誤りと仮定した**消失訂正のみ**で、水平方向の多数決
  誤り訂正 (パリティブロック自体の誤り訂正含む) は未対応です。消失数が符号の訂正能力を
  超える/一意に解けない場合は安全に訂正を見送ります (誤ったデータは出力しません)。
- **VICS L5 の意味復号 (リンク番号→座標・道路名) は解析中**です。同梱の
  `data/VICSLINK.KWI` (リンクマスタ) は 10 バイト単位のインデックス化バイナリ
  (KIWI-W 系、ASCII 識別子なし) で、メッシュ索引と座標エンコードの解析を継続中です。
  L5 データグループ CRC-16 (`x^16+x^12+x^5+1`) 等の仕様は把握済み。
- 実電波での検証・チューニング (クロック復元利得、LPF 帯域) は今後の課題です。

### NHK-FM 局周波数テーブルについて

同梱の `src/vics_stations.h` は VICS を送出する **NHK-FM 親局 (47 都道府県) の周波数**を収録しています。
中継局を含む細かな周波数は受信地により異なるため、親局で受信できない場合は
最寄りの NHK-FM 中継局へ手動同調してください。

---

## ライセンス

GPL-3.0-or-later (SDR++ 本体に準拠)。DARC/VICS は ARIB STD-B3 / ETSI EN 300 751
に基づく公開規格です。

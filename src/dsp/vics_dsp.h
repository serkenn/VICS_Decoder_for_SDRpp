#pragma once
#include <dsp/processor.h>
#include <dsp/demod/quadrature.h>
#include <dsp/convert/real_to_complex.h>
#include <dsp/channel/frequency_xlator.h>
#include <dsp/multirate/rational_resampler.h>
#include <dsp/filter/fir.h>
#include <dsp/taps/low_pass.h>
#include <dsp/clock_recovery/mm.h>
#include <dsp/digital/binary_slicer.h>
#include <fstream>
#include <mutex>
#include <atomic>
#include <string>
#include <cmath>
#include "../darc/constants.h"

// VICS FM 多重放送 (DARC) 復調チェーン。
//
//   IQ (広帯域 FM, INPUT_SR)
//     -> Quadrature   : FM 弁別器 -> MPX コンポジット (実信号)
//     -> RealToComplex
//     -> FrequencyXlator(-76 kHz) : 副搬送波を DC へ
//     -> RationalResampler(INPUT_SR -> DARC_SR)
//     -> FIR LowPass(~9 kHz)      : 隣接副搬送波 (RDS 57k 等) を除去
//     -> Quadrature   : MSK 弁別器 -> ビット極性 (+4k=1 / -4k=0)
//     -> MM clock recovery(16 kbaud) -> soft シンボル
//     -> BinarySlicer -> ハードビット
//
// 出力: out   = ハードビット (uint8_t 0/1)
//       soft  = 復元シンボル (float, コンスタレーション/アイ表示用)
class VicsDSP : public dsp::Processor<dsp::complex_t, uint8_t> {
    using base_type = dsp::Processor<dsp::complex_t, uint8_t>;

public:
    VicsDSP() {}
    VicsDSP(dsp::stream<dsp::complex_t>* in, double samplerate) { init(in, samplerate); }

    // MM ループ利得 (UI から調整可能)
    float omegaGain = 1e-4f;
    float muGain = 0.05f;

    void init(dsp::stream<dsp::complex_t>* in, double samplerate) {
        _samplerate = samplerate;

        const double darcSr = darc::BITRATE * SPS; // 64 kHz

        // FM (MPX) 弁別器。放送 FM の最大偏移 75 kHz 前後を想定。
        mpxDemod.init(NULL, 80000.0, samplerate);
        r2c.init(NULL);
        xlator.init(NULL, -darc::SUBCARRIER_HZ, samplerate);
        resamp.init(NULL, samplerate, darcSr);

        // DARC 帯域 (±約 9 kHz) を通す狭帯域 LPF。
        lpfTaps = dsp::taps::lowPass(9000.0, 3000.0, darcSr);
        lpf.init(NULL, lpfTaps);

        // DARC レベル計 用の参照分岐 (90 kHz の空き帯域を同じ帯域幅で測る)。
        xlatorRef.init(NULL, -90000.0, samplerate);
        resampRef.init(NULL, samplerate, darcSr);
        lpfRef.init(NULL, lpfTaps);

        // MSK 弁別器 (±4 kHz)。
        bitDemod.init(NULL, darc::MSK_DEVIATION, darcSr);

        // シンボルクロック復元。omega = サンプル/シンボル。
        recov.init(NULL, darcSr / darc::BITRATE, omegaGain, muGain, 0.005);

        base_type::init(in);
    }

    void setMMGains(float omGain, float muG) {
        assert(base_type::_block_init);
        std::lock_guard<std::recursive_mutex> lck(base_type::ctrlMtx);
        base_type::tempStop();
        omegaGain = omGain;
        muGain = muG;
        const double darcSr = darc::BITRATE * SPS;
        recov.init(NULL, darcSr / darc::BITRATE, omegaGain, muGain, 0.005);
        base_type::tempStart();
    }

    // 入力 VFO IQ (192kHz 複素) を保存 (復調診断用)。complex_t = {re,im} float。
    void openIqCapture(const std::string& path) {
        std::lock_guard<std::mutex> lck(iqMtx_);
        iqFile_.open(path, std::ios::binary | std::ios::app);
        captureIq_ = iqFile_.is_open();
    }
    void closeIqCapture() {
        std::lock_guard<std::mutex> lck(iqMtx_);
        captureIq_ = false;
        if (iqFile_.is_open()) { iqFile_.close(); }
    }
    bool iqCapturing() const { return captureIq_; }

    // DARC 副搬送波レベル (76kHz帯 / 90kHz参照帯 の電力比, dB)。>0 で DARC 検出。
    float darcSnrDb() const { return darcSnrDb_; }

    int process(int count, const dsp::complex_t* in, float* softOut, uint8_t* out) {
        if (captureIq_) {
            std::lock_guard<std::mutex> lck(iqMtx_);
            if (iqFile_.is_open()) {
                iqFile_.write((const char*)in, (std::streamsize)count * sizeof(dsp::complex_t));
            }
        }
        // 1) FM 弁別 -> MPX (実信号)
        count = mpxDemod.process(count, (dsp::complex_t*)in, mpxDemod.out.writeBuf);
        // 2) 実 -> 複素
        count = r2c.process(count, mpxDemod.out.writeBuf, r2c.out.writeBuf);
        const int count192 = count; // MPX (192kHz) のサンプル数
        // 3) 副搬送波を DC へ
        count = xlator.process(count, r2c.out.writeBuf, xlator.out.writeBuf);
        // 4) DARC サンプルレートへリサンプル
        count = resamp.process(count, xlator.out.writeBuf, resamp.out.writeBuf);
        // 5) 狭帯域 LPF (隣接副搬送波を除去)
        count = lpf.process(count, resamp.out.writeBuf, lpf.out.writeBuf);

        // 5b) DARC レベル計: DARC帯域(76k)電力 vs 参照帯域(90k, 空き)電力
        {
            double pd = 0.0;
            for (int i = 0; i < count; ++i) {
                const dsp::complex_t& s = lpf.out.writeBuf[i];
                pd += (double)s.re * s.re + (double)s.im * s.im;
            }
            int cr = xlatorRef.process(count192, r2c.out.writeBuf, xlatorRef.out.writeBuf);
            cr = resampRef.process(cr, xlatorRef.out.writeBuf, resampRef.out.writeBuf);
            cr = lpfRef.process(cr, resampRef.out.writeBuf, lpfRef.out.writeBuf);
            double pr = 0.0;
            for (int i = 0; i < cr; ++i) {
                const dsp::complex_t& s = lpfRef.out.writeBuf[i];
                pr += (double)s.re * s.re + (double)s.im * s.im;
            }
            if (count > 0 && cr > 0) {
                pdEma_ = 0.98 * pdEma_ + 0.02 * (pd / count);
                prEma_ = 0.98 * prEma_ + 0.02 * (pr / cr);
                darcSnrDb_ = (float)(10.0 * std::log10((pdEma_ + 1e-12) / (prEma_ + 1e-12)));
            }
        }

        // 6) MSK 弁別 -> ビット極性
        count = bitDemod.process(count, lpf.out.writeBuf, bitDemod.out.writeBuf);
        // 7) クロック復元 -> soft シンボル
        count = recov.process(count, bitDemod.out.writeBuf, softOut);
        // 8) スライサ -> ハードビット
        dsp::digital::BinarySlicer::process(count, softOut, out);
        return count;
    }

    int run() {
        int count = base_type::_in->read();
        if (count < 0) { return -1; }

        count = process(count, base_type::_in->readBuf, soft.writeBuf, base_type::out.writeBuf);

        base_type::_in->flush();
        if (count) {
            if (!base_type::out.swap(count)) { return -1; }
            if (!soft.swap(count)) { return -1; }
        }
        return count;
    }

    // コンスタレーション/アイ表示用の soft シンボル出力。
    dsp::stream<float> soft;

    static constexpr double SPS = 4.0; // サンプル/シンボル (DARC_SR = 64 kHz)

private:
    dsp::demod::Quadrature mpxDemod;
    dsp::convert::RealToComplex r2c;
    dsp::channel::FrequencyXlator xlator;
    dsp::multirate::RationalResampler<dsp::complex_t> resamp;
    dsp::tap<float> lpfTaps;
    dsp::filter::FIR<dsp::complex_t, float> lpf;
    dsp::demod::Quadrature bitDemod;
    dsp::clock_recovery::MM<float> recov;

    // DARC レベル計 参照分岐 (90kHz 空き帯域)
    dsp::channel::FrequencyXlator xlatorRef;
    dsp::multirate::RationalResampler<dsp::complex_t> resampRef;
    dsp::filter::FIR<dsp::complex_t, float> lpfRef;
    double pdEma_ = 0.0, prEma_ = 0.0;
    std::atomic<float> darcSnrDb_{0.0f};

    double _samplerate = 192000.0;

    // IQ キャプチャ
    std::atomic<bool> captureIq_{false};
    std::mutex iqMtx_;
    std::ofstream iqFile_;
};

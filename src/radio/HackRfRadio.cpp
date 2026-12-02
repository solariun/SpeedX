// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/HackRfRadio.cpp
//  Layer:  Radio (a modem's view of an SDR: complex baseband in and out)
//
//  What this file does
//  -------------------
//  Implements src/radio/HackRfRadio.h:
//
//    Filters      Kaiser-windowed sinc low-passes (kaiserLowpass).  The
//                 rate changers use 32 taps per phase (about 80 dB); the SSB
//                 band-pass is the low-pass moved to +centerHz, g[k] =
//                 gain h[k] e^(j w0 (k - D)), so the whole filter is a pure
//                 delay of D samples in its passband (no phase twist).
//    Rings        Every FIR keeps its history twice ("mirrored ring"): a
//                 sample is written at pos and pos + N, so the N newest are
//                 always contiguous at [pos, pos + N) and the dot product
//                 needs no wrap test.
//    Up/down      Polyphase: the interpolator computes each of its L
//                 output phases from T inputs; the decimator computes only
//                 every L-th output.  The oscillator runs at the high rate.
//    HackRfLink   TX: the HackRF's fill callback pulls baseband from the
//                 caller's source in chunks, up-converts into a pending
//                 byte buffer and copies out; RX: the sample callback
//                 down-converts each USB block and hands it on.
//
//  Contributing
//  ------------
//  The per-sample loops are written for clarity first; they cost about
//  64 multiply-adds per output I,Q pair at 2 MS/s (TX) and per input pair
//  (RX), well within a laptop or a Raspberry Pi 4.  Keep tests in
//  tests/test_hackrf_tx.cpp in step with any filter change.
// ============================================================================
#include "HackRfRadio.h"

#include <algorithm>
#include <atomic>
#include <cmath>

#include "../hackrf/HackRf.h"

namespace radio {

namespace {

const double kPi = 3.14159265358979323846;
const unsigned kTapsPerPhase = 32;     // rate changers
const double kRateChangerBeta = 7.857;  // Kaiser beta for ~80 dB
const double kSsbAttenuation = 80.0;    // dB, SSB band-pass design target

// The modified Bessel function I0 (series; converges fast for beta < 20).
double besselI0(double x) {
    double sum = 1, term = 1;
    const double q = x * x / 4;
    for (int k = 1; k < 60; ++k) {
        term *= q / (static_cast<double>(k) * k);
        sum += term;
        if (term < sum * 1e-17) break;
    }
    return sum;
}

// A linear-phase low-pass of n taps, cutoff in cycles per sample (0..0.5),
// Kaiser window `beta`, scaled so the taps sum to `gain`.
std::vector<double> kaiserLowpass(std::size_t n, double cutoff, double beta, double gain) {
    std::vector<double> h(n);
    const double mid = (static_cast<double>(n) - 1) / 2;
    const double i0beta = besselI0(beta);
    double sum = 0;
    for (std::size_t k = 0; k < n; ++k) {
        const double t = static_cast<double>(k) - mid;
        const double x = 2 * cutoff * t;
        const double sinc = std::fabs(x) < 1e-12 ? 1.0 : std::sin(kPi * x) / (kPi * x);
        const double r = n > 1 ? t / mid : 0;
        const double w = besselI0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0beta;
        h[k] = 2 * cutoff * sinc * w;
        sum += h[k];
    }
    for (std::size_t k = 0; k < n; ++k) h[k] *= gain / sum;
    return h;
}

// The SSB band-pass taps (not yet reversed), see the file header.
std::vector<Cf> ssbTaps(const SsbParams& p, double gain) {
    const double fs = p.sampleRate > 0 ? p.sampleRate : 48000;
    double pass = std::fabs(p.halfPassHz), stop = std::fabs(p.halfStopHz);
    if (stop <= pass) stop = pass + 100;  // (a usable filter whatever was asked)
    const double transition = (stop - pass) / fs;
    const double beta = 0.1102 * (kSsbAttenuation - 8.7);
    std::size_t n = static_cast<std::size_t>(std::ceil((kSsbAttenuation - 7.95) / (14.36 * transition))) + 1;
    n = std::max<std::size_t>(n, 15);
    n = std::min<std::size_t>(n, 16383);
    if (n % 2 == 0) ++n;  // an odd length: an integer delay
    const std::vector<double> h = kaiserLowpass(n, (pass + stop) / 2 / fs, beta, 1.0);
    const double w0 = 2 * kPi * p.centerHz / fs;
    const double mid = (static_cast<double>(n) - 1) / 2;
    std::vector<Cf> g(n);
    for (std::size_t k = 0; k < n; ++k) {
        const double ph = w0 * (static_cast<double>(k) - mid);
        g[k] = Cf(static_cast<float>(gain * h[k] * std::cos(ph)), static_cast<float>(gain * h[k] * std::sin(ph)));
    }
    std::reverse(g.begin(), g.end());  // oldest-first dot product
    return g;
}

}  // namespace

// ---------------------------------------------------------------------------
//  Nco
// ---------------------------------------------------------------------------
Nco::Nco(double frequencyHz, double rate) : step_(1, 0), phasor_(1, 0), count_(0) { set(frequencyHz, rate); }

void Nco::set(double frequencyHz, double rate) {
    const double w = rate > 0 ? 2 * kPi * frequencyHz / rate : 0;
    step_ = std::complex<double>(std::cos(w), std::sin(w));
    reset();
}

void Nco::reset() {
    phasor_ = std::complex<double>(1, 0);
    count_ = 0;
}

std::complex<double> Nco::next() {
    const std::complex<double> v = phasor_;
    phasor_ *= step_;
    if (++count_ >= 1024) {  // keep |phasor| at 1 (rounding would drift it)
        count_ = 0;
        phasor_ /= std::abs(phasor_);
    }
    return v;
}

// ---------------------------------------------------------------------------
//  Upconverter
// ---------------------------------------------------------------------------
Upconverter::Upconverter(double inRate, unsigned factor, double offsetHz, float level)
    : inRate_(inRate), factor_(std::max(1u, std::min(factor, 1000u))), taps_(kTapsPerPhase), pos_(0),
      level_(0.5f), clipped_(0) {
    setLevel(level);
    const std::size_t n = static_cast<std::size_t>(factor_) * taps_;
    const std::vector<double> h = kaiserLowpass(n, 0.5 / factor_, kRateChangerBeta, factor_);
    phases_.resize(n);
    for (unsigned p = 0; p < factor_; ++p)
        for (unsigned i = 0; i < taps_; ++i)
            phases_[p * taps_ + i] = static_cast<float>(h[p + static_cast<std::size_t>(taps_ - 1 - i) * factor_]);
    history_.assign(2 * taps_, Cf(0, 0));
    nco_.set(offsetHz, inRate_ * factor_);
}

void Upconverter::setLevel(float level) {
    level_ = std::isfinite(level) ? std::max(0.0f, std::min(1.0f, level)) : 0.0f;
}

void Upconverter::reset() {
    std::fill(history_.begin(), history_.end(), Cf(0, 0));
    pos_ = 0;
    nco_.reset();
}

void Upconverter::process(const Cf* in, std::size_t n, std::vector<std::int8_t>& out) {
    scratch_.resize(static_cast<std::size_t>(factor_));
    for (std::size_t s = 0; s < n; ++s) {
        history_[pos_] = history_[pos_ + taps_] = in[s];
        if (++pos_ == taps_) pos_ = 0;
        const Cf* x = &history_[pos_];
        for (unsigned p = 0; p < factor_; ++p) {
            const float* h = &phases_[p * taps_];
            float re = 0, im = 0;
            for (unsigned i = 0; i < taps_; ++i) {
                re += h[i] * x[i].real();
                im += h[i] * x[i].imag();
            }
            const std::complex<double> o = nco_.next();
            scratch_[p] = Cf(static_cast<float>(re * o.real() - im * o.imag()),
                             static_cast<float>(re * o.imag() + im * o.real()));
        }
        const std::size_t at = out.size();
        out.resize(at + 2 * factor_);
        toInt8(&scratch_[0], factor_, level_, &out[at], clipped_);
    }
}

void Upconverter::flush(std::vector<std::int8_t>& out) {
    const std::vector<Cf> zeros(taps_, Cf(0, 0));
    process(&zeros[0], zeros.size(), out);
    reset();
}

void Upconverter::toInt8(const Cf* in, std::size_t n, float level, std::int8_t* out, std::uint64_t& clipped) {
    const float scale = level * 127.0f;
    for (std::size_t i = 0; i < n; ++i) {
        const float v[2] = {in[i].real() * scale, in[i].imag() * scale};
        for (int k = 0; k < 2; ++k) {
            float r = std::round(v[k]);  // (halves away from zero: no DC bias)
            if (!(r <= 127.0f)) {  // (NaN saturates too)
                r = 127.0f;
                ++clipped;
            } else if (r < -127.0f) {
                r = -127.0f;
                ++clipped;
            }
            out[2 * i + k] = static_cast<std::int8_t>(r);
        }
    }
}

// ---------------------------------------------------------------------------
//  Downconverter
// ---------------------------------------------------------------------------
Downconverter::Downconverter(double outRate, unsigned factor, double offsetHz)
    : factor_(std::max(1u, std::min(factor, 1000u))), length_(factor_ * kTapsPerPhase), pos_(0), phase_(0) {
    const std::vector<double> h = kaiserLowpass(length_, 0.5 / factor_, kRateChangerBeta, 1.0);
    taps_.resize(length_);
    for (unsigned i = 0; i < length_; ++i) taps_[i] = static_cast<float>(h[length_ - 1 - i]);
    history_.assign(2 * static_cast<std::size_t>(length_), Cf(0, 0));
    nco_.set(-offsetHz, outRate * factor_);
}

void Downconverter::reset() {
    std::fill(history_.begin(), history_.end(), Cf(0, 0));
    pos_ = 0;
    phase_ = 0;
    nco_.reset();
}

void Downconverter::process(const std::int8_t* iq, std::size_t bytes, std::vector<Cf>& out) {
    const float scale = 1.0f / 128.0f;
    for (std::size_t s = 0; s + 1 < bytes; s += 2) {
        const double i = iq[s] * scale, q = iq[s + 1] * scale;
        const std::complex<double> o = nco_.next();
        const Cf v(static_cast<float>(i * o.real() - q * o.imag()), static_cast<float>(i * o.imag() + q * o.real()));
        history_[pos_] = history_[pos_ + length_] = v;
        if (++pos_ == length_) pos_ = 0;
        if (++phase_ < factor_) continue;
        phase_ = 0;
        const Cf* x = &history_[pos_];
        float re = 0, im = 0;
        for (unsigned k = 0; k < length_; ++k) {
            re += taps_[k] * x[k].real();
            im += taps_[k] * x[k].imag();
        }
        out.push_back(Cf(re, im));
    }
}

// ---------------------------------------------------------------------------
//  SSB
// ---------------------------------------------------------------------------
SsbModulator::SsbModulator(const SsbParams& params) : taps_(ssbTaps(params, 2.0)), pos_(0) {
    history_.assign(2 * taps_.size(), 0.0f);
}

void SsbModulator::reset() {
    std::fill(history_.begin(), history_.end(), 0.0f);
    pos_ = 0;
}

void SsbModulator::process(const float* audio, std::size_t n, std::vector<Cf>& out) {
    const std::size_t len = taps_.size();
    for (std::size_t s = 0; s < n; ++s) {
        history_[pos_] = history_[pos_ + len] = audio[s];
        if (++pos_ == len) pos_ = 0;
        const float* x = &history_[pos_];
        float re = 0, im = 0;
        for (std::size_t k = 0; k < len; ++k) {
            re += taps_[k].real() * x[k];
            im += taps_[k].imag() * x[k];
        }
        out.push_back(Cf(re, im));
    }
}

SsbDemodulator::SsbDemodulator(const SsbParams& params) : taps_(ssbTaps(params, 1.0)), pos_(0) {
    history_.assign(2 * taps_.size(), Cf(0, 0));
}

void SsbDemodulator::reset() {
    std::fill(history_.begin(), history_.end(), Cf(0, 0));
    pos_ = 0;
}

void SsbDemodulator::process(const Cf* in, std::size_t n, std::vector<float>& out) {
    const std::size_t len = taps_.size();
    for (std::size_t s = 0; s < n; ++s) {
        history_[pos_] = history_[pos_ + len] = in[s];
        if (++pos_ == len) pos_ = 0;
        const Cf* x = &history_[pos_];
        float re = 0;
        for (std::size_t k = 0; k < len; ++k) re += taps_[k].real() * x[k].real() - taps_[k].imag() * x[k].imag();
        out.push_back(re);
    }
}

std::vector<Cf> ssbFromAudio(const std::vector<float>& audio, const SsbParams& params) {
    SsbModulator mod(params);
    const std::size_t d = mod.delay();
    std::vector<float> padded(audio);
    padded.resize(audio.size() + d, 0.0f);
    std::vector<Cf> out;
    out.reserve(padded.size());
    if (!padded.empty()) mod.process(&padded[0], padded.size(), out);
    out.erase(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(std::min(d, out.size())));
    return out;
}

std::vector<float> audioFromSsb(const std::vector<Cf>& baseband, const SsbParams& params) {
    SsbDemodulator demod(params);
    const std::size_t d = demod.delay();
    std::vector<Cf> padded(baseband);
    padded.resize(baseband.size() + d, Cf(0, 0));
    std::vector<float> out;
    out.reserve(padded.size());
    if (!padded.empty()) demod.process(&padded[0], padded.size(), out);
    out.erase(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(std::min(d, out.size())));
    return out;
}

// ---------------------------------------------------------------------------
//  AnalyticFilter (SpeedX's SDR profiles: the real form <-> IQ)
// ---------------------------------------------------------------------------
namespace {
SsbParams analyticParams(double rate, double transitionHz) {
    SsbParams p;
    p.sampleRate = rate;
    p.centerHz = rate / 4;
    const double tr = std::max(transitionHz, rate / 1000);
    p.halfPassHz = rate / 4 - tr / 2;
    p.halfStopHz = rate / 4 + tr / 2;
    return p;
}
}  // namespace

AnalyticFilter::AnalyticFilter(double rate, double transitionHz) : taps_(ssbTaps(analyticParams(rate, transitionHz), 1.0)), pos_(0) {
    history_.assign(2 * taps_.size(), Cf(0, 0));
}

void AnalyticFilter::reset() {
    std::fill(history_.begin(), history_.end(), Cf(0, 0));
    pos_ = 0;
}

void AnalyticFilter::process(const Cf* in, std::size_t n, std::vector<Cf>& out) {
    const std::size_t len = taps_.size();
    for (std::size_t s = 0; s < n; ++s) {
        history_[pos_] = history_[pos_ + len] = in[s];
        if (++pos_ == len) pos_ = 0;
        const Cf* x = &history_[pos_];
        Cf acc(0, 0);
        for (std::size_t k = 0; k < len; ++k) acc += taps_[k] * x[k];
        out.push_back(acc);
    }
}

void AnalyticFilter::processReal(const float* in, std::size_t n, std::vector<Cf>& out) {
    const std::size_t len = taps_.size();
    for (std::size_t s = 0; s < n; ++s) {
        history_[pos_] = history_[pos_ + len] = Cf(in[s], 0);
        if (++pos_ == len) pos_ = 0;
        const Cf* x = &history_[pos_];
        float re = 0, im = 0;
        for (std::size_t k = 0; k < len; ++k) re += taps_[k].real() * x[k].real(), im += taps_[k].imag() * x[k].real();
        out.push_back(Cf(re, im));
    }
}

std::vector<Cf> iqFromReal(const std::vector<float>& x, double rate, double transitionHz) {
    AnalyticFilter f(rate, transitionHz);
    const std::size_t d = f.delay();
    std::vector<float> padded(x);
    padded.resize(x.size() + d, 0.0f);
    std::vector<Cf> out;
    out.reserve(padded.size());
    if (!padded.empty()) f.processReal(&padded[0], padded.size(), out);
    out.erase(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(std::min(d, out.size())));
    for (std::size_t i = 0; i < out.size(); ++i) out[i] *= 2.0f;
    return out;
}

std::vector<float> realFromIq(const std::vector<Cf>& z, double rate, double transitionHz) {
    AnalyticFilter f(rate, transitionHz);
    const std::size_t d = f.delay();
    std::vector<Cf> padded(z);
    padded.resize(z.size() + d, Cf(0, 0));
    std::vector<Cf> y;
    y.reserve(padded.size());
    if (!padded.empty()) f.process(&padded[0], padded.size(), y);
    std::vector<float> out;
    out.reserve(z.size());
    for (std::size_t i = d; i < y.size(); ++i) out.push_back(y[i].real());
    return out;
}

// ---------------------------------------------------------------------------
//  HackRfLink
// ---------------------------------------------------------------------------
struct HackRfLink::TxState {
    std::unique_ptr<Upconverter> up;
    TxSource source;
    std::vector<Cf> chunk;
    std::vector<std::int8_t> pending;
    std::size_t pendingPos;
    bool done;
    std::vector<Cf> burst;  // transmit(): the samples, and how far
    std::size_t burstPos;
    std::atomic<std::uint64_t> clipped;

    TxState() : pendingPos(0), done(false), burstPos(0), clipped(0) {}

    // The HackRF fill callback (USB thread): fewer than `bytes` = the end.
    std::size_t fill(std::int8_t* iq, std::size_t bytes) {
        std::size_t got = 0;
        while (got < bytes) {
            if (pendingPos == pending.size()) {
                pending.clear();
                pendingPos = 0;
                if (done) break;
                std::size_t n = source ? source(&chunk[0], chunk.size()) : 0;
                if (n > chunk.size()) n = chunk.size();
                if (n == 0) {
                    done = true;
                    up->flush(pending);  // the filter's tail
                } else {
                    up->process(&chunk[0], n, pending);
                }
                clipped = up->clipped();
                continue;
            }
            const std::size_t k = std::min(bytes - got, pending.size() - pendingPos);
            std::copy(pending.begin() + static_cast<std::ptrdiff_t>(pendingPos),
                      pending.begin() + static_cast<std::ptrdiff_t>(pendingPos + k), iq + got);
            pendingPos += k;
            got += k;
        }
        return got;
    }
};

struct HackRfLink::RxState {
    std::unique_ptr<Downconverter> down;
    RxSink sink;
    std::vector<Cf> out;

    void block(const std::int8_t* iq, std::size_t bytes) {
        out.clear();
        down->process(iq, bytes, out);
        if (!out.empty() && sink) sink(&out[0], out.size());
    }
};

HackRfLink::HackRfLink(hackrf::HackRf& rf) : rf_(rf), offset_(0), txLevel_(0.5f) {}

HackRfLink::~HackRfLink() {
    stopTx();
    stopRx();
}

void HackRfLink::setTxLevel(float level) {
    txLevel_ = std::isfinite(level) ? std::max(0.0f, std::min(1.0f, level)) : 0.0f;
}

std::uint32_t HackRfLink::hardwareRate(double rate) {
    if (!std::isfinite(rate) || rate < 1 || rate > hackrf::HackRf::kMaxSampleRate || rate != std::floor(rate))
        return 0;
    const std::uint64_t r = static_cast<std::uint64_t>(rate);
    const std::uint64_t factor = (hackrf::HackRf::kMinSampleRate + r - 1) / r;
    const std::uint64_t hw = factor * r;
    if (hw > hackrf::HackRf::kMaxSampleRate || factor > 1000) return 0;
    return static_cast<std::uint32_t>(hw);
}

bool HackRfLink::tune(double rfHz, double rate, std::uint32_t& hw, unsigned& factor, double& offset) {
    hw = hardwareRate(rate);
    if (hw == 0) {
        error_ = "Baseband rate must be a whole number of Hz whose multiple of 2 MS/s or more stays within 20 MS/s";
        return false;
    }
    factor = static_cast<unsigned>(hw / static_cast<std::uint32_t>(rate));
    const double want = offset_ != 0 ? offset_ : std::floor(hw / 8.0);
    if (!std::isfinite(want) || std::fabs(want) + rate / 2 >= 0.4 * hw) {
        error_ = "Offset too large for the hardware rate (|offset| + rate/2 must stay below 0.4 x rate)";
        return false;
    }
    const double centre = std::floor(rfHz - want + 0.5);
    if (!std::isfinite(rfHz) || centre < hackrf::HackRf::kMinFrequency ||
        centre > static_cast<double>(hackrf::HackRf::kMaxFrequency)) {
        error_ = "Frequency out of the HackRF's range";
        return false;
    }
    offset = rfHz - centre;  // exact: the centre is a whole number of Hz
    if (!rf_.setSampleRate(hw) || !rf_.setCenterFrequency(static_cast<std::uint64_t>(centre))) {
        error_ = rf_.error();
        return false;
    }
    return true;
}

bool HackRfLink::startTx(double rfHz, double rate, TxSource source) {
    if (!source) {
        error_ = "startTx: no source";
        return false;
    }
    if (!rf_.txAllowed()) {
        error_ = "Transmit not allowed: call HackRf::setTxAllowed(true) first";
        return false;
    }
    stopTx();
    stopRx();
    std::uint32_t hw = 0;
    unsigned factor = 1;
    double offset = 0;
    if (!tune(rfHz, rate, hw, factor, offset)) return false;
    std::shared_ptr<TxState> st(new TxState);
    st->up.reset(new Upconverter(rate, factor, offset, txLevel_));
    st->source = source;
    st->chunk.resize(256);
    tx_ = st;
    if (!rf_.startTx([st](std::int8_t* iq, std::size_t bytes) { return st->fill(iq, bytes); })) {
        error_ = rf_.error();
        tx_.reset();
        return false;
    }
    error_.clear();
    return true;
}

bool HackRfLink::transmit(double rfHz, double rate, const std::vector<Cf>& burst) {
    std::shared_ptr<std::vector<Cf> > data(new std::vector<Cf>(burst));
    std::shared_ptr<std::size_t> at(new std::size_t(0));
    return startTx(rfHz, rate, [data, at](Cf* out, std::size_t max) {
        const std::size_t n = std::min(max, data->size() - *at);
        std::copy(data->begin() + static_cast<std::ptrdiff_t>(*at),
                  data->begin() + static_cast<std::ptrdiff_t>(*at + n), out);
        *at += n;
        return n;
    });
}

bool HackRfLink::transmitting() const { return tx_ && rf_.isTransmitting(); }

void HackRfLink::stopTx() {
    if (!tx_) return;
    rf_.stopTx();
}

std::uint64_t HackRfLink::txClipped() const { return tx_ ? tx_->clipped.load() : 0; }

bool HackRfLink::startRx(double rfHz, double rate, RxSink sink) {
    if (!sink) {
        error_ = "startRx: no sink";
        return false;
    }
    stopTx();
    stopRx();
    std::uint32_t hw = 0;
    unsigned factor = 1;
    double offset = 0;
    if (!tune(rfHz, rate, hw, factor, offset)) return false;
    std::shared_ptr<RxState> st(new RxState);
    st->down.reset(new Downconverter(rate, factor, offset));
    st->sink = sink;
    rx_ = st;
    if (!rf_.start([st](const std::int8_t* iq, std::size_t bytes) { st->block(iq, bytes); })) {
        error_ = rf_.error();
        rx_.reset();
        return false;
    }
    error_.clear();
    return true;
}

void HackRfLink::stopRx() {
    if (!rx_) return;
    rf_.stop();
    rx_.reset();
}

}  // namespace radio

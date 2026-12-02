// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/sim/Channel.cpp
//  Layer:  Simulator
//
//  What this file does
//  -------------------
//  Channel.h.  The order of the effects, as on air: clipping (the
//  transmitter), the paths (fading, delay, Doppler), the frequency offset,
//  the noise, the SSB filter and FM de-emphasis (the receiver), the clock.
//  Fading: complex white Gaussian noise at a coarse rate (8 x the spread,
//  at least 16 Hz) through a Gaussian FIR filter whose spectrum has the
//  requested two-sigma width, normalised to unit power, then linearly
//  interpolated to the audio rate.
// ============================================================================
#include "Channel.h"

#include <algorithm>
#include <cmath>

namespace sim {

namespace {

const double kPi = 3.14159265358979323846;

// In-place radix-2 FFT (n a power of two); inverse scaled by 1/n.
void fft(std::vector<Cd>& a, bool inverse) {
    const std::size_t n = a.size();
    for (std::size_t i = 1, j = 0; i < n; ++i) {
        std::size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (std::size_t len = 2; len <= n; len <<= 1) {
        const double ang = 2 * kPi / static_cast<double>(len) * (inverse ? 1 : -1);
        const Cd wl(std::cos(ang), std::sin(ang));
        for (std::size_t i = 0; i < n; i += len) {
            Cd w(1, 0);
            for (std::size_t k = 0; k < len / 2; ++k) {
                const Cd u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
    if (inverse)
        for (std::size_t i = 0; i < n; ++i) a[i] /= static_cast<double>(n);
}

std::size_t pow2(std::size_t n) {
    std::size_t p = 1;
    while (p < n) p <<= 1;
    return p;
}

}  // namespace

// ---- profiles -------------------------------------------------------------------

const std::vector<Profile>& itu1487() {
    static std::vector<Profile> table;
    if (table.empty()) {
        struct Row {
            const char* name;
            double delayMs, spreadHz;
        } rows[] = {{"mid-quiet", 0.5, 0.1},   {"mid-moderate", 1, 0.5}, {"mid-disturbed", 2, 1},    {"mid-nvis", 7, 1},
                    {"low-quiet", 0.5, 0.5},   {"low-moderate", 2, 1.5}, {"low-disturbed", 6, 10},   {"high-quiet", 1, 0.5},
                    {"high-moderate", 3, 10},  {"high-disturbed", 7, 30}};
        for (std::size_t i = 0; i < sizeof rows / sizeof rows[0]; ++i) {
            Profile p;
            p.name = rows[i].name;
            p.paths.push_back(Path(0, 0, rows[i].spreadHz));
            p.paths.push_back(Path(rows[i].delayMs, 0, rows[i].spreadHz));
            table.push_back(p);
        }
    }
    return table;
}

bool profileByName(const std::string& name, Profile& out) {
    if (name == "awgn") {
        out = Profile();
        out.name = "awgn";
        return true;
    }
    const std::vector<Profile>& t = itu1487();
    for (std::size_t i = 0; i < t.size(); ++i)
        if (t[i].name == name) {
            out = t[i];
            return true;
        }
    return false;
}

// ---- fading ---------------------------------------------------------------------

Fading::Fading(double spreadHz, double rate, std::uint32_t seed)
    : spread_(spreadHz), rate_(rate), coarseRate_(std::max(16.0, 8 * spreadHz)), rng_(seed), coarseAt_(0), phase_(0), prev_(1, 0),
      cur_(1, 0) {
    if (spread_ <= 0) return;
    // Spectrum exp(-f^2 / (2 s_f^2)), s_f = spread / 2; the filter's amplitude
    // response is its square root, a Gaussian of variance 2 s_f^2, so its
    // impulse response is a Gaussian with s_t = 1 / (2 pi sqrt(2) s_f).
    const double sf = spread_ / 2, st = 1.0 / (2 * kPi * std::sqrt(2.0) * sf);
    const int half = static_cast<int>(std::ceil(4 * st * coarseRate_));
    double energy = 0;
    for (int k = -half; k <= half; ++k) {
        const double t = k / coarseRate_;
        filter_.push_back(std::exp(-t * t / (2 * st * st)));
        energy += filter_.back() * filter_.back();
    }
    for (std::size_t i = 0; i < filter_.size(); ++i) filter_[i] /= std::sqrt(energy);
    std::normal_distribution<double> g(0, std::sqrt(0.5));
    history_.resize(filter_.size());
    for (std::size_t i = 0; i < history_.size(); ++i) history_[i] = Cd(g(rng_), g(rng_));
    refill();
    prev_ = coarse_[coarseAt_++];
    cur_ = coarse_[coarseAt_++];
}

void Fading::refill() {
    std::normal_distribution<double> g(0, std::sqrt(0.5));
    coarse_.assign(256, Cd(0, 0));
    for (std::size_t m = 0; m < coarse_.size(); ++m) {
        history_.erase(history_.begin());
        history_.push_back(Cd(g(rng_), g(rng_)));
        Cd acc(0, 0);
        for (std::size_t k = 0; k < filter_.size(); ++k) acc += filter_[k] * history_[k];
        coarse_[m] = acc;
    }
    coarseAt_ = 0;
}

void Fading::next(std::size_t n, std::vector<Cd>& out) {
    out.resize(n);
    if (spread_ <= 0) {
        std::fill(out.begin(), out.end(), Cd(1, 0));
        return;
    }
    const double step = coarseRate_ / rate_;
    for (std::size_t i = 0; i < n; ++i) {
        out[i] = prev_ + (cur_ - prev_) * phase_;
        phase_ += step;
        while (phase_ >= 1) {
            phase_ -= 1;
            prev_ = cur_;
            if (coarseAt_ >= coarse_.size()) refill();
            cur_ = coarse_[coarseAt_++];
        }
    }
}

// ---- helpers --------------------------------------------------------------------

std::vector<Cd> analytic(const std::vector<float>& x) {
    const std::size_t n = x.size(), N = pow2(std::max<std::size_t>(2, n));
    std::vector<Cd> a(N, Cd(0, 0));
    for (std::size_t i = 0; i < n; ++i) a[i] = Cd(x[i], 0);
    fft(a, false);
    for (std::size_t k = 1; k < N / 2; ++k) a[k] *= 2.0;
    for (std::size_t k = N / 2 + 1; k < N; ++k) a[k] = Cd(0, 0);
    fft(a, true);
    a.resize(n);
    return a;
}

std::vector<float> realPart(const std::vector<Cd>& z) {
    std::vector<float> r(z.size());
    for (std::size_t i = 0; i < z.size(); ++i) r[i] = static_cast<float>(z[i].real());
    return r;
}

double bandPower(const std::vector<float>& x, double rate, double lowHz, double highHz) {
    const std::size_t n = x.size(), N = pow2(std::max<std::size_t>(2, n));
    if (n == 0) return 0;
    std::vector<Cd> a(N, Cd(0, 0));
    for (std::size_t i = 0; i < n; ++i) a[i] = Cd(x[i], 0);
    fft(a, false);
    double s = 0;
    for (std::size_t k = 0; k < N; ++k) {
        const double f = (k <= N / 2 ? static_cast<double>(k) : static_cast<double>(N) - k) * rate / N;
        if (f >= lowHz && f <= highHz) s += std::norm(a[k]);
    }
    return s / N / n;
}

double activePower(const std::vector<float>& x) {
    std::size_t a = 0, b = x.size();
    while (a < b && x[a] == 0) ++a;
    while (b > a && x[b - 1] == 0) --b;
    if (a == b) return 0;
    double s = 0;
    for (std::size_t i = a; i < b; ++i) s += static_cast<double>(x[i]) * x[i];
    return s / (b - a);
}

// ---- the channel ------------------------------------------------------------------

Channel::Channel(const ChannelConfig& c) : config_(c), rng_(c.seed), time_(0), lastSigma_(0) {
    double total = 0;
    for (std::size_t i = 0; i < c.profile.paths.size(); ++i) total += std::pow(10.0, c.profile.paths[i].powerDb / 10);
    for (std::size_t i = 0; i < c.profile.paths.size(); ++i) {
        fading_.push_back(Fading(c.profile.paths[i].spreadHz, c.rate, c.seed * 7919u + static_cast<std::uint32_t>(i) * 104729u + 1));
        gains_.push_back(std::sqrt(std::pow(10.0, c.profile.paths[i].powerDb / 10) / total));
    }
}

std::vector<float> Channel::apply(const std::vector<float>& audioIn) {
    const ChannelConfig& c = config_;
    const double fs = c.rate;
    std::vector<float> x(audioIn);
    // the transmitter: clipping to a peak-to-average ratio
    const double power = activePower(x);
    if (c.clipPapr > 0 && power > 0) {
        const float peak = static_cast<float>(std::sqrt(power) * std::pow(10.0, c.clipPapr / 20));
        for (std::size_t i = 0; i < x.size(); ++i) x[i] = std::max(-peak, std::min(peak, x[i]));
    }
    const std::size_t n = x.size();
    std::vector<Cd> z = analytic(x), y;
    // the paths
    if (c.profile.paths.empty()) {
        y = z;
    } else {
        y.assign(n, Cd(0, 0));
        std::vector<Cd> g;
        for (std::size_t p = 0; p < c.profile.paths.size(); ++p) {
            const Path& path = c.profile.paths[p];
            const std::size_t d = static_cast<std::size_t>(std::floor(path.delayMs * 1e-3 * fs + 0.5));
            fading_[p].next(n, g);
            const double w = 2 * kPi * path.shiftHz / fs;
            for (std::size_t i = d; i < n; ++i)
                y[i] += gains_[p] * g[i] * std::polar(1.0, w * (time_ + i)) * z[i - d];
        }
    }
    // the frequency offset
    if (c.offsetHz != 0) {
        const double w = 2 * kPi * c.offsetHz / fs;
        for (std::size_t i = 0; i < n; ++i) y[i] *= std::polar(1.0, w * (time_ + i));
    }
    time_ += static_cast<double>(n);
    std::vector<float> r = realPart(y);
    // the noise: its power in snrBandwidthHz is the signal's / 10^(snr/10)
    lastSigma_ = 0;
    if (c.snrDb < 1e8 && power > 0) {
        lastSigma_ = std::sqrt(power / std::pow(10.0, c.snrDb / 10) * (fs / 2) / c.snrBandwidthHz);
        std::normal_distribution<double> g(0, lastSigma_);
        for (std::size_t i = 0; i < n; ++i) r[i] += static_cast<float>(g(rng_));
    }
    // the receiver's SSB filter (raised-cosine edges, 100 Hz)
    if (c.ssbHighHz > c.ssbLowHz && c.ssbHighHz > 0) {
        const std::size_t N = pow2(std::max<std::size_t>(2, n));
        std::vector<Cd> a(N, Cd(0, 0));
        for (std::size_t i = 0; i < n; ++i) a[i] = Cd(r[i], 0);
        fft(a, false);
        for (std::size_t k = 0; k < N; ++k) {
            const double f = (k <= N / 2 ? static_cast<double>(k) : static_cast<double>(N) - k) * fs / N;
            double m = 0;
            if (f >= c.ssbLowHz && f <= c.ssbHighHz) m = 1;
            else if (f > c.ssbLowHz - 100 && f < c.ssbLowHz) m = 0.5 - 0.5 * std::cos(kPi * (f - (c.ssbLowHz - 100)) / 100);
            else if (f > c.ssbHighHz && f < c.ssbHighHz + 100) m = 0.5 + 0.5 * std::cos(kPi * (f - c.ssbHighHz) / 100);
            a[k] *= m;
        }
        fft(a, true);
        for (std::size_t i = 0; i < n; ++i) r[i] = static_cast<float>(a[i].real());
    }
    // FM: de-emphasis (750 us) at the receiver without pre-emphasis at the sender
    if (c.fmEmphasis == 1) {
        const double alpha = 1 - std::exp(-1 / (750e-6 * fs));
        double s = 0;
        for (std::size_t i = 0; i < n; ++i) {
            s += alpha * (r[i] - s);
            r[i] = static_cast<float>(s);
        }
    }
    // the clock: the receiver's samples are taken (1 + ppm) apart in the sender's time
    if (c.clockPpm != 0 && n > 4) {
        const double step = 1 + c.clockPpm * 1e-6;
        std::vector<float> out;
        out.reserve(static_cast<std::size_t>(n / step) + 1);
        for (double t = 1; t < static_cast<double>(n) - 2; t += step) {  // cubic (Catmull-Rom)
            const std::size_t i = static_cast<std::size_t>(t);
            const double u = t - i, p0 = r[i - 1], p1 = r[i], p2 = r[i + 1], p3 = r[i + 2];
            out.push_back(static_cast<float>(p1 + 0.5 * u * (p2 - p0 + u * (2 * p0 - 5 * p1 + 4 * p2 - p3 + u * (3 * (p1 - p2) + p3 - p0)))));
        }
        r.swap(out);
    }
    return r;
}

}  // namespace sim

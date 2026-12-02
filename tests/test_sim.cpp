// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_sim.cpp
//  Layer:  Tests (the channel simulator)
//
//  What this file does
//  -------------------
//  Self-checking test of sim::Channel: the simulator measured against what
//  it is asked for.
//    - fading: mean power 1, Rayleigh (P(|g|^2 < 0.1) = 0.095), the Doppler
//      spectrum's two-sigma width equal to the spread asked for (1, 10, 30 Hz),
//      and through Channel on a tone (2 Hz);
//    - every ITU-R F.1487 profile: two paths, its delay measured by a chirp
//      (fixed gains), its spread in the table;
//    - noise: the SNR in 2.5 kHz as asked; offset and clock as tone shifts;
//      the SSB filter's passband and rejection; clipping's peak-to-average;
//      the same seed gives the same output.
// ============================================================================
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "sim/Channel.h"

namespace {

int g_checks = 0, g_failures = 0;
const double kPi = 3.14159265358979323846;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string f2(const char* f, double a, double b = 0, double c = 0) {
    char buf[160];
    std::snprintf(buf, sizeof buf, f, a, b, c);
    return buf;
}

std::vector<float> tone(double hz, double seconds, double amp = 0.5, double rate = 48000) {
    std::vector<float> x(static_cast<std::size_t>(seconds * rate));
    for (std::size_t i = 0; i < x.size(); ++i) x[i] = static_cast<float>(amp * std::sin(2 * kPi * hz * i / rate));
    return x;
}

// The frequency of the strongest component, refined by the spectrum's centroid near the peak.
double peakHz(const std::vector<float>& x, double rate) {
    const std::vector<sim::Cd> z = sim::analytic(x);
    std::size_t N = 1;
    while (N < z.size()) N <<= 1;
    std::vector<sim::Cd> a(N, sim::Cd(0, 0));
    for (std::size_t i = 0; i < z.size(); ++i) a[i] = z[i] * (0.5 - 0.5 * std::cos(2 * kPi * i / z.size()));
    // DFT by FFT through analytic(): reuse via power spectrum helper below
    // (a small local FFT)
    struct F {
        static void run(std::vector<sim::Cd>& v) {
            const std::size_t n = v.size();
            for (std::size_t i = 1, j = 0; i < n; ++i) {
                std::size_t bit = n >> 1;
                for (; j & bit; bit >>= 1) j ^= bit;
                j ^= bit;
                if (i < j) std::swap(v[i], v[j]);
            }
            for (std::size_t len = 2; len <= n; len <<= 1) {
                const double ang = -2 * kPi / static_cast<double>(len);
                const sim::Cd wl(std::cos(ang), std::sin(ang));
                for (std::size_t i = 0; i < n; i += len) {
                    sim::Cd w(1, 0);
                    for (std::size_t k = 0; k < len / 2; ++k) {
                        const sim::Cd u = v[i + k], t = v[i + k + len / 2] * w;
                        v[i + k] = u + t;
                        v[i + k + len / 2] = u - t;
                        w *= wl;
                    }
                }
            }
        }
    };
    F::run(a);
    std::size_t best = 0;
    for (std::size_t k = 0; k < N / 2; ++k)
        if (std::norm(a[k]) > std::norm(a[best])) best = k;
    double s = 0, w = 0;
    for (std::size_t k = best > 3 ? best - 3 : 0; k <= best + 3 && k < N; ++k) {
        s += std::norm(a[k]) * k;
        w += std::norm(a[k]);
    }
    return s / w * rate / N;
}

// Two-sigma width of a complex process's power spectrum (rate in Hz).
double spreadOf(const std::vector<sim::Cd>& g, double rate, double& meanPower, double& fracBelow) {
    std::size_t N = 1;
    while (N < g.size()) N <<= 1;
    std::vector<float> re(g.size()), im(g.size());
    meanPower = 0;
    std::size_t below = 0;
    for (std::size_t i = 0; i < g.size(); ++i) {
        meanPower += std::norm(g[i]);
        below += std::norm(g[i]) < 0.1;
    }
    meanPower /= g.size();
    fracBelow = static_cast<double>(below) / g.size();
    // second moment of the spectrum = mean |dg/dt|^2 / mean |g|^2 / (2 pi)^2
    double d = 0;
    for (std::size_t i = 1; i < g.size(); ++i) d += std::norm((g[i] - g[i - 1]) * rate);
    d /= (g.size() - 1);
    const double sigma = std::sqrt(d / meanPower) / (2 * kPi);
    return 2 * sigma;
}

}  // namespace

int main() {
    // ---- fading statistics
    const double spreads[3] = {1, 10, 30};
    for (int k = 0; k < 3; ++k) {
        const double rate = 50 * spreads[k];  // well above the spectrum
        sim::Fading f(spreads[k], rate, 11 + k);
        std::vector<sim::Cd> g;
        f.next(static_cast<std::size_t>(rate * 4000 / spreads[k]), g);  // 4000 / spread seconds
        double mean = 0, frac = 0;
        const double s = spreadOf(g, rate, mean, frac);
        check(std::fabs(mean - 1) < 0.08 && std::fabs(frac - 0.095) < 0.015 && std::fabs(s / spreads[k] - 1) < 0.1,
              f2("fading, spread %.0f Hz: power 1, Rayleigh, Doppler spread as asked", spreads[k]),
              f2("power %.3f, P(<0.1) %.3f, spread %.3f Hz", mean, frac, s));
    }

    // ---- a tone through one fading path: its spectrum spreads by about the spread
    {
        sim::ChannelConfig c;
        c.profile.paths.push_back(sim::Path(0, 0, 2));
        c.seed = 5;
        sim::Channel ch(c);
        const std::vector<float> in = tone(1500, 120);
        const std::vector<float> out = ch.apply(in);
        // analytic signal, remove the 1500 Hz carrier, then the spread of the envelope
        std::vector<sim::Cd> z = sim::analytic(out);
        std::vector<sim::Cd> g(z.size() / 240);
        for (std::size_t i = 0; i < g.size(); ++i) g[i] = z[i * 240 + 120] * std::polar(2.0, -2 * kPi * 1500 * (i * 240 + 120) / 48000.0);
        double mean = 0, frac = 0;
        const double s = spreadOf(g, 200, mean, frac);
        check(std::fabs(s / 2 - 1) < 0.2, "a 1500 Hz tone through a 2 Hz fading path spreads by 2 Hz", f2("measured %.2f Hz", s));
    }

    // ---- the ITU-R F.1487 table and each profile's delay (fixed gains)
    {
        const std::vector<sim::Profile>& t = sim::itu1487();
        check(t.size() == 10, "ten F.1487 profiles", std::to_string(t.size()));
        sim::Profile p;
        check(sim::profileByName("mid-moderate", p) && p.paths.size() == 2 && p.paths[1].delayMs == 1 && p.paths[0].spreadHz == 0.5 &&
                  sim::profileByName("high-disturbed", p) && p.paths[1].delayMs == 7 && p.paths[1].spreadHz == 30 &&
                  sim::profileByName("mid-nvis", p) && p.paths[1].delayMs == 7 && !sim::profileByName("nowhere", p),
              "profiles by name with F.1487's delays and spreads");
        // a chirp 300-2700 Hz, 40 ms, then the impulse response by correlation
        std::vector<float> chirp(1920);
        for (std::size_t i = 0; i < chirp.size(); ++i) {
            const double tt = i / 48000.0;
            chirp[i] = static_cast<float>(0.5 * std::sin(2 * kPi * (300 * tt + 0.5 * (2400 / 0.04) * tt * tt)));
        }
        bool allDelays = true;
        std::string worst;
        for (std::size_t k = 0; k < t.size(); ++k) {
            sim::ChannelConfig c;
            c.profile = t[k];
            for (std::size_t q = 0; q < c.profile.paths.size(); ++q) c.profile.paths[q].spreadHz = 0;  // (fixed gains: the delay alone)
            sim::Channel ch(c);
            std::vector<float> in(48000, 0.0f);
            std::copy(chirp.begin(), chirp.end(), in.begin() + 4800);
            const std::vector<float> out = ch.apply(in);
            std::vector<double> corr(800, 0);
            for (std::size_t lag = 0; lag < corr.size(); ++lag) {
                double s = 0;
                for (std::size_t i = 0; i < chirp.size(); ++i) s += static_cast<double>(chirp[i]) * out[4800 + lag + i];
                corr[lag] = std::fabs(s);
            }
            std::size_t first = std::max_element(corr.begin(), corr.begin() + 20) - corr.begin();
            std::size_t second = 0;
            double best = 0;
            for (std::size_t lag = first + 10; lag < corr.size(); ++lag)
                if (corr[lag] > best) best = corr[lag], second = lag;
            const double measured = (second - first) / 48.0;
            const bool ok = std::fabs(measured - t[k].paths[1].delayMs) < 0.03;
            if (!ok) worst += t[k].name + f2(" %.2f ms ", measured);
            allDelays = allDelays && ok;
        }
        check(allDelays, "every profile's second path at its F.1487 delay (chirp correlation)", worst);
    }

    // ---- noise: the SNR in 2.5 kHz
    {
        sim::ChannelConfig c;
        c.snrDb = 10;
        c.seed = 9;
        sim::Channel ch(c);
        const std::vector<float> in = tone(1500, 10);
        const std::vector<float> out = ch.apply(in);
        std::vector<float> noise(out.size());
        for (std::size_t i = 0; i < out.size(); ++i) noise[i] = out[i] - in[i];
        const double snr = 10 * std::log10(sim::activePower(in) / sim::bandPower(noise, 48000, 250, 2750));
        check(std::fabs(snr - 10) < 0.2, "noise: the SNR in 2.5 kHz as asked (10 dB)", f2("measured %.2f dB", snr));
        sim::ChannelConfig c2 = c;
        sim::Channel a(c2), b(c2);
        check(a.apply(in) == b.apply(in), "the same seed: the same output");
    }

    // ---- frequency offset and clock error
    {
        sim::ChannelConfig c;
        c.offsetHz = 10;
        sim::Channel ch(c);
        const double f = peakHz(ch.apply(tone(1500, 6)), 48000);
        check(std::fabs(f - 1510) < 0.3, "a 10 Hz offset moves a 1500 Hz tone to 1510 Hz", f2("%.2f Hz", f));
        sim::ChannelConfig k;
        k.clockPpm = 1000;
        sim::Channel ck(k);
        const std::vector<float> in = tone(1500, 6), out = ck.apply(in);
        const double g = peakHz(out, 48000);
        check(std::fabs(g - 1501.5) < 0.3 && std::fabs(static_cast<double>(out.size()) / in.size() - 1 / 1.001) < 2e-4,
              "a 1000 ppm clock error: 1500 Hz heard at 1501.5 Hz, the audio 0.1 % shorter", f2("%.2f Hz", g));
    }

    // ---- SSB filter and clipping
    {
        sim::ChannelConfig c;
        c.ssbLowHz = 300;
        c.ssbHighHz = 2700;
        sim::Channel ch(c);
        const std::vector<float> lo = tone(100, 2), mid = tone(1500, 2), hi = tone(3200, 2);
        const double inP = sim::activePower(mid);
        const double pl = sim::activePower(ch.apply(lo)) / inP, pm = sim::activePower(ch.apply(mid)) / inP, ph = sim::activePower(ch.apply(hi)) / inP;
        check(10 * std::log10(pm) > -0.1 && 10 * std::log10(pl) < -40 && 10 * std::log10(ph) < -40, "SSB filter 300-2700 Hz: 1500 passes, 100 and 3200 Hz out",
              f2("1500 %.2f dB, 100 %.1f dB, 3200 %.1f dB", 10 * std::log10(pm), 10 * std::log10(pl), 10 * std::log10(ph)));
        sim::ChannelConfig k;
        k.clipPapr = 3;
        sim::Channel cl(k);
        std::vector<float> x(48000);
        for (std::size_t i = 0; i < x.size(); ++i) x[i] = static_cast<float>(0.3 * std::sin(2 * kPi * 700 * i / 48000.0) + 0.3 * std::sin(2 * kPi * 1900 * i / 48000.0) + 0.3 * std::sin(2 * kPi * 2300 * i / 48000.0));
        const double rms = std::sqrt(sim::activePower(x));
        const std::vector<float> y = cl.apply(x);
        double peak = 0;
        for (std::size_t i = 0; i < y.size(); ++i) peak = std::max(peak, static_cast<double>(std::fabs(y[i])));
        check(20 * std::log10(peak / rms) < 3.05, "clipping to a 3 dB peak-to-average ratio", f2("%.2f dB over the input's RMS", 20 * std::log10(peak / rms)));
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

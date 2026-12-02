// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_fm.cpp
//  Layer:  Tests (the FM profiles)
//
//  What this file does
//  -------------------
//  Self-checking test of SpeedX on FM transceivers (profiles fm-voice and
//  fm-data, src/speedx/Ofdm.h; the simulator's FM paths, src/sim):
//    - the FM paths: the SNR asked for is the SNR in the band at the
//      receiver's output; the voice path de-emphasises (its noise rises
//      less with frequency than the data port's);
//    - every level each profile's ladder uses decodes through its FM path at
//      40 dB, at least 2 bursts of 3 (FM-Voice 2-12: 256QAM does not survive
//      the radio's 6 dB limiter, and 64QAM 5/6 only mostly; FM-Data 2-14);
//    - the ladders: FM-Voice tops at 64QAM 5/6, FM-Data at 256QAM 7/8, no
//      floor levels;
//    - two link engines over real SpeedX audio through each FM path at
//      20 dB: 4 kB whole and in order, the rate climbing from the bottom.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "link/Engine.h"
#include "link/Phy.h"
#include "sim/Channel.h"
#include "speedx/Fft.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

// Power in a band, from a periodogram.
double bandPower(const std::vector<float>& x, double lo, double hi) {
    std::size_t N = 1;
    while (N < x.size()) N <<= 1;
    std::vector<std::complex<double> > a(N, 0.0);
    for (std::size_t i = 0; i < x.size(); ++i) a[i] = x[i];
    speedx::Fft f(N);
    f.transform(a);
    double p = 0;
    for (std::size_t k = 1; k < N / 2; ++k) {
        const double hz = k * 48000.0 / N;
        if (hz >= lo && hz <= hi) p += std::norm(a[k]);
    }
    return p;
}

std::vector<float> tone(double hz, double seconds) {
    std::vector<float> x(static_cast<std::size_t>(seconds * 48000));
    for (std::size_t i = 0; i < x.size(); ++i) x[i] = static_cast<float>(0.3 * std::sin(2 * 3.14159265358979 * hz * i / 48000));
    return x;
}

}  // namespace

int main() {
    std::mt19937 rng(9);
    // ---- the FM paths
    for (int path = 1; path <= 2; ++path) {
        const double lo = path == 1 ? 300 : 20, hi = path == 1 ? 3000 : 6000;
        std::vector<float> x;
        for (int k = 0; k < 8; ++k) {
            const std::vector<float> t = tone(500 + 600 * k * (path == 1 ? 0.4 : 0.9), 0.25);
            x.insert(x.end(), t.begin(), t.end());
        }
        sim::ChannelConfig c;
        c.fmPath = path;
        c.clipPapr = 40;  // (no limiting here: the SNR alone)
        sim::Channel clean(c);
        const std::vector<float> s = clean.apply(x);
        c.snrDb = 20;
        sim::Channel noisy(c);
        const std::vector<float> y = noisy.apply(x);
        std::vector<float> n(y.size());
        for (std::size_t i = 0; i < n.size(); ++i) n[i] = y[i] - s[i];
        const double snr = 10 * std::log10(bandPower(s, lo, hi) / bandPower(n, lo, hi));
        // the noise's slope: power in the top fifth of the band against the bottom fifth
        const double w = (hi - lo) / 5;
        const double slope = 10 * std::log10(bandPower(n, hi - w, hi) / bandPower(n, std::max(lo, 300.0), std::max(lo, 300.0) + w));
        char det[96];
        std::snprintf(det, sizeof det, "SNR %.1f dB (asked 20); noise top / bottom of the band %+.1f dB", snr, slope);
        check(std::fabs(snr - 20) < 0.5 && (path == 1 ? slope < 6 : slope > 12),
              path == 1 ? "FM voice path: the SNR in 300-3000 Hz as asked; de-emphasis flattens FM's rising noise" : "FM data port: the SNR in 20-6000 Hz as asked; FM's noise rises with frequency",
              det);
    }
    // ---- every level of each ladder, at 40 dB
    for (int pi = 0; pi < 2; ++pi) {
        const speedx::Profile& prof = pi ? speedx::fmData() : speedx::fmVoice();
        const std::vector<sxlink::Rung>& l = sxlink::ladder(prof);
        sxlink::Phy phy(prof);
        int ok = 0;
        std::string failed;
        for (std::size_t r = 0; r < l.size(); ++r) {
          int good3 = 0;
          for (int tries = 0; tries < 3; ++tries) {
            sxlink::Tx tx;
            tx.header.level = l[r].level;
            tx.header.source = 0x123;
            for (int k = 0; k < 2; ++k) {
                speedx::Codeword c;
                c.sequence = k;
                c.data.resize(100);
                for (std::size_t j = 0; j < c.data.size(); ++j) c.data[j] = static_cast<std::uint8_t>(rng());
                tx.codewords.push_back(c);
            }
            speedx::Audio a;
            std::string err;
            phy.render(tx, a, err);
            speedx::Audio x(9600, 0.0f);
            x.insert(x.end(), a.begin(), a.end());
            x.insert(x.end(), 9600, 0.0f);
            sim::ChannelConfig c;
            c.fmPath = pi ? 2 : 1;
            c.snrDb = 40;
            c.seed = static_cast<std::uint32_t>(rng());
            sim::Channel ch(c);
            const std::vector<sxlink::Rx> rx = phy.hear(ch.apply(x), 0);
            good3 += rx.size() == 1 && rx[0].burst.codewords.size() == 2 && rx[0].burst.codewords[0].ok && rx[0].burst.codewords[1].ok &&
                     rx[0].burst.codewords[1].data == tx.codewords[1].data;
          }
          ok += good3 >= 2;
          if (good3 < 3) failed += " " + std::to_string(l[r].level) + " (" + std::to_string(good3) + "/3)";
        }
        check(ok == static_cast<int>(l.size()), std::string(prof.name) + ": every level of its ladder through its FM path at 40 dB (2 of 3 bursts at least)",
              std::to_string(ok) + "/" + std::to_string(l.size()) + (failed.empty() ? "" : ", not every time:" + failed));
    }
    // ---- the ladders
    {
        const std::vector<sxlink::Rung>& v = sxlink::ladder(speedx::fmVoice());
        const std::vector<sxlink::Rung>& d = sxlink::ladder(speedx::fmData());
        bool noFloor = true;
        for (std::size_t i = 0; i < v.size(); ++i) noFloor = noFloor && !v[i].floor;
        for (std::size_t i = 0; i < d.size(); ++i) noFloor = noFloor && !d[i].floor;
        check(noFloor && v.back().level == 12 && d.back().level == 14 && v.front().level == 2 && d.front().level == 2,
              "ladders: FM-Voice OFDM 2-12, FM-Data OFDM 2-14, no floor levels");
    }
    // ---- two engines over each FM path
    for (int pi = 0; pi < 2; ++pi) {
        const speedx::Profile& prof = pi ? speedx::fmData() : speedx::fmVoice();
        sxlink::Phy phy(prof);
        std::unique_ptr<sxlink::Engine> e[2];
        std::vector<std::vector<std::uint8_t> > got;
        for (int i = 0; i < 2; ++i) {
            sxlink::Engine::Config c;
            c.callsign = i ? "N1CALL" : "N0CALL";
            c.profile = &prof;
            c.startRung = 0;
            c.broadcastRung = 0;
            c.seed = 50 + static_cast<unsigned>(i);
            e[i].reset(new sxlink::Engine(c));
        }
        e[1]->setDeliver([&got](unsigned, const std::vector<std::uint8_t>& d, bool) { got.push_back(d); });
        std::vector<std::vector<std::uint8_t> > sent;
        std::string err;
        for (int k = 0; k < 16; ++k) {
            std::vector<std::uint8_t> d(250);
            for (std::size_t j = 0; j < d.size(); ++j) d[j] = static_cast<std::uint8_t>(rng());
            sent.push_back(d);
            e[0]->send("N1CALL", d, err);
        }
        struct OnAir {
            int from;
            sxlink::Tx tx;
            double start, end;
        };
        std::vector<OnAir> air;
        double now = 0, txEnd[2] = {-1, -1};
        int topRung = 0;
        while (now < 600 && got.size() < sent.size()) {
            for (std::size_t k = 0; k < air.size();) {
                if (air[k].end > now) {
                    ++k;
                    continue;
                }
                const OnAir a = air[k];
                air.erase(air.begin() + static_cast<long>(k));
                speedx::Audio audio;
                if (!phy.render(a.tx, audio, err)) continue;
                speedx::Audio x(4800, 0.0f);
                x.insert(x.end(), audio.begin(), audio.end());
                x.insert(x.end(), 4800, 0.0f);
                sim::ChannelConfig c;
                c.fmPath = pi ? 2 : 1;
                c.snrDb = 20;
                c.seed = static_cast<std::uint32_t>(rng());
                sim::Channel ch(c);
                const std::vector<sxlink::Rx> rx = phy.hear(ch.apply(x), a.start - 0.1);
                for (std::size_t r = 0; r < rx.size(); ++r) e[1 - a.from]->heard(rx[r], now);
            }
            for (int i = 0; i < 2; ++i) {
                bool busy = false;
                for (std::size_t k = 0; k < air.size(); ++k) busy = busy || air[k].from != i;
                e[i]->carrier(busy, now);
                sxlink::Tx tx;
                if (now >= txEnd[i] && e[i]->poll(now, tx)) {
                    OnAir o = {i, tx, now, now + tx.duration};
                    air.push_back(o);
                    txEnd[i] = o.end;
                    if (i == 0 && tx.kind == sxlink::kData) topRung = std::max(topRung, tx.rung);
                }
            }
            now += 0.01;
        }
        char det[128];
        std::snprintf(det, sizeof det, "%.0f s, top rung %s, %u timeouts", now, sxlink::ladder(prof)[static_cast<std::size_t>(topRung)].name, e[0]->stats().timeouts);
        check(got == sent && topRung >= 6, std::string(prof.name) + " at 20 dB: 4 kB between two engines, whole and in order, the rate climbing", det);
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

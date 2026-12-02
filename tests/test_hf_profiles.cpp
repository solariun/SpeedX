// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_hf_profiles.cpp
//  Layer:  Tests (the HF profiles other than HF-2750)
//
//  What this file does
//  -------------------
//  Self-checking test of SpeedX's HF-2300, HF-500 and HF-Robust profiles
//  (src/speedx/Ofdm.h), each through an SSB receive filter fitting it
//  (300-2700, 1200-1800, 100-2950 Hz):
//    - every level of each profile's ladder decodes at 30 dB, a few Hz off;
//    - short bursts (ACKs) decode at 5 dB;
//    - the ladders: OFDM levels only, thresholds rising, top 256QAM 7/8;
//    - two link engines over real SpeedX audio through the filter at 15 dB
//      (HF-500: 20 dB): 3 kB (HF-500: 1 kB) whole and in order.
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

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

struct Prof {
    const speedx::Profile* p;
    double lo, hi, linkSnr;
    std::size_t bytes;
};

std::vector<float> through(const std::vector<float>& x, const Prof& pr, double snr, std::mt19937& rng) {
    sim::ChannelConfig c;
    c.snrDb = snr;
    c.ssbLowHz = pr.lo;
    c.ssbHighHz = pr.hi;
    c.offsetHz = std::uniform_real_distribution<double>(-3, 3)(rng);
    c.seed = static_cast<std::uint32_t>(rng());
    sim::Channel ch(c);
    return ch.apply(x);
}

}  // namespace

int main() {
    std::mt19937 rng(17);
    const Prof profs[3] = {{&speedx::hf2300(), 300, 2700, 15, 3000}, {&speedx::hf500(), 1200, 1800, 20, 1000}, {&speedx::hfRobust(), 100, 2950, 15, 3000}};
    for (int pi = 0; pi < 3; ++pi) {
        const Prof& pr = profs[pi];
        const speedx::Profile& prof = *pr.p;
        const std::vector<sxlink::Rung>& l = sxlink::ladder(prof);
        sxlink::Phy phy(prof);
        // ---- the ladder
        bool good = !l.empty() && l.front().level == 2 && l.back().level == 14;
        for (std::size_t i = 0; good && i < l.size(); ++i) good = !l[i].floor && (i == 0 || l[i].thresholdDb >= l[i - 1].thresholdDb);
        check(good, std::string(prof.name) + " ladder: OFDM 2-14, no floor levels, thresholds rising");
        // ---- every level at 30 dB
        int ok = 0;
        std::string failed;
        for (std::size_t r = 0; r < l.size(); ++r) {
            sxlink::Tx tx;
            tx.header.level = l[r].level;
            tx.header.source = 0x123;
            speedx::Codeword c;
            c.sequence = 1;
            c.data.resize(80);
            for (std::size_t j = 0; j < c.data.size(); ++j) c.data[j] = static_cast<std::uint8_t>(rng());
            tx.codewords.push_back(c);
            speedx::Audio a;
            std::string err;
            phy.render(tx, a, err);
            speedx::Audio x(9600, 0.0f);
            x.insert(x.end(), a.begin(), a.end());
            x.insert(x.end(), 9600, 0.0f);
            const std::vector<sxlink::Rx> rx = phy.hear(through(x, pr, 30, rng), 0);
            const bool g = rx.size() == 1 && rx[0].burst.codewords.size() == 1 && rx[0].burst.codewords[0].ok && rx[0].burst.codewords[0].data == c.data;
            ok += g;
            if (!g) failed += " " + std::to_string(l[r].level);
        }
        check(ok == static_cast<int>(l.size()), std::string(prof.name) + ": every level of its ladder at 30 dB through its filter",
              std::to_string(ok) + "/" + std::to_string(l.size()) + (failed.empty() ? "" : ", failed:" + failed));
        // ---- short bursts at 5 dB
        int sh = 0;
        for (int t = 0; t < 4; ++t) {
            sxlink::Tx tx;
            tx.isShort = true;
            tx.kind = sxlink::kAck;
            tx.header.flags = sxlink::kAck;
            tx.shortData = sxlink::encodeAck(static_cast<std::uint32_t>(t), 0xF0ull, 5);
            speedx::Audio a;
            std::string err;
            phy.render(tx, a, err);
            speedx::Audio x(9600, 0.0f);
            x.insert(x.end(), a.begin(), a.end());
            x.insert(x.end(), 9600, 0.0f);
            const std::vector<sxlink::Rx> rx = phy.hear(through(x, pr, 5, rng), 0);
            sh += rx.size() == 1 && rx[0].burst.shortOk && rx[0].burst.shortData == tx.shortData;
        }
        check(sh == 4, std::string(prof.name) + ": short bursts at 5 dB", std::to_string(sh) + "/4");
        // ---- two engines over real audio
        {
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
        for (std::size_t k = 0; k < pr.bytes / 250; ++k) {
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
        while (now < 1200 && got.size() < sent.size()) {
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
                const std::vector<sxlink::Rx> rx = phy.hear(through(x, pr, pr.linkSnr, rng), a.start - 0.1);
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
        check(got == sent && topRung >= 4, std::string(prof.name) + " at " + std::to_string(static_cast<int>(pr.linkSnr)) + " dB: " + std::to_string(pr.bytes / 1000) +
                                               " kB between two engines over real audio, whole and in order, the rate climbing", det);
    }
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

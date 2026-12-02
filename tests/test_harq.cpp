// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_harq.cpp
//  Layer:  Tests (SpeedX IR-HARQ)
//
//  What this file does
//  -------------------
//  Self-checking test of incremental redundancy (src/speedx/Harq.h):
//    - OFDM 64QAM 3/4 (level 11) 5 dB under its threshold: most codewords
//      fail; one increment (the next n mother bits, a burst flagged
//      kIncrement) makes them decode, where sending the same bits again
//      (chase combining) helps far less;
//    - floor F4 (QPSK 1/4) 3 dB under its threshold, the same way;
//    - an increment burst is not decoded by the receiver (soft values only);
//    - a codeword that decoded comes back without soft values.
// ============================================================================
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "sim/Channel.h"
#include "speedx/Floor.h"
#include "speedx/Harq.h"
#include "speedx/Ldpc.h"
#include "speedx/Ofdm.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

speedx::Audio through(const speedx::Audio& air, double snr, std::mt19937& rng) {
    speedx::Audio x(9600, 0.0f);
    x.insert(x.end(), air.begin(), air.end());
    x.insert(x.end(), 9600, 0.0f);
    sim::ChannelConfig c;
    c.snrDb = snr;
    c.offsetHz = std::uniform_real_distribution<double>(-5, 5)(rng);
    c.ssbLowHz = 100;
    c.ssbHighHz = 2950;
    c.seed = static_cast<std::uint32_t>(rng());
    sim::Channel ch(c);
    return ch.apply(x);
}

struct Result {
    int first, increment, chase, total;
    bool incrementNotDecoded;
};

// Bursts of `count` codewords at `snr`; the failed ones sent again once as an increment and, apart, once
// as the same bits (chase); how many decode each way.
template <class Mod, class Demod>
Result trial(const Mod& mod, const Demod& demod, int level, int z, int n, int count, double snr, int bursts, std::mt19937& rng, int capacity) {
    Result r = {0, 0, 0, 0, true};
    for (int b = 0; b < bursts; ++b) {
        speedx::Header h;
        h.level = level;
        std::vector<speedx::Codeword> cws(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i) {
            cws[static_cast<std::size_t>(i)].sequence = i;
            cws[static_cast<std::size_t>(i)].data.resize(static_cast<std::size_t>(capacity));
            for (std::size_t k = 0; k < cws[static_cast<std::size_t>(i)].data.size(); ++k) cws[static_cast<std::size_t>(i)].data[k] = static_cast<std::uint8_t>(rng());
        }
        speedx::Audio air;
        std::string err;
        mod.burst(h, cws, air, err);
        const std::vector<speedx::Burst> got = demod.receive(through(air, snr, rng));
        if (got.size() != 1 || !got[0].headerOk) continue;
        r.total += count;
        std::vector<int> failed;
        std::vector<speedx::SoftCodeword> keep, keepChase;
        for (int i = 0; i < count && i < static_cast<int>(got[0].codewords.size()); ++i) {
            const speedx::Codeword& c = got[0].codewords[static_cast<std::size_t>(i)];
            if (c.ok && c.data == cws[static_cast<std::size_t>(i)].data) {
                ++r.first;
                continue;
            }
            failed.push_back(i);
            speedx::SoftCodeword s(z), sc(z);
            speedx::Codeword dummy;
            s.add(c.soft, dummy);
            sc.add(c.soft, dummy);
            keep.push_back(s);
            keepChase.push_back(sc);
        }
        if (failed.empty()) continue;
        // the increment: the failed codewords, from n on
        for (int mode = 0; mode < 2; ++mode) {
            std::vector<speedx::Codeword> again;
            for (std::size_t k = 0; k < failed.size(); ++k) {
                speedx::Codeword c = cws[static_cast<std::size_t>(failed[k])];
                c.offset = mode == 0 ? n : 0;
                again.push_back(c);
            }
            speedx::Header hi = h;
            hi.flags = speedx::kIncrement;
            speedx::Audio air2;
            mod.burst(hi, again, air2, err);
            const std::vector<speedx::Burst> g2 = demod.receive(through(air2, snr, rng));
            if (g2.size() != 1 || !g2[0].headerOk) continue;
            for (std::size_t k = 0; k < failed.size() && k < g2[0].codewords.size(); ++k) {
                const speedx::Codeword& c = g2[0].codewords[k];
                if (c.ok) r.incrementNotDecoded = false;
                speedx::Codeword out;
                bool ok;
                if (mode == 0) {
                    ok = keep[k].add(c.soft, out);
                } else {  // chase: the same bits again: add them at offset 0 (a fresh copy holding the first)
                    speedx::SoftCodeword sc(z);
                    std::vector<float> sum(c.soft);
                    // (keepChase[k] holds the first sending from 0; adding n more bits at n would be IR: rebuild)
                    const std::vector<float>& first = got[0].codewords[static_cast<std::size_t>(failed[k])].soft;
                    for (std::size_t q = 0; q < sum.size() && q < first.size(); ++q) sum[q] += first[q];
                    ok = sc.add(sum, out);
                }
                ok = ok && out.data == cws[static_cast<std::size_t>(failed[k])].data;
                (mode == 0 ? r.increment : r.chase) += ok;
            }
        }
    }
    return r;
}

}  // namespace

int main() {
    std::mt19937 rng(5);
    // ---- OFDM level 11 (64QAM 3/4, threshold about 18 dB) at 13 dB
    {
        speedx::Modulator mod;
        speedx::Demodulator demod;
        const speedx::Level& l = *speedx::levelByNumber(11);
        const speedx::LdpcCode code(l.z);
        const Result r = trial(mod, demod, 11, l.z, code.txBits(l.num, l.den), 3, 13.0, 6, rng, speedx::codewordCapacity(l));
        const int failed = r.total - r.first;
        char det[160];
        std::snprintf(det, sizeof det, "%d codewords: %d decoded first; of the %d failed, %d with one increment, %d with the same bits again", r.total, r.first, failed,
                      r.increment, r.chase);
        check(r.total >= 12 && failed >= r.total / 2 && r.increment >= failed * 9 / 10 && r.increment > r.chase,
              "OFDM 64QAM 3/4, 5 dB under its threshold: one increment decodes what failed, better than sending it again", det);
        check(r.incrementNotDecoded, "an increment burst is not decoded alone (soft values only)");
    }
    // ---- floor F4 (QPSK 1/4, threshold about -1.5 dB) at -4.5 dB
    {
        speedx::FloorModulator mod;
        speedx::FloorDemodulator demod;
        const speedx::FloorLevel& l = *speedx::floorLevelByNumber(4);
        const speedx::LdpcCode code(64);
        const Result r = trial(mod, demod, 4, 64, code.txBits(l.num, l.den), 2, -4.5, 6, rng, speedx::floorCodewordCapacity(l));
        const int failed = r.total - r.first;
        char det[160];
        std::snprintf(det, sizeof det, "%d codewords: %d decoded first; of the %d failed, %d with one increment, %d with the same bits again", r.total, r.first, failed,
                      r.increment, r.chase);
        // (at rate 1/4 the mother codeword is all sent: the increment wraps round and is the same bits: no better than chase)
        check(r.total >= 8 && failed >= r.total / 2 && r.increment >= failed * 7 / 10,
              "floor F4 (rate 1/4: the increment comes round to the same bits) 3 dB under its threshold: one more sending decodes most", det);
    }
    // ---- a decoded codeword has no soft values
    {
        speedx::Modulator mod;
        speedx::Demodulator demod;
        speedx::Header h;
        h.level = 7;
        std::vector<speedx::Codeword> cws(1);
        cws[0].data.assign(100, 7);
        speedx::Audio air;
        std::string err;
        mod.burst(h, cws, air, err);
        const std::vector<speedx::Burst> g = demod.receive(through(air, 30, rng));
        check(g.size() == 1 && g[0].codewords.size() == 1 && g[0].codewords[0].ok && g[0].codewords[0].soft.empty(), "a codeword that decoded comes back without soft values");
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

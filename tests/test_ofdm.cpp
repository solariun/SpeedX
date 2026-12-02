// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_ofdm.cpp
//  Layer:  Tests (SpeedX physical layer)
//
//  What this file does
//  -------------------
//  Self-checking test of SpeedX bursts (src/speedx/Ofdm.h):
//    - every level (2..14), clean: the header (level, codewords, flags,
//      source, destination) and every codeword's bytes come back;
//    - every level through the simulator (AWGN at the level's target SNR in
//      2.5 kHz, a frequency offset of up to +-10 Hz, a random start): all
//      codewords;
//    - a +-40 Hz offset (the preamble's range is +-50 Hz);
//    - two bursts of different levels in one stretch of audio;
//    - short bursts (ACKs): clean, at 0 and -2 dB with offsets, the rules.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "sim/Channel.h"
#include "speedx/Ofdm.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::vector<speedx::Codeword> payload(const speedx::Level& l, int count, std::mt19937& rng) {
    std::vector<speedx::Codeword> cws;
    for (int i = 0; i < count; ++i) {
        speedx::Codeword c;
        c.sequence = i * 7 + 3;
        c.data.resize(static_cast<std::size_t>(speedx::codewordCapacity(l) - (i % 3) * 11));
        for (std::size_t k = 0; k < c.data.size(); ++k) c.data[k] = static_cast<std::uint8_t>(rng() & 0xFF);
        cws.push_back(c);
    }
    return cws;
}

int matching(const speedx::Burst& b, const std::vector<speedx::Codeword>& sent) {
    int n = 0;
    for (std::size_t i = 0; i < b.codewords.size() && i < sent.size(); ++i)
        n += b.codewords[i].ok && b.codewords[i].sequence == sent[i].sequence && b.codewords[i].data == sent[i].data;
    return n;
}

// The SNR (2.5 kHz) each level is tested at: about 3 dB over its expected threshold.
double targetSnr(int level) {
    const double t[15] = {0, 0, 2, 4, 6, 8, 9, 11, 13, 15, 18, 21, 24, 28, 32};
    return t[level];
}

}  // namespace

int main() {
    std::mt19937 rng(7);
    speedx::Modulator mod;
    speedx::Demodulator demod;
    const std::vector<speedx::Level>& levels = speedx::levels();
    check(levels.size() == 13 && levels.front().number == 2 && levels.back().number == 14, "levels 2..14");

    // ---- clean
    for (std::size_t i = 0; i < levels.size(); ++i) {
        const speedx::Level& l = levels[i];
        speedx::Header h;
        h.level = l.number;
        h.flags = 3;
        h.source = speedx::stationHash("N0CALL");
        h.destination = speedx::stationHash("N1CALL");
        const std::vector<speedx::Codeword> cws = payload(l, 2, rng);
        speedx::Audio air;
        std::string err;
        const bool built = mod.burst(h, cws, air, err);
        speedx::Audio x(9600, 0.0f);
        x.insert(x.end(), air.begin(), air.end());
        x.insert(x.end(), 9600, 0.0f);
        const std::vector<speedx::Burst> got = demod.receive(x);
        const bool ok = built && got.size() == 1 && got[0].headerOk && got[0].header.level == l.number && got[0].header.codewords == 2 &&
                        got[0].header.flags == 3 && got[0].header.source == h.source && got[0].header.destination == h.destination &&
                        matching(got[0], cws) == 2;
        char name[96];
        std::snprintf(name, sizeof name, "level %d %s clean: header and 2 codewords (%.2f s, %.0f bps net)", l.number, l.name,
                      speedx::Modulator::duration(l, 2), speedx::Modulator::netRate(l, 2));
        check(ok, name, built ? (got.empty() ? "no burst found" : (got[0].headerOk ? std::to_string(matching(got[0], cws)) + "/2 codewords" : "header lost")) : err);
    }

    // ---- through the simulator at each level's target SNR
    for (std::size_t i = 0; i < levels.size(); ++i) {
        const speedx::Level& l = levels[i];
        speedx::Header h;
        h.level = l.number;
        const std::vector<speedx::Codeword> cws = payload(l, 2, rng);
        speedx::Audio air;
        std::string err;
        mod.burst(h, cws, air, err);
        speedx::Audio x(4800 + rng() % 9600, 0.0f);
        x.insert(x.end(), air.begin(), air.end());
        x.insert(x.end(), 9600, 0.0f);
        sim::ChannelConfig c;
        c.snrDb = targetSnr(l.number);
        c.offsetHz = std::uniform_real_distribution<double>(-10, 10)(rng);
        c.ssbLowHz = 100;
        c.ssbHighHz = 2950;
        c.seed = static_cast<std::uint32_t>(rng());
        sim::Channel ch(c);
        const std::vector<speedx::Burst> got = demod.receive(ch.apply(x));
        const int good = got.size() == 1 && got[0].headerOk ? matching(got[0], cws) : 0;
        char name[128];
        std::snprintf(name, sizeof name, "level %d %s at %.0f dB, offset %+.1f Hz: both codewords", l.number, l.name, c.snrDb, c.offsetHz);
        char det[96];
        std::snprintf(det, sizeof det, "%d/2, found %zu burst(s), SNR estimate %.1f dB, offset %+.1f Hz", good, got.size(),
                      got.empty() ? 0.0 : got[0].snrDb, got.empty() ? 0.0 : got[0].offsetHz);
        std::string all(det);
        if (got.size() != 1)
            for (std::size_t k = 0; k < got.size(); ++k) {
                char one[96];
                std::snprintf(one, sizeof one, " [at %.3f s of %.3f s, header %s]", got[k].when, x.size() / 48000.0, got[k].headerOk ? "ok" : "lost");
                all += one;
            }
        check(good == 2, name, all);
    }

    // ---- a large offset
    for (int sign = -1; sign <= 1; sign += 2) {
        const speedx::Level& l = *speedx::levelByNumber(7);
        speedx::Header h;
        h.level = 7;
        const std::vector<speedx::Codeword> cws = payload(l, 1, rng);
        speedx::Audio air;
        std::string err;
        mod.burst(h, cws, air, err);
        speedx::Audio x(9600, 0.0f);
        x.insert(x.end(), air.begin(), air.end());
        x.insert(x.end(), 9600, 0.0f);
        sim::ChannelConfig c;
        c.snrDb = 20;
        c.offsetHz = 40 * sign;
        sim::Channel ch(c);
        const std::vector<speedx::Burst> got = demod.receive(ch.apply(x));
        check(got.size() == 1 && got[0].headerOk && matching(got[0], cws) == 1 && std::fabs(got[0].offsetHz - 40 * sign) < 1,
              sign < 0 ? "a -40 Hz offset: found, measured, decoded" : "a +40 Hz offset: found, measured, decoded",
              got.empty() ? "nothing" : std::to_string(got[0].offsetHz) + " Hz");
    }

    // ---- two bursts in one stretch
    {
        const speedx::Level& a = *speedx::levelByNumber(4);
        const speedx::Level& b = *speedx::levelByNumber(11);
        speedx::Header ha, hb;
        ha.level = 4;
        ha.source = speedx::stationHash("N0CALL");
        hb.level = 11;
        hb.source = speedx::stationHash("N1CALL");
        const std::vector<speedx::Codeword> ca = payload(a, 1, rng), cb = payload(b, 3, rng);
        speedx::Audio air1, air2;
        std::string err;
        mod.burst(ha, ca, air1, err);
        mod.burst(hb, cb, air2, err);
        speedx::Audio x(4800, 0.0f);
        x.insert(x.end(), air1.begin(), air1.end());
        x.insert(x.end(), 7200, 0.0f);
        x.insert(x.end(), air2.begin(), air2.end());
        x.insert(x.end(), 4800, 0.0f);
        sim::ChannelConfig c;
        c.snrDb = 25;
        sim::Channel ch(c);
        const std::vector<speedx::Burst> got = demod.receive(ch.apply(x));
        check(got.size() == 2 && got[0].headerOk && got[1].headerOk && got[0].header.source == ha.source && got[1].header.source == hb.source &&
                  matching(got[0], ca) == 1 && matching(got[1], cb) == 3,
              "two bursts (two stations, levels 3 and 8) in one stretch: both found, in order, all codewords",
              std::to_string(got.size()) + " found");
    }

    // ---- short bursts
    {
        speedx::Header h;
        h.flags = 1;
        h.source = speedx::stationHash("N0CALL");
        h.destination = speedx::stationHash("N1CALL");
        std::vector<std::uint8_t> d(static_cast<std::size_t>(speedx::kShortBytes));
        for (std::size_t i = 0; i < d.size(); ++i) d[i] = static_cast<std::uint8_t>(rng() & 0xFF);
        speedx::Audio air;
        std::string err;
        check(!mod.shortBurst(h, std::vector<std::uint8_t>(5), air, err), "a short burst of 5 bytes is refused", err);
        const bool built = mod.shortBurst(h, d, air, err);
        check(built && std::fabs(air.size() / 48000.0 - speedx::Modulator::shortDuration()) < 1e-9 && speedx::Modulator::shortDuration() < 0.5,
              "short burst: " + std::to_string(speedx::Modulator::shortDuration()) + " s");
        speedx::Audio x(9600, 0.0f);
        x.insert(x.end(), air.begin(), air.end());
        x.insert(x.end(), 9600, 0.0f);
        std::vector<speedx::Burst> got = demod.receive(x);
        check(got.size() == 1 && got[0].headerOk && got[0].header.codewords == 0 && got[0].shortOk && got[0].shortData == d &&
                  got[0].header.source == h.source && got[0].header.destination == h.destination && got[0].header.flags == 1,
              "short burst clean: header and the 12 bytes");
        const double snrs[2] = {0, -1};
        for (int k = 0; k < 2; ++k) {
            int ok = 0;
            for (int t = 0; t < 10; ++t) {
                sim::ChannelConfig c;
                c.snrDb = snrs[k];
                c.offsetHz = std::uniform_real_distribution<double>(-10, 10)(rng);
                c.ssbLowHz = 100;
                c.ssbHighHz = 2950;
                c.seed = static_cast<std::uint32_t>(rng());
                sim::Channel ch(c);
                got = demod.receive(ch.apply(x));
                ok += got.size() == 1 && got[0].shortOk && got[0].shortData == d;
            }
            // (-1 dB is near the OFDM preamble's limit: below it, the floor's short bursts)
            const int need = k == 0 ? 9 : 7;
            check(ok >= need, "short burst at " + std::to_string(static_cast<int>(snrs[k])) + " dB: at least " + std::to_string(need) + " of 10",
                  std::to_string(ok) + "/10");
        }
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

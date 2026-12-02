// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_floor.cpp
//  Layer:  Tests (SpeedX physical layer, floor levels)
//
//  What this file does
//  -------------------
//  Self-checking test of SpeedX's floor bursts (src/speedx/Floor.h):
//    - every floor level, clean: found, its level, flags, source,
//      destination and every codeword come back;
//    - the rules: a single-codeword level refuses two, a codeword too long
//      is refused, a level that does not exist is refused;
//    - every level through the simulator at an SNR it is built for (AWGN in
//      2.5 kHz, an offset of up to +-10 Hz, a random start);
//    - a +-40 Hz offset;
//    - noise alone finds nothing; an OFDM burst is not taken for a floor one;
//    - two floor bursts of different levels in one stretch;
//    - short bursts (ACKs) at every level: clean and at the level's test SNR,
//      told apart from the level's data bursts.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "sim/Channel.h"
#include "speedx/Floor.h"
#include "speedx/Ofdm.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::vector<speedx::Codeword> payload(const speedx::FloorLevel& l, int count, std::mt19937& rng) {
    std::vector<speedx::Codeword> cws;
    for (int i = 0; i < count; ++i) {
        speedx::Codeword c;
        c.sequence = i * 5 + 1;
        c.data.resize(static_cast<std::size_t>(speedx::floorCodewordCapacity(l) - (i % 2) * 9));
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

speedx::Audio padded(const speedx::Audio& air, std::size_t before, std::size_t after) {
    speedx::Audio x(before, 0.0f);
    x.insert(x.end(), air.begin(), air.end());
    x.insert(x.end(), after, 0.0f);
    return x;
}

// An SNR (2.5 kHz) each level holds with margin on AWGN (its threshold + about 2 dB).
double testSnr(int level) {
    const double t[5] = {-13, -10, -8, -4, 1};
    return t[level];
}

}  // namespace

int main() {
    std::mt19937 rng(11);
    speedx::FloorModulator mod;
    speedx::FloorDemodulator demod;
    const std::vector<speedx::FloorLevel>& levels = speedx::floorLevels();
    check(levels.size() == 5 && levels.front().number == 0 && levels.back().number == 4, "floor levels F0..F4");

    // ---- clean
    for (std::size_t i = 0; i < levels.size(); ++i) {
        const speedx::FloorLevel& l = levels[i];
        speedx::Header h;
        h.level = l.number;
        h.flags = 9;
        h.source = speedx::stationHash("N0CALL");
        h.destination = speedx::stationHash("N1CALL");
        const int count = l.single ? 1 : 2;
        const std::vector<speedx::Codeword> cws = payload(l, count, rng);
        speedx::Audio air;
        std::string err;
        const bool built = mod.burst(h, cws, air, err);
        const std::vector<speedx::Burst> got = demod.receive(padded(air, 9600, 9600));
        const bool ok = built && got.size() == 1 && got[0].headerOk && got[0].header.level == l.number && got[0].header.codewords == count &&
                        got[0].header.flags == 9 && got[0].header.source == h.source && got[0].header.destination == h.destination &&
                        matching(got[0], cws) == count && std::fabs(got[0].when - 0.2) < 0.002;
        char name[128];
        std::snprintf(name, sizeof name, "%s clean: header and %d codeword(s) (%.1f s, %.0f bps net)", l.name, count,
                      speedx::FloorModulator::duration(l, count), speedx::FloorModulator::netRate(l, count));
        check(ok, name, built ? (got.empty() ? "no burst found" : std::to_string(matching(got[0], cws)) + " codewords") : err);
    }

    // ---- the rules
    {
        speedx::Audio air;
        std::string err;
        speedx::Header h;
        h.level = 0;
        check(!mod.burst(h, payload(levels[0], 2, rng), air, err), "F0 refuses two codewords (one a burst)", err);
        h.level = 4;
        std::vector<speedx::Codeword> big = payload(levels[4], 1, rng);
        big[0].data.resize(200);
        check(!mod.burst(h, big, air, err), "a codeword too long is refused", err);
        h.level = 7;
        check(!mod.burst(h, payload(levels[4], 1, rng), air, err), "a floor level that does not exist is refused", err);
        check(speedx::floorCodewordCapacity(levels[0]) == 117 && speedx::floorCodewordCapacity(levels[4]) == 121,
              "capacity: 117 bytes on single-codeword levels, 121 on the others");
    }

    // ---- through the simulator
    for (std::size_t i = 0; i < levels.size(); ++i) {
        const speedx::FloorLevel& l = levels[i];
        speedx::Header h;
        h.level = l.number;
        const int count = l.single ? 1 : 2;
        const std::vector<speedx::Codeword> cws = payload(l, count, rng);
        speedx::Audio air;
        std::string err;
        mod.burst(h, cws, air, err);
        sim::ChannelConfig c;
        c.snrDb = testSnr(l.number);
        c.offsetHz = std::uniform_real_distribution<double>(-10, 10)(rng);
        c.ssbLowHz = 100;
        c.ssbHighHz = 2950;
        c.seed = static_cast<std::uint32_t>(rng());
        sim::Channel ch(c);
        const std::vector<speedx::Burst> got = demod.receive(ch.apply(padded(air, 4800 + rng() % 9600, 9600)));
        const int good = got.size() == 1 && got[0].headerOk ? matching(got[0], cws) : 0;
        char name[128];
        std::snprintf(name, sizeof name, "%s at %.0f dB, offset %+.1f Hz: every codeword", l.name, c.snrDb, c.offsetHz);
        char det[128];
        std::snprintf(det, sizeof det, "%d/%d, %zu burst(s), SNR estimate %.1f dB, offset %+.2f Hz", good, count, got.size(),
                      got.empty() ? 0.0 : got[0].snrDb, got.empty() ? 0.0 : got[0].offsetHz);
        check(good == count, name, det);
    }

    // ---- a large offset
    for (int sign = -1; sign <= 1; sign += 2) {
        const speedx::FloorLevel& l = levels[3];
        speedx::Header h;
        h.level = l.number;
        const std::vector<speedx::Codeword> cws = payload(l, 1, rng);
        speedx::Audio air;
        std::string err;
        mod.burst(h, cws, air, err);
        sim::ChannelConfig c;
        c.snrDb = 5;
        c.offsetHz = 40 * sign;
        sim::Channel ch(c);
        const std::vector<speedx::Burst> got = demod.receive(ch.apply(padded(air, 9600, 9600)));
        check(got.size() == 1 && got[0].headerOk && matching(got[0], cws) == 1 && std::fabs(got[0].offsetHz - 40 * sign) < 0.5,
              sign < 0 ? "a -40 Hz offset: found, measured, decoded" : "a +40 Hz offset: found, measured, decoded",
              got.empty() ? "nothing" : std::to_string(got[0].offsetHz) + " Hz");
    }

    // ---- noise alone, and an OFDM burst
    {
        std::normal_distribution<double> g(0, 0.1);
        speedx::Audio noise(48000 * 10);
        for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = static_cast<float>(g(rng));
        check(demod.receive(noise).empty(), "10 s of noise: no floor burst");
        speedx::Modulator om;
        speedx::Header h;
        h.level = 4;
        std::vector<speedx::Codeword> cws(3);
        for (std::size_t i = 0; i < cws.size(); ++i) cws[i].data.assign(20, static_cast<std::uint8_t>(i));
        speedx::Audio air;
        std::string err;
        om.burst(h, cws, air, err);
        check(demod.receive(padded(air, 9600, 9600)).empty(), "an OFDM burst is not a floor burst");
    }

    // ---- two bursts in one stretch
    {
        const speedx::FloorLevel& a = levels[2];
        const speedx::FloorLevel& b = levels[4];
        speedx::Header ha, hb;
        ha.level = a.number;
        ha.source = speedx::stationHash("N0CALL");
        hb.level = b.number;
        hb.source = speedx::stationHash("N1CALL");
        const std::vector<speedx::Codeword> ca = payload(a, 1, rng), cb = payload(b, 3, rng);
        speedx::Audio air1, air2;
        std::string err;
        mod.burst(ha, ca, air1, err);
        mod.burst(hb, cb, air2, err);
        speedx::Audio x = padded(air1, 4800, 7200);
        x.insert(x.end(), air2.begin(), air2.end());
        x.insert(x.end(), 4800, 0.0f);
        sim::ChannelConfig c;
        c.snrDb = 5;
        sim::Channel ch(c);
        const std::vector<speedx::Burst> got = demod.receive(ch.apply(x));
        check(got.size() == 2 && got[0].headerOk && got[1].headerOk && got[0].header.source == ha.source && got[1].header.source == hb.source &&
                  matching(got[0], ca) == 1 && matching(got[1], cb) == 3,
              "two bursts (two stations, F2 and F4) in one stretch: both found, in order, all codewords", std::to_string(got.size()) + " found");
    }

    // ---- short bursts
    for (std::size_t i = 0; i < levels.size(); ++i) {
        const speedx::FloorLevel& l = levels[i];
        speedx::Header h;
        h.level = l.number;
        h.flags = 3;
        h.source = speedx::stationHash("N1CALL");
        h.destination = speedx::stationHash("N0CALL");
        std::vector<std::uint8_t> d(static_cast<std::size_t>(speedx::kShortBytes));
        for (std::size_t k = 0; k < d.size(); ++k) d[k] = static_cast<std::uint8_t>(rng() & 0xFF);
        speedx::Audio air;
        std::string err;
        mod.shortBurst(h, d, air, err);
        int ok = 0;
        for (int t = 0; t < 2; ++t) {
            sim::ChannelConfig c;
            c.snrDb = t ? testSnr(l.number) : 1e9;
            c.offsetHz = std::uniform_real_distribution<double>(-10, 10)(rng);
            c.seed = static_cast<std::uint32_t>(rng());
            sim::Channel ch(c);
            const std::vector<speedx::Burst> got = demod.receive(ch.apply(padded(air, 4800 + rng() % 4800, 4800)));
            ok += got.size() == 1 && got[0].shortOk && got[0].header.codewords == 0 && got[0].shortData == d && got[0].header.flags == 3 &&
                  got[0].header.source == h.source && got[0].header.destination == h.destination && got[0].header.level == l.number;
        }
        char name[128];
        std::snprintf(name, sizeof name, "%s short burst (%.1f s): clean and at %.0f dB", l.name, speedx::FloorModulator::shortDuration(l), testSnr(l.number));
        check(ok == 2, name, std::to_string(ok) + "/2");
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

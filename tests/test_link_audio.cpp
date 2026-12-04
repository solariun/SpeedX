// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_link_audio.cpp
//  Layer:  Tests (SpeedX link layer over real SpeedX audio)
//
//  What this file does
//  -------------------
//  Two link engines talking through SpeedX audio (src/link/Phy.h) and the
//  channel simulator: every burst rendered, put through the channel (its
//  own seed, a random offset of +-5 Hz, the 100-2950 Hz filter) and heard
//  by the demodulators (the floor's only for floor bursts, to save time:
//  test_floor shows it finds nothing in OFDM bursts).  Half duplex: a station transmitting hears
//  nothing; carrier sense 50 ms after a burst starts.
//    - Phy: every kind of burst (OFDM and floor; data, ACK, broadcast)
//      rendered and heard back with its end time;
//    - 12 dB, noise only: 6 kB one way and 2 kB the other, whole and in order;
//    - 3 dB, mid-latitude moderate fading: 2 kB;
//    - -7 dB, noise only: 400 bytes over the floor levels;
//    - incremental redundancy on and off, the same transfer under fading:
//      everything arrives either way; with it, codewords are completed by
//      increments and the transfer is no slower.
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

struct Pair {
    std::unique_ptr<sxlink::Engine> e[2];
    std::vector<std::vector<std::uint8_t> > got[2];
    sxlink::Phy phy;
    sim::Profile profile;
    double snr, now;
    std::mt19937 rng;
    unsigned bursts;

    Pair(double s, const char* prof, unsigned seed, bool harq = true) : snr(s), now(0), rng(seed), bursts(0) {
        sim::profileByName(prof, profile);
        for (int i = 0; i < 2; ++i) {
            sxlink::Engine::Config c;
            c.callsign = i ? "N1CALL" : "N0CALL";
            c.seed = seed + static_cast<unsigned>(i);
            c.harq = harq;
            e[i].reset(new sxlink::Engine(c));
            std::vector<std::vector<std::uint8_t> >* g = &got[i];
            e[i]->setDeliver([g](unsigned, const std::vector<std::uint8_t>& d, bool) { g->push_back(d); });
        }
    }

    // Both stations until idle or `limit` s.  A burst is heard by the other station at its end, unless
    // that station transmitted while it was on the air.
    void run(double limit) {
        struct OnAir {
            int from;
            sxlink::Tx tx;
            double start, end;
        };
        std::vector<OnAir> air;
        double txEnd[2] = {-1, -1};
        std::vector<std::pair<double, double> > log[2];
        const double stop = now + limit;
        while (now < stop) {
            for (std::size_t k = 0; k < air.size();) {
                if (air[k].end > now) {
                    ++k;
                    continue;
                }
                const OnAir a = air[k];
                air.erase(air.begin() + static_cast<long>(k));
                const int to = 1 - a.from;
                bool deaf = false;  // (the other station on the air at any time during this burst)
                for (std::size_t j = 0; j < log[to].size(); ++j) deaf = deaf || (log[to][j].first < a.end && log[to][j].second > a.start);
                if (deaf) continue;
                speedx::Audio audio;
                std::string err;
                if (!phy.render(a.tx, audio, err)) continue;
                speedx::Audio x(9600, 0.0f);
                x.insert(x.end(), audio.begin(), audio.end());
                x.insert(x.end(), 9600, 0.0f);
                sim::ChannelConfig c;
                c.profile = profile;
                c.snrDb = snr;
                c.ssbLowHz = 100;
                c.ssbHighHz = 2950;
                c.offsetHz = std::uniform_real_distribution<double>(-5, 5)(rng);
                c.seed = static_cast<std::uint32_t>(rng());
                sim::Channel ch(c);
                const std::vector<sxlink::Rx> rx = phy.hear(ch.apply(x), a.start - 0.2, a.tx.floor);  // (the floor search only where it can find something: time)
                for (std::size_t r = 0; r < rx.size(); ++r) e[to]->heard(rx[r], now);
            }
            bool idle = true;
            for (int i = 0; i < 2; ++i) {
                bool busy = false;
                for (std::size_t k = 0; k < air.size(); ++k) busy = busy || (air[k].from != i && now >= air[k].start + 0.05);
                e[i]->carrier(busy, now);
                if (now >= txEnd[i]) {
                    sxlink::Tx tx;
                    if (e[i]->poll(now, tx)) {
                        OnAir o = {i, tx, now, now + tx.duration};
                        air.push_back(o);
                        txEnd[i] = o.end;
                        log[i].push_back(std::make_pair(o.start, o.end));
                        ++bursts;
                    }
                }
                idle = idle && e[i]->idle() && now >= txEnd[i];
            }
            if (idle && air.empty()) break;
            now += 0.01;
        }
    }
};

std::vector<std::vector<std::uint8_t> > datagrams(std::size_t total, std::size_t each, std::mt19937& rng) {
    std::vector<std::vector<std::uint8_t> > v;
    for (std::size_t at = 0; at < total; at += each) {
        std::vector<std::uint8_t> d(std::min(each, total - at));
        for (std::size_t k = 0; k < d.size(); ++k) d[k] = static_cast<std::uint8_t>(rng() & 0xFF);
        v.push_back(d);
    }
    return v;
}

std::string summary(Pair& p) {
    char b[200];
    const sxlink::Stats s0 = p.e[0]->stats(), s1 = p.e[1]->stats();
    std::snprintf(b, sizeof b, "%.0f s, %u bursts, timeouts %u+%u, slots resent %u+%u", p.now, p.bursts, s0.timeouts, s1.timeouts, s0.slotsResent, s1.slotsResent);
    return b;
}

}  // namespace

int main() {
    // ---- every kind of burst through Phy, clean
    {
        sxlink::Phy phy;
        struct K {
            bool floor, isShort;
            int level, kind, cws;
        } ks[] = {{false, false, 8, sxlink::kData, 3}, {false, true, 2, sxlink::kAck, 0}, {true, false, 3, sxlink::kBroadcast, 2},
                  {true, true, 2, sxlink::kAck, 0}, {true, false, 1, sxlink::kData, 1}};
        int ok = 0;
        for (std::size_t i = 0; i < sizeof ks / sizeof ks[0]; ++i) {
            sxlink::Tx tx;
            tx.floor = ks[i].floor;
            tx.isShort = ks[i].isShort;
            tx.kind = ks[i].kind;
            tx.header.level = ks[i].level;
            tx.header.flags = static_cast<unsigned>(ks[i].kind);
            tx.header.source = 0x123;
            tx.header.destination = 0x456;
            if (tx.isShort) tx.shortData = sxlink::encodeAck(77, 0xF0F0ull, 3.5);
            for (int k = 0; k < ks[i].cws; ++k) {
                speedx::Codeword c;
                c.sequence = k;
                c.data.assign(100, static_cast<std::uint8_t>(k + 1));
                tx.codewords.push_back(c);
            }
            speedx::Audio a;
            std::string err;
            if (!phy.render(tx, a, err)) continue;
            speedx::Audio x(9600, 0.0f);
            x.insert(x.end(), a.begin(), a.end());
            x.insert(x.end(), 9600, 0.0f);
            const std::vector<sxlink::Rx> rx = phy.hear(x, 10.0);
            const double end = 10.0 + 0.2 + a.size() / 48000.0;
            ok += rx.size() == 1 && rx[0].floor == tx.floor && rx[0].burst.header.flags == tx.header.flags && rx[0].burst.header.source == 0x123 &&
                  std::fabs(rx[0].end - end) < 0.01 && (tx.isShort ? rx[0].burst.shortData == tx.shortData : rx[0].burst.codewords.size() == tx.codewords.size());
        }
        check(ok == 5, "Phy: OFDM data, OFDM ACK, floor broadcast, floor ACK, single-codeword floor data: rendered, heard, ends on the clock",
              std::to_string(ok) + "/5");
    }
    // ---- 12 dB
    {
        Pair p(12, "awgn", 21);
        std::mt19937 rng(21);
        const std::vector<std::vector<std::uint8_t> > a = datagrams(6000, 240, rng), b = datagrams(2000, 100, rng);
        std::string err;
        for (std::size_t i = 0; i < a.size(); ++i) p.e[0]->send("N1CALL", a[i], err);
        for (std::size_t i = 0; i < b.size(); ++i) p.e[1]->send("N0CALL", b[i], err);
        p.run(900);
        check(p.got[1] == a && p.got[0] == b, "12 dB, noise only, real SpeedX audio: 6 kB one way and 2 kB back, whole and in order", summary(p));
    }
    // ---- 3 dB, fading
    {
        Pair p(3, "mid-moderate", 22);
        std::mt19937 rng(22);
        const std::vector<std::vector<std::uint8_t> > a = datagrams(2000, 200, rng);
        std::string err;
        for (std::size_t i = 0; i < a.size(); ++i) p.e[0]->send("N1CALL", a[i], err);
        p.run(1800);
        check(p.got[1] == a, "3 dB, mid-latitude moderate fading: 2 kB, whole and in order", summary(p));
    }
    // ---- -7 dB
    {
        Pair p(-7, "awgn", 23);
        std::mt19937 rng(23);
        const std::vector<std::vector<std::uint8_t> > a = datagrams(400, 100, rng);
        std::string err;
        for (std::size_t i = 0; i < a.size(); ++i) p.e[0]->send("N1CALL", a[i], err);
        p.run(3600);
        check(p.got[1] == a, "-7 dB, noise only: 400 bytes over the floor levels", summary(p));
    }
    // ---- incremental redundancy on and off
    {
        double t[2] = {0, 0};
        bool whole[2] = {false, false};
        unsigned inc = 0, done = 0, resent[2] = {0, 0};
        for (int k = 0; k < 2; ++k) {
            Pair p(12, "mid-moderate", 24, k == 0);
            std::mt19937 rng(24);
            const std::vector<std::vector<std::uint8_t> > a = datagrams(8000, 250, rng);
            std::string err;
            for (std::size_t i = 0; i < a.size(); ++i) p.e[0]->send("N1CALL", a[i], err);
            p.run(1800);
            t[k] = p.now;
            whole[k] = p.got[1] == a;
            resent[k] = p.e[0]->stats().slotsResent;
            if (k == 0) inc = p.e[0]->stats().increments, done = p.e[1]->stats().incrementsDecoded;
        }
        char det[240];
        std::snprintf(det, sizeof det, "with: %.0f s, %u increments sent, %u codewords completed by them, %u slots sent again; without: %.0f s, %u slots sent again", t[0], inc,
                      done, resent[0], t[1], resent[1]);
        check(whole[0] && whole[1] && done > 0 && t[0] <= t[1] * 1.05,
              "12 dB, moderate fading, 8 kB: with incremental redundancy codewords are completed by increments, and no slower", det);
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_link.cpp
//  Layer:  Tests (SpeedX link layer)
//
//  What this file does
//  -------------------
//  Self-checking test of the link engine (src/link/Engine.h) on a model of
//  the air: stations in 10 ms steps, each half duplex; an SNR between every
//  two; carrier sense 50 ms after a burst starts (when it is heard above
//  -12 dB); bursts that overlap at a receiver are lost there (unless one is
//  10 dB stronger); otherwise each codeword, header and short burst
//  arrives with a probability from the rung's measured threshold (90 % at
//  the threshold, a logistic 0.55 dB wide), the SNR jittered 1 dB a burst.
//    - the ACK's 12 bytes;
//    - two stations: 40 kB in 300-byte datagrams, at 15 dB and at 6 dB:
//      every datagram, in order, unchanged; throughput against the rung;
//    - both ways at once;
//    - four stations, each sending to the next (a ring), all at once;
//    - deep in the noise (-9 dB): the floor levels carry it;
//    - the rate climbs from F4 to the top at 30 dB;
//    - broadcasts reach everyone;
//    - a station that has gone: the queue is dropped after the retries;
//    - incremental redundancy: increments go for the codewords an ACK
//      reports missing, and everything still arrives whole and in order.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "link/Engine.h"
#include "speedx/Floor.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

double logistic(double snr, double thr) { return 1.0 / (1.0 + std::exp(-(snr - (thr - 1.2)) / 0.55)); }

struct Air {
    struct Station {
        std::unique_ptr<sxlink::Engine> engine;
        std::vector<std::pair<unsigned, std::vector<std::uint8_t> > > got;  // (from, datagram)
        std::vector<std::vector<std::uint8_t> > broadcasts;
        double txEnd;
    };
    struct OnAir {
        int from;
        sxlink::Tx tx;
        double start, end;
        bool done;
    };
    std::vector<Station> st;
    std::vector<std::vector<double> > snr;  // snr[from][to]
    std::vector<OnAir> air;
    std::mt19937 rng;
    double now;
    int collisions;

    explicit Air(int n, double s, unsigned seed = 1) : st(static_cast<std::size_t>(n)), snr(static_cast<std::size_t>(n), std::vector<double>(static_cast<std::size_t>(n), s)), rng(seed), now(0), collisions(0) {
        for (int i = 0; i < n; ++i) {
            sxlink::Engine::Config c;
            c.callsign = "N" + std::to_string(i) + "CALL";
            c.seed = seed * 31 + static_cast<unsigned>(i);
            st[static_cast<std::size_t>(i)].engine.reset(new sxlink::Engine(c));
            st[static_cast<std::size_t>(i)].txEnd = -1;
            Station* me = &st[static_cast<std::size_t>(i)];
            me->engine->setDeliver([me](unsigned from, const std::vector<std::uint8_t>& d, bool b) {
                if (b) me->broadcasts.push_back(d);
                else me->got.push_back(std::make_pair(from, d));
            });
        }
    }
    sxlink::Engine& e(int i) { return *st[static_cast<std::size_t>(i)].engine; }

    void deliver(const OnAir& a) {
        std::normal_distribution<double> jitter(0, 1);
        for (int r = 0; r < static_cast<int>(st.size()); ++r) {
            if (r == a.from) continue;
            const double s = snr[static_cast<std::size_t>(a.from)][static_cast<std::size_t>(r)];
            if (s < -20) continue;
            // half duplex, collisions
            bool lost = false;
            for (std::size_t k = 0; k < air.size() && !lost; ++k) {
                const OnAir& o = air[k];
                if (&o == &a || o.start >= a.end || o.end <= a.start) continue;
                if (o.from == r) lost = true;
                else if (snr[static_cast<std::size_t>(o.from)][static_cast<std::size_t>(r)] > s - 10 && snr[static_cast<std::size_t>(o.from)][static_cast<std::size_t>(r)] > -15) lost = true, ++collisions;
            }
            if (lost) continue;
            const double es = s + jitter(rng);
            std::uniform_real_distribution<double> u(0, 1);
            sxlink::Rx rx;
            rx.floor = a.tx.floor;
            rx.end = a.end;
            rx.burst.header = a.tx.header;
            rx.burst.header.codewords = a.tx.isShort ? 0 : static_cast<int>(a.tx.codewords.size());
            rx.burst.snrDb = es + jitter(rng) * 0.5;
            if (a.tx.isShort) {
                double thr = -0.8;
                if (a.tx.floor) thr = sxlink::ladder()[static_cast<std::size_t>(a.tx.header.level)].thresholdDb - 1;
                rx.burst.shortOk = rx.burst.headerOk = u(rng) < logistic(es, thr);
                if (rx.burst.shortOk) rx.burst.shortData = a.tx.shortData;
            } else {
                const sxlink::Rung& rg = sxlink::ladder()[static_cast<std::size_t>(a.tx.rung)];
                const double hthr = rg.floor ? rg.thresholdDb - 1 : -1.5;
                rx.burst.headerOk = u(rng) < logistic(es, hthr);
                // (an increment completes a codeword already partly received: modelled as 3 dB more)
                const double gain = (a.tx.header.flags & speedx::kIncrement) ? 3.0 : 0.0;
                for (std::size_t i = 0; i < a.tx.codewords.size(); ++i) {
                    speedx::Codeword cw = a.tx.codewords[i];
                    cw.ok = u(rng) < logistic(es + gain, rg.thresholdDb);
                    if (!cw.ok) cw.data.clear();
                    rx.burst.codewords.push_back(cw);
                }
                if (rg.single && !rx.burst.codewords[0].ok) rx.burst.headerOk = false;
            }
            if (rx.burst.headerOk) e(r).heard(rx, now);
        }
    }

    // Run until every engine is idle (or `limit` seconds).
    void run(double limit) {
        const double dt = 0.01;
        const double stop = now + limit;
        while (now < stop) {
            // bursts that end now
            for (std::size_t k = 0; k < air.size(); ++k)
                if (!air[k].done && air[k].end <= now) air[k].done = true, deliver(air[k]);
            std::vector<OnAir> keep;
            for (std::size_t k = 0; k < air.size(); ++k)
                if (air[k].end > now - 30) keep.push_back(air[k]);
            air.swap(keep);
            bool allIdle = true;
            for (int i = 0; i < static_cast<int>(st.size()); ++i) {
                Station& s = st[static_cast<std::size_t>(i)];
                bool busy = false;
                for (std::size_t k = 0; k < air.size(); ++k) {
                    const OnAir& o = air[k];
                    if (o.from != i && !o.done && now >= o.start + 0.05 && snr[static_cast<std::size_t>(o.from)][static_cast<std::size_t>(i)] > -12) busy = true;
                }
                s.engine->carrier(busy, now);
                if (now >= s.txEnd) {
                    sxlink::Tx tx;
                    if (s.engine->poll(now, tx)) {
                        OnAir o = {i, tx, now, now + tx.duration, false};
                        air.push_back(o);
                        s.txEnd = o.end;
                    }
                }
                allIdle = allIdle && s.engine->idle() && now >= s.txEnd;
            }
            bool pending = false;
            for (std::size_t k = 0; k < air.size(); ++k) pending = pending || !air[k].done;
            if (allIdle && !pending) break;
            now += dt;
        }
    }
};

std::vector<std::vector<std::uint8_t> > datagrams(std::size_t total, std::size_t each, std::mt19937& rng, unsigned tag) {
    std::vector<std::vector<std::uint8_t> > v;
    for (std::size_t at = 0; at < total; at += each) {
        std::vector<std::uint8_t> d(std::min(each, total - at) + rng() % 7);
        d[0] = static_cast<std::uint8_t>(tag);
        for (std::size_t k = 1; k < d.size(); ++k) d[k] = static_cast<std::uint8_t>(rng() & 0xFF);
        v.push_back(d);
    }
    return v;
}

bool sameInOrder(const std::vector<std::pair<unsigned, std::vector<std::uint8_t> > >& got, unsigned from, const std::vector<std::vector<std::uint8_t> >& sent) {
    std::size_t k = 0;
    for (std::size_t i = 0; i < got.size(); ++i) {
        if (got[i].first != from) continue;
        if (k >= sent.size() || got[i].second != sent[k]) {
            int same = -1;
            for (std::size_t j = 0; j < sent.size(); ++j)
                if (sent[j] == got[i].second) same = static_cast<int>(j);
            std::size_t at = 0, bad = 0;
            while (at < got[i].second.size() && at < sent[k].size() && got[i].second[at] == sent[k][at]) ++at;
            for (std::size_t q = 0; q < got[i].second.size() && q < sent[k].size(); ++q) bad += got[i].second[q] != sent[k][q];
            std::printf("      (datagram %zu of %zu: %zu bytes, expected %zu; it is sent datagram %d; first difference at byte %zu, %zu bytes differ)\n", k, sent.size(), got[i].second.size(),
                        k < sent.size() ? sent[k].size() : 0, same, at, bad);
            return false;
        }
        ++k;
    }
    if (k != sent.size()) std::printf("      (%zu of %zu datagrams arrived)\n", k, sent.size());
    return k == sent.size();
}

std::size_t bytesOf(const std::vector<std::vector<std::uint8_t> >& v) {
    std::size_t n = 0;
    for (std::size_t i = 0; i < v.size(); ++i) n += v[i].size();
    return n;
}

void transfer(double s, std::size_t bytes, double minShare, unsigned seed) {
    Air a(2, s, seed);
    std::mt19937 rng(seed);
    const std::vector<std::vector<std::uint8_t> > d = datagrams(bytes, 300, rng, 1);
    std::string err;
    for (std::size_t i = 0; i < d.size(); ++i) a.e(0).send("N1CALL", d[i], err);
    a.run(3600);
    const double bps = bytesOf(d) * 8.0 / a.now;
    const std::vector<sxlink::PeerInfo> pi = a.e(0).peers();
    const int rung = pi.empty() ? 0 : pi[0].rung;
    const sxlink::Rung& r = sxlink::ladder()[static_cast<std::size_t>(rung)];
    const double rungBps = r.floor ? speedx::FloorModulator::netRate(*speedx::floorLevelByNumber(r.level), sxlink::codewordsFor(r, 4.0))
                                   : speedx::Modulator::netRate(*speedx::levelByNumber(r.level), sxlink::codewordsFor(r, 4.0));
    const sxlink::Stats st = a.e(0).stats();
    char name[160], det[200];
    std::snprintf(name, sizeof name, "%.0f dB: %zu bytes in %zu datagrams arrive whole, in order; at least %.0f %% of the rung's rate", s, bytesOf(d), d.size(), minShare * 100);
    std::snprintf(det, sizeof det, "%.0f s, %.0f bps net = %.0f %% of rung %s (%.0f bps); %u bursts, %u ACKs, %u timeouts, %u slots resent", a.now, bps,
                  100 * bps / rungBps, r.name, rungBps, st.bursts, st.acksHeard, st.timeouts, st.slotsResent);
    check(sameInOrder(a.st[1].got, a.e(0).address(), d) && bps >= minShare * rungBps, name, det);
}

}  // namespace

int main() {
    // ---- the ACK
    {
        const std::vector<std::uint8_t> b = sxlink::encodeAck(0x1234, 0xA5000000000000F1ull, 12.25);
        std::uint8_t e = 0;
        std::uint64_t m = 0;
        double s = 0;
        check(b.size() == 12 && sxlink::decodeAck(b, e, m, s) && e == 0x34 && m == 0xA5000000000000F1ull && std::fabs(s - 12.25) < 0.01,
              "ACK: 12 bytes, expected slot, bitmap and SNR back");
        check(sxlink::ladder().size() == 17 && sxlink::rungFor(-20, 2) == 0 && sxlink::rungFor(40, 2) == 16 && sxlink::rungFor(0, 1) == 4,
              "the ladder: 17 rungs, F0 at the bottom, level 14 at the top, F4 at 0 dB");
    }
    // ---- two stations
    transfer(15, 40000, 0.6, 3);
    transfer(6, 40000, 0.5, 4);
    // ---- both ways at once
    {
        Air a(2, 12, 5);
        std::mt19937 rng(5);
        const std::vector<std::vector<std::uint8_t> > d0 = datagrams(15000, 200, rng, 1), d1 = datagrams(15000, 250, rng, 2);
        std::string err;
        for (std::size_t i = 0; i < d0.size(); ++i) a.e(0).send("N1CALL", d0[i], err);
        for (std::size_t i = 0; i < d1.size(); ++i) a.e(1).send("N0CALL", d1[i], err);
        a.run(3600);
        check(sameInOrder(a.st[1].got, a.e(0).address(), d0) && sameInOrder(a.st[0].got, a.e(1).address(), d1),
              "both ways at once (12 dB): 15 kB each way, whole and in order",
              std::to_string(static_cast<int>(a.now)) + " s, " + std::to_string(a.collisions) + " collisions, bursts " + std::to_string(a.e(0).stats().bursts) + "+" +
                  std::to_string(a.e(1).stats().bursts) + ", timeouts " + std::to_string(a.e(0).stats().timeouts) + "+" + std::to_string(a.e(1).stats().timeouts) +
                  ", air " + std::to_string(static_cast<int>(a.e(0).stats().airSeconds)) + "+" + std::to_string(static_cast<int>(a.e(1).stats().airSeconds)) + " s");
    }
    // ---- four stations, a ring
    {
        Air a(4, 0, 6);
        std::mt19937 rng(6);
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) a.snr[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = 12 + (i * 7 + j * 3) % 9;
        std::vector<std::vector<std::vector<std::uint8_t> > > d(4);
        std::string err;
        for (int i = 0; i < 4; ++i) {
            d[static_cast<std::size_t>(i)] = datagrams(8000, 180, rng, static_cast<unsigned>(i));
            for (std::size_t k = 0; k < d[static_cast<std::size_t>(i)].size(); ++k) a.e(i).send("N" + std::to_string((i + 1) % 4) + "CALL", d[static_cast<std::size_t>(i)][k], err);
        }
        a.run(3600);
        bool all = true;
        unsigned timeouts = 0, fails = 0;
        for (int i = 0; i < 4; ++i) {
            all = all && sameInOrder(a.st[static_cast<std::size_t>((i + 1) % 4)].got, a.e(i).address(), d[static_cast<std::size_t>(i)]);
            timeouts += a.e(i).stats().timeouts;
            fails += a.e(i).stats().linkFailures;
        }
        char det[160];
        std::snprintf(det, sizeof det, "%.0f s, %d collisions, %u timeouts, %u link failures", a.now, a.collisions, timeouts, fails);
        check(all && fails == 0, "four stations on one channel, each sending 8 kB to the next at once: all arrive, whole and in order", det);
    }
    // ---- deep in the noise
    {
        Air a(2, -9, 7);
        std::mt19937 rng(7);
        const std::vector<std::vector<std::uint8_t> > d = datagrams(600, 150, rng, 1);
        std::string err;
        for (std::size_t i = 0; i < d.size(); ++i) a.e(0).send("N1CALL", d[i], err);
        a.run(7200);
        const std::vector<sxlink::PeerInfo> pi = a.e(0).peers();
        check(sameInOrder(a.st[1].got, a.e(0).address(), d) && !pi.empty() && sxlink::ladder()[static_cast<std::size_t>(pi[0].rung)].floor,
              "-9 dB: 600 bytes arrive over the floor levels",
              std::to_string(static_cast<int>(a.now)) + " s, rung " + (pi.empty() ? "?" : sxlink::ladder()[static_cast<std::size_t>(pi[0].rung)].name));
    }
    // ---- the rate climbs
    {
        Air a(2, 30, 8);
        std::mt19937 rng(8);
        const std::vector<std::vector<std::uint8_t> > d = datagrams(60000, 400, rng, 1);
        std::string err;
        for (std::size_t i = 0; i < d.size(); ++i) a.e(0).send("N1CALL", d[i], err);
        a.run(3600);
        const std::vector<sxlink::PeerInfo> pi = a.e(0).peers();
        check(sameInOrder(a.st[1].got, a.e(0).address(), d) && !pi.empty() && pi[0].rung >= 15,
              "30 dB: from F4 the rate climbs to the top rungs", std::string("ended at ") + (pi.empty() ? "?" : sxlink::ladder()[static_cast<std::size_t>(pi[0].rung)].name) + ", " +
                  std::to_string(static_cast<int>(a.now)) + " s for 60 kB");
    }
    // ---- broadcasts
    {
        Air a(3, 10, 9);
        std::mt19937 rng(9);
        const std::vector<std::vector<std::uint8_t> > d = datagrams(900, 300, rng, 1);
        std::string err;
        for (std::size_t i = 0; i < d.size(); ++i) a.e(0).broadcast(d[i], err);
        a.run(600);
        check(a.st[1].broadcasts == d && a.st[2].broadcasts == d, "broadcasts (3, one longer than a codeword) reach both other stations",
              std::to_string(a.st[1].broadcasts.size()) + " and " + std::to_string(a.st[2].broadcasts.size()));
    }
    // ---- a station that has gone
    {
        Air a(2, -40, 10);
        std::string err;
        a.e(0).send("N1CALL", std::vector<std::uint8_t>(500, 7), err);
        a.run(3600);
        check(a.e(0).stats().linkFailures == 1 && a.e(0).idle(), "nobody answers: after the retries the queue is dropped (link failure)",
              std::to_string(a.e(0).stats().timeouts) + " timeouts, " + std::to_string(static_cast<int>(a.now)) + " s");
    }
    // ---- incremental redundancy on the model (the real gain: tests/test_link_audio.cpp)
    {
        Air a(2, 7, 11);
        std::mt19937 rng(11);
        const std::vector<std::vector<std::uint8_t> > d = datagrams(30000, 280, rng, 1);
        std::string err;
        for (std::size_t i = 0; i < d.size(); ++i) a.e(0).send("N1CALL", d[i], err);
        a.run(3600);
        const sxlink::Stats st = a.e(0).stats();
        check(sameInOrder(a.st[1].got, a.e(0).address(), d) && st.increments > 0, "7 dB: increments for the codewords reported missing; 30 kB whole and in order",
              std::to_string(st.increments) + " increments, " + std::to_string(static_cast<int>(a.now)) + " s");
    }
    // ---- bad input
    {
        sxlink::Engine::Config c;
        c.callsign = "N0CALL";
        sxlink::Engine e(c);
        std::string err;
        check(!e.send("N1CALL", std::vector<std::uint8_t>(), err) && !e.send("N0CALL", std::vector<std::uint8_t>(3), err) &&
                  !e.send("N1CALL", std::vector<std::uint8_t>(70000), err),
              "refused: an empty datagram, one to ourselves, one over 65535 bytes");
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

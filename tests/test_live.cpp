// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_live.cpp
//  Layer:  Tests (SpeedX live: streaming receiver and station core)
//
//  What this file does
//  -------------------
//  Two station cores (src/live/Station.h) in simulated time, each hearing
//  a continuous stream in 10 ms blocks: noise all the time (its level set
//  by the SNR in 2.5 kHz against an OFDM burst's power), and the other
//  station's bursts through the channel simulator (fading, offset, SSB
//  filter) at the time they are sent.  Half duplex: a station hears nothing
//  of its own.  So the whole live path is exercised: bursts found as they
//  begin, decoded once at their end, answered within the ACK gap.
//    - the streaming receiver alone: a stream with bursts of every kind
//      (OFDM data and short, floor data of one and of several codewords,
//      floor short) between stretches of noise: each reported once, its
//      end on the stream's clock, within 0.3 s of it; nothing in noise;
//    - two stations: 3 kB and 1 kB both ways at 12 dB; 1.5 kB at 3 dB under
//      moderate fading; 300 bytes at -7 dB (the floor levels): every
//      datagram whole and in order.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "link/Phy.h"
#include "live/Station.h"
#include "sim/Channel.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

const int kRate = 48000, kBlock = 480;

// The power of an OFDM data burst at amplitude 0.5: the reference the SNR is set against.
double referencePower() {
    sxlink::Phy phy;
    sxlink::Tx tx;
    tx.header.level = 7;
    for (int i = 0; i < 3; ++i) {
        speedx::Codeword c;
        c.data.assign(400, static_cast<std::uint8_t>(i * 37));
        tx.codewords.push_back(c);
    }
    speedx::Audio a;
    std::string err;
    phy.render(tx, a, err, 0.5f);
    double p = 0;
    for (std::size_t i = 0; i < a.size(); ++i) p += static_cast<double>(a[i]) * a[i];
    return p / a.size();
}

// What one station hears: noise, plus bursts placed at their sample.
struct Ear {
    std::vector<float> future;  // signal to come, from `at` on
    long long at;
    double sigma;
    std::mt19937 rng;
    Ear(double snrDb, unsigned seed) : at(0), rng(seed) { sigma = std::sqrt(referencePower() * 24000.0 / (2500.0 * std::pow(10.0, snrDb / 10))); }
    void add(const std::vector<float>& x, long long sample) {
        const std::size_t off = static_cast<std::size_t>(sample - at);
        if (future.size() < off + x.size()) future.resize(off + x.size(), 0.0f);
        for (std::size_t i = 0; i < x.size(); ++i) future[off + i] += x[i];
    }
    void block(std::vector<float>& out) {
        std::normal_distribution<double> g(0, sigma);
        out.resize(kBlock);
        for (int i = 0; i < kBlock; ++i) out[static_cast<std::size_t>(i)] = static_cast<float>(g(rng)) + (static_cast<std::size_t>(i) < future.size() ? future[static_cast<std::size_t>(i)] : 0.0f);
        if (future.size() > static_cast<std::size_t>(kBlock)) future.erase(future.begin(), future.begin() + kBlock);
        else future.clear();
        at += kBlock;
    }
};

// A burst through the channel: fading, offset, filter; no noise (the ear adds it).
std::vector<float> channel(const std::vector<float>& x, const sim::Profile& prof, std::mt19937& rng) {
    sim::ChannelConfig c;
    c.profile = prof;
    c.ssbLowHz = 100;
    c.ssbHighHz = 2950;
    c.offsetHz = std::uniform_real_distribution<double>(-5, 5)(rng);
    c.seed = static_cast<std::uint32_t>(rng());
    sim::Channel ch(c);
    return ch.apply(x);
}

struct Pair {
    std::unique_ptr<sxlive::Core> core[2];
    std::unique_ptr<Ear> ear[2];
    std::vector<std::vector<std::uint8_t> > got[2];
    sim::Profile prof;
    std::mt19937 rng;
    long long sample;
    long long txUntil[2];
    unsigned bursts;
    Pair(double snr, const char* p, unsigned seed) : rng(seed), sample(0), bursts(0) {
        sim::profileByName(p, prof);
        for (int i = 0; i < 2; ++i) {
            sxlive::Config c;
            c.link.callsign = i ? "N1CALL" : "N0CALL";
            c.link.seed = seed + static_cast<unsigned>(i);
            core[i].reset(new sxlive::Core(c));
            ear[i].reset(new Ear(snr, seed * 7 + static_cast<unsigned>(i)));
            std::vector<std::vector<std::uint8_t> >* g = &got[i];
            core[i]->engine().setDeliver([g](unsigned, const std::vector<std::uint8_t>& d, bool) { g->push_back(d); });
            txUntil[i] = -1;
        }
    }
    void run(double limit) {
        std::vector<float> b;
        while (sample < static_cast<long long>(limit * kRate)) {
            bool idle = true;
            for (int i = 0; i < 2; ++i) {
                ear[i]->block(b);
                core[i]->receive(&b[0], b.size());  // (the core drops it while it transmits)
                speedx::Audio out;
                if (core[i]->next(out)) {
                    ++bursts;
                    txUntil[i] = sample + static_cast<long long>(out.size());
                    ear[1 - i]->add(channel(out, prof, rng), sample + kBlock);
                }
                idle = idle && core[i]->engine().idle() && sample >= txUntil[i];
            }
            sample += kBlock;
            if (idle && ear[0]->future.empty() && ear[1]->future.empty()) break;
        }
    }
    double seconds() const { return static_cast<double>(sample) / kRate; }
};

std::vector<std::vector<std::uint8_t> > datagrams(std::size_t total, std::size_t each, std::mt19937& rng) {
    std::vector<std::vector<std::uint8_t> > v;
    for (std::size_t at = 0; at < total; at += each) {
        std::vector<std::uint8_t> d(std::min(each, total - at));
        for (std::size_t k = 0; k < d.size(); ++k) d[k] = static_cast<std::uint8_t>(rng());
        v.push_back(d);
    }
    return v;
}

}  // namespace

int main() {
    // ---- the streaming receiver alone
    {
        sxlink::Phy phy;
        std::mt19937 rng(3);
        struct K {
            bool floor, isShort;
            int level, cws;
        } ks[] = {{false, false, 8, 3}, {false, true, 2, 0}, {true, false, 4, 3}, {true, false, 2, 1}, {true, true, 3, 0}};
        Ear ear(15, 9);
        std::vector<double> ends;
        long long at = kRate;  // 1 s of noise first
        for (std::size_t i = 0; i < sizeof ks / sizeof ks[0]; ++i) {
            sxlink::Tx tx;
            tx.floor = ks[i].floor;
            tx.isShort = ks[i].isShort;
            tx.header.level = ks[i].level;
            tx.header.flags = ks[i].isShort ? sxlink::kAck : sxlink::kData;
            tx.header.source = 0x111;
            tx.header.destination = 0x222;
            if (tx.isShort) tx.shortData = sxlink::encodeAck(5, 0, 9);
            for (int k = 0; k < ks[i].cws; ++k) {
                speedx::Codeword c;
                c.sequence = k;
                c.data.assign(90, static_cast<std::uint8_t>(k + i));
                tx.codewords.push_back(c);
            }
            speedx::Audio a;
            std::string err;
            phy.render(tx, a, err, 0.5f);
            sim::Profile awgn;
            ear.add(channel(a, awgn, rng), at);
            ends.push_back(static_cast<double>(at + static_cast<long long>(a.size())) / kRate);
            at += static_cast<long long>(a.size()) + kRate;  // 1 s of noise between
        }
        sxlive::StreamReceiver rx;
        std::vector<sxlink::Rx> heard;
        std::vector<double> when;
        std::vector<float> b;
        while (rx.now() < static_cast<double>(at) / kRate + 2) {
            ear.block(b);
            rx.push(&b[0], b.size());
            const std::vector<sxlink::Rx> r = rx.poll();
            for (std::size_t k = 0; k < r.size(); ++k) heard.push_back(r[k]), when.push_back(rx.now());
        }
        bool ok = heard.size() == ends.size();
        double worst = 0, endErr = 0;
        for (std::size_t i = 0; ok && i < heard.size(); ++i) {
            endErr = std::max(endErr, std::fabs(heard[i].end - ends[i]));
            worst = std::max(worst, when[i] - ends[i]);
            ok = heard[i].floor == ks[i].floor && (ks[i].isShort ? heard[i].burst.shortOk : heard[i].burst.codewords.size() == static_cast<std::size_t>(ks[i].cws));
        }
        char det[160];
        std::snprintf(det, sizeof det, "%zu of %zu heard; ends within %.3f s; reported at most %.2f s after the end", heard.size(), ends.size(), endErr, worst);
        check(ok && endErr < 0.01 && worst < 0.3, "streaming receiver: OFDM data and ACK, floor data (3 codewords and 1), floor ACK: each once, soon after its end", det);
    }
    // ---- two stations
    struct Case {
        double snr;
        const char* profile;
        std::size_t a, b;
        unsigned seed;
        double limit;
        const char* name;
    } cases[] = {{12, "awgn", 3000, 1000, 41, 600, "12 dB, noise only: 3 kB and 1 kB both ways, live"},
                 {3, "mid-moderate", 1500, 0, 42, 900, "3 dB, mid-latitude moderate fading: 1.5 kB, live"},
                 {-7, "awgn", 300, 0, 43, 1800, "-7 dB, noise only: 300 bytes over the floor levels, live"}};
    for (std::size_t c = 0; c < sizeof cases / sizeof cases[0]; ++c) {
        Pair p(cases[c].snr, cases[c].profile, cases[c].seed);
        std::mt19937 rng(cases[c].seed);
        const std::vector<std::vector<std::uint8_t> > a = datagrams(cases[c].a, 250, rng), b = datagrams(cases[c].b, 200, rng);
        std::string err;
        for (std::size_t i = 0; i < a.size(); ++i) p.core[0]->engine().send("N1CALL", a[i], err);
        for (std::size_t i = 0; i < b.size(); ++i) p.core[1]->engine().send("N0CALL", b[i], err);
        p.run(cases[c].limit);
        const sxlink::Stats s0 = p.core[0]->engine().stats(), s1 = p.core[1]->engine().stats();
        char det[200];
        std::snprintf(det, sizeof det, "%.0f s, %u bursts, timeouts %u+%u, %u+%u heard", p.seconds(), p.bursts, s0.timeouts, s1.timeouts, p.core[0]->heard(),
                      p.core[1]->heard());
        check(p.got[1] == a && p.got[0] == b, cases[c].name, det);
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

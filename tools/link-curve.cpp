// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tools/link-curve.cpp
//  Layer:  Tools (measurements)
//
//  What this file does
//  -------------------
//  Whole transfers between two link engines over real SpeedX audio and the
//  channel simulator (as tests/test_link_audio.cpp): BYTES in 250-byte
//  datagrams, one way, for each SNR and seed, with incremental redundancy
//  off, on at the data's rung, and on with increments STEP rungs faster.
//  One line a transfer:
//      mode snr_db seed seconds net_bps whole slots_resent increments completed
//
//      link-curve PROFILE "SNR,..." BYTES "SEED,..." [STEP]
// ============================================================================
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "link/Engine.h"
#include "link/Phy.h"
#include "sim/Channel.h"

namespace {

struct Pair {
    std::unique_ptr<sxlink::Engine> e[2];
    std::vector<std::vector<std::uint8_t> > got[2];
    sxlink::Phy phy;
    sim::Profile profile;
    double snr, now;
    std::mt19937 rng;
    unsigned bursts;

    Pair(double s, const char* prof, unsigned seed, bool harq, int step) : snr(s), now(0), rng(seed), bursts(0) {
        sim::profileByName(prof, profile);
        for (int i = 0; i < 2; ++i) {
            sxlink::Engine::Config c;
            c.callsign = i ? "N1CALL" : "N0CALL";
            c.seed = seed + static_cast<unsigned>(i);
            c.harq = harq;
            c.harqStep = step;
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


std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> out;
    std::size_t at = 0;
    while (true) {
        const std::size_t e = s.find(',', at);
        out.push_back(s.substr(at, e == std::string::npos ? std::string::npos : e - at));
        if (e == std::string::npos) break;
        at = e + 1;
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr, "usage: link-curve PROFILE \"SNR,...\" BYTES \"SEED,...\" [STEP]\n");
        return 2;
    }
    const std::vector<std::string> snrs = split(argv[2]), seeds = split(argv[4]);
    const std::size_t bytes = static_cast<std::size_t>(std::atol(argv[3]));
    const int step = argc > 5 ? std::atoi(argv[5]) : 2;
    std::printf("# profile %s, %zu bytes one way in 250-byte datagrams\n# mode snr_db seed seconds net_bps whole slots_resent increments completed\n", argv[1], bytes);
    const char* names[3] = {"off", "same", "faster"};
    for (std::size_t si = 0; si < snrs.size(); ++si)
        for (std::size_t ki = 0; ki < seeds.size(); ++ki)
            for (int m = 0; m < 3; ++m) {
                const unsigned seed = static_cast<unsigned>(std::atoi(seeds[ki].c_str()));
                Pair p(std::atof(snrs[si].c_str()), argv[1], seed, m > 0, m == 2 ? step : 0);
                std::mt19937 rng(seed);
                std::vector<std::vector<std::uint8_t> > d;
                for (std::size_t at = 0; at < bytes; at += 250) {
                    std::vector<std::uint8_t> v(std::min<std::size_t>(250, bytes - at));
                    for (std::size_t k = 0; k < v.size(); ++k) v[k] = static_cast<std::uint8_t>(rng());
                    d.push_back(v);
                }
                std::string err;
                for (std::size_t i = 0; i < d.size(); ++i) p.e[0]->send("N1CALL", d[i], err);
                p.run(3600);
                const sxlink::Stats a = p.e[0]->stats(), b = p.e[1]->stats();
                std::printf("%s %.1f %u %.1f %.0f %d %u %u %u\n", names[m], std::atof(snrs[si].c_str()), seed, p.now, bytes * 8.0 / p.now, p.got[1] == d ? 1 : 0,
                            a.slotsResent, a.increments, b.incrementsDecoded);
                std::fflush(stdout);
            }
    return 0;
}

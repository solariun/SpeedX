// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tools/speedx-curve.cpp
//  Layer:  Tools (measurements)
//
//  What this file does
//  -------------------
//  SpeedX HF-2750 levels through the channel simulator (src/sim; receive
//  filter 100-2950 Hz, a random offset of +-5 Hz): bursts of about 3 s of random
//  bytes, the share of codewords delivered and the net rate while sending
//  (data delivered / air time).  One line a point:
//      level snr_db delivered sent share net_bps
//
//      speedx-curve PROFILE "LEVEL,..." "SNR,..." BURSTS [SEED]
//  A level F0..F4 is a floor level (src/speedx/Floor.h): bursts of as many
//  codewords as fit in 6 s (at least one).
// ============================================================================
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "sim/Channel.h"
#include "speedx/Floor.h"
#include "speedx/Ofdm.h"

namespace {

std::vector<std::string> split(const std::string& s, char c) {
    std::vector<std::string> out;
    std::size_t at = 0;
    while (true) {
        const std::size_t e = s.find(c, at);
        out.push_back(s.substr(at, e == std::string::npos ? std::string::npos : e - at));
        if (e == std::string::npos) break;
        at = e + 1;
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr, "usage: speedx-curve PROFILE \"LEVEL,...\" \"SNR,...\" BURSTS [SEED]\n");
        return 2;
    }
    sim::Profile profile;
    if (!sim::profileByName(argv[1], profile)) {
        std::fprintf(stderr, "unknown profile %s\n", argv[1]);
        return 2;
    }
    const std::vector<std::string> lv = split(argv[2], ','), snrs = split(argv[3], ',');
    const int bursts = std::atoi(argv[4]);
    std::mt19937 rng(argc > 5 ? static_cast<unsigned>(std::atoi(argv[5])) : 1u);
    speedx::Modulator mod;
    speedx::Demodulator demod;
    std::printf("# profile %s, %d bursts a point (about 3 s each), receive filter 100-2950 Hz\n# level snr_db delivered sent share net_bps\n", argv[1], bursts);
    speedx::FloorModulator fmod;
    speedx::FloorDemodulator fdemod;
    for (std::size_t li = 0; li < lv.size(); ++li) {
        if (!lv[li].empty() && (lv[li][0] == 'F' || lv[li][0] == 'f')) {
            const speedx::FloorLevel* fl = speedx::floorLevelByNumber(std::atoi(lv[li].c_str() + 1));
            if (!fl) continue;
            int count = 1;  // codewords a burst: as many as fit in 6 s
            while (count < 63 && speedx::FloorModulator::duration(*fl, count + 1) <= 6.0) ++count;
            const double air = speedx::FloorModulator::duration(*fl, count);
            const int cap = speedx::floorCodewordCapacity(*fl);
            for (std::size_t si = 0; si < snrs.size(); ++si) {
                const double snr = std::atof(snrs[si].c_str());
                int delivered = 0, sent = 0, found = 0;
                for (int b = 0; b < bursts; ++b) {
                    speedx::Header h;
                    h.level = fl->number;
                    std::vector<speedx::Codeword> cws(static_cast<std::size_t>(count));
                    for (int i = 0; i < count; ++i) {
                        cws[static_cast<std::size_t>(i)].sequence = i;
                        cws[static_cast<std::size_t>(i)].data.resize(static_cast<std::size_t>(cap));
                        for (std::size_t k = 0; k < cws[static_cast<std::size_t>(i)].data.size(); ++k)
                            cws[static_cast<std::size_t>(i)].data[k] = static_cast<std::uint8_t>(rng() & 0xFF);
                    }
                    speedx::Audio audio;
                    std::string err;
                    if (!fmod.burst(h, cws, audio, err)) continue;
                    speedx::Audio x(9600, 0.0f);
                    x.insert(x.end(), audio.begin(), audio.end());
                    x.insert(x.end(), 9600, 0.0f);
                    sim::ChannelConfig c;
                    c.profile = profile;
                    c.snrDb = snr;
                    c.ssbLowHz = 100;
                    c.ssbHighHz = 2950;
                    c.offsetHz = std::uniform_real_distribution<double>(-5, 5)(rng);
                    c.seed = rng();
                    sim::Channel ch(c);
                    const std::vector<speedx::Burst> got = fdemod.receive(ch.apply(x));
                    sent += count;
                    for (std::size_t g = 0; g < got.size(); ++g) {
                        if (!got[g].headerOk) continue;
                        ++found;
                        for (std::size_t i = 0; i < got[g].codewords.size() && i < cws.size(); ++i)
                            delivered += got[g].codewords[i].ok && got[g].codewords[i].data == cws[i].data;
                        break;
                    }
                }
                const double share = sent ? static_cast<double>(delivered) / sent : 0;
                const double net = share * count * cap * 8.0 / air;
                std::printf("F%d %.1f %d %d %.3f %.0f  (headers %d/%d, %.1f s a burst)\n", fl->number, snr, delivered, sent, share, net, found, bursts, air);
                std::fflush(stdout);
            }
            continue;
        }
        const speedx::Level* l = speedx::levelByNumber(std::atoi(lv[li].c_str()));
        if (!l) continue;
        int count = 1;  // codewords a burst: about 3 s
        while (count < 63 && speedx::Modulator::duration(*l, count + 1) <= 3.2) ++count;
        const double air = speedx::Modulator::duration(*l, count);
        for (std::size_t si = 0; si < snrs.size(); ++si) {
            const double snr = std::atof(snrs[si].c_str());
            int delivered = 0, sent = 0;
            for (int b = 0; b < bursts; ++b) {
                speedx::Header h;
                h.level = l->number;
                std::vector<speedx::Codeword> cws(static_cast<std::size_t>(count));
                for (int i = 0; i < count; ++i) {
                    cws[static_cast<std::size_t>(i)].sequence = i;
                    cws[static_cast<std::size_t>(i)].data.resize(static_cast<std::size_t>(speedx::codewordCapacity(*l)));
                    for (std::size_t k = 0; k < cws[static_cast<std::size_t>(i)].data.size(); ++k)
                        cws[static_cast<std::size_t>(i)].data[k] = static_cast<std::uint8_t>(rng() & 0xFF);
                }
                speedx::Audio audio;
                std::string err;
                if (!mod.burst(h, cws, audio, err)) continue;
                speedx::Audio x(9600, 0.0f);
                x.insert(x.end(), audio.begin(), audio.end());
                x.insert(x.end(), 9600, 0.0f);
                sim::ChannelConfig c;
                c.profile = profile;
                c.snrDb = snr;
                c.ssbLowHz = 100;
                c.ssbHighHz = 2950;
                c.offsetHz = std::uniform_real_distribution<double>(-5, 5)(rng);
                c.seed = rng();
                sim::Channel ch(c);
                const std::vector<speedx::Burst> got = demod.receive(ch.apply(x));
                sent += count;
                for (std::size_t g = 0; g < got.size(); ++g) {
                    if (!got[g].headerOk) continue;
                    for (std::size_t i = 0; i < got[g].codewords.size() && i < cws.size(); ++i)
                        delivered += got[g].codewords[i].ok && got[g].codewords[i].data == cws[i].data;
                    break;
                }
            }
            const double share = sent ? static_cast<double>(delivered) / sent : 0;
            const double net = share * count * speedx::codewordCapacity(*l) * 8.0 / air;
            std::printf("%d %.1f %d %d %.3f %.0f\n", l->number, snr, delivered, sent, share, net);
            std::fflush(stdout);
        }
    }
    return 0;
}

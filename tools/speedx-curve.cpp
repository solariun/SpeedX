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
//  PROFILE: an HF channel (awgn, mid-moderate ...) for HF-2750, or fm-voice /
//  fm-data: an FM link (the simulator's FM path) with that SpeedX profile;
//  the SNR is then the FM receiver's audio SNR in the path's band;
//  SPEEDX_FM_LIMIT=dB sets the radio's limiter headroom (default 6 voice, 9 data);
//  or hf2300 / hf500 / hf-robust[:CHANNEL] (SpeedX's other HF profiles, each
//  through an SSB filter fitting it: 300-2700, 1200-1800, 100-2950 Hz);
//  or sdr-25 / sdr-50 / sdr-100[:CHANNEL]: complex baseband through the
//  channel (default awgn), the SNR in the profile's band, offset +-50 Hz,
//  bursts of about 0.5 s.
//  A level F0..F4 is a floor level (src/speedx/Floor.h): bursts of as many
//  codewords as fit in 6 s (at least one).
//  SPEEDX_TRACE=1: one line a burst on stderr (found, header, codewords delivered).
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
    // fm-voice / fm-data: the FM link (src/sim fmPath) and the matching SpeedX profile
    // sdr-25 / sdr-50 / sdr-100[:CHANNEL]: complex baseband (sim applyIQ), the SNR in the profile's band
    std::string chan = argv[1], sdrChan = "awgn";
    const speedx::Profile* sdr = 0;
    if (chan.compare(0, 4, "sdr-") == 0) {
        const std::size_t colon = chan.find(':');
        if (colon != std::string::npos) sdrChan = chan.substr(colon + 1), chan = chan.substr(0, colon);
        sdr = speedx::profileNamed(chan);
        if (!sdr || !sim::profileByName(sdrChan, profile)) {
            std::fprintf(stderr, "unknown SDR profile or channel %s\n", argv[1]);
            return 2;
        }
    }
    // hf2300 / hf500 / hf-robust[:CHANNEL]: SpeedX's other HF profiles, through an SSB filter fitting each
    const speedx::Profile* hf = 0;
    {
        const std::size_t colon = chan.find(':');
        const std::string head = chan.substr(0, colon);
        if (head == "hf2300" || head == "hf500" || head == "hf-robust" || head == "hf2750") {
            hf = speedx::profileNamed(head);
            const std::string ch = colon == std::string::npos ? "awgn" : chan.substr(colon + 1);
            if (!sim::profileByName(ch, profile)) {
                std::fprintf(stderr, "unknown channel %s\n", ch.c_str());
                return 2;
            }
            chan = head;
        }
    }
    const int fmPath = chan == "fm-voice" ? 1 : chan == "fm-data" ? 2 : 0;
    const speedx::Profile& sp = sdr ? *sdr : hf ? *hf : fmPath == 1 ? speedx::fmVoice() : fmPath == 2 ? speedx::fmData() : speedx::hf2750();
    // the receive filter: the profile's band with a margin (the usual 100-2950 Hz for hf2750)
    const double rxLo = &sp == &speedx::hf2300() ? 300 : &sp == &speedx::hf500() ? 1200 : 100;
    const double rxHi = &sp == &speedx::hf2300() ? 2700 : &sp == &speedx::hf500() ? 1800 : 2950;
    if (!sdr && !hf && !fmPath && !sim::profileByName(argv[1], profile)) {
        std::fprintf(stderr, "unknown profile %s\n", argv[1]);
        return 2;
    }
    const std::vector<std::string> lv = split(argv[2], ','), snrs = split(argv[3], ',');
    const int bursts = std::atoi(argv[4]);
    std::mt19937 rng(argc > 5 ? static_cast<unsigned>(std::atoi(argv[5])) : 1u);
    speedx::Modulator mod(sp);
    speedx::Demodulator demod(sp);
    if (sp.iq)
        std::printf("# profile %s, %d bursts a point (about 0.5 s each), complex baseband, SNR in %.0f-%.0f Hz\n# level snr_db delivered sent share net_bps\n", argv[1],
                    bursts, sp.lowHz(), sp.highHz());
    else
        std::printf("# profile %s, %d bursts a point (about 3 s each), receive filter %.0f-%.0f Hz\n# level snr_db delivered sent share net_bps\n", argv[1], bursts,
                    rxLo, rxHi);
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
        int count = 1;  // codewords a burst: about 3 s (SDR: 0.5 s, its rates are high)
        while (count < 63 && speedx::Modulator::duration(*l, count + 1, sp) <= (sp.iq ? 0.5 : 3.2)) ++count;
        const double air = speedx::Modulator::duration(*l, count, sp);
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
                std::string err;
                std::vector<speedx::Burst> got;
                if (sp.iq) {
                    speedx::IQ iq;
                    if (!mod.burstIQ(h, cws, iq, err)) continue;
                    const std::size_t pad = static_cast<std::size_t>(sp.rate / 5);
                    speedx::IQ x(pad);
                    x.insert(x.end(), iq.begin(), iq.end());
                    x.insert(x.end(), pad, std::complex<float>(0, 0));
                    sim::ChannelConfig c;
                    c.profile = profile;
                    c.rate = sp.rate;
                    c.snrDb = snr;
                    c.snrBandwidthHz = sp.highHz() - sp.lowHz();
                    c.offsetHz = std::uniform_real_distribution<double>(-50, 50)(rng);
                    c.seed = rng();
                    sim::Channel ch(c);
                    got = demod.receiveIQ(ch.applyIQ(x));
                } else {
                speedx::Audio audio;
                if (!mod.burst(h, cws, audio, err)) continue;
                speedx::Audio x(9600, 0.0f);
                x.insert(x.end(), audio.begin(), audio.end());
                x.insert(x.end(), 9600, 0.0f);
                sim::ChannelConfig c;
                c.profile = profile;
                c.snrDb = snr;
                c.ssbLowHz = fmPath ? 0 : rxLo;
                c.ssbHighHz = fmPath ? 0 : rxHi;
                c.fmPath = fmPath;
                if (std::getenv("SPEEDX_FM_LIMIT")) c.clipPapr = std::atof(std::getenv("SPEEDX_FM_LIMIT"));  // (the radio's limiter headroom, dB)
                c.offsetHz = std::uniform_real_distribution<double>(-5, 5)(rng);
                c.seed = rng();
                sim::Channel ch(c);
                got = demod.receive(ch.apply(x));
                }
                sent += count;
                int hdr = 0, okHere = 0;
                for (std::size_t g = 0; g < got.size(); ++g) {
                    if (!got[g].headerOk) continue;
                    hdr = 1;
                    for (std::size_t i = 0; i < got[g].codewords.size() && i < cws.size(); ++i)
                        okHere += got[g].codewords[i].ok && got[g].codewords[i].data == cws[i].data;
                    break;
                }
                delivered += okHere;
                if (std::getenv("SPEEDX_TRACE")) std::fprintf(stderr, "  burst %d: found %d header %d delivered %d/%d\n", b, (int)got.size(), hdr, okHere, count);
            }
            const double share = sent ? static_cast<double>(delivered) / sent : 0;
            const double net = share * count * speedx::codewordCapacity(*l) * 8.0 / air;
            std::printf("%d %.1f %d %d %.3f %.0f\n", l->number, snr, delivered, sent, share, net);
            std::fflush(stdout);
        }
    }
    return 0;
}

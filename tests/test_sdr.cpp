// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_sdr.cpp
//  Layer:  Tests (the SDR profiles)
//
//  What this file does
//  -------------------
//  Self-checking test of SpeedX on complex baseband (profiles sdr-25, sdr-50,
//  sdr-100, src/speedx/Ofdm.h; the simulator's applyIQ, src/sim):
//    - applyIQ: the SNR asked for is the SNR in the bandwidth given;
//    - every OFDM level (2-14) of each SDR profile decodes at 35 dB with a
//      frequency offset, every codeword whole;
//    - short bursts (ACKs) decode at 0 dB;
//    - the SDR ladders: OFDM levels only, rising thresholds, top 256QAM 7/8.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "link/Ladder.h"
#include "sim/Channel.h"
#include "speedx/Ofdm.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
}

speedx::IQ padded(const speedx::IQ& x, int rate) {
    speedx::IQ y(static_cast<std::size_t>(rate / 5));
    y.insert(y.end(), x.begin(), x.end());
    y.insert(y.end(), static_cast<std::size_t>(rate / 5), std::complex<float>(0, 0));
    return y;
}

}  // namespace

int main() {
    std::mt19937 rng(11);
    const speedx::Profile* profiles[3] = {&speedx::sdr25(), &speedx::sdr50(), &speedx::sdr100()};
    // ---- the IQ channel's SNR: white complex noise, so the SNR in B is signal power / (noise power * B / rate)
    {
        const int rate = 96000;
        speedx::IQ x(rate);
        for (std::size_t i = 0; i < x.size(); ++i) {
            const double ph = 2 * 3.14159265358979 * 5000.0 * i / rate;
            x[i] = std::complex<float>(static_cast<float>(0.3 * std::cos(ph)), static_cast<float>(0.3 * std::sin(ph)));
        }
        sim::ChannelConfig c;
        c.rate = rate;
        c.snrDb = 10;
        c.snrBandwidthHz = 24000;
        c.seed = 3;
        sim::Channel ch(c);
        const speedx::IQ y = ch.applyIQ(x);
        double ps = 0, pn = 0;
        for (std::size_t i = 0; i < x.size(); ++i) ps += std::norm(x[i]), pn += std::norm(y[i] - x[i]);
        const double snr = 10 * std::log10(ps / (pn * c.snrBandwidthHz / rate));
        char det[64];
        std::snprintf(det, sizeof det, "%.2f dB (asked 10)", snr);
        check(std::fabs(snr - 10) < 0.3, "applyIQ: the SNR in the bandwidth stated", det);
    }
    // ---- every level of each profile, at 35 dB
    for (int pi = 0; pi < 3; ++pi) {
        const speedx::Profile& p = *profiles[pi];
        speedx::Modulator mod(p);
        speedx::Demodulator demod(p);
        int ok = 0;
        std::string failed;
        for (int lv = 2; lv <= 14; ++lv) {
            speedx::Header h;
            h.level = lv;
            h.source = 0x321;
            std::vector<speedx::Codeword> cws(3);
            const speedx::Level& l = *speedx::levelByNumber(lv);
            for (std::size_t k = 0; k < cws.size(); ++k) {
                cws[k].sequence = static_cast<std::uint16_t>(k);
                cws[k].data.resize(static_cast<std::size_t>(speedx::codewordCapacity(l)));
                for (std::size_t j = 0; j < cws[k].data.size(); ++j) cws[k].data[j] = static_cast<std::uint8_t>(rng());
            }
            speedx::IQ iq;
            std::string err;
            bool good = mod.burstIQ(h, cws, iq, err);
            if (good) {
                sim::ChannelConfig c;
                c.rate = p.rate;
                c.snrDb = 35;
                c.snrBandwidthHz = p.highHz() - p.lowHz();
                c.offsetHz = 120;
                c.seed = static_cast<std::uint32_t>(rng());
                sim::Channel ch(c);
                const std::vector<speedx::Burst> got = demod.receiveIQ(ch.applyIQ(padded(iq, p.rate)));
                good = got.size() == 1 && got[0].headerOk && got[0].codewords.size() == cws.size();
                for (std::size_t k = 0; good && k < cws.size(); ++k) good = got[0].codewords[k].ok && got[0].codewords[k].data == cws[k].data;
            }
            ok += good;
            if (!good) failed += " " + std::to_string(lv);
        }
        check(ok == 13, std::string(p.name) + ": every OFDM level (2-14) at 35 dB, 120 Hz off, every codeword whole",
              std::to_string(ok) + "/13" + (failed.empty() ? "" : ", failed:" + failed));
    }
    // ---- short bursts at 0 dB
    for (int pi = 0; pi < 3; ++pi) {
        const speedx::Profile& p = *profiles[pi];
        speedx::Modulator mod(p);
        speedx::Demodulator demod(p);
        int ok = 0;
        for (int t = 0; t < 5; ++t) {
            speedx::Header h;
            h.source = 0x55;
            std::vector<std::uint8_t> d(speedx::kShortBytes);
            for (std::size_t j = 0; j < d.size(); ++j) d[j] = static_cast<std::uint8_t>(rng());
            speedx::IQ iq;
            std::string err;
            if (!mod.shortBurstIQ(h, d, iq, err)) continue;
            sim::ChannelConfig c;
            c.rate = p.rate;
            c.snrDb = 0;
            c.snrBandwidthHz = p.highHz() - p.lowHz();
            c.offsetHz = -80;
            c.seed = static_cast<std::uint32_t>(rng());
            sim::Channel ch(c);
            const std::vector<speedx::Burst> got = demod.receiveIQ(ch.applyIQ(padded(iq, p.rate)));
            ok += got.size() == 1 && got[0].shortOk && got[0].shortData == d;
        }
        check(ok == 5, std::string(p.name) + ": short bursts at 0 dB", std::to_string(ok) + "/5");
    }
    // ---- the ladders
    for (int pi = 0; pi < 3; ++pi) {
        const std::vector<sxlink::Rung>& l = sxlink::ladder(*profiles[pi]);
        bool good = !l.empty() && l.front().level == 2 && l.back().level == 14;
        for (std::size_t i = 0; good && i < l.size(); ++i) good = !l[i].floor && (i == 0 || l[i].thresholdDb >= l[i - 1].thresholdDb);
        check(good, std::string(profiles[pi]->name) + " ladder: OFDM 2-14, no floor levels, thresholds rising");
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

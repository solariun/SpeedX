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
//    - the SDR ladders: OFDM levels only, rising thresholds, top 256QAM 7/8;
//    - the real form (src/radio AnalyticFilter: the IQ's real part, as the
//      live stack and a HackRF link in IQ mode carry it) loses no SNR: IQ
//      with noise turned into the real form decodes as well as the IQ;
//    - two live stations (src/live Core, profile sdr-25) over simulated IQ:
//      each one's real form made IQ, noise added as complex baseband, back
//      to the real form through a streaming AnalyticFilter: 20 kB and 5 kB
//      both ways at 15 dB, whole and in order.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include <memory>

#include "link/Ladder.h"
#include "live/Station.h"
#include "radio/HackRfRadio.h"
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

// What one SDR station hears: its receive chain (complex noise plus the other's IQ,
// then the analytic filter) giving the real form, block by block.
struct IqEar {
    speedx::IQ future;
    double sigma;
    std::mt19937 rng;
    radio::AnalyticFilter filter;
    IqEar(const speedx::Profile& p, double snrDb, double signalPower, unsigned seed)
        : rng(seed), filter(p.rate, 1.6 * p.lowHz()) {
        // complex noise of variance sigma^2 over the rate: sigma^2 * B / rate of it in the band B
        sigma = std::sqrt(signalPower * p.rate / ((p.highHz() - p.lowHz()) * std::pow(10.0, snrDb / 10)) / 2);
    }
    void add(const speedx::IQ& z, std::size_t offset) {
        if (future.size() < offset + z.size()) future.resize(offset + z.size(), std::complex<float>(0, 0));
        for (std::size_t i = 0; i < z.size(); ++i) future[offset + i] += z[i];
    }
    void block(std::size_t n, std::vector<float>& out) {
        std::normal_distribution<double> g(0, sigma);
        std::vector<radio::Cf> in(n), y;
        for (std::size_t i = 0; i < n; ++i)
            in[i] = radio::Cf(static_cast<float>(g(rng)), static_cast<float>(g(rng))) + (i < future.size() ? future[i] : radio::Cf(0, 0));
        future.erase(future.begin(), future.begin() + static_cast<long>(std::min(n, future.size())));
        filter.process(&in[0], n, y);
        out.resize(n);
        for (std::size_t i = 0; i < n; ++i) out[i] = y[i].real();
    }
};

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
    // ---- the real form loses no SNR: level 8 (threshold 10 dB) at 12 dB, through the IQ and through the real form
    {
        const speedx::Profile& p = speedx::sdr25();
        speedx::Modulator mod(p);
        speedx::Demodulator demod(p);
        int viaIq = 0, viaReal = 0, total = 0;
        for (int t = 0; t < 6; ++t) {
            speedx::Header h;
            h.level = 8;
            std::vector<speedx::Codeword> cws(4);
            for (std::size_t k = 0; k < cws.size(); ++k) {
                cws[k].sequence = static_cast<std::uint16_t>(k);
                cws[k].data.resize(static_cast<std::size_t>(speedx::codewordCapacity(*speedx::levelByNumber(8))));
                for (std::size_t j = 0; j < cws[k].data.size(); ++j) cws[k].data[j] = static_cast<std::uint8_t>(rng());
            }
            speedx::IQ iq;
            std::string err;
            mod.burstIQ(h, cws, iq, err);
            sim::ChannelConfig c;
            c.rate = p.rate;
            c.snrDb = 12;
            c.snrBandwidthHz = p.highHz() - p.lowHz();
            c.offsetHz = 40;
            c.seed = static_cast<std::uint32_t>(rng());
            sim::Channel ch(c);
            const speedx::IQ y = ch.applyIQ(padded(iq, p.rate));
            const std::vector<speedx::Burst> a = demod.receiveIQ(y);
            const std::vector<speedx::Burst> b = demod.receive(radio::realFromIq(std::vector<radio::Cf>(y.begin(), y.end()), p.rate, 1.6 * p.lowHz()));
            for (std::size_t k = 0; k < cws.size(); ++k) {
                viaIq += a.size() == 1 && a[0].codewords.size() == cws.size() && a[0].codewords[k].ok;
                viaReal += b.size() == 1 && b[0].codewords.size() == cws.size() && b[0].codewords[k].ok;
                ++total;
            }
        }
        char det[96];
        std::snprintf(det, sizeof det, "IQ %d/%d, real form %d/%d codewords", viaIq, total, viaReal, total);
        check(viaReal >= total - 1 && viaIq >= total - 1, "sdr-25 level 8 at 12 dB: the real form decodes as the IQ does (no folded noise)", det);
    }
    // ---- two live SDR stations
    {
        const speedx::Profile& p = speedx::sdr25();
        const std::size_t block = static_cast<std::size_t>(p.rate / 100);
        speedx::Modulator mod(p);
        double ref = 0;
        {
            speedx::Header h;
            h.level = 7;
            std::vector<speedx::Codeword> cws(3);
            for (std::size_t k = 0; k < cws.size(); ++k) cws[k].data.assign(200, static_cast<std::uint8_t>(k));
            speedx::IQ iq;
            std::string err;
            mod.burstIQ(h, cws, iq, err, 0.5f);
            for (std::size_t i = 0; i < iq.size(); ++i) ref += std::norm(iq[i]);
            ref /= iq.size();
        }
        std::unique_ptr<sxlive::Core> core[2];
        std::unique_ptr<IqEar> ear[2];
        std::vector<std::vector<std::uint8_t> > got[2], sent[2];
        for (int i = 0; i < 2; ++i) {
            sxlive::Config c;
            c.setProfile(p);
            c.link.callsign = i ? "N1CALL" : "N0CALL";
            c.link.seed = 70 + static_cast<unsigned>(i);
            core[i].reset(new sxlive::Core(c));
            ear[i].reset(new IqEar(p, 15, ref, 90 + static_cast<unsigned>(i)));
            std::vector<std::vector<std::uint8_t> >* g = &got[i];
            core[i]->engine().setDeliver([g](unsigned, const std::vector<std::uint8_t>& d, bool) { g->push_back(d); });
        }
        std::string err;
        for (int i = 0; i < 2; ++i)
            for (std::size_t k = 0; k < (i ? 20u : 80u); ++k) {
                std::vector<std::uint8_t> d(250);
                for (std::size_t j = 0; j < d.size(); ++j) d[j] = static_cast<std::uint8_t>(rng());
                sent[i].push_back(d);
                core[i]->engine().send(i ? "N0CALL" : "N1CALL", d, err);
            }
        long long sample = 0, txUntil[2] = {-1, -1};
        unsigned bursts = 0;
        std::vector<float> b;
        while (sample < 300LL * p.rate) {
            bool idle = true;
            for (int i = 0; i < 2; ++i) {
                ear[i]->block(block, b);
                core[i]->receive(&b[0], b.size());
                speedx::Audio out;
                if (core[i]->next(out)) {
                    ++bursts;
                    txUntil[i] = sample + static_cast<long long>(out.size());
                    std::mt19937 r2(static_cast<unsigned>(sample));
                    sim::ChannelConfig c;
                    c.rate = p.rate;
                    c.offsetHz = std::uniform_real_distribution<double>(-200, 200)(r2);
                    c.seed = static_cast<std::uint32_t>(r2());
                    sim::Channel ch(c);
                    const std::vector<radio::Cf> z = radio::iqFromReal(out, p.rate, 1.6 * p.lowHz());
                    ear[1 - i]->add(ch.applyIQ(speedx::IQ(z.begin(), z.end())), block);
                }
                idle = idle && core[i]->engine().idle() && sample >= txUntil[i];
            }
            sample += static_cast<long long>(block);
            if (idle && ear[0]->future.empty() && ear[1]->future.empty()) break;
        }
        const sxlink::Stats s0 = core[0]->engine().stats(), s1 = core[1]->engine().stats();
        char det[160];
        std::snprintf(det, sizeof det, "%.1f s, %u bursts, timeouts %u+%u", static_cast<double>(sample) / p.rate, bursts, s0.timeouts, s1.timeouts);
        check(got[1] == sent[0] && got[0] == sent[1], "two live sdr-25 stations over simulated IQ at 15 dB: 20 kB and 5 kB both ways, whole and in order", det);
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

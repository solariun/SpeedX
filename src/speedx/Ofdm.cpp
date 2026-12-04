// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Ofdm.cpp
//  Layer:  SpeedX (the physical layer)
//
//  What this file does
//  -------------------
//  Ofdm.h: the transmitter and the receiver of a SpeedX burst.
//    Transmit: codewords -> LDPC -> one interleaver over the burst's coded
//    bits (i -> i * a mod L, a about 0.618 L and prime to L) -> scrambling
//    -> Gray QAM on the data cells; pilots +-1 from SpeedX's pilot
//    sequence; each symbol an inverse FFT of the positive-frequency carriers,
//    the real part sent, its cyclic prefix in front.
//    Receive: the analytic signal; Schmidl-Cox on P1 finds the burst and its
//    frequency offset (the two halves 480 samples apart: +-50 Hz); P2 by
//    correlation gives the exact start and the first channel; the header
//    (equalised with P2, its phase tracked by its pilots) by soft Viterbi;
//    then the data: each symbol's common phase from its pilots, the channel
//    at the scattered pilots interpolated in time on the even carriers and
//    in frequency on the odd ones, the noise from the pilots' scatter, exact
//    per-axis LLRs, deinterleaving, LDPC, CRC-32.
// ============================================================================
#include "Ofdm.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "Common.h"
#include "Ldpc.h"
#include "Fft.h"

namespace speedx {

namespace {

using namespace detail;
// SpeedX's own sequence seeds.
const std::uint32_t kScrambleSeed = 0x5C4A86u, kHeaderSeed = 0x5EAD86u;
// The FFT window starts half a cyclic prefix early: timing locks on P2's strongest path, which may be a later
// one, and every path within the delay spread on either side must then still fall inside the prefix.
int backoffFor(int cp) { return cp / 2; }

// ---- small helpers ------------------------------------------------------------------------



// ---- Gray QAM ---------------------------------------------------------------------------------
// bps 1: BPSK on I.  bps even: m = bps/2 bits per axis, Gray PAM, unit average power.
int grayToIndex(int g) {
    int b = g;
    for (int s = 1; s < 8; s <<= 1) b ^= b >> s;
    return b;
}

double pamScale(int m) {  // per axis, so that both axes together have power 1
    const int M = 1 << m;
    return std::sqrt(3.0 / (2.0 * (M * M - 1)));
}

Cx mapCell(const std::uint8_t* bits, int bps) {
    if (bps == 1) return Cx(bits[0] ? -1 : 1, 0);
    const int m = bps / 2, M = 1 << m;
    const double k = pamScale(m);
    int gi = 0, gq = 0;
    for (int i = 0; i < m; ++i) gi = (gi << 1) | (bits[i] & 1);
    for (int i = 0; i < m; ++i) gq = (gq << 1) | (bits[m + i] & 1);
    return Cx((2 * grayToIndex(gi) - (M - 1)) * k, (2 * grayToIndex(gq) - (M - 1)) * k);
}

// Exact per-axis LLRs (positive = 0) of y with noise variance `var` per complex sample.
void demapCell(const Cx& y, int bps, double var, double* llr) {
    if (bps == 1) {
        llr[0] = 4 * y.real() / var;  // (2 x / (var / 2))
        return;
    }
    const int m = bps / 2, M = 1 << m;
    const double k = pamScale(m), v = var / 2;
    for (int axis = 0; axis < 2; ++axis) {
        const double r = axis ? y.imag() : y.real();
        double best0[8], best1[8];
        double sum0[8], sum1[8];
        for (int b = 0; b < m; ++b) sum0[b] = sum1[b] = 0, best0[b] = best1[b] = -1e300;
        // log-sum-exp, relative to the best term
        double lmax = -1e300;
        std::vector<double> l(static_cast<std::size_t>(M));
        for (int g = 0; g < M; ++g) {
            const double a = (2 * grayToIndex(g) - (M - 1)) * k;
            l[static_cast<std::size_t>(g)] = -(r - a) * (r - a) / (2 * v);
            lmax = std::max(lmax, l[static_cast<std::size_t>(g)]);
        }
        for (int g = 0; g < M; ++g) {
            const double e = std::exp(l[static_cast<std::size_t>(g)] - lmax);
            for (int b = 0; b < m; ++b) {
                if ((g >> (m - 1 - b)) & 1) sum1[b] += e, best1[b] = std::max(best1[b], l[static_cast<std::size_t>(g)]);
                else sum0[b] += e, best0[b] = std::max(best0[b], l[static_cast<std::size_t>(g)]);
            }
        }
        for (int b = 0; b < m; ++b) {
            double L = std::log(sum0[b] + 1e-300) - std::log(sum1[b] + 1e-300);
            if (!(L == L)) L = best0[b] - best1[b];
            llr[axis * m + b] = std::max(-60.0, std::min(60.0, L));
        }
    }
}


// The positive-frequency spectrum of one symbol to its time samples (n = fftSize), unnormalised.
void synth(const Fft& fft, const std::vector<Cx>& carriers, const Profile& p, std::vector<Cx>& time) {
    time.assign(static_cast<std::size_t>(p.fftSize), Cx(0, 0));
    for (int c = 0; c < p.carriers; ++c) time[static_cast<std::size_t>(p.firstBin + c)] = carriers[static_cast<std::size_t>(c)];
    fft.transform(time, true);  // (scaled 1/N)
    for (std::size_t i = 0; i < time.size(); ++i) time[i] *= static_cast<double>(p.fftSize);
}

// P1: only the carriers on even FFT bins (its two halves then repeat; on odd bins they would come out negated
// and the offset estimate half a period off), a chirp across them.
std::vector<Cx> preamble1(const Profile& p) {
    std::vector<Cx> c(static_cast<std::size_t>(p.carriers), Cx(0, 0));
    const int first = (p.firstBin % 2) ? 1 : 0;
    const int L = (p.carriers - first + 1) / 2;
    for (int i = first; i < p.carriers; i += 2) {
        const int m = (i - first) / 2;
        c[static_cast<std::size_t>(i)] = std::polar(std::sqrt(2.0), -kPi * m * (m + 1) / L);
    }
    return c;
}

std::vector<Cx> preamble2(const Profile& p) {
    std::vector<Cx> c(static_cast<std::size_t>(p.carriers));
    for (int i = 0; i < p.carriers; ++i) c[static_cast<std::size_t>(i)] = std::polar(1.0, -kPi * i * i / p.carriers);
    return c;
}

int dataCells(int s, const Profile& p) {
    int n = 0;
    for (int c = 0; c < p.carriers; ++c) n += !isPilot(s, c, p.carriers);
    return n;
}

bool parseHeader(const std::vector<std::uint8_t>& b, Header& h) {
    return headerFromBits(b, h) && h.version == 0 && levelByNumber(h.level) && (h.codewords >= 1 || h.level == 2);
}



// Delay-domain denoising: the snapshots (each n channel values on equally spaced carriers, each value with
// noise variance noiseVar) are taken to the delay domain by a DFT; a delay is kept, with its neighbours, when
// its energy over all snapshots exceeds 4 x what noise alone would give there (snapshots x n x noiseVar), the
// rest set to zero, and each snapshot taken back.  A channel has energy at a few delays only (its paths, and
// their spread where they fall between the DFT's delays: kept at high SNR, so no bias); noise spreads over all.

}  // namespace

// ---- profile and levels ---------------------------------------------------------------------

const Profile& hf2750() {
    static const Profile p = {48000, 960, 4, 54, 240, 120, 6, 11, "hf2750", false};
    return p;
}

const Profile& fmVoice() {
    static const Profile p = {48000, 640, 6, 34, 48, 48, 6, 11, "fm-voice", false};
    return p;
}

const Profile& fmData() {
    static const Profile p = {48000, 480, 3, 55, 48, 48, 6, 11, "fm-data", false};
    return p;
}

const Profile& sdr25() {
    static const Profile p = {96000, 240, 5, 62, 48, 48, 6, 11, "sdr-25", true};
    return p;
}

const Profile& sdr50() {
    static const Profile p = {144000, 288, 6, 100, 72, 72, 6, 11, "sdr-50", true};
    return p;
}

const Profile& sdr100() {
    static const Profile p = {252000, 252, 5, 100, 126, 126, 6, 11, "sdr-100", true};
    return p;
}

const Profile& hf2300() {
    static const Profile p = {48000, 960, 7, 46, 240, 120, 6, 11, "hf2300", false};
    return p;
}

const Profile& hf500() {
    static const Profile p = {48000, 960, 25, 10, 240, 120, 36, 66, "hf500", false};
    return p;
}

const Profile& hfRobust() {
    static const Profile p = {48000, 1920, 12, 96, 384, 384, 6, 11, "hf-robust", false};
    return p;
}

const Profile* profileNamed(const std::string& name) {
    if (name == "hf2300" || name == "hf-2300") return &hf2300();
    if (name == "hf500" || name == "hf-500") return &hf500();
    if (name == "hf-robust" || name == "robust" || name == "hfrobust") return &hfRobust();
    if (name == "sdr-25" || name == "sdr25") return &sdr25();
    if (name == "sdr-50" || name == "sdr50") return &sdr50();
    if (name == "sdr-100" || name == "sdr100") return &sdr100();
    if (name == "hf2750" || name == "hf" || name == "hf-2750") return &hf2750();
    if (name == "fm-voice" || name == "fmvoice") return &fmVoice();
    if (name == "fm-data" || name == "fmdata") return &fmData();
    return 0;
}

const std::vector<Level>& levels() {
    static std::vector<Level> t;
    if (t.empty()) {
        const Level rows[] = {{2, 1, 1, 4, false, 64, "BPSK 1/4"},    {3, 2, 1, 3, false, 64, "QPSK 1/3"},    {4, 2, 1, 2, false, 64, "QPSK 1/2"},
                              {5, 4, 1, 3, false, 64, "16QAM 1/3"},   {6, 4, 2, 5, false, 64, "16QAM 2/5"},    {7, 4, 1, 2, false, 256, "16QAM 1/2"},
                              {8, 4, 2, 3, false, 256, "16QAM 2/3"},  {9, 4, 3, 4, false, 256, "16QAM 3/4"},  {10, 6, 2, 3, false, 256, "64QAM 2/3"},
                              {11, 6, 3, 4, false, 256, "64QAM 3/4"}, {12, 6, 5, 6, true, 256, "64QAM 5/6"},  {13, 8, 3, 4, true, 256, "256QAM 3/4"},
                              {14, 8, 7, 8, true, 256, "256QAM 7/8"}};
        t.assign(rows, rows + sizeof rows / sizeof rows[0]);
    }
    return t;
}

const Level* levelByNumber(int n) {
    const std::vector<Level>& t = levels();
    for (std::size_t i = 0; i < t.size(); ++i)
        if (t[i].number == n) return &t[i];
    return 0;
}

int codewordCapacity(const Level& l) { return kInfoCols * l.z / 8 - 7; }  // (sequence, length 2, CRC-32 4)

bool isPilot(int s, int c, int carriers) { return c == 0 || c == carriers - 1 || (c % 8) == 2 * (s % 4); }

bool isPilot(int s, int c) { return isPilot(s, c, hf2750().carriers); }

unsigned stationHash(const std::string& callsign) {
    std::uint32_t h = 2166136261u;
    for (std::size_t i = 0; i < callsign.size(); ++i) {
        h ^= static_cast<std::uint8_t>(std::toupper(static_cast<unsigned char>(callsign[i])));
        h *= 16777619u;
    }
    unsigned v = (h ^ (h >> 12) ^ (h >> 24)) & 0xFFF;
    return v == 0xFFF ? 0xFFE : v;
}

// ---- transmit -----------------------------------------------------------------------------------

Modulator::Modulator(const Profile& p) : p_(&p) {}

double Modulator::duration(const Level& l, int codewords, const Profile& p) {
    const LdpcCode code(l.z);
    const long bits = static_cast<long>(codewords) * code.txBits(l.num, l.den);
    const long cells = (bits + l.bps - 1) / l.bps;
    long have = 0;
    int symbols = 0;
    for (int s = p.headerSymbols; have < cells; ++s, ++symbols) have += dataCells(s, p);
    const int cp = l.shortCp ? p.cpShort : p.cpNormal;
    const long samples = 2L * (p.cpNormal + p.fftSize) + p.headerSymbols * (p.cpNormal + p.fftSize) + static_cast<long>(symbols) * (cp + p.fftSize);
    return static_cast<double>(samples) / p.rate;
}

double Modulator::netRate(const Level& l, int codewords, const Profile& p) { return codewords * codewordCapacity(l) * 8.0 / duration(l, codewords, p); }

namespace {

const std::uint32_t kShortSeed = 0x5A0C86u;  // (ours) the short burst's payload scrambling
const int kShortCoded = 2 * (kShortBytes * 8 + 16 + 6);  // 236

// The burst from its header and its data symbols' bits (L = the cells' bits, already scrambled).
// Clip-and-filter (docs/PROTOCOL.md §3.4): the symbol's real waveform clipped at paprDb over its RMS, the
// distortion outside the carriers dropped, the pilots put back exact; twice.  Lower peaks, so more average
// power from the same transmitter, and nothing for a radio's limiter or amplifier to clip.
void clipFilter(const Fft& fft, const Profile& p, int s, double paprDb, std::vector<Cx>& carriers) {
    const int N = p.fftSize;
    std::vector<Cx> t;
    for (int pass = 0; pass < 2; ++pass) {
        synth(fft, carriers, p, t);
        double pw = 0;
        for (int i = 0; i < N; ++i) pw += t[static_cast<std::size_t>(i)].real() * t[static_cast<std::size_t>(i)].real();
        const double a = std::sqrt(pw / N) * std::pow(10.0, paprDb / 20);
        std::vector<Cx> x(static_cast<std::size_t>(N));
        for (int i = 0; i < N; ++i) x[static_cast<std::size_t>(i)] = Cx(std::max(-a, std::min(a, t[static_cast<std::size_t>(i)].real())), 0);
        fft.transform(x, false);
        for (int c = 0; c < p.carriers; ++c) {
            if (isPilot(s, c, p.carriers)) continue;
            carriers[static_cast<std::size_t>(c)] = x[static_cast<std::size_t>(p.firstBin + c)] * (2.0 / N);
        }
    }
}

// The PAPR of the real waveform a level's cells allow (its envelope's about 3 dB lower): 8.5 dB on
// BPSK/QPSK, 10 on 16QAM, 11 on 64QAM, 12 on 256QAM.
double paprFor(int bps) { return bps <= 2 ? 8.5 : bps == 4 ? 10.0 : bps == 6 ? 11.0 : 12.0; }

void emitBurst(const Profile& p, const Header& h, const Level* lv, int dataSymbols, const std::vector<std::uint8_t>& bits, std::vector<Cx>& sig) {
    // header: convolutional code, repeated over the header's data cells, scrambled
    const std::vector<std::uint8_t> hcoded = convEncode(headerBits(h));
    const std::vector<std::uint8_t> hscr = bitSequence(kHeaderSeed, 1024);

    Fft fft(static_cast<std::size_t>(p.fftSize));
    std::vector<Cx> carriers(static_cast<std::size_t>(p.carriers)), time;
    sig.clear();
    auto emit = [&](int cp) {
        synth(fft, carriers, p, time);
        for (int i = p.fftSize - cp; i < p.fftSize; ++i) sig.push_back(time[static_cast<std::size_t>(i)]);
        for (int i = 0; i < p.fftSize; ++i) sig.push_back(time[static_cast<std::size_t>(i)]);
    };
    carriers = preamble1(p);
    emit(p.cpNormal);
    carriers = preamble2(p);
    emit(p.cpNormal);
    std::size_t hAt = 0;
    for (int s = 0; s < p.headerSymbols; ++s) {
        for (int c = 0; c < p.carriers; ++c) {
            if (isPilot(s, c, p.carriers)) carriers[static_cast<std::size_t>(c)] = Cx(pilotValue(s, c), 0);
            else {
                const std::uint8_t b = static_cast<std::uint8_t>(hcoded[hAt % hcoded.size()] ^ hscr[hAt % hscr.size()]);
                carriers[static_cast<std::size_t>(c)] = Cx(b ? -1 : 1, 0);
                ++hAt;
            }
        }
        clipFilter(fft, p, s, paprFor(1), carriers);
        emit(p.cpNormal);
    }
    std::size_t at = 0;
    const int cp = lv->shortCp ? p.cpShort : p.cpNormal;
    for (int d = 0; d < dataSymbols; ++d) {
        const int s = p.headerSymbols + d;
        for (int c = 0; c < p.carriers; ++c) {
            if (isPilot(s, c, p.carriers)) carriers[static_cast<std::size_t>(c)] = Cx(pilotValue(s, c), 0);
            else {
                carriers[static_cast<std::size_t>(c)] = mapCell(&bits[at], lv->bps);
                at += static_cast<std::size_t>(lv->bps);
            }
        }
        clipFilter(fft, p, s, paprFor(lv->bps), carriers);
        emit(cp);
    }
}

// Real audio (its peak at amplitude) or complex baseband (peak |z| at amplitude).
void toAudio(const std::vector<Cx>& sig, Audio& out, float amplitude) {
    double peak = 0;
    for (std::size_t i = 0; i < sig.size(); ++i) peak = std::max(peak, std::fabs(sig[i].real()));
    out.resize(sig.size());
    for (std::size_t i = 0; i < sig.size(); ++i) out[i] = static_cast<float>(peak > 0 ? sig[i].real() / peak * amplitude : 0);
}

void toIQ(const std::vector<Cx>& sig, IQ& out, float amplitude) {
    double peak = 0;
    for (std::size_t i = 0; i < sig.size(); ++i) peak = std::max(peak, std::abs(sig[i]));
    out.resize(sig.size());
    for (std::size_t i = 0; i < sig.size(); ++i) {
        const Cx v = peak > 0 ? sig[i] / peak * static_cast<double>(amplitude) : Cx(0, 0);
        out[i] = std::complex<float>(static_cast<float>(v.real()), static_cast<float>(v.imag()));
    }
}

}  // namespace

static bool buildBurst(const Profile& pr, const Header& hIn, const std::vector<Codeword>& cws, std::vector<Cx>& out, std::string& error) {
    const Profile& p = pr;
    const Level* lv = levelByNumber(hIn.level);
    if (!lv) {
        error = "no such level";
        return false;
    }
    if (cws.empty() || cws.size() > 63) {
        error = "1 to 63 codewords a burst";
        return false;
    }
    Header h = hIn;
    h.codewords = static_cast<int>(cws.size());
    const LdpcCode code(lv->z);
    const int K = code.infoBits(), n = code.txBits(lv->num, lv->den), cap = codewordCapacity(*lv);
    // the coded bits of every codeword, one after another
    std::vector<std::uint8_t> coded;
    coded.reserve(cws.size() * static_cast<std::size_t>(n));
    for (std::size_t i = 0; i < cws.size(); ++i) {
        if (static_cast<int>(cws[i].data.size()) > cap) {
            error = "a codeword carries at most " + std::to_string(cap) + " bytes at this level";
            return false;
        }
        std::vector<std::uint8_t> bytes(static_cast<std::size_t>(K / 8), 0);
        bytes[0] = static_cast<std::uint8_t>(cws[i].sequence & 0xFF);
        bytes[1] = static_cast<std::uint8_t>(cws[i].data.size() >> 8);
        bytes[2] = static_cast<std::uint8_t>(cws[i].data.size() & 0xFF);
        std::copy(cws[i].data.begin(), cws[i].data.end(), bytes.begin() + 3);
        const std::uint32_t c = crc32(&bytes[0], bytes.size() - 4);
        for (int k = 0; k < 4; ++k) bytes[bytes.size() - 4 + static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(c >> (24 - 8 * k));
        std::vector<std::uint8_t> info(static_cast<std::size_t>(K)), tx;
        for (int b = 0; b < K; ++b) info[static_cast<std::size_t>(b)] = static_cast<std::uint8_t>((bytes[static_cast<std::size_t>(b / 8)] >> (7 - b % 8)) & 1);
        code.encode(&info[0], tx);
        const std::size_t N = tx.size(), off = static_cast<std::size_t>(std::max(0, cws[i].offset)) % N;
        for (int k = 0; k < n; ++k) coded.push_back(tx[(off + static_cast<std::size_t>(k)) % N]);
    }
    // cells: as many data symbols as the bits need; the rest of the last one random
    const std::size_t cells = (coded.size() + static_cast<std::size_t>(lv->bps) - 1) / static_cast<std::size_t>(lv->bps);
    std::size_t have = 0;
    int dataSymbols = 0;
    for (int s = p.headerSymbols; have < cells; ++s, ++dataSymbols) have += static_cast<std::size_t>(dataCells(s, p));
    const std::size_t L = have * static_cast<std::size_t>(lv->bps);
    std::vector<std::uint8_t> bits(L);
    const std::vector<std::uint8_t> filler = bitSequence(kScrambleSeed ^ 0xA5A5u, L);
    const std::size_t step = interleaveStep(L);
    for (std::size_t i = 0; i < L; ++i) bits[(i * step) % L] = i < coded.size() ? coded[i] : filler[i];
    const std::vector<std::uint8_t> scramble = bitSequence(kScrambleSeed, L);
    for (std::size_t i = 0; i < L; ++i) bits[i] ^= scramble[i];
    emitBurst(pr, h, lv, dataSymbols, bits, out);
    return true;
}

static bool buildShort(const Profile& pr, const Header& hIn, const std::vector<std::uint8_t>& data, std::vector<Cx>& out, std::string& error) {
    if (data.size() != static_cast<std::size_t>(kShortBytes)) {
        error = "a short burst carries " + std::to_string(kShortBytes) + " bytes";
        return false;
    }
    Header h = hIn;
    h.level = 2;
    h.codewords = 0;
    std::vector<std::uint8_t> b;
    for (int i = 0; i < kShortBytes; ++i)
        for (int k = 7; k >= 0; --k) b.push_back(static_cast<std::uint8_t>((data[static_cast<std::size_t>(i)] >> k) & 1));
    const std::uint16_t c = crc16(&data[0], data.size());
    for (int k = 15; k >= 0; --k) b.push_back(static_cast<std::uint8_t>((c >> k) & 1));
    const std::vector<std::uint8_t> coded = convEncode(b);
    const Profile& p = pr;
    std::size_t L = 0;
    for (int s = p.headerSymbols; s < p.headerSymbols + p.shortSymbols; ++s) L += static_cast<std::size_t>(dataCells(s, p));
    std::vector<std::uint8_t> bits(L);
    const std::vector<std::uint8_t> scr = bitSequence(kShortSeed, L);
    for (std::size_t i = 0; i < L; ++i) bits[i] = static_cast<std::uint8_t>(coded[i % coded.size()] ^ scr[i]);
    emitBurst(pr, h, levelByNumber(2), p.shortSymbols, bits, out);
    return true;
}

bool Modulator::burst(const Header& h, const std::vector<Codeword>& cws, Audio& out, std::string& error, float amplitude) const {
    std::vector<Cx> sig;
    if (!buildBurst(*p_, h, cws, sig, error)) return false;
    toAudio(sig, out, amplitude);
    return true;
}

bool Modulator::burstIQ(const Header& h, const std::vector<Codeword>& cws, IQ& out, std::string& error, float amplitude) const {
    std::vector<Cx> sig;
    if (!buildBurst(*p_, h, cws, sig, error)) return false;
    toIQ(sig, out, amplitude);
    return true;
}

bool Modulator::shortBurst(const Header& h, const std::vector<std::uint8_t>& data, Audio& out, std::string& error, float amplitude) const {
    std::vector<Cx> sig;
    if (!buildShort(*p_, h, data, sig, error)) return false;
    toAudio(sig, out, amplitude);
    return true;
}

bool Modulator::shortBurstIQ(const Header& h, const std::vector<std::uint8_t>& data, IQ& out, std::string& error, float amplitude) const {
    std::vector<Cx> sig;
    if (!buildShort(*p_, h, data, sig, error)) return false;
    toIQ(sig, out, amplitude);
    return true;
}

double Modulator::shortDuration(const Profile& p) {
    return static_cast<double>((2 + p.headerSymbols + p.shortSymbols) * (p.cpNormal + p.fftSize)) / p.rate;
}

// ---- receive ------------------------------------------------------------------------------------

struct Demodulator::Impl {
    explicit Impl(const Profile& pr) : prof(pr), fft(static_cast<std::size_t>(pr.fftSize)) {
        const Profile& p = prof;
        p1 = preamble1(p);
        p2 = preamble2(p);
        synth(fft, p2, p, p2time);
    }
    const Profile& prof;
    Fft fft;
    std::vector<Cx> p1, p2, p2time;

    // The carriers of the symbol whose body starts at `body` in z (the window starts `backoff` samples early).
    void carriersAt(const std::vector<Cx>& z, long body, int backoff, std::vector<Cx>& out) const {
        const long start = body - backoff;
        const Profile& p = prof;
        std::vector<Cx> buf(static_cast<std::size_t>(p.fftSize), Cx(0, 0));
        for (int i = 0; i < p.fftSize; ++i) {
            const long k = start + i;
            if (k >= 0 && k < static_cast<long>(z.size())) buf[static_cast<std::size_t>(i)] = z[static_cast<std::size_t>(k)];
        }
        fft.transform(buf, false);
        out.resize(static_cast<std::size_t>(p.carriers));
        // the window starts `backoff` samples early, which turns carrier k by exp(-j 2 pi k b / N): undo it
        for (int c = 0; c < p.carriers; ++c) {
            const int bin = p.firstBin + c;
            out[static_cast<std::size_t>(c)] = buf[static_cast<std::size_t>(bin)] * std::polar(1.0 / p.fftSize, 2 * kPi * bin * backoff / p.fftSize);
        }
    }

    bool decodeAt(const std::vector<Cx>& zIn, long p2Body, double offset, Burst& b, long& end) const;
};

Demodulator::Demodulator(const Profile& p) : impl_(new Impl(p)) {}
const Profile& Demodulator::profile() const { return impl_->prof; }
Demodulator::~Demodulator() {}

bool Demodulator::Impl::decodeAt(const std::vector<Cx>& z, long p2Body, double offset, Burst& out, long& end) const {
    const Profile& p = prof;
    const int N = p.fftSize, C = p.carriers, cpN = p.cpNormal;
    std::vector<Cx> y;
    // P2: the first channel estimate, and the noise from its scatter around a smoothed one
    const int boN = backoffFor(cpN);
    carriersAt(z, p2Body, boN, y);
    std::vector<Cx> h2(static_cast<std::size_t>(C));
    for (int c = 0; c < C; ++c) h2[static_cast<std::size_t>(c)] = y[static_cast<std::size_t>(c)] / p2[static_cast<std::size_t>(c)];
    double noise = 0, power = 0;
    for (int c = 1; c + 1 < C; ++c) {
        const Cx smooth = (h2[static_cast<std::size_t>(c - 1)] + h2[static_cast<std::size_t>(c + 1)]) * 0.5;
        noise += std::norm(h2[static_cast<std::size_t>(c)] - smooth);
        power += std::norm(h2[static_cast<std::size_t>(c)]);
    }
    noise = noise / (C - 2) / 1.5;  // (the difference has 1.5 times the noise)
    power /= (C - 2);
    noise = std::max(noise, power * 1e-6);  // (never above 60 dB: soft values must stay finite)
    // header: equalised with P2's channel denoised in the delay domain, each symbol's common phase from its pilots
    std::vector<std::vector<Cx> > one(1, h2);
    denoise(one, noise);
    const std::vector<Cx> h2s = one[0];
    std::vector<double> hl;  // soft header bits, combined over their repetitions
    const std::vector<std::uint8_t> hscr = bitSequence(kHeaderSeed, 1024);
    const std::size_t hn = static_cast<std::size_t>(2 * (kHeaderBits + kHeaderCrcBits + 6));
    hl.assign(hn, 0.0);
    std::size_t hAt = 0;
    const long hStart = p2Body + N;  // first header symbol's cyclic prefix
    for (int s = 0; s < p.headerSymbols; ++s) {
        carriersAt(z, hStart + static_cast<long>(s) * (cpN + N) + cpN, boN, y);
        Cx turn(0, 0);
        for (int c = 0; c < C; ++c)
            if (isPilot(s, c, p.carriers)) turn += y[static_cast<std::size_t>(c)] * std::conj(h2s[static_cast<std::size_t>(c)] * static_cast<double>(pilotValue(s, c)));
        const Cx rot = std::abs(turn) > 0 ? std::conj(turn) / std::abs(turn) : Cx(1, 0);
        for (int c = 0; c < C; ++c) {
            if (isPilot(s, c, p.carriers)) continue;
            const Cx hc = h2s[static_cast<std::size_t>(c)];
            const double l = 4 * (y[static_cast<std::size_t>(c)] * rot * std::conj(hc)).real() / (noise + 1e-30);
            hl[hAt % hn] += hscr[hAt % hscr.size()] ? -l : l;
            ++hAt;
        }
    }
    const std::vector<std::uint8_t> hbits = viterbi(hl, static_cast<std::size_t>(kHeaderBits + kHeaderCrcBits));
    Header h;
    out.offsetHz = offset;
    out.snrDb = 10 * std::log10(power / (noise + 1e-30) * C / 50.0 + 1e-30);
    out.headerOk = parseHeader(hbits, h);
    const long dataStart = hStart + static_cast<long>(p.headerSymbols) * (cpN + N);
    end = dataStart;
    if (!out.headerOk) return false;
    out.header = h;
    const Level& lv = *levelByNumber(h.level);
    const bool isShort = h.codewords == 0;
    const LdpcCode code(lv.z);
    const int n = code.txBits(lv.num, lv.den);
    const std::size_t coded = static_cast<std::size_t>(h.codewords) * static_cast<std::size_t>(n);
    const std::size_t cells = (coded + static_cast<std::size_t>(lv.bps) - 1) / static_cast<std::size_t>(lv.bps);
    std::size_t have = 0;
    int D = 0;
    if (isShort)
        for (int s = p.headerSymbols; D < p.shortSymbols; ++s, ++D) have += static_cast<std::size_t>(dataCells(s, p));
    else
        for (int s = p.headerSymbols; have < cells; ++s, ++D) have += static_cast<std::size_t>(dataCells(s, p));
    const int cp = lv.shortCp ? p.cpShort : cpN;
    end = dataStart + static_cast<long>(D) * (cp + N);
    if (end > static_cast<long>(z.size()) + cp) return false;  // (cut off)
    // every symbol from the first header symbol to the last data symbol
    const int S = p.headerSymbols + D;
    std::vector<std::vector<Cx> > Y(static_cast<std::size_t>(S));
    for (int s = 0; s < S; ++s) {
        const long start = s < p.headerSymbols ? hStart + static_cast<long>(s) * (cpN + N) + cpN : dataStart + static_cast<long>(s - p.headerSymbols) * (cp + N) + cp;
        carriersAt(z, start, s < p.headerSymbols ? boN : backoffFor(cp), Y[static_cast<std::size_t>(s)]);
    }
    // per-symbol common phase (residual offset, phase noise) from all of the symbol's pilots against a tracked
    // reference: per pilot carrier, the mean of its last value and the one before (after correction), P2 to begin
    // with.  (Against P2 alone the estimate decorrelates within a second under fading and jitters symbol to
    // symbol, which the per-carrier interpolation below cannot follow: 10 dB mid-latitude moderate, level 7
    // from 44 % to 62 % of codewords.)
    std::vector<Cx> cpe(static_cast<std::size_t>(S), Cx(1, 0));
    std::vector<Cx> ref(h2);
    for (int s = 0; s < S; ++s) {
        Cx t(0, 0);
        for (int c = 0; c < C; ++c)
            if (isPilot(s, c, p.carriers)) t += Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] * static_cast<double>(pilotValue(s, c)) * std::conj(ref[static_cast<std::size_t>(c)]);
        cpe[static_cast<std::size_t>(s)] = std::abs(t) > 0 ? std::conj(t) / std::abs(t) : Cx(1, 0);
        for (int c = 0; c < C; ++c) Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] *= cpe[static_cast<std::size_t>(s)];
        for (int c = 0; c < C; ++c)
            if (isPilot(s, c, p.carriers))
                ref[static_cast<std::size_t>(c)] = (ref[static_cast<std::size_t>(c)] + Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] * static_cast<double>(pilotValue(s, c))) * 0.5;
    }
    // channel: pilots, interpolated in time per carrier (P2 at s = -1 for every carriers), then in frequency
    std::vector<std::vector<Cx> > H(static_cast<std::size_t>(S), std::vector<Cx>(static_cast<std::size_t>(C), Cx(0, 0)));
    std::vector<std::uint8_t> known(static_cast<std::size_t>(C), 0);
    double resid = 0;
    int residN = 0;
    for (int c = 0; c < C; ++c) {
        std::vector<int> at;
        std::vector<Cx> val;
        for (int s = 0; s < S; ++s)
            if (isPilot(s, c, p.carriers)) {
                at.push_back(s);
                val.push_back(Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] * static_cast<double>(pilotValue(s, c)));
            }
        if (at.empty()) continue;
        known[static_cast<std::size_t>(c)] = 1;
        at.insert(at.begin(), -1);
        val.insert(val.begin(), h2[static_cast<std::size_t>(c)]);
        // noise from the pilots' scatter around their neighbours' mean
        for (std::size_t i = 1; i + 1 < at.size(); ++i) {
            resid += std::norm(val[i] - (val[i - 1] + val[i + 1]) * 0.5) / 1.5;
            ++residN;
        }
        // smoothed in time ([1 2 1] over a carrier's pilots, about 200 ms): each estimate less noisy than the data
        if (val.size() >= 3) {
            std::vector<Cx> sm(val);
            for (std::size_t i = 1; i + 1 < val.size(); ++i) sm[i] = (val[i - 1] + 2.0 * val[i] + val[i + 1]) * 0.25;
            val.swap(sm);
        }
        std::size_t k = 0;
        for (int s = 0; s < S; ++s) {
            while (k + 1 < at.size() && at[k + 1] <= s) ++k;
            Cx v;
            if (k + 1 < at.size()) {
                const double f = static_cast<double>(s - at[k]) / (at[k + 1] - at[k]);
                v = val[k] * (1 - f) + val[k + 1] * f;
            } else {
                v = val[k];
            }
            H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = v;
        }
    }
    if (residN > 8) noise = std::max(noise * 0.25, resid / residN);
    noise = std::max(noise, power * 1e-6);
    // in frequency: the even carriers (every one has pilots, 100 Hz apart) denoised in the delay domain over the
    // whole burst; no plain smoothing (two paths 1 ms apart turn the channel 18 degrees a carrier)
    {
        std::vector<std::vector<Cx> > snaps(static_cast<std::size_t>(S));
        for (int s = 0; s < S; ++s)
            for (int c = 0; c < C; c += 2) snaps[static_cast<std::size_t>(s)].push_back(H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)]);
        denoise(snaps, noise * 0.375);  // (the [1 2 1] time smoothing leaves 3/8 of a pilot's noise)
        for (int s = 0; s < S; ++s)
            for (int c = 0, i = 0; c < C; c += 2, ++i) H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = snaps[static_cast<std::size_t>(s)][static_cast<std::size_t>(i)];
    }
    for (int s = 0; s < S; ++s)
        for (int c = 0; c < C; ++c) {
            if (known[static_cast<std::size_t>(c)]) continue;
            int lo = c - 1, hi = c + 1;
            while (lo >= 0 && !known[static_cast<std::size_t>(lo)]) --lo;
            while (hi < C && !known[static_cast<std::size_t>(hi)]) ++hi;
            Cx v;
            if (lo >= 0 && hi < C) {
                const double f = static_cast<double>(c - lo) / (hi - lo);
                v = H[static_cast<std::size_t>(s)][static_cast<std::size_t>(lo)] * (1 - f) + H[static_cast<std::size_t>(s)][static_cast<std::size_t>(hi)] * f;
            } else {
                v = H[static_cast<std::size_t>(s)][static_cast<std::size_t>(lo >= 0 ? lo : hi)];
            }
            H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = v;
        }
    if (residN > 8) noise = std::max(noise * 0.25, resid / residN);
    noise = std::max(noise, power * 1e-6);
    // LLRs of the data cells, in order
    const std::size_t L = have * static_cast<std::size_t>(lv.bps);
    std::vector<double> llr(L);
    std::size_t at = 0;
    double llrCell[8];
    for (int s = p.headerSymbols; s < S; ++s)
        for (int c = 0; c < C; ++c) {
            if (isPilot(s, c, p.carriers)) continue;
            const Cx hc = H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)];
            const double g = std::norm(hc) + 1e-30;
            const Cx eq = Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] * std::conj(hc) / g;
            demapCell(eq, lv.bps, noise / g, llrCell);
            for (int b = 0; b < lv.bps && at < L; ++b) llr[at++] = llrCell[b];
        }
    if (isShort) {  // the payload's coded bits, repeated: add the repetitions, Viterbi, CRC-16
        const std::vector<std::uint8_t> scr = bitSequence(kShortSeed, L);
        std::vector<double> sl(static_cast<std::size_t>(kShortCoded), 0.0);
        for (std::size_t i = 0; i < L; ++i) sl[i % sl.size()] += scr[i] ? -llr[i] : llr[i];
        const std::vector<std::uint8_t> b = viterbi(sl, static_cast<std::size_t>(kShortBytes * 8 + 16));
        std::vector<std::uint8_t> d(static_cast<std::size_t>(kShortBytes), 0);
        for (int i = 0; i < kShortBytes * 8; ++i) d[static_cast<std::size_t>(i / 8)] = static_cast<std::uint8_t>(d[static_cast<std::size_t>(i / 8)] | (b[static_cast<std::size_t>(i)] << (7 - i % 8)));
        unsigned c = 0;
        for (int i = 0; i < 16; ++i) c = (c << 1) | b[static_cast<std::size_t>(kShortBytes * 8 + i)];
        out.shortOk = c == crc16(&d[0], d.size());
        if (out.shortOk) out.shortData = d;
    }
    const std::vector<std::uint8_t> scramble = bitSequence(kScrambleSeed, L);
    for (std::size_t i = 0; i < L; ++i)
        if (scramble[i]) llr[i] = -llr[i];
    const std::size_t step = interleaveStep(L);
    std::vector<float> cwLlr(static_cast<std::size_t>(n));
    const int K = code.infoBits();
    std::vector<std::vector<float> > post(static_cast<std::size_t>(h.codewords));  // failed codewords' posterior LLRs
    for (int w = 0; w < h.codewords; ++w) {
        for (int i = 0; i < n; ++i) {
            const std::size_t idx = static_cast<std::size_t>(w) * static_cast<std::size_t>(n) + static_cast<std::size_t>(i);
            cwLlr[static_cast<std::size_t>(i)] = static_cast<float>(llr[(idx * step) % L]);
        }
        std::vector<std::uint8_t> info;
        Codeword cw;
        if (h.flags & kIncrement) {  // (an increment: its soft values for the link to add to what it kept)
            cw.soft = cwLlr;
            out.codewords.push_back(cw);
            continue;
        }
        code.decode(&cwLlr[0], static_cast<std::size_t>(n), info, 100, &cw.iterations, &post[static_cast<std::size_t>(w)]);
        std::vector<std::uint8_t> bytes(static_cast<std::size_t>(K / 8), 0);
        for (int b = 0; b < K; ++b) bytes[static_cast<std::size_t>(b / 8)] = static_cast<std::uint8_t>(bytes[static_cast<std::size_t>(b / 8)] | (info[static_cast<std::size_t>(b)] << (7 - b % 8)));
        std::uint32_t c = 0;
        for (int k = 0; k < 4; ++k) c = (c << 8) | bytes[bytes.size() - 4 + static_cast<std::size_t>(k)];
        const std::size_t len = (static_cast<std::size_t>(bytes[1]) << 8) | bytes[2];
        cw.ok = c == crc32(&bytes[0], bytes.size() - 4) && len <= static_cast<std::size_t>(codewordCapacity(lv));
        cw.sequence = bytes[0];
        if (cw.ok) cw.data.assign(bytes.begin() + 3, bytes.begin() + 3 + static_cast<long>(len));
        else cw.soft = cwLlr;
        out.codewords.push_back(cw);
    }
    // Decision-directed: when codewords failed and others decoded (or the last symbol has filler), the decoded
    // ones re-encoded and the filler are known cells as well as the pilots - many more points to follow the
    // channel by.  The channel again from them, then the failed codewords again (twice at most).
    if (!isShort && !(h.flags & kIncrement)) {
        const std::vector<std::uint8_t> filler = bitSequence(kScrambleSeed ^ 0xA5A5u, L);
        for (int pass = 0; pass < 2; ++pass) {
            int failed = 0, decoded = 0;
            for (std::size_t w = 0; w < out.codewords.size(); ++w) out.codewords[w].ok ? ++decoded : ++failed;
            // a failed codeword's bits whose posterior is this sure count as known too (so a pass runs when none decoded)
            const double sureLlr = 4.0;
            if (!failed || (!decoded && coded >= L && sureLlr <= 0)) break;
            // the bits sent, where known
            std::vector<std::vector<std::uint8_t> > tx(static_cast<std::size_t>(h.codewords));
            for (int w = 0; w < h.codewords; ++w) {
                const Codeword& cw = out.codewords[static_cast<std::size_t>(w)];
                if (!cw.ok) continue;
                std::vector<std::uint8_t> bytes(static_cast<std::size_t>(K / 8), 0);
                bytes[0] = static_cast<std::uint8_t>(cw.sequence & 0xFF);
                bytes[1] = static_cast<std::uint8_t>(cw.data.size() >> 8);
                bytes[2] = static_cast<std::uint8_t>(cw.data.size() & 0xFF);
                std::copy(cw.data.begin(), cw.data.end(), bytes.begin() + 3);
                const std::uint32_t crc = crc32(&bytes[0], bytes.size() - 4);
                for (int k = 0; k < 4; ++k) bytes[bytes.size() - 4 + static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(crc >> (24 - 8 * k));
                std::vector<std::uint8_t> info(static_cast<std::size_t>(K));
                for (int b = 0; b < K; ++b) info[static_cast<std::size_t>(b)] = static_cast<std::uint8_t>((bytes[static_cast<std::size_t>(b / 8)] >> (7 - b % 8)) & 1);
                code.encode(&info[0], tx[static_cast<std::size_t>(w)]);
            }
            std::vector<std::uint8_t> kb(L, 0), isK(L, 0);
            for (std::size_t i = 0; i < L; ++i) {
                const std::size_t pos = (i * step) % L;
                if (i < coded) {
                    const std::size_t w = i / static_cast<std::size_t>(n);
                    if (!out.codewords[w].ok) {  // a failed codeword: its bits the decoder is sure of
                        const std::vector<float>& pw = post[w];
                        const std::size_t t = i % static_cast<std::size_t>(n);
                        if (sureLlr <= 0 || t >= pw.size() || std::fabs(pw[t]) < sureLlr) continue;
                        kb[pos] = pw[t] < 0 ? 1 : 0;
                        isK[pos] = 1;
                        continue;
                    }
                    kb[pos] = tx[w][i % static_cast<std::size_t>(n)];
                } else {
                    kb[pos] = filler[i];
                }
                isK[pos] = 1;
            }
            for (std::size_t i = 0; i < L; ++i) kb[i] = static_cast<std::uint8_t>(kb[i] ^ scramble[i]);
            // per carrier: the channel at the pilots (and P2) and at the known data cells, smoothed [1 2 1] over its
            // neighbours in time, interpolated between them
            std::vector<std::vector<Cx> > H2(static_cast<std::size_t>(S), std::vector<Cx>(static_cast<std::size_t>(C), Cx(0, 0)));
            std::vector<std::vector<int> > ats(static_cast<std::size_t>(C));
            std::vector<std::vector<Cx> > vals(static_cast<std::size_t>(C));
            for (int c = 0; c < C; ++c) ats[static_cast<std::size_t>(c)].push_back(-1), vals[static_cast<std::size_t>(c)].push_back(h2[static_cast<std::size_t>(c)]);
            std::size_t cell = 0;
            for (int s2 = 0; s2 < S; ++s2)
                for (int c = 0; c < C; ++c) {
                    const Cx y = Y[static_cast<std::size_t>(s2)][static_cast<std::size_t>(c)];
                    if (isPilot(s2, c, p.carriers)) {
                        ats[static_cast<std::size_t>(c)].push_back(s2);
                        vals[static_cast<std::size_t>(c)].push_back(y * static_cast<double>(pilotValue(s2, c)));
                        continue;
                    }
                    if (s2 < p.headerSymbols) continue;
                    const std::size_t b0 = cell * static_cast<std::size_t>(lv.bps);
                    ++cell;
                    bool all = b0 + static_cast<std::size_t>(lv.bps) <= L;
                    for (int b = 0; all && b < lv.bps; ++b) all = isK[b0 + static_cast<std::size_t>(b)] != 0;
                    if (!all) continue;
                    const Cx x = mapCell(&kb[b0], lv.bps);
                    if (std::norm(x) < 1e-6) continue;
                    ats[static_cast<std::size_t>(c)].push_back(s2);
                    vals[static_cast<std::size_t>(c)].push_back(y / x);
                }
            for (int c = 0; c < C; ++c) {
                std::vector<int>& at2 = ats[static_cast<std::size_t>(c)];
                std::vector<Cx>& val = vals[static_cast<std::size_t>(c)];
                if (val.size() >= 3) {
                    std::vector<Cx> sm(val);
                    for (std::size_t i = 1; i + 1 < val.size(); ++i) sm[i] = (val[i - 1] + 2.0 * val[i] + val[i + 1]) * 0.25;
                    val.swap(sm);
                }
                std::size_t k = 0;
                for (int s2 = 0; s2 < S; ++s2) {
                    while (k + 1 < at2.size() && at2[k + 1] <= s2) ++k;
                    Cx v;
                    if (k + 1 < at2.size() && at2[k + 1] != at2[k]) {
                        const double f = static_cast<double>(s2 - at2[k]) / (at2[k + 1] - at2[k]);
                        v = val[k] * (1 - f) + val[k + 1] * f;
                    } else {
                        v = val[k];
                    }
                    H2[static_cast<std::size_t>(s2)][static_cast<std::size_t>(c)] = v;
                }
            }
            denoise(H2, noise * 0.375);
            // the failed codewords again, from LLRs on the new channel
            std::vector<double> l2(L, 0.0);
            std::size_t a2 = 0;
            for (int s2 = p.headerSymbols; s2 < S; ++s2)
                for (int c = 0; c < C; ++c) {
                    if (isPilot(s2, c, p.carriers)) continue;
                    const Cx hc = H2[static_cast<std::size_t>(s2)][static_cast<std::size_t>(c)];
                    const double g = std::norm(hc) + 1e-30;
                    const Cx eq = Y[static_cast<std::size_t>(s2)][static_cast<std::size_t>(c)] * std::conj(hc) / g;
                    demapCell(eq, lv.bps, noise / g, llrCell);
                    for (int b = 0; b < lv.bps && a2 < L; ++b) l2[a2++] = llrCell[b];
                }
            for (std::size_t i = 0; i < L; ++i)
                if (scramble[i]) l2[i] = -l2[i];
            int gained = 0;
            for (int w = 0; w < h.codewords; ++w) {
                Codeword& cw = out.codewords[static_cast<std::size_t>(w)];
                if (cw.ok) continue;
                for (int i = 0; i < n; ++i) {
                    const std::size_t idx = static_cast<std::size_t>(w) * static_cast<std::size_t>(n) + static_cast<std::size_t>(i);
                    cwLlr[static_cast<std::size_t>(i)] = static_cast<float>(l2[(idx * step) % L]);
                }
                std::vector<std::uint8_t> info;
                Codeword again;
                code.decode(&cwLlr[0], static_cast<std::size_t>(n), info, 100, &again.iterations, &post[static_cast<std::size_t>(w)]);
                std::vector<std::uint8_t> bytes(static_cast<std::size_t>(K / 8), 0);
                for (int b = 0; b < K; ++b) bytes[static_cast<std::size_t>(b / 8)] = static_cast<std::uint8_t>(bytes[static_cast<std::size_t>(b / 8)] | (info[static_cast<std::size_t>(b)] << (7 - b % 8)));
                std::uint32_t crc = 0;
                for (int k = 0; k < 4; ++k) crc = (crc << 8) | bytes[bytes.size() - 4 + static_cast<std::size_t>(k)];
                const std::size_t len = (static_cast<std::size_t>(bytes[1]) << 8) | bytes[2];
                if (crc == crc32(&bytes[0], bytes.size() - 4) && len <= static_cast<std::size_t>(codewordCapacity(lv))) {
                    again.ok = true;
                    again.sequence = bytes[0];
                    again.data.assign(bytes.begin() + 3, bytes.begin() + 3 + static_cast<long>(len));
                    cw = again;
                    ++gained;
                } else {
                    cw.soft = cwLlr;  // (the better soft values, for IR-HARQ)
                }
            }
            if (!gained && sureLlr <= 0) break;
        }
    }
    out.snrDb = 0;
    {
        double pw = 0;
        int k = 0;
        for (int s = 0; s < S; ++s)
            for (int c = 0; c < C; ++c) pw += std::norm(H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)]), ++k;
        out.snrDb = 10 * std::log10(pw / k / (noise + 1e-30) * C / 50.0 + 1e-30);
    }
    return true;
}

std::vector<Burst> Demodulator::receive(const Audio& x) const {
    const Profile& p = impl_->prof;
    if (x.size() < static_cast<std::size_t>(4 * (p.fftSize + p.cpNormal))) return std::vector<Burst>();
    // (an SDR profile's real form: the IQ's real part at its rate, the band wholly above 0 Hz)
    const double guard = p.iq ? static_cast<double>(p.rate) / p.fftSize : 50;
    return receiveBaseband(analyticOf(x, p.lowHz() - guard, p.highHz() + guard, p.rate));
}

std::vector<Burst> Demodulator::receiveIQ(const IQ& x) const {
    const Profile& p = impl_->prof;
    std::vector<Cx> z(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) z[i] = Cx(x[i].real(), x[i].imag());
    const double guard = static_cast<double>(p.rate) / p.fftSize;
    return receiveBaseband(bandOf(z, p.rate, p.lowHz() - guard, p.highHz() + guard));
}

std::vector<Burst> Demodulator::receiveBaseband(const std::vector<Cx>& z0) const {
    const Profile& p = impl_->prof;
    const int N = p.fftSize, Lh = N / 2, cpN = p.cpNormal;
    std::vector<Burst> found;
    if (z0.size() < static_cast<std::size_t>(4 * (N + cpN))) return found;
    // Schmidl-Cox over the whole stretch: P(d) and R(d) by running sums
    const long n = static_cast<long>(z0.size()) - 2 * Lh;
    std::vector<double> metric(static_cast<std::size_t>(std::max(0L, n)), 0);
    std::vector<Cx> P(static_cast<std::size_t>(std::max(0L, n)));
    Cx acc(0, 0);
    double r = 0;
    for (int m = 0; m < Lh; ++m) {
        acc += std::conj(z0[static_cast<std::size_t>(m)]) * z0[static_cast<std::size_t>(m + Lh)];
        r += std::norm(z0[static_cast<std::size_t>(m + Lh)]);
    }
    for (long d = 0; d < n; ++d) {
        P[static_cast<std::size_t>(d)] = acc;
        metric[static_cast<std::size_t>(d)] = r > 0 ? std::norm(acc) / (r * r) : 0;
        if (d + 2 * Lh < static_cast<long>(z0.size())) {
            acc += std::conj(z0[static_cast<std::size_t>(d + Lh)]) * z0[static_cast<std::size_t>(d + 2 * Lh)] -
                   std::conj(z0[static_cast<std::size_t>(d)]) * z0[static_cast<std::size_t>(d + Lh)];
            r += std::norm(z0[static_cast<std::size_t>(d + 2 * Lh)]) - std::norm(z0[static_cast<std::size_t>(d + Lh)]);
        }
    }
    // energy gate: windows with less than 1/1000 of the strongest window's energy are not looked at (silence's
    // rounding dust would otherwise give a ratio near 1)
    double rmax = 0;
    {
        double rr = 0;
        for (int m = 0; m < Lh; ++m) rr += std::norm(z0[static_cast<std::size_t>(m + Lh)]);
        for (long k = 0; k < n; ++k) {
            rmax = std::max(rmax, rr);
            if (k + 2 * Lh < static_cast<long>(z0.size())) rr += std::norm(z0[static_cast<std::size_t>(k + 2 * Lh)]) - std::norm(z0[static_cast<std::size_t>(k + Lh)]);
        }
    }
    std::vector<double> energy(static_cast<std::size_t>(std::max(0L, n)), 0);
    {
        double rr = 0;
        for (int m = 0; m < Lh; ++m) rr += std::norm(z0[static_cast<std::size_t>(m + Lh)]);
        for (long k = 0; k < n; ++k) {
            energy[static_cast<std::size_t>(k)] = rr;
            if (k + 2 * Lh < static_cast<long>(z0.size())) rr += std::norm(z0[static_cast<std::size_t>(k + 2 * Lh)]) - std::norm(z0[static_cast<std::size_t>(k + Lh)]);
        }
    }
    long d = 0;
    while (d < n) {
        // 0.12: a burst at 0 dB in 2.5 kHz gives about 0.23 (the energy gate and P2's check keep noise out)
        if (metric[static_cast<std::size_t>(d)] < 0.12 || energy[static_cast<std::size_t>(d)] < rmax * 1e-3) {
            ++d;
            continue;
        }
        // the plateau's best point within the next cyclic prefix
        long best = d;
        for (long k = d; k < std::min(n, d + cpN + 64); ++k)
            if (metric[static_cast<std::size_t>(k)] > metric[static_cast<std::size_t>(best)]) best = k;
        const double offset = std::arg(P[static_cast<std::size_t>(best)]) * p.rate / (2 * kPi * Lh);
        // P2 by correlation around where it should be (P1 body starts between best and best + cp), the offset
        // removed from that stretch only (the whole audio only once P2 is found: noise gives many candidates)
        const long guess = best + cpN / 2 + N + cpN;
        const long segFrom = std::max(0L, guess - cpN - 64), segTo = std::min(static_cast<long>(z0.size()), guess + cpN + 64 + N);
        std::vector<Cx> seg(static_cast<std::size_t>(std::max(0L, segTo - segFrom)));
        for (long i = segFrom; i < segTo; ++i)
            seg[static_cast<std::size_t>(i - segFrom)] = z0[static_cast<std::size_t>(i)] * std::polar(1.0, -2 * kPi * offset * static_cast<double>(i) / p.rate);
        long p2 = -1;
        double top = 0, quality = 0;
        for (long k = guess - cpN - 64; k <= guess + cpN + 64; ++k) {
            if (k < segFrom || k + N > segTo) continue;
            Cx c(0, 0);
            double ez = 0, ep = 0;
            for (int m = 0; m < N; m += 2) {
                const Cx v = seg[static_cast<std::size_t>(k - segFrom + m)];
                c += std::conj(impl_->p2time[static_cast<std::size_t>(m)]) * v;
                ez += std::norm(v);
                ep += std::norm(impl_->p2time[static_cast<std::size_t>(m)]);
            }
            if (std::norm(c) > top) {
                top = std::norm(c);
                p2 = k;
                quality = ez > 0 && ep > 0 ? std::abs(c) / std::sqrt(ez * ep) : 0;
            }
        }
        // a burst only when P2 is really there: normalised correlation at least 0.45 (a burst at -2 dB gives
        // about 0.6, noise searched over a few hundred positions stays well under)
        if (p2 < 0 || quality < 0.45) {
            d = best + cpN;  // (the P2 search above covered every start near this one)
            continue;
        }
        Burst b;
        b.when = static_cast<double>(p2 - N - 2 * cpN) / p.rate;
        const bool again = !found.empty() && std::fabs(found.back().when - b.when) < 0.05;  // (the same burst found again)
        if (again && found.back().headerOk) {
            d = best + 1;
            continue;
        }
        std::vector<Cx> z(z0.size());
        for (std::size_t i = 0; i < z.size(); ++i) z[i] = z0[i] * std::polar(1.0, -2 * kPi * offset * static_cast<double>(i) / p.rate);
        long end = 0;
        impl_->decodeAt(z, p2, offset, b, end);
        // A narrow profile's single P2 symbol (few carriers) is passed by chance now and then: there only a
        // header whose CRC holds makes a burst.  A burst found again replaces one whose header failed.
        const bool keep = b.headerOk || p.carriers >= 24;
        if (again) {
            if (b.headerOk) found.back() = b;
        } else if (keep) {
            found.push_back(b);
        }
        d = std::max(best + N, b.headerOk ? end : best + N);
    }
    return found;
}

}  // namespace speedx

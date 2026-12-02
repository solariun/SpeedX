// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Floor.cpp
//  Layer:  SpeedX (the physical layer)
//
//  What this file does
//  -------------------
//  Floor.h: the floor levels' transmitter and receiver.
//    Transmit: preamble (the floor symbol times the level's signs), header
//    and data symbols (BPSK cells and the OFDM levels' pilots), each an
//    inverse FFT of the positive-frequency carriers, the real part sent,
//    a 5 ms cyclic prefix in front.
//    Receive: the band-limited analytic signal is correlated with the floor
//    symbol (one large FFT, nine frequency shifts 12.5 Hz apart); where the
//    Np correlations a symbol apart hold enough energy, they are added with
//    the level's signs, coherently, over eleven residual offsets 1.25 Hz
//    apart; a peak well above the noise (gain >= 30 and >= 4 x the energy)
//    is a burst: its timing, offset (refined by a parabola) and level.  The
//    channel: preamble and pilots averaged in time (a triangle of `window`
//    symbols each side), denoised in the delay domain on the even carriers,
//    interpolated on the odd ones; the noise from the preamble's
//    symbol-to-symbol differences.  BPSK LLRs 4 Re(y h*) / noise; the header
//    by soft Viterbi over its repetitions; the data's repetitions added, then
//    LDPC and the CRC-32.
// ============================================================================
#include "Floor.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>

#include "Common.h"
#include "Ldpc.h"
#include "Fft.h"

namespace speedx {

namespace {

using namespace detail;

// SpeedX's floor seeds (ours).
const std::uint32_t kFloorSeed = 0xF1005Du, kFloorScramble = 0x5F1C4Au, kFloorHeaderSeed = 0x5F1EADu;
const int kHeaderCoded = 2 * (kHeaderBits + kHeaderCrcBits + 6);  // 124
const int kCoarse = 4;            // coarse offsets -4..4 x 12.5 Hz
const double kCoarseStep = 12.5;  // Hz
const int kFine = 5;              // fine offsets -5..5 x 1.25 Hz
const double kFineStep = 1.25;    // Hz
const double kMinGain = 30, kMinShare = 4;
const double kMinCoherence = 0.35;  // (a real preamble: about 0.6 even at -15 dB; part of another burst: less)
const int kZ = 64;

int symbolLength() { return hf2750().fftSize + hf2750().cpNormal; }

std::vector<Cx> floorSymbol() {
    const Profile& p = hf2750();
    std::vector<Cx> c(static_cast<std::size_t>(p.carriers));
    std::uint32_t s = kFloorSeed;
    for (int i = 0; i < p.carriers; ++i) {
        const int q = static_cast<int>((xorshift(s) >> 9) & 3);
        c[static_cast<std::size_t>(i)] = std::polar(1.0, kPi / 4 + kPi / 2 * q);
    }
    return c;
}

// The level's preamble signs; a short burst's preamble has signs of its own.
std::vector<int> signsOf(const FloorLevel& l, bool isShort = false) {
    std::vector<int> s(static_cast<std::size_t>(l.preamble));
    std::uint32_t x = kFloorSeed ^ (0x9E3779B9u * static_cast<std::uint32_t>(l.number + 1 + (isShort ? 16 : 0)));
    for (int i = 0; i < 4; ++i) xorshift(x);
    for (int j = 0; j < l.preamble; ++j) s[static_cast<std::size_t>(j)] = (xorshift(x) >> 13) & 1 ? -1 : 1;
    return s;
}

int dataCellsOf(int s) {
    int n = 0;
    for (int c = 0; c < hf2750().carriers; ++c) n += !isPilot(s, c);
    return n;
}

// The header's repetitions: about twice the energy per bit the data gets.
int headerCells(const FloorLevel& l) {
    if (l.single) return 0;
    return kHeaderCoded * std::max(4, static_cast<int>(std::ceil(4.0 * l.repeat * l.den / (4.0 * l.num) / l.bps)));
}

// A short burst: the header's 40 bits, kShortBytes bytes and a CRC-16 over both, convolutionally coded
// (316 bits), repeated twice as often as the level's header would be.
const int kShortInfo = kHeaderBits + kShortBytes * 8 + 16;  // 152
const int kShortCoded = 2 * (kShortInfo + 6);                // 316
const std::uint32_t kFloorShortSeed = 0x5F150Cu;

int shortCells(const FloorLevel& l) {
    return kShortCoded * std::max(4, static_cast<int>(std::ceil(8.0 * l.repeat * l.den / (4.0 * l.num) / l.bps)));
}

// Symbols from s0 on whose data cells hold `cells`; `have` gets their cells.
int symbolsFor(long cells, int s0, long& have) {
    have = 0;
    int n = 0;
    for (int s = s0; have < cells; ++s, ++n) have += dataCellsOf(s);
    return n;
}

// Coded bits a codeword sends (its repetitions included), and the cells they need.
int bitsPerCodeword(const FloorLevel& l) {
    const LdpcCode code(kZ);
    return static_cast<int>(std::ceil(l.repeat * code.txBits(l.num, l.den)));
}

// Where the header's cells are: spread evenly over the cells of a one-codeword burst (`region` symbols), so
// that a fade cannot take the whole header; every other cell, and every cell after the region, is data.
struct Layout {
    int region;                         // symbols
    long headerCells, regionCells;
    std::vector<std::uint8_t> isHeader;  // per cell of the region (cells: non-pilot, counted from symbol 0)
    // Symbols for `codewords` codewords, and their data bits (L).
    int symbols(const FloorLevel& l, int codewords, long& L) const {
        const long need = headerCells + (static_cast<long>(codewords) * bitsPerCodeword(l) + l.bps - 1) / l.bps;
        long have = 0;
        int n = 0;
        while (have < need || n < region) have += dataCellsOf(n++);
        L = (have - headerCells) * l.bps;
        return n;
    }
};

Layout layoutOf(const FloorLevel& l) {
    Layout y;
    long hHave = 0, have1 = 0;
    const int hs = symbolsFor(headerCells(l), 0, hHave);
    y.headerCells = hHave;
    // (a one-codeword burst as if the header came first: its length)
    y.region = hs + symbolsFor((bitsPerCodeword(l) + l.bps - 1) / l.bps, hs, have1);
    y.regionCells = 0;
    for (int s = 0; s < y.region; ++s) y.regionCells += dataCellsOf(s);
    y.isHeader.assign(static_cast<std::size_t>(y.regionCells), 0);
    for (long i = 0; i < y.headerCells; ++i)
        y.isHeader[static_cast<std::size_t>(static_cast<long>((static_cast<double>(i) + 0.5) * y.regionCells / y.headerCells))] = 1;
    return y;
}

Cx cellOf(const std::uint8_t* b, int bps) {
    if (bps == 1) return Cx(b[0] ? -1 : 1, 0);
    const double a = std::sqrt(0.5);
    return Cx(b[0] ? -a : a, b[1] ? -a : a);
}

}  // namespace

const std::vector<FloorLevel>& floorLevels() {
    static const std::vector<FloorLevel> v = {
        {0, 1, 1, 4, 12.0, 40, 24, true, "F0 BPSK 1/48"},
        {1, 1, 1, 4, 6.0, 32, 24, true, "F1 BPSK 1/24"},
        {2, 1, 1, 4, 4.0, 24, 16, true, "F2 BPSK 1/16"},
        {3, 1, 1, 4, 1.5, 16, 8, false, "F3 BPSK 1/6"},
        {4, 2, 1, 4, 1.0, 16, 6, false, "F4 QPSK 1/4"},
    };
    return v;
}

const FloorLevel* floorLevelByNumber(int n) {
    for (std::size_t i = 0; i < floorLevels().size(); ++i)
        if (floorLevels()[i].number == n) return &floorLevels()[i];
    return 0;
}

int floorCodewordCapacity(const FloorLevel& l) { return kInfoCols * kZ / 8 - 7 - (l.single ? 4 : 0); }

// ---- transmit -------------------------------------------------------------------------------

double FloorModulator::duration(const FloorLevel& l, int codewords) {
    long L = 0;
    const int S = layoutOf(l).symbols(l, codewords, L);
    return static_cast<double>(l.preamble + S) * symbolLength() / hf2750().rate;
}

double FloorModulator::netRate(const FloorLevel& l, int codewords) {
    return codewords * floorCodewordCapacity(l) * 8.0 / duration(l, codewords);
}

bool FloorModulator::burst(const Header& hIn, const std::vector<Codeword>& cws, Audio& out, std::string& error, float amplitude) const {
    const Profile& p = hf2750();
    const FloorLevel* lv = floorLevelByNumber(hIn.level);
    if (!lv) {
        error = "no such floor level";
        return false;
    }
    if (cws.empty() || cws.size() > 63 || (lv->single && cws.size() != 1)) {
        error = lv->single ? "one codeword a burst at this level" : "1 to 63 codewords a burst";
        return false;
    }
    Header h = hIn;
    h.codewords = static_cast<int>(cws.size());
    const LdpcCode code(kZ);
    const int K = code.infoBits(), n = code.txBits(lv->num, lv->den), per = bitsPerCodeword(*lv);
    std::vector<std::vector<std::uint8_t> > tx(cws.size());
    for (std::size_t i = 0; i < cws.size(); ++i) {
        std::vector<std::uint8_t> info;
        Codeword cw = cws[i];
        if (lv->single) {  // the header's fields first: version 2, flags 4, (2 spare), source 12, destination 12
            const std::uint8_t pre[4] = {static_cast<std::uint8_t>(((h.version & 3) << 6) | ((h.flags & 15) << 2)),
                                         static_cast<std::uint8_t>((h.source >> 4) & 0xFF),
                                         static_cast<std::uint8_t>(((h.source & 15) << 4) | ((h.destination >> 8) & 15)),
                                         static_cast<std::uint8_t>(h.destination & 0xFF)};
            cw.data.insert(cw.data.begin(), pre, pre + 4);
        }
        if (static_cast<int>(cws[i].data.size()) > floorCodewordCapacity(*lv) || !packCodeword(cw, K, info)) {
            error = "a floor codeword carries at most " + std::to_string(floorCodewordCapacity(*lv)) + " bytes at this level";
            return false;
        }
        code.encode(&info[0], tx[i]);
    }
    // header cells (spread over the region), then the data's
    const Layout lay = layoutOf(*lv);
    const std::vector<std::uint8_t> hcoded = convEncode(headerBits(h));
    const std::vector<std::uint8_t> hscr = bitSequence(kFloorHeaderSeed, static_cast<std::size_t>(lay.headerCells));
    // data bits: codeword w's w * per .. (w + 1) * per - 1 are its coded bits t % n; interleaved and scrambled
    const long total = static_cast<long>(cws.size()) * per;
    long L = 0;
    const int S = lay.symbols(*lv, static_cast<int>(cws.size()), L);
    std::vector<std::uint8_t> bits(static_cast<std::size_t>(L));
    const std::vector<std::uint8_t> filler = bitSequence(kFloorScramble ^ 0xA5A5u, static_cast<std::size_t>(L));
    const std::size_t step = interleaveStep(static_cast<std::size_t>(L));
    for (long i = 0; i < L; ++i) {
        std::uint8_t b = filler[static_cast<std::size_t>(i)];
        if (i < total) {  // (from the codeword's offset in its mother codeword, read as a circle: IR-HARQ increments)
            const std::vector<std::uint8_t>& m = tx[static_cast<std::size_t>(i / per)];
            const std::size_t off = static_cast<std::size_t>(std::max(0, cws[static_cast<std::size_t>(i / per)].offset));
            b = m[(off + static_cast<std::size_t>((i % per) % n)) % m.size()];
        }
        bits[(static_cast<std::size_t>(i) * step) % static_cast<std::size_t>(L)] = b;
    }
    const std::vector<std::uint8_t> scr = bitSequence(kFloorScramble, static_cast<std::size_t>(L));
    for (long i = 0; i < L; ++i) bits[static_cast<std::size_t>(i)] ^= scr[static_cast<std::size_t>(i)];

    Fft fft(static_cast<std::size_t>(p.fftSize));
    std::vector<Cx> carriers(static_cast<std::size_t>(p.carriers)), time;
    std::vector<double> sig;
    auto emit = [&]() {
        time.assign(static_cast<std::size_t>(p.fftSize), Cx(0, 0));
        for (int c = 0; c < p.carriers; ++c) time[static_cast<std::size_t>(p.firstBin + c)] = carriers[static_cast<std::size_t>(c)];
        fft.transform(time, true);
        for (int i = p.fftSize - p.cpNormal; i < p.fftSize; ++i) sig.push_back(time[static_cast<std::size_t>(i)].real());
        for (int i = 0; i < p.fftSize; ++i) sig.push_back(time[static_cast<std::size_t>(i)].real());
    };
    const std::vector<Cx> base = floorSymbol();
    const std::vector<int> signs = signsOf(*lv);
    for (int j = 0; j < lv->preamble; ++j) {
        for (int c = 0; c < p.carriers; ++c) carriers[static_cast<std::size_t>(c)] = base[static_cast<std::size_t>(c)] * static_cast<double>(signs[static_cast<std::size_t>(j)]);
        emit();
    }
    long hAt = 0, dAt = 0, k = 0;
    for (int s = 0; s < S; ++s) {
        for (int c = 0; c < p.carriers; ++c) {
            if (isPilot(s, c)) {
                carriers[static_cast<std::size_t>(c)] = Cx(pilotValue(s, c), 0);
                continue;
            }
            if (k < lay.regionCells && lay.isHeader[static_cast<std::size_t>(k++)]) {
                const std::uint8_t b = static_cast<std::uint8_t>(hcoded[static_cast<std::size_t>(hAt % kHeaderCoded)] ^ hscr[static_cast<std::size_t>(hAt)]);
                carriers[static_cast<std::size_t>(c)] = Cx(b ? -1 : 1, 0);
                ++hAt;
            } else {
                carriers[static_cast<std::size_t>(c)] = cellOf(&bits[static_cast<std::size_t>(dAt)], lv->bps);
                dAt += lv->bps;
            }
            if (k >= lay.regionCells) ++k;
        }
        emit();
    }
    double peak = 0;
    for (std::size_t i = 0; i < sig.size(); ++i) peak = std::max(peak, std::fabs(sig[i]));
    out.resize(sig.size());
    for (std::size_t i = 0; i < sig.size(); ++i) out[i] = static_cast<float>(peak > 0 ? sig[i] / peak * amplitude : 0);
    return true;
}

double FloorModulator::shortDuration(const FloorLevel& l) {
    long have = 0;
    return static_cast<double>(l.preamble + symbolsFor(shortCells(l), 0, have)) * symbolLength() / hf2750().rate;
}

bool FloorModulator::shortBurst(const Header& h, const std::vector<std::uint8_t>& data, Audio& out, std::string& error, float amplitude) const {
    const Profile& p = hf2750();
    const FloorLevel* lv = floorLevelByNumber(h.level);
    if (!lv) {
        error = "no such floor level";
        return false;
    }
    if (data.size() != static_cast<std::size_t>(kShortBytes)) {
        error = "a short burst carries " + std::to_string(kShortBytes) + " bytes";
        return false;
    }
    Header hh = h;
    hh.codewords = 0;
    std::vector<std::uint8_t> bits = headerBits(hh);
    bits.resize(static_cast<std::size_t>(kHeaderBits));
    for (int i = 0; i < kShortBytes; ++i)
        for (int k = 7; k >= 0; --k) bits.push_back(static_cast<std::uint8_t>((data[static_cast<std::size_t>(i)] >> k) & 1));
    std::vector<std::uint8_t> bytes((bits.size() + 7) / 8, 0);
    for (std::size_t i = 0; i < bits.size(); ++i) bytes[i / 8] = static_cast<std::uint8_t>(bytes[i / 8] | (bits[i] << (7 - i % 8)));
    const std::uint16_t crc = crc16(&bytes[0], bytes.size());
    for (int k = 15; k >= 0; --k) bits.push_back(static_cast<std::uint8_t>((crc >> k) & 1));
    const std::vector<std::uint8_t> coded = convEncode(bits);
    long have = 0;
    const int S = symbolsFor(shortCells(*lv), 0, have);
    const std::vector<std::uint8_t> scr = bitSequence(kFloorShortSeed, static_cast<std::size_t>(have));
    Fft fft(static_cast<std::size_t>(p.fftSize));
    std::vector<Cx> carriers(static_cast<std::size_t>(p.carriers)), time;
    std::vector<double> sig;
    auto emit = [&]() {
        time.assign(static_cast<std::size_t>(p.fftSize), Cx(0, 0));
        for (int c = 0; c < p.carriers; ++c) time[static_cast<std::size_t>(p.firstBin + c)] = carriers[static_cast<std::size_t>(c)];
        fft.transform(time, true);
        for (int i = p.fftSize - p.cpNormal; i < p.fftSize; ++i) sig.push_back(time[static_cast<std::size_t>(i)].real());
        for (int i = 0; i < p.fftSize; ++i) sig.push_back(time[static_cast<std::size_t>(i)].real());
    };
    const std::vector<Cx> base = floorSymbol();
    const std::vector<int> signs = signsOf(*lv, true);
    for (int j = 0; j < lv->preamble; ++j) {
        for (int c = 0; c < p.carriers; ++c) carriers[static_cast<std::size_t>(c)] = base[static_cast<std::size_t>(c)] * static_cast<double>(signs[static_cast<std::size_t>(j)]);
        emit();
    }
    long at = 0;
    for (int s = 0; s < S; ++s) {
        for (int c = 0; c < p.carriers; ++c) {
            if (isPilot(s, c)) {
                carriers[static_cast<std::size_t>(c)] = Cx(pilotValue(s, c), 0);
            } else {
                const int b = coded[static_cast<std::size_t>(at % kShortCoded)] ^ scr[static_cast<std::size_t>(at)];
                carriers[static_cast<std::size_t>(c)] = Cx(b ? -1 : 1, 0);
                ++at;
            }
        }
        emit();
    }
    double peak = 0;
    for (std::size_t i = 0; i < sig.size(); ++i) peak = std::max(peak, std::fabs(sig[i]));
    out.resize(sig.size());
    for (std::size_t i = 0; i < sig.size(); ++i) out[i] = static_cast<float>(peak > 0 ? sig[i] / peak * amplitude : 0);
    return true;
}

// ---- receive --------------------------------------------------------------------------------

struct FloorDemodulator::Impl {
    Impl() : fft(static_cast<std::size_t>(hf2750().fftSize)), base(floorSymbol()) {
        const Profile& p = hf2750();
        // the floor symbol's body in time (analytic, unit carriers)
        std::vector<Cx> t(static_cast<std::size_t>(p.fftSize), Cx(0, 0));
        for (int c = 0; c < p.carriers; ++c) t[static_cast<std::size_t>(p.firstBin + c)] = base[static_cast<std::size_t>(c)];
        fft.transform(t, true);
        body = t;
    }

    // Carriers of the symbol whose body starts at `start` (window `backoff` early), offset removed.
    void carriersAt(const std::vector<Cx>& z, long start, double offset, std::vector<Cx>& out) const {
        const Profile& p = hf2750();
        const int bo = p.cpNormal / 2;
        std::vector<Cx> buf(static_cast<std::size_t>(p.fftSize), Cx(0, 0));
        for (int i = 0; i < p.fftSize; ++i) {
            const long k = start - bo + i;
            if (k >= 0 && k < static_cast<long>(z.size()))
                buf[static_cast<std::size_t>(i)] = z[static_cast<std::size_t>(k)] * std::polar(1.0, -2 * kPi * offset * static_cast<double>(k) / p.rate);
        }
        fft.transform(buf, false);
        out.resize(static_cast<std::size_t>(p.carriers));
        for (int c = 0; c < p.carriers; ++c) {
            const int bin = p.firstBin + c;
            out[static_cast<std::size_t>(c)] = buf[static_cast<std::size_t>(bin)] * std::polar(1.0 / p.fftSize, 2 * kPi * bin * bo / p.fftSize);
        }
    }

    // The channel for symbols 0..S-1 (Y: their carriers) from the preamble's observations (pre[j][c], symbol
    // j - Np) and the pilots: averaged in time, denoised in the delay domain, interpolated in frequency.
    void channel(const std::vector<std::vector<Cx> >& Y, const std::vector<std::vector<Cx> >& pre, int window, double noise,
                 std::vector<std::vector<Cx> >& H) const {
        const Profile& p = hf2750();
        const int C = p.carriers, S = static_cast<int>(Y.size()), Np = static_cast<int>(pre.size());
        H.assign(static_cast<std::size_t>(S), std::vector<Cx>(static_cast<std::size_t>(C), Cx(0, 0)));
        std::vector<std::uint8_t> known(static_cast<std::size_t>(C), 0);
        double gainSum = 0;
        int gainN = 0;
        for (int c = 0; c < C; ++c) {
            if (!(c % 2 == 0 || c == C - 1)) continue;
            known[static_cast<std::size_t>(c)] = 1;
            std::vector<int> at;
            std::vector<Cx> val;
            for (int j = 0; j < Np; ++j) at.push_back(j - Np), val.push_back(pre[static_cast<std::size_t>(j)][static_cast<std::size_t>(c)]);
            for (int s = 0; s < S; ++s)
                if (isPilot(s, c)) at.push_back(s), val.push_back(Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] * static_cast<double>(pilotValue(s, c)));
            std::size_t lo = 0;
            for (int s = 0; s < S; ++s) {
                while (lo < at.size() && at[lo] < s - window) ++lo;
                Cx acc(0, 0);
                double w = 0, w2 = 0;
                for (std::size_t i = lo; i < at.size() && at[i] <= s + window; ++i) {
                    const double wi = window + 1 - std::abs(at[i] - s);
                    acc += val[i] * wi;
                    w += wi;
                    w2 += wi * wi;
                }
                if (w <= 0) {  // (nothing near: the nearest)
                    std::size_t best = 0;
                    for (std::size_t i = 1; i < at.size(); ++i)
                        if (std::abs(at[i] - s) < std::abs(at[best] - s)) best = i;
                    acc = val[best];
                    w = w2 = 1;
                }
                H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = acc / w;
                gainSum += w2 / (w * w);
                ++gainN;
            }
        }
        {
            std::vector<std::vector<Cx> > snaps(static_cast<std::size_t>(S));
            for (int s = 0; s < S; ++s)
                for (int c = 0; c < C; c += 2) snaps[static_cast<std::size_t>(s)].push_back(H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)]);
            denoise(snaps, noise * (gainN ? gainSum / gainN : 1));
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
    }

    // The channel again with every cell an observation: X[s][c] the (soft) symbol sent there (0: unknown).
    // Per carrier, Y X* and |X|^2 summed over a triangle in time (the preamble included), divided; then
    // denoised in the delay domain over all carriers.
    void channelAll(const std::vector<std::vector<Cx> >& Y, const std::vector<std::vector<Cx> >& X, const std::vector<std::vector<Cx> >& pre,
                    int window, double noise, std::vector<std::vector<Cx> >& H) const {
        const int C = hf2750().carriers, S = static_cast<int>(Y.size()), Np = static_cast<int>(pre.size());
        H.assign(static_cast<std::size_t>(S), std::vector<Cx>(static_cast<std::size_t>(C), Cx(0, 0)));
        double gainSum = 0;
        long gainN = 0;
        std::vector<Cx> num(static_cast<std::size_t>(S + Np));
        std::vector<double> den(static_cast<std::size_t>(S + Np));
        for (int c = 0; c < C; ++c) {
            for (int j = 0; j < Np; ++j) num[static_cast<std::size_t>(j)] = pre[static_cast<std::size_t>(j)][static_cast<std::size_t>(c)], den[static_cast<std::size_t>(j)] = 1;
            for (int s = 0; s < S; ++s) {
                const Cx x = X[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)];
                num[static_cast<std::size_t>(Np + s)] = Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] * std::conj(x);
                den[static_cast<std::size_t>(Np + s)] = std::norm(x);
            }
            for (int s = 0; s < S; ++s) {
                Cx a(0, 0);
                double d = 0, d2 = 0;
                for (int t = std::max(0, Np + s - window); t <= std::min(Np + S - 1, Np + s + window); ++t) {
                    const double w = window + 1 - std::abs(t - (Np + s));
                    a += num[static_cast<std::size_t>(t)] * w;
                    d += den[static_cast<std::size_t>(t)] * w;
                    d2 += den[static_cast<std::size_t>(t)] * w * w;
                }
                H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = d > 1e-9 ? a / d : Cx(0, 0);
                if (d > 1e-9) gainSum += d2 / (d * d), ++gainN;
            }
        }
        denoise(H, noise * (gainN ? gainSum / gainN : 1));
    }

    // A short burst after its preamble: its block's repetitions added, Viterbi, CRC-16; if that fails, the
    // decoded block re-encoded as pilots, the channel again (twice at most).
    bool decodeShort(const std::vector<Cx>& z, long tau, double offset, const FloorLevel& lv, const std::vector<std::vector<Cx> >& pre, double noise,
                     double power, Burst& out, long& end) const {
        const Profile& p = hf2750();
        const int C = p.carriers, T = symbolLength();
        long have = 0;
        const int S = symbolsFor(shortCells(lv), 0, have);
        const long first = tau + static_cast<long>(lv.preamble) * T;
        end = first + static_cast<long>(S) * T;
        out.snrDb = 10 * std::log10(std::max(power - noise, power * 1e-6) / noise * C / 50.0);
        if (end - p.cpNormal > static_cast<long>(z.size())) return false;
        std::vector<std::vector<Cx> > Y(static_cast<std::size_t>(S)), H;
        for (int s = 0; s < S; ++s) carriersAt(z, first + static_cast<long>(s) * T, offset, Y[static_cast<std::size_t>(s)]);
        channel(Y, pre, lv.window, noise, H);
        const std::vector<std::uint8_t> scr = bitSequence(kFloorShortSeed, static_cast<std::size_t>(have));
        auto attempt = [&]() {
            std::vector<double> l(static_cast<std::size_t>(kShortCoded), 0.0);
            long at = 0;
            for (int s = 0; s < S; ++s)
                for (int c = 0; c < C; ++c) {
                    if (isPilot(s, c)) continue;
                    const double v = 4 * (Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] * std::conj(H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)])).real() / noise;
                    l[static_cast<std::size_t>(at % kShortCoded)] += scr[static_cast<std::size_t>(at)] ? -v : v;
                    ++at;
                }
            return viterbi(l, static_cast<std::size_t>(kShortInfo));
        };
        auto check = [&](const std::vector<std::uint8_t>& b) {
            std::vector<std::uint8_t> bytes(static_cast<std::size_t>((kShortInfo - 16) / 8), 0);
            for (int i = 0; i < kShortInfo - 16; ++i) bytes[static_cast<std::size_t>(i / 8)] = static_cast<std::uint8_t>(bytes[static_cast<std::size_t>(i / 8)] | (b[static_cast<std::size_t>(i)] << (7 - i % 8)));
            unsigned c = 0;
            for (int i = 0; i < 16; ++i) c = (c << 1) | b[static_cast<std::size_t>(kShortInfo - 16 + i)];
            if (c != crc16(&bytes[0], bytes.size())) return false;
            Header h;
            std::vector<std::uint8_t> hb(b.begin(), b.begin() + kHeaderBits);
            const std::uint16_t hc = crc16(&bytes[0], 5);
            for (int k = 15; k >= 0; --k) hb.push_back(static_cast<std::uint8_t>((hc >> k) & 1));
            if (!headerFromBits(hb, h) || h.version != 0 || h.level != lv.number || h.codewords != 0) return false;
            out.header = h;
            out.shortData.assign(bytes.begin() + 5, bytes.end());
            return true;
        };
        std::vector<std::uint8_t> b = attempt();
        bool ok = check(b);
        for (int pass = 0; !ok && pass < 2; ++pass) {
            const std::vector<std::uint8_t> coded = convEncode(b);
            std::vector<std::vector<Cx> > X(static_cast<std::size_t>(S), std::vector<Cx>(static_cast<std::size_t>(C), Cx(0, 0)));
            long at = 0;
            for (int s = 0; s < S; ++s)
                for (int c = 0; c < C; ++c) {
                    if (isPilot(s, c)) {
                        X[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = Cx(pilotValue(s, c), 0);
                        continue;
                    }
                    const int bit = coded[static_cast<std::size_t>(at % kShortCoded)] ^ scr[static_cast<std::size_t>(at)];
                    X[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = Cx(bit ? -1 : 1, 0);
                    ++at;
                }
            channelAll(Y, X, pre, lv.window, noise, H);
            b = attempt();
            ok = check(b);
        }
        out.headerOk = out.shortOk = ok;
        return ok;
    }

    // Decode the burst whose first preamble body starts at tau.  false when its header is lost.
    bool decodeAt(const std::vector<Cx>& z, long tau, double offset, const FloorLevel& lv, bool isShort, Burst& out, long& end) const {
        const Profile& p = hf2750();
        const int C = p.carriers, T = symbolLength(), Np = lv.preamble;
        const std::vector<int> signs = signsOf(lv, isShort);
        out.when = static_cast<double>(tau - p.cpNormal) / p.rate;
        out.offsetHz = offset;
        // preamble: observations of the channel, and the noise from their symbol-to-symbol differences
        std::vector<std::vector<Cx> > pre(static_cast<std::size_t>(Np));
        std::vector<Cx> y;
        double diff = 0, power = 0;
        for (int j = 0; j < Np; ++j) {
            carriersAt(z, tau + static_cast<long>(j) * T, offset, y);
            pre[static_cast<std::size_t>(j)].resize(static_cast<std::size_t>(C));
            for (int c = 0; c < C; ++c) {
                const Cx o = y[static_cast<std::size_t>(c)] / base[static_cast<std::size_t>(c)] * static_cast<double>(signs[static_cast<std::size_t>(j)]);
                pre[static_cast<std::size_t>(j)][static_cast<std::size_t>(c)] = o;
                if (j) diff += std::norm(o - pre[static_cast<std::size_t>(j - 1)][static_cast<std::size_t>(c)]);
                power += std::norm(o);
            }
        }
        double noise = diff / (2.0 * C * (Np - 1));
        power = power / (static_cast<double>(C) * Np);
        noise = std::max(noise, power * 1e-6);
        if (isShort) return decodeShort(z, tau, offset, lv, pre, noise, power, out, end);
        // header: its cells spread over the region
        const Layout lay = layoutOf(lv);
        const long first = tau + static_cast<long>(Np) * T;
        if (first + static_cast<long>(lay.region) * T - p.cpNormal > static_cast<long>(z.size())) return false;  // (cut off)
        std::vector<std::vector<Cx> > Y(static_cast<std::size_t>(lay.region)), H;
        for (int s = 0; s < lay.region; ++s) carriersAt(z, first + static_cast<long>(s) * T, offset, Y[static_cast<std::size_t>(s)]);
        const int window = lv.window;
        channel(Y, pre, window, noise, H);
        const std::vector<std::uint8_t> hscr = bitSequence(kFloorHeaderSeed, static_cast<std::size_t>(lay.headerCells));
        long k = 0;
        Header h;
        if (lv.single) {  // (the fields come with the codeword)
            h.level = lv.number;
            h.codewords = 1;
            out.headerOk = true;
        } else {
            auto headerTry = [&]() {
                std::vector<double> hl(static_cast<std::size_t>(kHeaderCoded), 0.0);
                long hAt = 0, kk = 0;
                for (int s = 0; s < lay.region; ++s)
                    for (int c = 0; c < C; ++c) {
                        if (isPilot(s, c)) continue;
                        if (!lay.isHeader[static_cast<std::size_t>(kk++)]) continue;
                        const double l = 4 * (Y[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] * std::conj(H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)])).real() / noise;
                        hl[static_cast<std::size_t>(hAt % kHeaderCoded)] += hscr[static_cast<std::size_t>(hAt)] ? -l : l;
                        ++hAt;
                    }
                return viterbi(hl, static_cast<std::size_t>(kHeaderBits + kHeaderCrcBits));
            };
            std::vector<std::uint8_t> hb = headerTry();
            out.headerOk = headerFromBits(hb, h);
            // not yet: the decoded header's cells (most of them right) as pilots too, the channel again, once more
            for (int pass = 0; !out.headerOk && pass < 2; ++pass) {
                const std::vector<std::uint8_t> hc = convEncode(hb);
                std::vector<std::vector<Cx> > X(static_cast<std::size_t>(lay.region), std::vector<Cx>(static_cast<std::size_t>(C), Cx(0, 0)));
                long hAt = 0, kk = 0;
                for (int s = 0; s < lay.region; ++s)
                    for (int c = 0; c < C; ++c) {
                        if (isPilot(s, c)) {
                            X[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = Cx(pilotValue(s, c), 0);
                            continue;
                        }
                        if (!lay.isHeader[static_cast<std::size_t>(kk++)]) continue;
                        const int bit = hc[static_cast<std::size_t>(hAt % kHeaderCoded)] ^ hscr[static_cast<std::size_t>(hAt)];
                        X[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = Cx(bit ? -1 : 1, 0);
                        ++hAt;
                    }
                channelAll(Y, X, pre, window, noise, H);
                hb = headerTry();
                out.headerOk = headerFromBits(hb, h);
            }
            out.headerOk = out.headerOk && h.version == 0 && h.level == lv.number && h.codewords >= 1;
        }
        end = first + static_cast<long>(lay.region) * T;
        out.snrDb = 10 * std::log10(std::max(power - noise, power * 1e-6) / noise * C / 50.0);
        if (!out.headerOk) return false;
        out.header = h;
        // data
        const LdpcCode code(kZ);
        const int n = code.txBits(lv.num, lv.den), per = bitsPerCodeword(lv), K = code.infoBits();
        long L = 0;
        const int S = lay.symbols(lv, h.codewords, L);
        end = first + static_cast<long>(S) * T;
        if (end - p.cpNormal > static_cast<long>(z.size())) return false;  // (cut off)
        Y.resize(static_cast<std::size_t>(S));
        for (int s = lay.region; s < S; ++s) carriersAt(z, first + static_cast<long>(s) * T, offset, Y[static_cast<std::size_t>(s)]);
        if (S > lay.region) channel(Y, pre, window, noise, H);
        // where each data bit sits: cell (s, c) and axis; header and pilot cells' known symbols
        std::vector<int> bitCell(static_cast<std::size_t>(L));
        std::vector<std::uint8_t> bitAxis(static_cast<std::size_t>(L));
        std::vector<std::vector<Cx> > known(static_cast<std::size_t>(S), std::vector<Cx>(static_cast<std::size_t>(C), Cx(0, 0)));
        {
            const std::vector<std::uint8_t> hcoded = convEncode(headerBits(h));
            long at = 0, hk = 0;
            k = 0;
            for (int s = 0; s < S; ++s)
                for (int c = 0; c < C; ++c) {
                    if (isPilot(s, c)) {
                        known[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = Cx(pilotValue(s, c), 0);
                        continue;
                    }
                    if (k < lay.regionCells && lay.isHeader[static_cast<std::size_t>(k++)]) {
                        const int bit = hcoded[static_cast<std::size_t>(hk % kHeaderCoded)] ^ hscr[static_cast<std::size_t>(hk)];
                        known[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)] = Cx(bit ? -1 : 1, 0);
                        ++hk;
                        continue;
                    }
                    if (k >= lay.regionCells) ++k;
                    for (int b = 0; b < lv.bps; ++b, ++at) {
                        bitCell[static_cast<std::size_t>(at)] = s * C + c;
                        bitAxis[static_cast<std::size_t>(at)] = static_cast<std::uint8_t>(b);
                    }
                }
        }
        const std::vector<std::uint8_t> scr = bitSequence(kFloorScramble, static_cast<std::size_t>(L));
        const std::vector<std::uint8_t> filler = bitSequence(kFloorScramble ^ 0xA5A5u, static_cast<std::size_t>(L));
        const std::size_t step = interleaveStep(static_cast<std::size_t>(L));
        const long total = static_cast<long>(h.codewords) * per;
        const double axisGain = lv.bps == 1 ? 1.0 : std::sqrt(0.5);
        std::vector<double> llr(static_cast<std::size_t>(L));
        auto llrs = [&]() {
            for (long i = 0; i < L; ++i) {
                const int cell = bitCell[static_cast<std::size_t>(i)];
                const Cx m = Y[static_cast<std::size_t>(cell / C)][static_cast<std::size_t>(cell % C)] *
                             std::conj(H[static_cast<std::size_t>(cell / C)][static_cast<std::size_t>(cell % C)]) * (4.0 / noise);
                llr[static_cast<std::size_t>(i)] = (bitAxis[static_cast<std::size_t>(i)] ? m.imag() : m.real()) * axisGain;
            }
        };
        out.codewords.assign(static_cast<std::size_t>(h.codewords), Codeword());
        std::vector<std::vector<float> > post(static_cast<std::size_t>(h.codewords));
        std::vector<float> cw(static_cast<std::size_t>(n));
        auto decodeAll = [&]() {
            int failed = 0;
            for (int w = 0; w < h.codewords; ++w) {
                if (out.codewords[static_cast<std::size_t>(w)].ok) continue;
                std::fill(cw.begin(), cw.end(), 0.0f);
                for (int t = 0; t < per; ++t) {
                    const std::size_t i = static_cast<std::size_t>(w) * static_cast<std::size_t>(per) + static_cast<std::size_t>(t);
                    const std::size_t ph = (i * step) % static_cast<std::size_t>(L);
                    const double l = scr[ph] ? -llr[ph] : llr[ph];
                    cw[static_cast<std::size_t>(t % n)] += static_cast<float>(l);
                }
                if (h.flags & kIncrement) {  // (an increment: soft values only, for the link)
                    out.codewords[static_cast<std::size_t>(w)].soft = cw;
                    continue;
                }
                std::vector<std::uint8_t> info;
                int iterations = 0;
                code.decode(&cw[0], static_cast<std::size_t>(n), info, 100, &iterations, &post[static_cast<std::size_t>(w)]);
                Codeword got = unpackCodeword(info, K);
                got.iterations = iterations;
                if (!got.ok) got.soft = cw;
                if (got.ok) {  // (exact from now on)
                    std::vector<std::uint8_t> bits;
                    code.encode(&info[0], bits);
                    for (int t = 0; t < n; ++t) post[static_cast<std::size_t>(w)][static_cast<std::size_t>(t)] = bits[static_cast<std::size_t>(t)] ? -40.0f : 40.0f;
                }
                failed += !got.ok;
                out.codewords[static_cast<std::size_t>(w)] = got;
            }
            return failed;
        };
        llrs();
        // then, while a codeword fails: every cell a (soft) pilot, from the codewords' posteriors; the channel again
        for (int pass = 0; decodeAll() > 0 && pass < 2; ++pass) {
            std::vector<std::vector<Cx> > X(known);
            for (long i = 0; i < L; ++i) {
                double lb;
                if (i < total) {
                    const std::vector<float>& pw = post[static_cast<std::size_t>(i / per)];
                    lb = pw.empty() ? 0 : pw[static_cast<std::size_t>((i % per) % n)];
                } else {
                    lb = filler[static_cast<std::size_t>(i)] ? -40 : 40;
                }
                const std::size_t ph = (static_cast<std::size_t>(i) * step) % static_cast<std::size_t>(L);
                if (scr[ph]) lb = -lb;
                const double soft = std::tanh(std::max(-20.0, std::min(20.0, lb)) / 2) * axisGain;
                const int cell = bitCell[ph];
                Cx& x = X[static_cast<std::size_t>(cell / C)][static_cast<std::size_t>(cell % C)];
                x += bitAxis[ph] ? Cx(0, soft) : Cx(soft, 0);
            }
            channelAll(Y, X, pre, window, noise, H);
            llrs();
        }
        double hp = 0;
        for (int s = 0; s < S; ++s)
            for (int c = 0; c < C; ++c) hp += std::norm(H[static_cast<std::size_t>(s)][static_cast<std::size_t>(c)]);
        out.snrDb = 10 * std::log10(hp / (static_cast<double>(S) * C) / noise * C / 50.0 + 1e-30);
        if (lv.single) {
            Codeword& cw = out.codewords[0];
            if (!cw.ok || cw.data.size() < 4) {
                out.headerOk = false;
                out.codewords.clear();
                return false;
            }
            const std::uint8_t* d = &cw.data[0];
            h.version = d[0] >> 6;
            h.flags = (d[0] >> 2) & 15;
            h.source = (static_cast<unsigned>(d[1]) << 4) | (d[2] >> 4);
            h.destination = (static_cast<unsigned>(d[2] & 15) << 8) | d[3];
            cw.data.erase(cw.data.begin(), cw.data.begin() + 4);
            out.header = h;
        }
        return true;
    }

    Fft fft;
    std::vector<Cx> base, body;
};

FloorDemodulator::FloorDemodulator() : impl_(new Impl()) {}
FloorDemodulator::~FloorDemodulator() {}

std::vector<Burst> FloorDemodulator::receive(const Audio& x, double startSeconds) const {
    return run(x, 0, 0, static_cast<long>(startSeconds * hf2750().rate));
}

std::vector<FloorDetection> FloorDemodulator::detect(const Audio& x, double newSeconds) const {
    std::vector<FloorDetection> d;
    run(x, &d, static_cast<long>(newSeconds * hf2750().rate));
    return d;
}

std::vector<Burst> FloorDemodulator::run(const Audio& x, std::vector<FloorDetection>* only, long newSamples, long startSamples) const {
    const Profile& p = hf2750();
    const int N = p.fftSize, T = symbolLength();
    std::vector<Burst> found;
    const std::vector<FloorLevel>& levels = floorLevels();
    int maxNp = 0;
    for (std::size_t i = 0; i < levels.size(); ++i) maxNp = std::max(maxNp, levels[i].preamble);
    if (x.size() < static_cast<std::size_t>(4 * T)) return found;
    const std::vector<Cx> z = analyticOf(x);
    // the preamble search covers the whole stretch, or (startSamples) only preambles starting that early
    const long len = startSamples > 0 ? std::min(static_cast<long>(z.size()), startSamples + static_cast<long>(maxNp) * T + N) : static_cast<long>(z.size());
    std::size_t Lb = 1;
    while (Lb < static_cast<std::size_t>(len) + static_cast<std::size_t>(N)) Lb <<= 1;
    Fft big(Lb);
    std::vector<Cx> Z(Lb, Cx(0, 0)), B(Lb, Cx(0, 0));
    std::copy(z.begin(), z.begin() + len, Z.begin());
    std::copy(impl_->body.begin(), impl_->body.end(), B.begin());
    big.transform(Z, false);
    big.transform(B, false);

    struct Cand {
        long tau;
        double offset, gain;
        int level;
        bool isShort;
        double coherence;  // |S|^2 / (Np x the energy): 1 when every symbol of the preamble fits
    };
    std::vector<Cand> cands;
    std::vector<Cx> c(Lb);
    std::vector<double> e2(static_cast<std::size_t>(len));
    for (int k = -kCoarse; k <= kCoarse; ++k) {
        const double fk = k * kCoarseStep;
        const long shift = static_cast<long>(std::floor(fk * static_cast<double>(Lb) / p.rate + 0.5));
        for (std::size_t m = 0; m < Lb; ++m) {
            const std::size_t from = static_cast<std::size_t>((static_cast<long>(m) + shift + static_cast<long>(Lb)) % static_cast<long>(Lb));
            c[m] = Z[from] * std::conj(B[m]);
        }
        big.transform(c, true);
        // c[tau]: the correlation of the stretch, mixed down by fk, with the floor symbol's body at tau
        double top = 0;
        for (long t = 0; t < len; ++t) e2[static_cast<std::size_t>(t)] = std::norm(c[static_cast<std::size_t>(t)]), top = std::max(top, e2[static_cast<std::size_t>(t)]);
        if (top <= 0) continue;
        // the noise: the median correlation power (exponential: median = ln 2 x mean), silence left out
        std::vector<double> v;
        v.reserve(static_cast<std::size_t>(len));
        for (long t = 0; t < len; ++t)
            if (e2[static_cast<std::size_t>(t)] > top * 1e-12) v.push_back(e2[static_cast<std::size_t>(t)]);
        if (v.empty()) continue;
        std::nth_element(v.begin(), v.begin() + static_cast<long>(v.size() / 2), v.end());
        const double sigma2 = std::max(v[v.size() / 2] / std::log(2.0), top * 1e-9);
        // the energy of every preamble-long comb (t, t + T, ... t + (Np - 1) T), by a running sum per Np
        std::map<int, std::vector<double> > comb;
        for (std::size_t li = 0; li < levels.size(); ++li) {
            const int Np = levels[li].preamble;
            if (comb.count(Np)) continue;
            std::vector<double>& E = comb[Np];
            E.assign(static_cast<std::size_t>(len), 0.0);
            for (long t = len - 1; t >= 0; --t) {
                double v = e2[static_cast<std::size_t>(t)];
                if (t + T < len) v += E[static_cast<std::size_t>(t + T)];
                if (t + static_cast<long>(Np) * T < len) v -= e2[static_cast<std::size_t>(t + static_cast<long>(Np) * T)];
                E[static_cast<std::size_t>(t)] = v;
            }
        }
        for (std::size_t li = 0; li < 2 * levels.size(); ++li) {
            const FloorLevel& lv = levels[li % levels.size()];
            const bool isShort = li >= levels.size();
            const int Np = lv.preamble;
            const std::vector<int> signs = signsOf(lv, isShort);
            const std::vector<double>& comb_ = comb[Np];
            // only preambles that end in the newest part (newSamples; 0: anywhere)
            long t0 = 0;
            if (newSamples > 0) t0 = std::max(0L, len - static_cast<long>(Np) * T - newSamples);
            const long tEnd = startSamples > 0 ? std::min(len, startSamples) : len;
            for (long t = t0; t < tEnd && t + static_cast<long>(Np - 1) * T < len; t += 2) {
                const double E = comb_[static_cast<std::size_t>(t)];
                if (E < 1.5 * Np * sigma2) continue;
                double best = 0, bestF = 0;
                for (int f = -kFine; f <= kFine; ++f) {
                    const Cx turn = std::polar(1.0, -2 * kPi * f * kFineStep * T / p.rate);
                    Cx rot(1, 0), S(0, 0);
                    for (int j = 0; j < Np; ++j) {
                        S += c[static_cast<std::size_t>(t + static_cast<long>(j) * T)] * rot * static_cast<double>(signs[static_cast<std::size_t>(j)]);
                        rot *= turn;
                    }
                    const double g = std::norm(S);
                    if (g > best) best = g, bestF = f * kFineStep;
                }
                const double gain = best / (Np * sigma2);
                if (gain >= kMinGain && best / E >= kMinShare && best / (E * Np) >= kMinCoherence) {
                    Cand cd = {t, fk + bestF, gain, static_cast<int>(li % levels.size()), isShort, best / (E * Np)};
                    cands.push_back(cd);
                }
            }
        }
    }
    // two steps: (1) each hypothesis' (level, data or short) peaks by gain - the exact timing and offset;
    // (2) among those peaks the best-fitting preamble first (by coherence, not gain: a longer preamble only
    // partly there - another level's burst - can gather more energy than the right one); each one silences
    // every other within a preamble of it
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.gain > b.gain; });
    std::vector<Cand> peaks;
    for (std::size_t i = 0; i < cands.size(); ++i) {
        bool near = false;
        const long span = static_cast<long>(levels[static_cast<std::size_t>(cands[i].level)].preamble) * T;
        for (std::size_t j = 0; j < peaks.size() && !near; ++j)
            near = peaks[j].level == cands[i].level && peaks[j].isShort == cands[i].isShort && std::labs(peaks[j].tau - cands[i].tau) < span;
        if (!near) peaks.push_back(cands[i]);
    }
    std::sort(peaks.begin(), peaks.end(), [](const Cand& a, const Cand& b) { return a.coherence > b.coherence; });
    std::vector<Cand> chosen;
    for (std::size_t i = 0; i < peaks.size(); ++i) {
        bool near = false;
        for (std::size_t j = 0; j < chosen.size() && !near; ++j) near = std::labs(chosen[j].tau - peaks[i].tau) < static_cast<long>(maxNp) * T;
        if (!near) chosen.push_back(peaks[i]);
    }
    std::sort(chosen.begin(), chosen.end(), [](const Cand& a, const Cand& b) { return a.tau < b.tau; });
    if (only) {
        for (std::size_t i = 0; i < chosen.size(); ++i) {
            FloorDetection d;
            d.when = static_cast<double>(chosen[i].tau - p.cpNormal) / p.rate;
            d.level = levels[static_cast<std::size_t>(chosen[i].level)].number;
            d.isShort = chosen[i].isShort;
            d.offsetHz = chosen[i].offset;
            d.gain = chosen[i].gain;
            only->push_back(d);
        }
        return found;
    }
    long busyUntil = -1;
    for (std::size_t i = 0; i < chosen.size(); ++i) {
        if (chosen[i].tau < busyUntil) continue;
        const FloorLevel& lv = levels[static_cast<std::size_t>(chosen[i].level)];
        const int Np = lv.preamble;
        const std::vector<int> signs = signsOf(lv, chosen[i].isShort);
        // refine: timing to the sample, the offset by a parabola through the coherent gain at +-0.5 Hz
        auto gainAt = [&](long tau, double off) {
            std::vector<Cx> y;
            Cx S(0, 0);
            for (int j = 0; j < Np; ++j) {
                const long at = tau + static_cast<long>(j) * T;
                Cx acc(0, 0);
                for (int m = 0; m < N; ++m) {
                    const long k = at + m;
                    if (k < 0 || k >= len) continue;
                    acc += z[static_cast<std::size_t>(k)] * std::conj(impl_->body[static_cast<std::size_t>(m)]) *
                           std::polar(1.0, -2 * kPi * off * static_cast<double>(k) / p.rate);
                }
                S += acc * static_cast<double>(signs[static_cast<std::size_t>(j)]);
            }
            return std::norm(S);
        };
        long tau = chosen[i].tau;
        double off = chosen[i].offset;
        {
            double best = gainAt(tau, off);
            long bt = tau;
            for (long d = -2; d <= 2; ++d) {
                if (!d) continue;
                const double g = gainAt(tau + d, off);
                if (g > best) best = g, bt = tau + d;
            }
            tau = bt;
            const double h = 0.5, gm = gainAt(tau, off - h), gp = gainAt(tau, off + h), den = gm - 2 * best + gp;
            if (den < 0) off += std::max(-h, std::min(h, 0.5 * h * (gm - gp) / den));
        }
        Burst b;
        long end = 0;
        impl_->decodeAt(z, tau, off, lv, chosen[i].isShort, b, end);
        if (!b.headerOk) continue;
        found.push_back(b);
        busyUntil = end;
    }
    return found;
}

}  // namespace speedx

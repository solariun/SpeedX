// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_spec.cpp
//  Layer:  Tests (the specification)
//
//  What this file does
//  -------------------
//  docs/SPEC.md is enough to build a SpeedX transmitter: this test is a
//  second transmitter written from SPEC.md alone (its sequences, CRCs,
//  header, convolutional code, LDPC encoder from the base matrix, Gray
//  maps, interleaver, pilots, preambles, clip-and-filter, floor layout),
//  sharing nothing with src/speedx but the FFT and the base-matrix table.
//  Its bursts must equal the library's, sample for sample: OFDM data
//  bursts on every profile (normal and short prefix, increments, IQ),
//  short bursts, floor data bursts (F2 with the header inside, F3, F4)
//  and floor short bursts.  Also pins SPEC.md's test vectors (CRCs,
//  station hashes, sequences, header bits, ACK, control message and tag),
//  so a change to the protocol cannot pass unnoticed.
// ============================================================================
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "link/Auth.h"
#include "link/Engine.h"
#include "speedx/Fft.h"
#include "speedx/Floor.h"
#include "speedx/Ldpc.h"
#include "speedx/Ofdm.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

typedef std::complex<double> Cx;
typedef std::vector<std::uint8_t> Bits;
const double kPi = 3.14159265358979323846;

// ---- SPEC.md §2: sequences, CRCs, the convolutional code ---------------------------------------
std::uint32_t xorshift(std::uint32_t& s) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
}

Bits sequence(std::uint32_t seed, std::size_t n) {
    Bits b(n);
    std::uint32_t s = seed;
    for (std::size_t i = 0; i < n; ++i) b[i] = static_cast<std::uint8_t>((xorshift(s) >> 11) & 1);
    return b;
}

std::uint16_t crc16(const std::uint8_t* d, std::size_t n) {
    std::uint16_t c = 0xFFFF;
    for (std::size_t i = 0; i < n; ++i) {
        c = static_cast<std::uint16_t>(c ^ (d[i] << 8));
        for (int k = 0; k < 8; ++k) c = static_cast<std::uint16_t>(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1);
    }
    return c;
}

std::uint32_t crc32(const std::uint8_t* d, std::size_t n) {
    std::uint32_t c = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= d[i];
        for (int k = 0; k < 8; ++k) c = c & 1 ? (c >> 1) ^ 0xEDB88320u : c >> 1;
    }
    return ~c;
}

// taps on u[t-i]: 133 -> i = 0, 2, 3, 5, 6; 171 -> i = 0, 1, 2, 3, 6
Bits conv(const Bits& u) {
    Bits out;
    const int g0[] = {0, 2, 3, 5, 6}, g1[] = {0, 1, 2, 3, 6};
    const std::size_t T = u.size() + 6;
    for (std::size_t t = 0; t < T; ++t) {
        auto at = [&](int i) -> int {
            const long k = static_cast<long>(t) - i;
            return k >= 0 && k < static_cast<long>(u.size()) ? u[static_cast<std::size_t>(k)] : 0;
        };
        int a = 0, b = 0;
        for (int i = 0; i < 5; ++i) a ^= at(g0[i]), b ^= at(g1[i]);
        out.push_back(static_cast<std::uint8_t>(a));
        out.push_back(static_cast<std::uint8_t>(b));
    }
    return out;
}

void putBits(Bits& b, unsigned v, int n) {
    for (int i = n - 1; i >= 0; --i) b.push_back(static_cast<std::uint8_t>((v >> i) & 1));
}

std::vector<std::uint8_t> toBytes(const Bits& b) {
    std::vector<std::uint8_t> o((b.size() + 7) / 8, 0);
    for (std::size_t i = 0; i < b.size(); ++i) o[i / 8] = static_cast<std::uint8_t>(o[i / 8] | (b[i] << (7 - i % 8)));
    return o;
}

// SPEC.md §4: the header
Bits header(int version, int level, int codewords, unsigned flags, unsigned src, unsigned dst) {
    Bits b;
    putBits(b, static_cast<unsigned>(version), 2);
    putBits(b, static_cast<unsigned>(level), 4);
    putBits(b, static_cast<unsigned>(codewords), 6);
    putBits(b, flags, 4);
    putBits(b, src, 12);
    putBits(b, dst, 12);
    const std::vector<std::uint8_t> by = toBytes(b);
    putBits(b, crc16(&by[0], 5), 16);
    return b;
}

unsigned stationHash(const std::string& call) {
    std::uint32_t h = 2166136261u;
    for (std::size_t i = 0; i < call.size(); ++i) {
        char c = call[i];
        if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
        h ^= static_cast<std::uint8_t>(c);
        h *= 16777619u;
    }
    const unsigned v = (h ^ (h >> 12) ^ (h >> 24)) & 0xFFF;
    return v == 0xFFF ? 0xFFE : v;
}

// ---- SPEC.md §3: the grid -------------------------------------------------------------------
bool isPilot(int s, int c, int C) { return c == 0 || c == C - 1 || c % 8 == 2 * (s % 4); }

int pilot(int s, int c) {
    std::uint32_t x = 0x5BEE86u ^ (static_cast<std::uint32_t>(s + 7) * 2654435761u + static_cast<std::uint32_t>(c) * 40503u + 1u);
    xorshift(x);
    xorshift(x);
    return (x >> 7) & 1 ? -1 : 1;
}

std::size_t step(std::size_t L) {
    if (L < 3) return 1;
    std::size_t a = static_cast<std::size_t>(static_cast<double>(L) * 0.6180339887) | 1;
    auto gcd = [](std::size_t x, std::size_t y) {
        while (y) {
            const std::size_t t = x % y;
            x = y;
            y = t;
        }
        return x;
    };
    while (gcd(a, L) != 1) ++a;
    return a % L ? a % L : 1;
}

int cells(int s, int C) {
    int n = 0;
    for (int c = 0; c < C; ++c) n += !isPilot(s, c, C);
    return n;
}

// ---- SPEC.md §5: the LDPC code ----------------------------------------------------------------
int txBits(int z, int num, int den) {
    const long K = 16L * z;
    long n = (K * den + num - 1) / num;
    n = std::max<long>(n, 18L * z);
    n = std::min<long>(n, 64L * z);
    return static_cast<int>(n);
}

// The mother codeword (64 z bits: columns 2..65) of K = 16 z information bits.
Bits encode(const Bits& info, int z) {
    speedx::BaseMatrix m;
    speedx::baseMatrix(z, m);
    std::vector<Bits> col(66, Bits(static_cast<std::size_t>(z), 0));
    for (int c = 0; c < 16; ++c)
        for (int k = 0; k < z; ++k) col[static_cast<std::size_t>(c)][static_cast<std::size_t>(k)] = info[static_cast<std::size_t>(c * z + k)];
    // row r, check k: XOR over its columns c (shift h) of bit (k + h) mod z
    auto rowSum = [&](int r, int k, int below) {
        int v = 0;
        for (int c = 0; c < below; ++c) {
            const int h = m.at(r, c);
            if (h >= 0) v ^= col[static_cast<std::size_t>(c)][static_cast<std::size_t>((k + h) % z)];
        }
        return v;
    };
    std::vector<Bits> s(4, Bits(static_cast<std::size_t>(z)));
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < z; ++k) s[static_cast<std::size_t>(r)][static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(rowSum(r, k, 16));
    Bits &p0 = col[16], &p1 = col[17], &p2 = col[18], &p3 = col[19];
    for (int k = 0; k < z; ++k) p0[static_cast<std::size_t>(k)] = s[0][static_cast<std::size_t>(k)] ^ s[1][static_cast<std::size_t>(k)] ^ s[2][static_cast<std::size_t>(k)] ^ s[3][static_cast<std::size_t>(k)];
    for (int k = 0; k < z; ++k) p1[static_cast<std::size_t>(k)] = s[0][static_cast<std::size_t>(k)] ^ p0[static_cast<std::size_t>((k + 1) % z)];
    for (int k = 0; k < z; ++k) p2[static_cast<std::size_t>(k)] = s[1][static_cast<std::size_t>(k)] ^ p0[static_cast<std::size_t>(k)] ^ p1[static_cast<std::size_t>(k)];
    for (int k = 0; k < z; ++k) p3[static_cast<std::size_t>(k)] = s[2][static_cast<std::size_t>(k)] ^ p2[static_cast<std::size_t>(k)];
    for (int r = 4; r < 50; ++r)
        for (int k = 0; k < z; ++k) col[static_cast<std::size_t>(16 + r)][static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(rowSum(r, k, 20));
    Bits tx;
    for (int c = 2; c < 66; ++c) tx.insert(tx.end(), col[static_cast<std::size_t>(c)].begin(), col[static_cast<std::size_t>(c)].end());
    return tx;
}

// Every check of the lifted H holds (x: the info's punctured columns 0, 1, then the transmitted bits).
bool checksHoldFull(const Bits& info, const Bits& tx, int z) {
    speedx::BaseMatrix m;
    speedx::baseMatrix(z, m);
    Bits x(info.begin(), info.begin() + 2 * z);
    x.insert(x.end(), tx.begin(), tx.end());
    for (int r = 0; r < 50; ++r)
        for (int k = 0; k < z; ++k) {
            int v = 0;
            for (int c = 0; c < 66; ++c) {
                const int h = m.at(r, c);
                if (h >= 0) v ^= x[static_cast<std::size_t>(c * z + (k + h) % z)];
            }
            if (v) return false;
        }
    return true;
}

// SPEC.md §5.4: a codeword's K information bits
Bits pack(int sequence, const std::vector<std::uint8_t>& data, int K) {
    std::vector<std::uint8_t> by(static_cast<std::size_t>(K / 8), 0);
    by[0] = static_cast<std::uint8_t>(sequence);
    by[1] = static_cast<std::uint8_t>(data.size() >> 8);
    by[2] = static_cast<std::uint8_t>(data.size());
    std::copy(data.begin(), data.end(), by.begin() + 3);
    const std::uint32_t c = crc32(&by[0], by.size() - 4);
    for (int k = 0; k < 4; ++k) by[by.size() - 4 + static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(c >> (24 - 8 * k));
    Bits b;
    for (std::size_t i = 0; i < by.size(); ++i) putBits(b, by[i], 8);
    return b;
}

// ---- SPEC.md §3, §6: OFDM symbols and bursts -------------------------------------------------------
struct Prof {
    int rate, N, b0, C, cpN, cpS, H, S;
    bool iq;
};
Prof profOf(const speedx::Profile& p) {
    Prof r = {p.rate, p.fftSize, p.firstBin, p.carriers, p.cpNormal, p.cpShort, p.headerSymbols, p.shortSymbols, p.iq};
    return r;
}

struct Lvl {
    int bps, num, den, z;
    bool shortCp;
};
Lvl lvlOf(int n) {
    const speedx::Level* l = speedx::levelByNumber(n);
    Lvl r = {l->bps, l->num, l->den, l->z, l->shortCp};
    return r;
}

// x[n] = sum_c X[c] e^{+j 2 pi (b0 + c) n / N}
std::vector<Cx> synth(const speedx::Fft& fft, const std::vector<Cx>& X, const Prof& p, double scale) {
    std::vector<Cx> t(static_cast<std::size_t>(p.N), Cx(0, 0));
    for (int c = 0; c < p.C; ++c) t[static_cast<std::size_t>(p.b0 + c)] = X[static_cast<std::size_t>(c)];
    fft.transform(t, true);
    for (std::size_t i = 0; i < t.size(); ++i) t[i] *= scale;
    return t;
}

Cx gray(const std::uint8_t* b, int bps) {
    if (bps == 1) return Cx(b[0] ? -1 : 1, 0);
    const int m = bps / 2, M = 1 << m;
    const double k = std::sqrt(3.0 / (2.0 * (M * M - 1)));
    auto level = [&](const std::uint8_t* q) {
        int g = 0;
        for (int i = 0; i < m; ++i) g = (g << 1) | q[i];
        int idx = 0;  // the index whose Gray code is g
        for (int v = g; v; v >>= 1) idx ^= v;
        return (2 * idx - (M - 1)) * k;
    };
    return Cx(level(b), level(b + m));
}

void clip(const speedx::Fft& fft, const Prof& p, int s, double papr, std::vector<Cx>& X) {
    for (int pass = 0; pass < 2; ++pass) {
        const std::vector<Cx> t = synth(fft, X, p, p.N);
        double pw = 0;
        for (int i = 0; i < p.N; ++i) pw += t[static_cast<std::size_t>(i)].real() * t[static_cast<std::size_t>(i)].real();
        const double a = std::sqrt(pw / p.N) * std::pow(10.0, papr / 20);
        std::vector<Cx> y(static_cast<std::size_t>(p.N));
        for (int i = 0; i < p.N; ++i) y[static_cast<std::size_t>(i)] = Cx(std::max(-a, std::min(a, t[static_cast<std::size_t>(i)].real())), 0);
        fft.transform(y, false);
        for (int c = 0; c < p.C; ++c)
            if (!isPilot(s, c, p.C)) X[static_cast<std::size_t>(c)] = y[static_cast<std::size_t>(p.b0 + c)] * (2.0 / p.N);
    }
}

double papr(int bps) { return bps <= 2 ? 8.5 : bps == 4 ? 10.0 : bps == 6 ? 11.0 : 12.0; }

// The whole OFDM burst (complex) from the header's 56 bits and the data cells' L bits.
std::vector<Cx> ofdm(const Prof& p, const Bits& hdr, const Lvl& lv, int D, const Bits& bits) {
    speedx::Fft fft(static_cast<std::size_t>(p.N));
    std::vector<Cx> sig, X(static_cast<std::size_t>(p.C));
    auto emit = [&](int cp) {
        const std::vector<Cx> t = synth(fft, X, p, p.N);
        for (int i = p.N - cp; i < p.N; ++i) sig.push_back(t[static_cast<std::size_t>(i)]);
        for (int i = 0; i < p.N; ++i) sig.push_back(t[static_cast<std::size_t>(i)]);
    };
    // P1: the carriers on even absolute bins, a chirp
    std::fill(X.begin(), X.end(), Cx(0, 0));
    const int f = p.b0 % 2, L1 = (p.C - f + 1) / 2;
    for (int c = f; c < p.C; c += 2) {
        const int m = (c - f) / 2;
        X[static_cast<std::size_t>(c)] = std::polar(std::sqrt(2.0), -kPi * m * (m + 1) / L1);
    }
    emit(p.cpN);
    for (int c = 0; c < p.C; ++c) X[static_cast<std::size_t>(c)] = std::polar(1.0, -kPi * c * c / p.C);
    emit(p.cpN);
    const Bits hc = conv(hdr), hs = sequence(0x5EAD86u, 1024);
    std::size_t k = 0;
    for (int s = 0; s < p.H; ++s) {
        for (int c = 0; c < p.C; ++c) {
            if (isPilot(s, c, p.C)) X[static_cast<std::size_t>(c)] = Cx(pilot(s, c), 0);
            else X[static_cast<std::size_t>(c)] = Cx((hc[k % hc.size()] ^ hs[k % 1024]) ? -1 : 1, 0), ++k;
        }
        clip(fft, p, s, 8.5, X);
        emit(p.cpN);
    }
    std::size_t at = 0;
    for (int d = 0; d < D; ++d) {
        const int s = p.H + d;
        for (int c = 0; c < p.C; ++c) {
            if (isPilot(s, c, p.C)) X[static_cast<std::size_t>(c)] = Cx(pilot(s, c), 0);
            else X[static_cast<std::size_t>(c)] = gray(&bits[at], lv.bps), at += static_cast<std::size_t>(lv.bps);
        }
        clip(fft, p, s, papr(lv.bps), X);
        emit(lv.shortCp ? p.cpS : p.cpN);
    }
    return sig;
}

struct Cw {
    int sequence, offset;
    std::vector<std::uint8_t> data;
};

std::vector<Cx> dataBurst(const Prof& p, int level, unsigned flags, unsigned src, unsigned dst, const std::vector<Cw>& cws) {
    const Lvl lv = lvlOf(level);
    const int n = txBits(lv.z, lv.num, lv.den), K = 16 * lv.z;
    Bits coded;
    for (std::size_t i = 0; i < cws.size(); ++i) {
        const Bits m = encode(pack(cws[i].sequence, cws[i].data, K), lv.z);
        for (int j = 0; j < n; ++j) coded.push_back(m[(static_cast<std::size_t>(cws[i].offset) + static_cast<std::size_t>(j)) % m.size()]);
    }
    const std::size_t need = (coded.size() + static_cast<std::size_t>(lv.bps) - 1) / static_cast<std::size_t>(lv.bps);
    std::size_t have = 0;
    int D = 0;
    for (int s = p.H; have < need; ++s, ++D) have += static_cast<std::size_t>(cells(s, p.C));
    const std::size_t L = have * static_cast<std::size_t>(lv.bps), a = step(L);
    const Bits fill = sequence(0x5C4A86u ^ 0xA5A5u, L), scr = sequence(0x5C4A86u, L);
    Bits bits(L);
    for (std::size_t i = 0; i < L; ++i) bits[(i * a) % L] = i < coded.size() ? coded[i] : fill[i];
    for (std::size_t i = 0; i < L; ++i) bits[i] ^= scr[i];
    return ofdm(p, header(0, level, static_cast<int>(cws.size()), flags, src, dst), lv, D, bits);
}

std::vector<Cx> shortBurst(const Prof& p, unsigned flags, unsigned src, unsigned dst, const std::vector<std::uint8_t>& d12) {
    Bits u;
    for (std::size_t i = 0; i < 12; ++i) putBits(u, d12[i], 8);
    putBits(u, crc16(&d12[0], 12), 16);
    const Bits c = conv(u);
    std::size_t L = 0;
    for (int s = p.H; s < p.H + p.S; ++s) L += static_cast<std::size_t>(cells(s, p.C));
    const Bits scr = sequence(0x5A0C86u, L);
    Bits bits(L);
    for (std::size_t i = 0; i < L; ++i) bits[i] = c[i % c.size()] ^ scr[i];
    return ofdm(p, header(0, 2, 0, flags, src, dst), lvlOf(2), p.S, bits);
}

// ---- SPEC.md §7: the floor -------------------------------------------------------------------------
const Prof kHf = {48000, 960, 4, 54, 240, 120, 6, 11, false};

struct Fl {
    int number, bps;
    double repeat;
    int np;
    bool single;
};
const Fl kFloor[] = {{0, 1, 12.0, 40, true}, {1, 1, 6.0, 32, true}, {2, 1, 4.0, 24, true}, {3, 1, 1.5, 16, false}, {4, 2, 1.0, 16, false}};

std::vector<Cx> floorSymbol() {
    std::vector<Cx> v;
    std::uint32_t s = 0xF1005Du;
    for (int c = 0; c < 54; ++c) v.push_back(std::polar(1.0, kPi / 4 + kPi / 2 * static_cast<double>((xorshift(s) >> 9) & 3)));
    return v;
}

std::vector<int> signs(int number, int np, bool isShort) {
    std::vector<int> v;
    std::uint32_t x = 0xF1005Du ^ (0x9E3779B9u * static_cast<std::uint32_t>(number + 1 + (isShort ? 16 : 0)));
    for (int i = 0; i < 4; ++i) xorshift(x);
    for (int j = 0; j < np; ++j) v.push_back((xorshift(x) >> 13) & 1 ? -1 : 1);
    return v;
}

// symbols from s0 whose cells hold `need`; `have` their cells
int symbolsFor(long need, int s0, long& have) {
    have = 0;
    int n = 0;
    for (int s = s0; have < need; ++s, ++n) have += cells(s, 54);
    return n;
}

// The floor burst's symbols (after the preamble) from a cell function.
std::vector<Cx> floorBurst(const Fl& l, bool isShort, int S, const std::function<Cx(int s, long cell)>& cell) {
    speedx::Fft fft(960);
    std::vector<Cx> sig, X(54);
    auto emit = [&]() {
        const std::vector<Cx> t = synth(fft, X, kHf, 1.0);  // (the floor keeps the inverse FFT's 1/N)
        for (int i = 960 - 240; i < 960; ++i) sig.push_back(Cx(t[static_cast<std::size_t>(i)].real(), 0));
        for (int i = 0; i < 960; ++i) sig.push_back(Cx(t[static_cast<std::size_t>(i)].real(), 0));
    };
    const std::vector<Cx> base = floorSymbol();
    const std::vector<int> sg = signs(l.number, l.np, isShort);
    for (int j = 0; j < l.np; ++j) {
        for (int c = 0; c < 54; ++c) X[static_cast<std::size_t>(c)] = base[static_cast<std::size_t>(c)] * static_cast<double>(sg[static_cast<std::size_t>(j)]);
        emit();
    }
    long k = 0;
    for (int s = 0; s < S; ++s) {
        for (int c = 0; c < 54; ++c) X[static_cast<std::size_t>(c)] = isPilot(s, c, 54) ? Cx(pilot(s, c), 0) : cell(s, k++);
        emit();
    }
    return sig;
}

std::vector<Cx> floorData(const Fl& l, unsigned flags, unsigned src, unsigned dst, const std::vector<Cw>& cwsIn) {
    std::vector<Cw> cws = cwsIn;
    const int n = txBits(64, 1, 4), per = static_cast<int>(std::ceil(l.repeat * n));
    if (l.single) {
        const std::uint8_t pre[4] = {static_cast<std::uint8_t>(((flags & 15) << 2)), static_cast<std::uint8_t>(src >> 4),
                                     static_cast<std::uint8_t>(((src & 15) << 4) | (dst >> 8)), static_cast<std::uint8_t>(dst)};
        cws[0].data.insert(cws[0].data.begin(), pre, pre + 4);
    }
    const long hNeed = l.single ? 0 : 124L * std::max(4, static_cast<int>(std::ceil(l.repeat * 4 / 1.0 / l.bps)));
    long hCells = 0, tmp = 0;
    const int hs = symbolsFor(hNeed, 0, hCells);
    const int region = hs + symbolsFor((per + l.bps - 1) / l.bps, hs, tmp);
    long regionCells = 0;
    for (int s = 0; s < region; ++s) regionCells += cells(s, 54);
    std::vector<std::uint8_t> isHeader(static_cast<std::size_t>(regionCells), 0);
    for (long i = 0; i < hCells; ++i) isHeader[static_cast<std::size_t>(static_cast<long>((static_cast<double>(i) + 0.5) * regionCells / hCells))] = 1;
    const long need = hCells + (static_cast<long>(cws.size()) * per + l.bps - 1) / l.bps;
    long have = 0;
    int S = 0;
    while (have < need || S < region) have += cells(S++, 54);
    const long L = (have - hCells) * l.bps;
    std::vector<Bits> m;
    for (std::size_t i = 0; i < cws.size(); ++i) m.push_back(encode(pack(cws[i].sequence, cws[i].data, 1024), 64));
    const Bits fill = sequence(0x5F1C4Au ^ 0xA5A5u, static_cast<std::size_t>(L)), scr = sequence(0x5F1C4Au, static_cast<std::size_t>(L));
    const std::size_t a = step(static_cast<std::size_t>(L));
    Bits bits(static_cast<std::size_t>(L));
    for (long i = 0; i < L; ++i) {
        std::uint8_t b = fill[static_cast<std::size_t>(i)];
        if (i < static_cast<long>(cws.size()) * per) {
            const std::size_t w = static_cast<std::size_t>(i / per);
            b = m[w][(static_cast<std::size_t>(cws[w].offset) + static_cast<std::size_t>((i % per) % n)) % 4096];
        }
        bits[(static_cast<std::size_t>(i) * a) % static_cast<std::size_t>(L)] = b;
    }
    for (long i = 0; i < L; ++i) bits[static_cast<std::size_t>(i)] ^= scr[static_cast<std::size_t>(i)];
    const Bits hc = conv(header(0, l.number, static_cast<int>(cws.size()), flags, src, dst));
    const Bits hscr = sequence(0x5F1EADu, static_cast<std::size_t>(hCells));
    long hAt = 0, dAt = 0;
    const double q = std::sqrt(0.5);
    return floorBurst(l, false, S, [&](int, long k) {
        if (k < regionCells && isHeader[static_cast<std::size_t>(k)]) {
            const int b = hc[static_cast<std::size_t>(hAt % 124)] ^ hscr[static_cast<std::size_t>(hAt)];
            ++hAt;
            return Cx(b ? -1 : 1, 0);
        }
        Cx v = l.bps == 1 ? Cx(bits[static_cast<std::size_t>(dAt)] ? -1 : 1, 0)
                          : Cx(bits[static_cast<std::size_t>(dAt)] ? -q : q, bits[static_cast<std::size_t>(dAt + 1)] ? -q : q);
        dAt += l.bps;
        return v;
    });
}

std::vector<Cx> floorShort(const Fl& l, unsigned flags, unsigned src, unsigned dst, const std::vector<std::uint8_t>& d12) {
    Bits u = header(0, l.number, 0, flags, src, dst);
    u.resize(40);
    for (std::size_t i = 0; i < 12; ++i) putBits(u, d12[i], 8);
    const std::vector<std::uint8_t> by = toBytes(u);
    putBits(u, crc16(&by[0], by.size()), 16);
    const Bits c = conv(u);  // 316
    const long need = 316L * std::max(4, static_cast<int>(std::ceil(2.0 * l.repeat * 4 / l.bps)));
    long have = 0;
    const int S = symbolsFor(need, 0, have);
    const Bits scr = sequence(0x5F150Cu, static_cast<std::size_t>(have));
    return floorBurst(l, true, S, [&](int, long k) { return Cx((c[static_cast<std::size_t>(k % 316)] ^ scr[static_cast<std::size_t>(k)]) ? -1 : 1, 0); });
}

// ---- comparing with the library ---------------------------------------------------------------------
// The library's audio: the real part, peak at 0.5.
double compareAudio(const std::vector<Cx>& ref, const speedx::Audio& lib) {
    if (ref.size() != lib.size()) return 1e9;
    double peak = 0, e = 0;
    for (std::size_t i = 0; i < ref.size(); ++i) peak = std::max(peak, std::fabs(ref[i].real()));
    for (std::size_t i = 0; i < ref.size(); ++i) e = std::max(e, std::fabs(ref[i].real() / peak * 0.5 - lib[i]));
    return e;
}

double compareIQ(const std::vector<Cx>& ref, const speedx::IQ& lib) {
    if (ref.size() != lib.size()) return 1e9;
    double peak = 0, e = 0;
    for (std::size_t i = 0; i < ref.size(); ++i) peak = std::max(peak, std::abs(ref[i]));
    for (std::size_t i = 0; i < ref.size(); ++i) e = std::max(e, std::abs(ref[i] / peak * 0.5 - Cx(lib[i].real(), lib[i].imag())));
    return e;
}

std::vector<speedx::Codeword> libCws(const std::vector<Cw>& v) {
    std::vector<speedx::Codeword> o;
    for (std::size_t i = 0; i < v.size(); ++i) {
        speedx::Codeword c;
        c.sequence = v[i].sequence;
        c.offset = v[i].offset;
        c.data = v[i].data;
        o.push_back(c);
    }
    return o;
}

std::string hex(const std::vector<std::uint8_t>& b) {
    std::string s;
    char t[4];
    for (std::size_t i = 0; i < b.size(); ++i) std::snprintf(t, sizeof t, "%s%02X", i ? " " : "", b[i]), s += t;
    return s;
}

std::string hexBits(const Bits& b) { return hex(toBytes(b)); }

void report(const std::string& name, double err) {
    char d[48];
    std::snprintf(d, sizeof d, "max difference %.1e", err);
    check(err < 1e-6, name, d);
}

}  // namespace

int main() {
    // ---- vectors (docs/SPEC.md, appendix B) ----
    const std::uint8_t* nine = reinterpret_cast<const std::uint8_t*>("123456789");
    check(crc16(nine, 9) == 0x29B1 && speedx::stationHash("N0CALL") == stationHash("N0CALL"), "CRC-16 of \"123456789\" is 0x29B1");
    check(crc32(nine, 9) == 0xCBF43926u, "CRC-32 of \"123456789\" is 0xCBF43926");
    {
        const char* calls[] = {"N0CALL", "n0call", "W1AW", "PY2XYZ", "DL1ABC", "VK2RG", "N0CALL-7", "A"};
        const unsigned want[] = {0xA39, 0xA39, 0x4F9, 0xBC5, 0x3DB, 0xE19, 0xB9D, 0x6B7};
        bool ok = true;
        for (int i = 0; i < 8; ++i) ok = ok && stationHash(calls[i]) == want[i] && speedx::stationHash(calls[i]) == want[i];
        check(ok, "station hashes as SPEC.md gives them (N0CALL 0xA39, W1AW 0x4F9, ...)");
    }
    check(hexBits(sequence(0x5C4A86u, 64)) == "D4 96 BD FB 2E D5 CE 05" && hexBits(sequence(0x5F150Cu, 64)) == "B5 E9 64 F4 5A 6B 6F 02",
          "bit sequences: 0x5C4A86 starts D496BDFB2ED5CE05, 0x5F150C B5E964F45A6B6F02");
    {
        const Bits h = header(0, 7, 3, 8, 0xA39, 0x4F9);
        check(hexBits(h) == "1C 38 A3 94 F9 79 82", "a header's 56 bits", hexBits(h));
        Bits c = conv(h);
        c.resize(128, 0);
        check(hexBits(c) == "03 94 59 51 8E D0 92 17 9D B5 19 29 FF 91 F2 C0", "its 124 coded bits", hexBits(c));
    }
    {
        const std::vector<std::uint8_t> ack = sxlink::encodeAck(300, (1ull << 63) | (1ull << 60), 12.3, 2.47);
        check(hex(ack) == "2C 90 00 00 00 00 00 00 00 81 19 00", "an ACK's 12 bytes", hex(ack));
        sxlink::Control c;
        c.type = sxlink::kAccept;
        c.session = 0x2A;
        c.callsign = "PY2XYZ";
        c.snrDb = -3.5;
        std::vector<std::uint8_t> m = sxlink::encodeControl(c);
        check(hex(m) == "02 2A 41 97 58 65 A0 00 42 00 00 00", "an ACCEPT's 12 bytes", hex(m));
        // the tag, from SPEC.md's layout
        std::vector<std::uint8_t> in(m.begin(), m.begin() + 9);
        const unsigned src = 0xBC5, dst = 0xA39;
        const std::uint32_t minute = 29000000;
        const std::uint8_t tail[] = {static_cast<std::uint8_t>(src >> 8), static_cast<std::uint8_t>(src), static_cast<std::uint8_t>(dst >> 8), static_cast<std::uint8_t>(dst),
                                     static_cast<std::uint8_t>(minute >> 24), static_cast<std::uint8_t>(minute >> 16), static_cast<std::uint8_t>(minute >> 8),
                                     static_cast<std::uint8_t>(minute)};
        in.insert(in.end(), tail, tail + 8);
        const std::vector<std::uint8_t> t = sxlink::hmacSha256("secret", &in[0], in.size());
        sxlink::signControl(m, "secret", src, dst, minute);
        check(m[9] == t[0] && m[10] == t[1] && m[11] == t[2] && hex(m) == "02 2A 41 97 58 65 A0 00 42 76 DD 7F", "its tag (key \"secret\", minute 29000000)", hex(m));
    }
    // ---- the LDPC encoder from the base matrix ----
    {
        bool ok = true, holds = true;
        for (int z = 64; z <= 256; z *= 4) {
            Bits info(static_cast<std::size_t>(16 * z));
            std::uint32_t s = 12345u + static_cast<std::uint32_t>(z);
            for (std::size_t i = 0; i < info.size(); ++i) info[i] = static_cast<std::uint8_t>(xorshift(s) & 1);
            const Bits tx = encode(info, z);
            std::vector<std::uint8_t> lib;
            speedx::LdpcCode(z).encode(&info[0], lib);
            ok = ok && lib == tx;
            holds = holds && checksHoldFull(info, tx, z);
        }
        check(ok && holds, "the LDPC encoder written from SPEC.md equals the library's, and every check of H holds (z = 64, 256)");
    }
    // ---- OFDM bursts ----
    const unsigned A = stationHash("N0CALL"), B = stationHash("W1AW");
    std::vector<Cw> two(2);
    two[0].sequence = 5;
    two[0].offset = 0;
    for (int i = 0; i < 100; ++i) two[0].data.push_back(static_cast<std::uint8_t>(i));
    two[1].sequence = 6;
    two[1].offset = 0;
    two[1].data.assign(100, 0xA5);
    std::string err;
    const speedx::Profile* profs[] = {&speedx::hf2750(), &speedx::hf2300(), &speedx::hf500(), &speedx::hfRobust(), &speedx::fmVoice(), &speedx::fmData()};
    const int lvls[] = {4, 7, 9, 12, 13, 14};
    for (int i = 0; i < 6; ++i) {
        speedx::Header h;
        h.level = lvls[i];
        h.flags = 8;
        h.source = A;
        h.destination = B;
        speedx::Audio a;
        speedx::Modulator(*profs[i]).burst(h, libCws(two), a, err);
        report(std::string(profs[i]->name) + " level " + std::to_string(lvls[i]) + ", 2 codewords: the burst from SPEC.md equals the library's",
               compareAudio(dataBurst(profOf(*profs[i]), lvls[i], 8, A, B, two), a));
    }
    {
        std::vector<Cw> inc = two;
        inc[0].offset = 2048;
        inc[1].offset = 4096 + 1366;  // (past the end: round the circle)
        speedx::Header h;
        h.level = 6;
        h.flags = 4;
        h.source = A;
        h.destination = B;
        speedx::Audio a;
        speedx::Modulator(speedx::hf2750()).burst(h, libCws(inc), a, err);
        report("hf2750 level 6, increments (offsets 2048, 5462): the burst from SPEC.md equals the library's", compareAudio(dataBurst(profOf(speedx::hf2750()), 6, 4, A, B, inc), a));
    }
    {
        const speedx::Profile* sdr[] = {&speedx::sdr25(), &speedx::sdr50(), &speedx::sdr100()};
        for (int i = 0; i < 3; ++i) {
            speedx::Header h;
            h.level = 10 + i;
            h.source = A;
            h.destination = B;
            speedx::IQ iq;
            speedx::Modulator(*sdr[i]).burstIQ(h, libCws(two), iq, err);
            const std::vector<Cx> ref = dataBurst(profOf(*sdr[i]), 10 + i, 0, A, B, two);
            report(std::string(sdr[i]->name) + " level " + std::to_string(10 + i) + " as IQ: the burst from SPEC.md equals the library's", compareIQ(ref, iq));
            speedx::Audio a;
            speedx::Modulator(*sdr[i]).burst(h, libCws(two), a, err);
            report(std::string(sdr[i]->name) + " its real form (the IQ's real part): equal", compareAudio(ref, a));
        }
    }
    std::vector<std::uint8_t> d12;
    for (int i = 0; i < 12; ++i) d12.push_back(static_cast<std::uint8_t>(0x11 * (i + 1)));
    for (int i = 0; i < 6; ++i) {
        speedx::Header h;
        h.flags = 1;
        h.source = B;
        h.destination = A;
        speedx::Audio a;
        speedx::Modulator(*profs[i]).shortBurst(h, d12, a, err);
        report(std::string(profs[i]->name) + " short burst: equal", compareAudio(shortBurst(profOf(*profs[i]), 1, B, A, d12), a));
    }
    // ---- floor bursts ----
    {
        std::vector<Cw> one(1, two[0]);
        const int which[] = {2, 3, 4};
        for (int i = 0; i < 3; ++i) {
            const Fl& l = kFloor[which[i]];
            std::vector<Cw> cws = l.single ? one : two;
            if (!l.single) cws[1].offset = 4096 * which[i] - 7;
            speedx::Header h;
            h.level = l.number;
            h.flags = 0;
            h.source = A;
            h.destination = B;
            speedx::Audio a;
            speedx::FloorModulator().burst(h, libCws(cws), a, err);
            report("floor F" + std::to_string(l.number) + ", " + std::to_string(cws.size()) + " codeword(s): the burst from SPEC.md equals the library's",
                   compareAudio(floorData(l, 0, A, B, cws), a));
        }
        const int shorts[] = {1, 3, 4};
        for (int i = 0; i < 3; ++i) {
            const Fl& l = kFloor[shorts[i]];
            speedx::Header h;
            h.level = l.number;
            h.flags = 3;
            h.source = B;
            h.destination = A;
            speedx::Audio a;
            speedx::FloorModulator().shortBurst(h, d12, a, err);
            report("floor F" + std::to_string(l.number) + " short burst: equal", compareAudio(floorShort(l, 3, B, A, d12), a));
        }
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

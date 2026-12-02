// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Common.cpp
//  Layer:  SpeedX (the physical layer, shared parts)
//
//  What this file does
//  -------------------
//  Common.h: sequences, CRCs, the header code and its Viterbi decoder, the
//  header's bits, the interleaver step, codeword packing, the analytic signal.
// ============================================================================
#include "Common.h"

#include <algorithm>
#include <cmath>

#include "Fft.h"

namespace speedx {
namespace detail {

// ---- sequences and CRCs ---------------------------------------------------------------------
std::uint32_t xorshift(std::uint32_t& s) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
}

std::vector<std::uint8_t> bitSequence(std::uint32_t seed, std::size_t n) {
    std::vector<std::uint8_t> b(n);
    std::uint32_t s = seed;
    for (std::size_t i = 0; i < n; ++i) b[i] = static_cast<std::uint8_t>((xorshift(s) >> 11) & 1);
    return b;
}

std::uint16_t crc16(const std::uint8_t* d, std::size_t n) {
    std::uint16_t c = 0xFFFF;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= static_cast<std::uint16_t>(d[i] << 8);
        for (int b = 0; b < 8; ++b) c = static_cast<std::uint16_t>(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1);
    }
    return c;
}

std::uint32_t crc32(const std::uint8_t* d, std::size_t n) {
    std::uint32_t c = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= d[i];
        for (int b = 0; b < 8; ++b) c = c & 1 ? (c >> 1) ^ 0xEDB88320u : c >> 1;
    }
    return ~c;
}

// ---- convolutional code K = 7 (133, 171), rate 1/2, terminated ------------------------------
// Register: newest bit at bit 6.  State: the register's bits 6..1 after a step (6 bits).
const int kG0 = 0133, kG1 = 0171;
int parity(int x) {
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return x & 1;
}

std::vector<std::uint8_t> convEncode(const std::vector<std::uint8_t>& bits) {
    std::vector<std::uint8_t> out;
    int reg = 0;
    for (std::size_t i = 0; i < bits.size() + 6; ++i) {
        const int b = i < bits.size() ? bits[i] & 1 : 0;
        reg = ((reg >> 1) | (b << 6)) & 0x7F;
        out.push_back(static_cast<std::uint8_t>(parity(reg & kG0)));
        out.push_back(static_cast<std::uint8_t>(parity(reg & kG1)));
    }
    return out;
}

// llr: positive = 0.  The n information bits.
std::vector<std::uint8_t> viterbi(const std::vector<double>& llr, std::size_t n) {
    const int S = 64;
    const std::size_t steps = n + 6;
    std::vector<double> metric(S, -1e30), next(S);
    metric[0] = 0;
    std::vector<std::uint8_t> from(steps * S, 0);
    for (std::size_t t = 0; t < steps; ++t) {
        std::fill(next.begin(), next.end(), -1e30);
        const double l0 = 2 * t < llr.size() ? llr[2 * t] : 0, l1 = 2 * t + 1 < llr.size() ? llr[2 * t + 1] : 0;
        for (int s = 0; s < S; ++s) {
            if (metric[static_cast<std::size_t>(s)] < -1e29) continue;
            for (int b = 0; b < 2; ++b) {
                if (t >= n && b) continue;  // the tail is zeros
                const int reg = s | (b << 6);
                const double bm = (parity(reg & kG0) ? -l0 : l0) + (parity(reg & kG1) ? -l1 : l1);
                const int ns = (s >> 1) | (b << 5);
                const double m = metric[static_cast<std::size_t>(s)] + bm;
                if (m > next[static_cast<std::size_t>(ns)]) {
                    next[static_cast<std::size_t>(ns)] = m;
                    from[t * S + static_cast<std::size_t>(ns)] = static_cast<std::uint8_t>(s);
                }
            }
        }
        metric.swap(next);
    }
    std::vector<std::uint8_t> bits(steps);
    int s = 0;
    for (std::size_t t = steps; t-- > 0;) {
        bits[t] = static_cast<std::uint8_t>((s >> 5) & 1);
        s = from[t * S + static_cast<std::size_t>(s)];
    }
    bits.resize(n);
    return bits;
}

// The interleaver's step for L bits: about 0.618 L, prime to L.
std::size_t interleaveStep(std::size_t L) {
    if (L < 3) return 1;
    std::size_t a = static_cast<std::size_t>(L * 0.6180339887) | 1;
    struct G {
        static std::size_t gcd(std::size_t x, std::size_t y) { return y ? gcd(y, x % y) : x; }
    };
    while (G::gcd(a, L) != 1) ++a;
    return a % L ? a % L : 1;
}

std::vector<std::uint8_t> headerBits(const Header& h) {
    std::vector<std::uint8_t> b;
    auto put = [&b](unsigned v, int n) {
        for (int i = n - 1; i >= 0; --i) b.push_back(static_cast<std::uint8_t>((v >> i) & 1));
    };
    put(static_cast<unsigned>(h.version), 2);
    put(static_cast<unsigned>(h.level), 4);
    put(static_cast<unsigned>(h.codewords), 6);
    put(h.flags, 4);
    put(h.source & 0xFFF, 12);
    put(h.destination & 0xFFF, 12);
    std::uint8_t bytes[5] = {0, 0, 0, 0, 0};
    for (int i = 0; i < kHeaderBits; ++i) bytes[i / 8] = static_cast<std::uint8_t>(bytes[i / 8] | (b[static_cast<std::size_t>(i)] << (7 - i % 8)));
    put(crc16(bytes, 5), kHeaderCrcBits);
    return b;
}

bool headerFromBits(const std::vector<std::uint8_t>& b, Header& h) {
    std::uint8_t bytes[5] = {0, 0, 0, 0, 0};
    for (int i = 0; i < kHeaderBits; ++i) bytes[i / 8] = static_cast<std::uint8_t>(bytes[i / 8] | (b[static_cast<std::size_t>(i)] << (7 - i % 8)));
    unsigned crc = 0;
    for (int i = 0; i < kHeaderCrcBits; ++i) crc = (crc << 1) | b[static_cast<std::size_t>(kHeaderBits + i)];
    if (crc != crc16(bytes, 5)) return false;
    std::size_t at = 0;
    auto get = [&b, &at](int n) {
        unsigned v = 0;
        for (int i = 0; i < n; ++i) v = (v << 1) | b[at++];
        return v;
    };
    h.version = static_cast<int>(get(2));
    h.level = static_cast<int>(get(4));
    h.codewords = static_cast<int>(get(6));
    h.flags = get(4);
    h.source = get(12);
    h.destination = get(12);
    return true;
}

// Only the signal's band kept: the noise outside it would otherwise blind the preamble detectors.
std::vector<std::complex<double> > analyticOf(const Audio& x, double lo, double hi, double rate) {
    std::size_t N = 1;
    while (N < x.size()) N <<= 1;
    std::vector<std::complex<double> > a(N, std::complex<double>(0, 0));
    for (std::size_t i = 0; i < x.size(); ++i) a[i] = std::complex<double>(x[i], 0);
    Fft fft(N);
    fft.transform(a, false);
    const double hz = rate / static_cast<double>(N);
    for (std::size_t k = 0; k < N; ++k) {
        const double f = static_cast<double>(k) * hz;
        a[k] = k < N / 2 && f >= lo && f <= hi ? a[k] * 2.0 : std::complex<double>(0, 0);
    }
    fft.transform(a, true);
    a.resize(x.size());
    return a;
}

std::vector<std::complex<double> > bandOf(const std::vector<std::complex<double> >& z, double rate, double lo, double hi) {
    std::size_t N = 1;
    while (N < z.size()) N <<= 1;
    std::vector<std::complex<double> > a(N, std::complex<double>(0, 0));
    std::copy(z.begin(), z.end(), a.begin());
    Fft fft(N);
    fft.transform(a, false);
    for (std::size_t k = 0; k < N; ++k) {
        const double f = (k < N / 2 ? static_cast<double>(k) : static_cast<double>(k) - static_cast<double>(N)) * rate / static_cast<double>(N);
        if (f < lo || f > hi) a[k] = 0;
    }
    fft.transform(a, true);
    a.resize(z.size());
    return a;
}

// ---- pilots and the channel ------------------------------------------------------------------
const std::uint32_t kPilotSeed = 0x5BEE86u;

int pilotValue(int s, int c) {
    std::uint32_t x = kPilotSeed ^ (static_cast<std::uint32_t>(s + 7) * 2654435761u + static_cast<std::uint32_t>(c) * 40503u + 1u);
    xorshift(x);
    xorshift(x);
    return (x >> 7) & 1 ? -1 : 1;
}

void denoise(std::vector<std::vector<std::complex<double> > >& snaps, double noiseVar) {
    if (snaps.empty() || snaps[0].size() < 8) return;
    const std::size_t n = snaps[0].size();
    std::vector<std::complex<double> > tw(n);
    for (std::size_t k = 0; k < n; ++k) tw[k] = std::polar(1.0, -2 * kPi * static_cast<double>(k) / n);
    std::vector<std::vector<std::complex<double> > > E(snaps.size(), std::vector<std::complex<double> >(n));
    std::vector<double> power(n, 0);
    for (std::size_t s = 0; s < snaps.size(); ++s)
        for (std::size_t t = 0; t < n; ++t) {
            std::complex<double> acc(0, 0);
            for (std::size_t i = 0; i < n; ++i) acc += snaps[s][i] * tw[(i * t) % n];
            E[s][t] = acc;
            power[t] += std::norm(acc);
        }
    const double floor = static_cast<double>(snaps.size()) * static_cast<double>(n) * noiseVar;
    std::vector<std::uint8_t> keep(n, 0);
    for (std::size_t t = 0; t < n; ++t)
        if (power[t] > 4 * floor) keep[t] = keep[(t + 1) % n] = keep[(t + n - 1) % n] = 1;
    for (std::size_t s = 0; s < snaps.size(); ++s)
        for (std::size_t i = 0; i < n; ++i) {
            std::complex<double> acc(0, 0);
            for (std::size_t t = 0; t < n; ++t)
                if (keep[t]) acc += E[s][t] * std::conj(tw[(i * t) % n]);
            snaps[s][i] = acc / static_cast<double>(n);
        }
}

bool packCodeword(const Codeword& cw, int K, std::vector<std::uint8_t>& info) {
    const std::size_t nb = static_cast<std::size_t>(K / 8);
    if (cw.data.size() + 7 > nb) return false;
    std::vector<std::uint8_t> bytes(nb, 0);
    bytes[0] = static_cast<std::uint8_t>(cw.sequence & 0xFF);
    bytes[1] = static_cast<std::uint8_t>(cw.data.size() >> 8);
    bytes[2] = static_cast<std::uint8_t>(cw.data.size() & 0xFF);
    std::copy(cw.data.begin(), cw.data.end(), bytes.begin() + 3);
    const std::uint32_t c = crc32(&bytes[0], nb - 4);
    for (int k = 0; k < 4; ++k) bytes[nb - 4 + static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(c >> (24 - 8 * k));
    info.resize(static_cast<std::size_t>(K));
    for (int b = 0; b < K; ++b) info[static_cast<std::size_t>(b)] = static_cast<std::uint8_t>((bytes[static_cast<std::size_t>(b / 8)] >> (7 - b % 8)) & 1);
    return true;
}

Codeword unpackCodeword(const std::vector<std::uint8_t>& info, int K) {
    const std::size_t nb = static_cast<std::size_t>(K / 8);
    std::vector<std::uint8_t> bytes(nb, 0);
    for (int b = 0; b < K && static_cast<std::size_t>(b) < info.size(); ++b)
        bytes[static_cast<std::size_t>(b / 8)] = static_cast<std::uint8_t>(bytes[static_cast<std::size_t>(b / 8)] | ((info[static_cast<std::size_t>(b)] & 1) << (7 - b % 8)));
    std::uint32_t c = 0;
    for (int k = 0; k < 4; ++k) c = (c << 8) | bytes[nb - 4 + static_cast<std::size_t>(k)];
    const std::size_t len = (static_cast<std::size_t>(bytes[1]) << 8) | bytes[2];
    Codeword cw;
    cw.ok = c == crc32(&bytes[0], nb - 4) && len + 7 <= nb;
    cw.sequence = bytes[0];
    if (cw.ok) cw.data.assign(bytes.begin() + 3, bytes.begin() + 3 + static_cast<long>(len));
    return cw;
}

}  // namespace detail
}  // namespace speedx

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Auth.cpp
//  Layer:  Link (SpeedX's link layer)
//
//  What this file does
//  -------------------
//  Auth.h: SHA-256 (FIPS 180-4), HMAC (RFC 2104) and the control tags.
// ============================================================================
#include "Auth.h"

namespace sxlink {

namespace {

const std::uint32_t kK[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be,
    0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa,
    0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85,
    0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3,
    0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f,
    0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

inline std::uint32_t rotr(std::uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

void block(std::uint32_t h[8], const std::uint8_t* p) {
    std::uint32_t w[64];
    for (int i = 0; i < 16; ++i)
        w[i] = (static_cast<std::uint32_t>(p[4 * i]) << 24) | (static_cast<std::uint32_t>(p[4 * i + 1]) << 16) | (static_cast<std::uint32_t>(p[4 * i + 2]) << 8) |
               p[4 * i + 3];
    for (int i = 16; i < 64; ++i) {
        const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
        const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], k = h[7];
    for (int i = 0; i < 64; ++i) {
        const std::uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
        const std::uint32_t ch = (e & f) ^ (~e & g);
        const std::uint32_t t1 = k + S1 + ch + kK[i] + w[i];
        const std::uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
        const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        const std::uint32_t t2 = S0 + maj;
        k = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }
    h[0] += a, h[1] += b, h[2] += c, h[3] += d, h[4] += e, h[5] += f, h[6] += g, h[7] += k;
}

std::vector<std::uint8_t> tagInput(const std::vector<std::uint8_t>& d, unsigned source, unsigned destination, long long minute) {
    std::vector<std::uint8_t> m(d.begin(), d.begin() + 9);
    m.push_back(static_cast<std::uint8_t>(source >> 8));
    m.push_back(static_cast<std::uint8_t>(source));
    m.push_back(static_cast<std::uint8_t>(destination >> 8));
    m.push_back(static_cast<std::uint8_t>(destination));
    const std::uint32_t u = static_cast<std::uint32_t>(minute);
    for (int i = 3; i >= 0; --i) m.push_back(static_cast<std::uint8_t>(u >> (8 * i)));
    return m;
}

}  // namespace

std::vector<std::uint8_t> sha256(const std::uint8_t* data, std::size_t n) {
    std::uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    std::size_t at = 0;
    for (; at + 64 <= n; at += 64) block(h, data + at);
    std::uint8_t tail[128] = {0};
    const std::size_t rest = n - at;
    for (std::size_t i = 0; i < rest; ++i) tail[i] = data[at + i];
    tail[rest] = 0x80;
    const std::size_t len = rest + 9 <= 64 ? 64 : 128;
    const std::uint64_t bits = static_cast<std::uint64_t>(n) * 8;
    for (int i = 0; i < 8; ++i) tail[len - 1 - static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(bits >> (8 * i));
    block(h, tail);
    if (len == 128) block(h, tail + 64);
    std::vector<std::uint8_t> out(32);
    for (int i = 0; i < 8; ++i)
        for (int j = 0; j < 4; ++j) out[static_cast<std::size_t>(4 * i + j)] = static_cast<std::uint8_t>(h[i] >> (24 - 8 * j));
    return out;
}

std::vector<std::uint8_t> hmacSha256(const std::string& key, const std::uint8_t* data, std::size_t n) {
    std::vector<std::uint8_t> k(key.begin(), key.end());
    if (k.size() > 64) k = sha256(k.empty() ? 0 : &k[0], k.size());
    k.resize(64, 0);
    std::vector<std::uint8_t> inner(64), outer(64);
    for (int i = 0; i < 64; ++i) inner[static_cast<std::size_t>(i)] = k[static_cast<std::size_t>(i)] ^ 0x36, outer[static_cast<std::size_t>(i)] = k[static_cast<std::size_t>(i)] ^ 0x5c;
    inner.insert(inner.end(), data, data + n);
    const std::vector<std::uint8_t> ih = sha256(&inner[0], inner.size());
    outer.insert(outer.end(), ih.begin(), ih.end());
    return sha256(&outer[0], outer.size());
}

void signControl(std::vector<std::uint8_t>& d, const std::string& key, unsigned source, unsigned destination, long long utcMinute) {
    if (d.size() < 12) return;
    const std::vector<std::uint8_t> m = tagInput(d, source, destination, utcMinute);
    const std::vector<std::uint8_t> t = hmacSha256(key, &m[0], m.size());
    d[9] = t[0], d[10] = t[1], d[11] = t[2];
}

bool controlSigned(const std::vector<std::uint8_t>& d, const std::string& key, unsigned source, unsigned destination, long long utcMinute) {
    if (d.size() < 12) return false;
    for (long long m = utcMinute - 2; m <= utcMinute + 2; ++m) {
        const std::vector<std::uint8_t> in = tagInput(d, source, destination, m);
        const std::vector<std::uint8_t> t = hmacSha256(key, &in[0], in.size());
        if (d[9] == t[0] && d[10] == t[1] && d[11] == t[2]) return true;
    }
    return false;
}

}  // namespace sxlink

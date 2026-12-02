// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Ldpc.cpp
//  Layer:  SpeedX (forward error correction)
//
//  What this file does
//  -------------------
//  Ldpc.h.  Circulants: check k of row r touches bit (k + shift) mod Z of
//  each column on that row.  The core's parity part is fixed (802.11-like):
//      row 0: p0 at shift 1, p1           row 2: p2, p3
//      row 1: p0, p1, p2                   row 3: p0 at shift 1, p3
//  so the sum of the four rows leaves p0 alone (p0 = s0 ^ s1 ^ s2 ^ s3, the
//  rows' information sums), then p1, p2, p3 follow row by row.  Extension
//  parity e_r is the sum of its row's other columns.
// ============================================================================
#include "Ldpc.h"

#include <algorithm>
#include <cmath>

namespace speedx {

LdpcCode::LdpcCode(int z) : z_(z), valid_(false), algorithm_(Algorithm::SumProduct) {
    if (!baseMatrix(z, m_)) return;
    rows_.resize(kRows);
    for (int r = 0; r < kRows; ++r)
        for (int c = 0; c < kCols; ++c)
            if (m_.at(r, c) >= 0) rows_[static_cast<std::size_t>(r)].push_back(std::make_pair(c, m_.at(r, c)));
    valid_ = true;
}

int LdpcCode::txBits(int num, int den) const {
    if (num <= 0 || den <= 0) return maxTxBits();
    const long k = infoBits();
    long n = (k * den + num - 1) / num;
    n = std::max<long>(n, (kInfoCols - kPunctured + kCoreRows) * z_);
    n = std::min<long>(n, maxTxBits());
    return static_cast<int>(n);
}

void LdpcCode::encode(const std::uint8_t* info, std::vector<std::uint8_t>& tx) const {
    const int Z = z_;
    std::vector<std::uint8_t> x(static_cast<std::size_t>(kCols * Z), 0);  // every column's bits
    for (int i = 0; i < kInfoCols * Z; ++i) x[static_cast<std::size_t>(i)] = info[i] & 1;
    // the core rows' information sums
    std::vector<std::uint8_t> s(static_cast<std::size_t>(kCoreRows * Z), 0);
    for (int r = 0; r < kCoreRows; ++r)
        for (std::size_t e = 0; e < rows_[static_cast<std::size_t>(r)].size(); ++e) {
            const int c = rows_[static_cast<std::size_t>(r)][e].first, sh = rows_[static_cast<std::size_t>(r)][e].second;
            if (c >= kInfoCols) continue;
            for (int k = 0; k < Z; ++k) s[static_cast<std::size_t>(r * Z + k)] ^= x[static_cast<std::size_t>(c * Z + (k + sh) % Z)];
        }
    std::uint8_t* p0 = &x[static_cast<std::size_t>(16 * Z)];
    std::uint8_t* p1 = p0 + Z;
    std::uint8_t* p2 = p1 + Z;
    std::uint8_t* p3 = p2 + Z;
    const std::uint8_t *s0 = &s[0], *s1 = s0 + Z, *s2 = s1 + Z, *s3 = s2 + Z;
    for (int k = 0; k < Z; ++k) p0[k] = s0[k] ^ s1[k] ^ s2[k] ^ s3[k];
    for (int k = 0; k < Z; ++k) p1[k] = s0[k] ^ p0[(k + 1) % Z];
    for (int k = 0; k < Z; ++k) p2[k] = s1[k] ^ p0[k] ^ p1[k];
    for (int k = 0; k < Z; ++k) p3[k] = s2[k] ^ p2[k];
    // extension rows
    for (int r = kCoreRows; r < kRows; ++r) {
        std::uint8_t* e = &x[static_cast<std::size_t>((kInfoCols + r) * Z)];
        for (std::size_t q = 0; q < rows_[static_cast<std::size_t>(r)].size(); ++q) {
            const int c = rows_[static_cast<std::size_t>(r)][q].first, sh = rows_[static_cast<std::size_t>(r)][q].second;
            if (c == kInfoCols + r) continue;
            for (int k = 0; k < Z; ++k) e[k] ^= x[static_cast<std::size_t>(c * Z + (k + sh) % Z)];
        }
    }
    tx.assign(x.begin() + kPunctured * Z, x.end());
}

bool LdpcCode::decode(const float* llr, std::size_t n, std::vector<std::uint8_t>& info, int maxIterations, int* iterationsOut,
                      std::vector<float>* posterior) const {
    const int Z = z_;
    const std::size_t N = static_cast<std::size_t>(kCols * Z);
    std::vector<float> L(N, 0.0f);
    n = std::min(n, static_cast<std::size_t>(maxTxBits()));
    for (std::size_t i = 0; i < n; ++i) L[static_cast<std::size_t>(kPunctured * Z) + i] = llr[i];
    // rows in use: the core and every extension row whose parity column has a bit sent
    int rowsUsed = kCoreRows;
    for (int r = kCoreRows; r < kRows; ++r)
        if (static_cast<std::size_t>((kInfoCols + r - kPunctured) * Z) < n) rowsUsed = r + 1;
    // check-to-variable messages, per row, per edge, per k
    std::vector<std::vector<float> > R(static_cast<std::size_t>(rowsUsed));
    for (int r = 0; r < rowsUsed; ++r) R[static_cast<std::size_t>(r)].assign(rows_[static_cast<std::size_t>(r)].size() * static_cast<std::size_t>(Z), 0.0f);
    const float alpha = 0.75f;
    std::vector<float> q(64), ph(64);
    int it = 0;
    bool ok = false;
    for (it = 1; it <= maxIterations && !ok; ++it) {
        for (int r = 0; r < rowsUsed; ++r) {
            const std::vector<std::pair<int, int> >& edges = rows_[static_cast<std::size_t>(r)];
            const std::size_t d = edges.size();
            if (q.size() < d) q.resize(d), ph.resize(d);
            float* Rr = &R[static_cast<std::size_t>(r)][0];
            for (int k = 0; k < Z; ++k) {
                // inputs: q[e] = L[v] - R_old
                for (std::size_t e = 0; e < d; ++e) {
                    const std::size_t v = static_cast<std::size_t>(edges[e].first * Z + (k + edges[e].second) % Z);
                    q[e] = L[v] - Rr[e * static_cast<std::size_t>(Z) + static_cast<std::size_t>(k)];
                }
                if (algorithm_ == Algorithm::MinSum) {
                    float min1 = 1e30f, min2 = 1e30f;
                    std::size_t at = 0;
                    int sign = 0;
                    for (std::size_t e = 0; e < d; ++e) {
                        const float a = std::fabs(q[e]);
                        if (q[e] < 0) sign ^= 1;
                        if (a < min1) {
                            min2 = min1;
                            min1 = a;
                            at = e;
                        } else if (a < min2) {
                            min2 = a;
                        }
                    }
                    for (std::size_t e = 0; e < d; ++e) {
                        const float mag = alpha * (e == at ? min2 : min1);
                        const float m = (sign ^ (q[e] < 0 ? 1 : 0)) ? -mag : mag;
                        Rr[e * static_cast<std::size_t>(Z) + static_cast<std::size_t>(k)] = m;
                        L[static_cast<std::size_t>(edges[e].first * Z + (k + edges[e].second) % Z)] = q[e] + m;
                    }
                } else {
                    // sum-product: phi(x) = -log(tanh(x / 2)), its own inverse
                    float total = 0;
                    int sign = 0;
                    for (std::size_t e = 0; e < d; ++e) {
                        const float a = std::min(std::max(std::fabs(q[e]), 1e-7f), 30.0f);
                        ph[e] = -std::log(std::tanh(a * 0.5f));
                        total += ph[e];
                        if (q[e] < 0) sign ^= 1;
                    }
                    for (std::size_t e = 0; e < d; ++e) {
                        const float x = std::max(total - ph[e], 1e-7f);
                        float mag = -std::log(std::tanh(x * 0.5f));
                        mag = std::min(mag, 30.0f);
                        const float m = (sign ^ (q[e] < 0 ? 1 : 0)) ? -mag : mag;
                        Rr[e * static_cast<std::size_t>(Z) + static_cast<std::size_t>(k)] = m;
                        L[static_cast<std::size_t>(edges[e].first * Z + (k + edges[e].second) % Z)] = q[e] + m;
                    }
                }
            }
        }
        // every check in use holds?
        ok = true;
        for (int r = 0; r < rowsUsed && ok; ++r) {
            const std::vector<std::pair<int, int> >& edges = rows_[static_cast<std::size_t>(r)];
            for (int k = 0; k < Z && ok; ++k) {
                int par = 0;
                for (std::size_t e = 0; e < edges.size(); ++e)
                    par ^= L[static_cast<std::size_t>(edges[e].first * Z + (k + edges[e].second) % Z)] < 0 ? 1 : 0;
                ok = par == 0;
            }
        }
    }
    if (iterationsOut) *iterationsOut = it - 1;
    info.resize(static_cast<std::size_t>(kInfoCols * Z));
    for (int i = 0; i < kInfoCols * Z; ++i) info[static_cast<std::size_t>(i)] = L[static_cast<std::size_t>(i)] < 0 ? 1 : 0;
    if (posterior) posterior->assign(L.begin() + static_cast<long>(kPunctured * Z), L.begin() + static_cast<long>(kPunctured * Z) + static_cast<long>(n));
    return ok;
}

}  // namespace speedx

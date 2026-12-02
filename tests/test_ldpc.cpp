// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_ldpc.cpp
//  Layer:  Tests (SpeedX LDPC)
//
//  What this file does
//  -------------------
//  Self-checking test of SpeedX's LDPC code (src/speedx/Ldpc.h):
//    - both lifting sizes load; every row of a codeword's parity holds
//      (decoded at once from clean LLRs), for random information;
//    - the PEXIT tool: BI-AWGN thresholds near the known limits for the
//      generated protograph (rate 1/2 under 1 dB, rate 8/9 under 4 dB);
//    - each rate (8/9 ... 1/4) decodes every frame 1.5 dB above its
//      threshold (K = 4096, 20 frames a rate);
//    - incremental redundancy: on a channel where rate 1/2 sits at 2 dB
//      (rate 8/9 about -0.5 dB), a codeword fails at 8/9 and decodes once its
//      next columns (rate 1/2) are added to the same received bits.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "speedx/Ldpc.h"
#include "speedx/LdpcDesign.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string fmt(const char* f, double a, double b = 0) {
    char buf[128];
    std::snprintf(buf, sizeof buf, f, a, b);
    return buf;
}

int rowsFor(int z, int n) {
    int rows = speedx::kCoreRows;
    for (int r = speedx::kCoreRows; r < speedx::kRows; ++r)
        if ((speedx::kInfoCols + r - speedx::kPunctured) * z < n) rows = r + 1;
    return rows;
}

}  // namespace

int main() {
    std::mt19937 rng(42);
    std::normal_distribution<double> gauss(0, 1);
    const std::vector<int> sizes = speedx::liftingSizes();
    check(sizes.size() == 2 && sizes[0] == 64 && sizes[1] == 256, "lifting sizes 64 and 256 (K = 1024, 4096)");

    // ---- clean codewords: every check holds
    for (std::size_t s = 0; s < sizes.size(); ++s) {
        speedx::LdpcCode code(sizes[s]);
        bool ok = code.valid();
        for (int t = 0; t < 5 && ok; ++t) {
            std::vector<std::uint8_t> info(static_cast<std::size_t>(code.infoBits())), tx, out;
            for (std::size_t i = 0; i < info.size(); ++i) info[i] = static_cast<std::uint8_t>(rng() & 1);
            code.encode(&info[0], tx);
            std::vector<float> llr(tx.size());
            for (std::size_t i = 0; i < tx.size(); ++i) llr[i] = tx[i] ? -10.0f : 10.0f;
            int it = 0;
            ok = tx.size() == static_cast<std::size_t>(code.maxTxBits()) && code.decode(&llr[0], llr.size(), out, 50, &it) && out == info && it == 1;
        }
        check(ok, fmt("Z = %.0f: encoded codewords satisfy every check (decoded in one pass)", sizes[s]));
    }

    // ---- thresholds
    speedx::BaseMatrix m;
    speedx::baseMatrix(256, m);
    speedx::Protograph p(static_cast<std::size_t>(speedx::kRows * speedx::kCols), 0);
    for (std::size_t i = 0; i < p.size(); ++i) p[i] = m.shift[i] >= 0 ? 1 : 0;
    const double t89 = speedx::pexitThreshold(p, speedx::kCoreRows), t12 = speedx::pexitThreshold(p, 18), t14 = speedx::pexitThreshold(p, speedx::kRows);
    check(t89 < 4 && t12 < 1 && t14 < 0, "PEXIT thresholds: rate 8/9 under 4 dB, 1/2 under 1 dB, 1/4 under 0 dB",
          fmt("8/9 %.2f dB, 1/2 %.2f dB", t89, t12) + fmt(", 1/4 %.2f dB", t14));

    // ---- each rate 1.5 dB above its threshold (K = 4096)
    speedx::LdpcCode code(256);
    const int rates[7][2] = {{8, 9}, {5, 6}, {3, 4}, {2, 3}, {1, 2}, {1, 3}, {1, 4}};
    for (int k = 0; k < 7; ++k) {
        const int n = code.txBits(rates[k][0], rates[k][1]), K = code.infoBits();
        const double R = static_cast<double>(K) / n, thr = speedx::pexitThreshold(p, rowsFor(256, n));
        const double eb = thr + 1.5, sigma = std::sqrt(1 / (2 * R * std::pow(10.0, eb / 10)));
        int good = 0;
        for (int f = 0; f < 20; ++f) {
            std::vector<std::uint8_t> info(static_cast<std::size_t>(K)), tx, out;
            for (std::size_t i = 0; i < info.size(); ++i) info[i] = static_cast<std::uint8_t>(rng() & 1);
            code.encode(&info[0], tx);
            std::vector<float> llr(static_cast<std::size_t>(n));
            for (int i = 0; i < n; ++i) {
                const double y = (tx[static_cast<std::size_t>(i)] ? -1.0 : 1.0) + sigma * gauss(rng);
                llr[static_cast<std::size_t>(i)] = static_cast<float>(2 * y / (sigma * sigma));
            }
            good += code.decode(&llr[0], llr.size(), out) && out == info;
        }
        check(good == 20, fmt("rate %.0f/", rates[k][0]) + std::to_string(rates[k][1]) + fmt(" decodes 20/20 at %.2f dB (threshold + 1.5)", eb),
              std::to_string(good) + "/20");
    }

    // ---- incremental redundancy: fail at 8/9, decode with more columns
    {
        const int K = code.infoBits(), nHigh = code.txBits(8, 9), nLow = code.txBits(1, 2);
        const double esn0 = 0.5 * std::pow(10.0, 2.0 / 10);  // per coded bit: Eb/N0 2 dB at rate 1/2 (about -0.5 dB at 8/9)
        const double sigma = std::sqrt(1 / (2 * esn0));
        std::vector<std::uint8_t> info(static_cast<std::size_t>(K)), tx, out;
        for (std::size_t i = 0; i < info.size(); ++i) info[i] = static_cast<std::uint8_t>(rng() & 1);
        code.encode(&info[0], tx);
        std::vector<float> llr(static_cast<std::size_t>(nLow));
        for (int i = 0; i < nLow; ++i) {
            const double y = (tx[static_cast<std::size_t>(i)] ? -1.0 : 1.0) + sigma * gauss(rng);
            llr[static_cast<std::size_t>(i)] = static_cast<float>(2 * y / (sigma * sigma));
        }
        const bool high = code.decode(&llr[0], static_cast<std::size_t>(nHigh), out) && out == info;
        const bool low = code.decode(&llr[0], static_cast<std::size_t>(nLow), out) && out == info;
        check(!high && low, "incremental redundancy: lost at rate 8/9, decoded when the rate-1/2 columns are added",
              std::string(high ? "8/9 decoded" : "8/9 failed") + (low ? ", 1/2 decoded" : ", 1/2 failed"));
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/LdpcDesign.cpp
//  Layer:  SpeedX (designing the LDPC family)
//
//  What this file does
//  -------------------
//  LdpcDesign.h.  PEXIT: mutual information on every edge of the
//  protograph, J(s) = (1 - 2^(-H1 s^(2 H2)))^H3 (H1 0.3073, H2 0.8935,
//  H3 1.1064) and its inverse; channel sigma^2 = 8 R Eb/N0 for each column
//  sent; converged when every column's a-posteriori information exceeds
//  1 - 1e-5 within 400 iterations.
// ============================================================================
#include "LdpcDesign.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <random>
#include <sstream>
#include <thread>

namespace speedx {

namespace {

const double H1 = 0.3073, H2 = 0.8935, H3 = 1.1064;
// every information column reaches this many rows as early as the rows allow (an error-floor guard)
const int kMinInfoDegree = 4;

double J(double s) {
    if (s <= 0) return 0;
    if (s > 30) return 1;
    return std::pow(1 - std::pow(2.0, -H1 * std::pow(s, 2 * H2)), H3);
}

double Jinv(double I) {
    if (I <= 0) return 0;
    if (I >= 1 - 1e-12) return 30;
    return std::pow(-1 / H1 * std::log2(1 - std::pow(I, 1 / H3)), 1 / (2 * H2));
}

int colsReached(int rowsUsed) { return kInfoCols + rowsUsed; }  // info + core parity + extension columns up to here

bool converges(const Protograph& p, int rowsUsed, double ebn0dB) {
    const int cols = colsReached(rowsUsed);
    const double R = protographRate(rowsUsed);
    const double s2 = 8 * R * std::pow(10.0, ebn0dB / 10);
    // edges
    std::vector<int> er, ec;
    for (int r = 0; r < rowsUsed; ++r)
        for (int c = 0; c < cols; ++c)
            if (p[static_cast<std::size_t>(r * kCols + c)]) er.push_back(r), ec.push_back(c);
    const std::size_t E = er.size();
    std::vector<double> iv(E, 0), ic(E, 0);
    std::vector<double> sumC(static_cast<std::size_t>(cols)), sumR(static_cast<std::size_t>(rowsUsed));
    for (int it = 0; it < 400; ++it) {
        // variable to check: J( sqrt( sum_other Jinv(ic)^2 + ch ) )
        std::fill(sumC.begin(), sumC.end(), 0.0);
        for (std::size_t e = 0; e < E; ++e) {
            const double j = Jinv(ic[e]);
            sumC[static_cast<std::size_t>(ec[e])] += j * j;
        }
        for (std::size_t e = 0; e < E; ++e) {
            const double ch = ec[e] < kPunctured ? 0 : s2;
            const double j = Jinv(ic[e]);
            iv[e] = J(std::sqrt(std::max(0.0, sumC[static_cast<std::size_t>(ec[e])] - j * j + ch)));
        }
        // check to variable: 1 - J( sqrt( sum_other Jinv(1 - iv)^2 ) )
        std::fill(sumR.begin(), sumR.end(), 0.0);
        for (std::size_t e = 0; e < E; ++e) {
            const double j = Jinv(1 - iv[e]);
            sumR[static_cast<std::size_t>(er[e])] += j * j;
        }
        for (std::size_t e = 0; e < E; ++e) {
            const double j = Jinv(1 - iv[e]);
            ic[e] = 1 - J(std::sqrt(std::max(0.0, sumR[static_cast<std::size_t>(er[e])] - j * j)));
        }
        // a posteriori
        std::fill(sumC.begin(), sumC.end(), 0.0);
        for (std::size_t e = 0; e < E; ++e) {
            const double j = Jinv(ic[e]);
            sumC[static_cast<std::size_t>(ec[e])] += j * j;
        }
        bool all = true;
        for (int c = 0; c < cols && all; ++c) {
            const double ch = c < kPunctured ? 0 : s2;
            all = J(std::sqrt(sumC[static_cast<std::size_t>(c)] + ch)) > 1 - 1e-5;
        }
        if (all) return true;
    }
    return false;
}

}  // namespace

double protographRate(int rowsUsed) { return static_cast<double>(kInfoCols) / (colsReached(rowsUsed) - kPunctured); }

Protograph fixedProtograph() {
    Protograph p(static_cast<std::size_t>(kRows * kCols), 0);
    const int core[][2] = {{0, 16}, {1, 16}, {3, 16}, {0, 17}, {1, 17}, {1, 18}, {2, 18}, {2, 19}, {3, 19}};
    for (std::size_t i = 0; i < sizeof core / sizeof core[0]; ++i) p[static_cast<std::size_t>(core[i][0] * kCols + core[i][1])] = 1;
    for (int e = 0; e < kExtRows; ++e) p[static_cast<std::size_t>((kCoreRows + e) * kCols + kInfoCols + kCoreRows + e)] = 1;
    return p;
}

double pexitThreshold(const Protograph& p, int rowsUsed, double lo, double hi, double step) {
    if (!converges(p, rowsUsed, hi)) return hi + 1;
    while (hi - lo > step) {
        const double mid = (lo + hi) / 2;
        if (converges(p, rowsUsed, mid)) hi = mid;
        else lo = mid;
    }
    return hi;
}

namespace {

// The best of `count` candidates (evaluated on every core); make(i, rng) builds candidate i.
Protograph bestOf(int count, std::uint32_t seed, int rowsUsed, double hi, std::function<Protograph(std::mt19937&)> make, double& bestThr) {
    std::mutex m;
    Protograph best;
    bestThr = 1e9;
    std::atomic<int> next(0);
    const unsigned threads = std::max(1u, std::thread::hardware_concurrency());
    std::vector<std::thread> pool;
    for (unsigned t = 0; t < threads; ++t)
        pool.push_back(std::thread([&, t]() {
            for (int i; (i = next++) < count;) {
                std::mt19937 rng(seed + 7919u * static_cast<std::uint32_t>(i) + t * 0u);
                const Protograph cand = make(rng);
                const double thr = pexitThreshold(cand, rowsUsed, -2, hi, 0.02);
                std::lock_guard<std::mutex> lock(m);
                if (thr < bestThr) {
                    bestThr = thr;
                    best = cand;
                }
            }
        }));
    for (std::size_t i = 0; i < pool.size(); ++i) pool[i].join();
    return best;
}

}  // namespace

Protograph designProtograph(std::uint32_t seed, DesignReport& report, int coreCandidates, int rowCandidates,
                            std::function<void(const std::string&)> progress) {
    const Protograph fixed = fixedProtograph();
    report.threshold.assign(static_cast<std::size_t>(kRows + 1), 0);
    // the core's information part: the punctured columns on every core row, the others at random (each column at least once)
    double thr = 0;
    Protograph p = bestOf(coreCandidates, seed, kCoreRows, 12, [&fixed](std::mt19937& rng) {
        Protograph c(fixed);
        std::uniform_real_distribution<double> u(0, 1);
        const double density = 0.55 + 0.45 * u(rng);
        for (int col = 0; col < kInfoCols; ++col) {
            bool any = false;
            for (int r = 0; r < kCoreRows; ++r) {
                const bool on = u(rng) < (col < kPunctured ? 0.75 : density);
                c[static_cast<std::size_t>(r * kCols + col)] = on ? 1 : 0;
                any = any || on;
            }
            if (!any) c[static_cast<std::size_t>((rng() % kCoreRows) * kCols + col)] = 1;
        }
        // a check with two never-sent inputs tells nothing at first: some core row must hold exactly one of
        // them, or decoding cannot start (each punctured column on two rows at least)
        bool single = false;
        int deg0 = 0, deg1 = 0;
        for (int r = 0; r < kCoreRows; ++r) {
            const bool a = c[static_cast<std::size_t>(r * kCols)] != 0, b = c[static_cast<std::size_t>(r * kCols + 1)] != 0;
            single = single || (a != b);
            deg0 += a, deg1 += b;
        }
        if (!single || deg0 < 2 || deg1 < 2) {
            c[0] = 1, c[1] = 0, c[static_cast<std::size_t>(kCols)] = 0, c[static_cast<std::size_t>(kCols + 1)] = 1;
            c[static_cast<std::size_t>(2 * kCols)] = 1, c[static_cast<std::size_t>(3 * kCols + 1)] = 1;
        }
        return c;
    }, thr);
    report.threshold[kCoreRows] = thr;
    if (progress) {
        char b[96];
        std::snprintf(b, sizeof b, "core (rate %.3f): threshold %.2f dB", protographRate(kCoreRows), thr);
        progress(b);
    }
    // the extension rows, one at a time
    for (int e = 0; e < kExtRows; ++e) {
        const int row = kCoreRows + e;
        const double hiNow = std::min(12.0, thr + 0.5);
        const Protograph base(p);
        // information columns still on fewer than kMinInfoDegree rows: a low-degree information column beside the degree-2
        // parity chain makes low-weight codewords (an error floor the threshold analysis cannot see)
        std::vector<int> needy;
        for (int col = kPunctured; col < kInfoCols; ++col) {
            int deg = 0;
            for (int r = 0; r < row; ++r) deg += base[static_cast<std::size_t>(r * kCols + col)];
            if (deg < kMinInfoDegree) needy.push_back(col);
        }
        p = bestOf(rowCandidates, seed + 1000003u * static_cast<std::uint32_t>(e + 1), row + 1, hiNow, [&base, row, &needy](std::mt19937& rng) {
            Protograph c(base);
            // weight 2..7 over the information and core parity columns, usually with a punctured column, and up
            // to three of the information columns that still need rows
            const int w = 2 + static_cast<int>(rng() % 6);
            if (rng() % 4 != 0) c[static_cast<std::size_t>(row * kCols + static_cast<int>(rng() % kPunctured))] = 1;
            int placed = 0;
            for (int k = 0; k < 3 && !needy.empty(); ++k) {
                std::uint8_t& cell = c[static_cast<std::size_t>(row * kCols + needy[rng() % needy.size()])];
                if (!cell) {
                    cell = 1;
                    ++placed;
                }
            }
            for (int guard = 0; placed < w && guard < 200; ++guard) {
                const int col = static_cast<int>(rng() % (kInfoCols + kCoreRows));
                std::uint8_t& cell = c[static_cast<std::size_t>(row * kCols + col)];
                if (!cell) {
                    cell = 1;
                    ++placed;
                }
            }
            return c;
        }, thr);
        report.threshold[static_cast<std::size_t>(row + 1)] = thr;
        if (progress) {
            char b[96];
            std::snprintf(b, sizeof b, "row %d (rate %.3f): threshold %.2f dB", row, protographRate(row + 1), thr);
            progress(b);
        }
    }
    return p;
}

BaseMatrix lift(const Protograph& p, int z, std::uint32_t seed, int& fourCycles) {
    BaseMatrix m;
    m.z = z;
    m.shift.assign(static_cast<std::size_t>(kRows * kCols), -1);
    // the fixed shifts: core parity (Ldpc.cpp) and the extension diagonal
    const int core[][3] = {{0, 16, 1}, {1, 16, 0}, {3, 16, 1}, {0, 17, 0}, {1, 17, 0}, {1, 18, 0}, {2, 18, 0}, {2, 19, 0}, {3, 19, 0}};
    for (std::size_t i = 0; i < sizeof core / sizeof core[0]; ++i) m.shift[static_cast<std::size_t>(core[i][0] * kCols + core[i][1])] = core[i][2] % z;
    for (int e = 0; e < kExtRows; ++e) m.shift[static_cast<std::size_t>((kCoreRows + e) * kCols + kInfoCols + kCoreRows + e)] = 0;
    std::mt19937 rng(seed);
    fourCycles = 0;
    auto S = [&m](int r, int c) { return m.shift[static_cast<std::size_t>(r * kCols + c)]; };
    const int width = kInfoCols + kCoreRows;  // (extension parity columns have degree 1: no cycles)
    std::vector<long> c4(static_cast<std::size_t>(z)), c6(static_cast<std::size_t>(z));
    for (int r = 0; r < kRows; ++r)
        for (int c = 0; c < width; ++c) {
            if (!p[static_cast<std::size_t>(r * kCols + c)] || S(r, c) >= 0) continue;
            std::fill(c4.begin(), c4.end(), 0);
            std::fill(c6.begin(), c6.end(), 0);
            // the shifts that would close a cycle through (r, c) with what is placed:
            //   4-cycle r-c-r2-c2-r: s = a + b - d;   6-cycle r-c-r2-c3-r3-c2-r: s = a - b + d - e + f
            for (int r2 = 0; r2 < kRows; ++r2) {
                if (r2 == r || S(r2, c) < 0) continue;
                const int a = S(r2, c);
                for (int c2 = 0; c2 < width; ++c2) {
                    if (c2 == c || S(r, c2) < 0 || S(r2, c2) < 0) continue;
                    ++c4[static_cast<std::size_t>(((a + S(r, c2) - S(r2, c2)) % z + 2 * z) % z)];
                }
                for (int c3 = 0; c3 < width; ++c3) {
                    if (c3 == c || S(r2, c3) < 0) continue;
                    const int b = S(r2, c3);
                    for (int r3 = 0; r3 < kRows; ++r3) {
                        if (r3 == r || r3 == r2 || S(r3, c3) < 0) continue;
                        const int d = S(r3, c3);
                        for (int c2 = 0; c2 < width; ++c2) {
                            if (c2 == c || c2 == c3 || S(r, c2) < 0 || S(r3, c2) < 0) continue;
                            const long v = static_cast<long>(a) - b + d - S(r3, c2) + S(r, c2);
                            ++c6[static_cast<std::size_t>((v % z + 2L * z) % z)];
                        }
                    }
                }
            }
            // the fewest 4-cycles, then the fewest 6-cycles, ties at random
            long bestScore = -1;
            int best = 0, ties = 0;
            for (int v = 0; v < z; ++v) {
                const long score = c4[static_cast<std::size_t>(v)] * 1000000L + c6[static_cast<std::size_t>(v)];
                if (bestScore < 0 || score < bestScore) {
                    bestScore = score;
                    best = v;
                    ties = 1;
                } else if (score == bestScore && rng() % static_cast<unsigned>(++ties) == 0) {
                    best = v;
                }
            }
            m.shift[static_cast<std::size_t>(r * kCols + c)] = best;
            fourCycles += static_cast<int>(c4[static_cast<std::size_t>(best)]);
        }
    return m;
}

std::string tablesSource(const Protograph& p, const std::vector<BaseMatrix>& lifted, const DesignReport& report) {
    std::ostringstream o;
    o << "// ============================================================================\n"
         "//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.\n"
         "//  SPDX-License-Identifier: MIT\n"
         "// ----------------------------------------------------------------------------\n"
         "//  File:   src/speedx/LdpcTables.cpp   (generated by tools/ldpc-design.cpp)\n"
         "//  Layer:  SpeedX (forward error correction)\n"
         "//\n"
         "//  What this file does\n"
         "//  -------------------\n"
         "//  SpeedX's LDPC base matrices: the protograph found by the design tool and\n"
         "//  its circulant shifts per lifting size (-1 = no edge).  Do not edit by\n"
         "//  hand: run bin/ldpc-design again.  Thresholds (BI-AWGN, Eb/N0 dB):\n";
    for (int r = kCoreRows; r <= kRows; ++r) {
        char b[96];
        std::snprintf(b, sizeof b, "//    rate %.3f (%2d rows): %.2f dB\n", protographRate(r), r, report.threshold[static_cast<std::size_t>(r)]);
        o << b;
    }
    o << "// ============================================================================\n"
         "#include \"Ldpc.h\"\n\nnamespace speedx {\n\nnamespace {\n\n";
    (void)p;
    for (std::size_t i = 0; i < lifted.size(); ++i) {
        o << "const int kShift" << lifted[i].z << "[" << kRows * kCols << "] = {\n";
        for (int r = 0; r < kRows; ++r) {
            o << "   ";
            for (int c = 0; c < kCols; ++c) o << " " << lifted[i].at(r, c) << ",";
            o << "\n";
        }
        o << "};\n\n";
    }
    o << "}  // namespace\n\nstd::vector<int> liftingSizes() {\n    std::vector<int> z;\n";
    for (std::size_t i = 0; i < lifted.size(); ++i) o << "    z.push_back(" << lifted[i].z << ");\n";
    o << "    return z;\n}\n\nbool baseMatrix(int z, BaseMatrix& out) {\n    const int* t = 0;\n";
    for (std::size_t i = 0; i < lifted.size(); ++i) o << "    if (z == " << lifted[i].z << ") t = kShift" << lifted[i].z << ";\n";
    o << "    if (!t) return false;\n    out.z = z;\n    out.shift.assign(t, t + kRows * kCols);\n    return true;\n}\n\n}  // namespace speedx\n";
    return o.str();
}

}  // namespace speedx

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tools/ldpc-curve.cpp
//  Layer:  Tools (SpeedX)
//
//  What this file does
//  -------------------
//  Frame error rate of SpeedX's LDPC code against Eb/N0 (BPSK, AWGN): for
//  each rate and Eb/N0, codewords of random bits until `errors` frames fail
//  or `frames` were sent.  Also the protograph's threshold for that rate
//  (PEXIT), so the gap of the real code to it shows.  One line a point:
//      z rate ebn0_db frames failed fer mean_iterations threshold_db
//
//      ldpc-curve Z "1/4,1/2,3/4,8/9" "0,0.5,1,1.5" [FRAMES [ERRORS [SEED]]]
// ============================================================================
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "speedx/Ldpc.h"
#include "speedx/LdpcDesign.h"

namespace {

std::vector<std::string> split(const std::string& s, char c) {
    std::vector<std::string> out;
    std::size_t at = 0;
    while (true) {
        const std::size_t e = s.find(c, at);
        out.push_back(s.substr(at, e == std::string::npos ? std::string::npos : e - at));
        if (e == std::string::npos) break;
        at = e + 1;
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: ldpc-curve Z \"1/4,1/2,...\" \"EBN0,...\" [FRAMES [ERRORS [SEED]]]\n");
        return 2;
    }
    const int z = std::atoi(argv[1]);
    const int maxFrames = argc > 4 ? std::atoi(argv[4]) : 2000, maxErrors = argc > 5 ? std::atoi(argv[5]) : 50;
    std::mt19937 rng(argc > 6 ? static_cast<unsigned>(std::atoi(argv[6])) : 1u);
    speedx::LdpcCode code(z);
    speedx::BaseMatrix m;
    if (!code.valid() || !speedx::baseMatrix(z, m)) {
        std::fprintf(stderr, "no tables for Z = %d (run bin/ldpc-design)\n", z);
        return 1;
    }
    speedx::Protograph p(static_cast<std::size_t>(speedx::kRows * speedx::kCols), 0);
    for (std::size_t i = 0; i < p.size(); ++i) p[i] = m.shift[i] >= 0 ? 1 : 0;
    std::printf("# z rate ebn0_db frames failed fer mean_iterations threshold_db\n");
    const std::vector<std::string> rates = split(argv[2], ','), ebs = split(argv[3], ',');
    std::normal_distribution<double> gauss(0, 1);
    for (std::size_t ri = 0; ri < rates.size(); ++ri) {
        const std::vector<std::string> nd = split(rates[ri], '/');
        if (nd.size() != 2) continue;
        const int num = std::atoi(nd[0].c_str()), den = std::atoi(nd[1].c_str());
        const int n = code.txBits(num, den), K = code.infoBits();
        const double R = static_cast<double>(K) / n;
        // rows the decoder uses for n bits (as Ldpc.cpp)
        int rowsUsed = speedx::kCoreRows;
        for (int r = speedx::kCoreRows; r < speedx::kRows; ++r)
            if ((speedx::kInfoCols + r - speedx::kPunctured) * z < n) rowsUsed = r + 1;
        const double thr = speedx::pexitThreshold(p, rowsUsed);
        for (std::size_t ei = 0; ei < ebs.size(); ++ei) {
            const double eb = std::atof(ebs[ei].c_str());
            const double sigma = std::sqrt(1 / (2 * R * std::pow(10.0, eb / 10)));
            int frames = 0, failed = 0;
            long iters = 0;
            std::vector<std::uint8_t> info(static_cast<std::size_t>(K)), tx, out;
            std::vector<float> llr(static_cast<std::size_t>(n));
            while (frames < maxFrames && failed < maxErrors) {
                for (int i = 0; i < K; ++i) info[static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(rng() & 1);
                code.encode(&info[0], tx);
                for (int i = 0; i < n; ++i) {
                    const double y = (tx[static_cast<std::size_t>(i)] ? -1.0 : 1.0) + sigma * gauss(rng);
                    llr[static_cast<std::size_t>(i)] = static_cast<float>(2 * y / (sigma * sigma));
                }
                int it = 0;
                const bool ok = code.decode(&llr[0], static_cast<std::size_t>(n), out, 50, &it) && out == info;
                ++frames;
                iters += it;
                if (!ok) ++failed;
            }
            std::printf("%d %d/%d %.2f %d %d %.4f %.1f %.2f\n", z, num, den, eb, frames, failed, static_cast<double>(failed) / frames,
                        static_cast<double>(iters) / frames, thr);
            std::fflush(stdout);
        }
    }
    return 0;
}

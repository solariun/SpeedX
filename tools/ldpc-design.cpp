// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tools/ldpc-design.cpp
//  Layer:  Tools (SpeedX)
//
//  What this file does
//  -------------------
//  Designs SpeedX's LDPC family and writes src/speedx/LdpcTables.cpp:
//  the protograph (src/speedx/LdpcDesign.h: PEXIT thresholds, greedy row
//  search), then its liftings for Z = 64 and 256 (no 4-cycles).
//
//      ldpc-design OUT.cpp [SEED [CORE_CANDIDATES ROW_CANDIDATES]]
//      LDPC_RELIFT=1 ldpc-design OUT.cpp [SEED]   (the current protograph, lifted again)
// ============================================================================
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include "speedx/LdpcDesign.h"

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: ldpc-design OUT.cpp [SEED [CORE_CANDIDATES ROW_CANDIDATES]]\n");
        return 2;
    }
    const std::uint32_t seed = argc > 2 ? static_cast<std::uint32_t>(std::atoi(argv[2])) : 20261201u;
    const int coreN = argc > 4 ? std::atoi(argv[3]) : 3000, rowN = argc > 4 ? std::atoi(argv[4]) : 400;
    speedx::DesignReport report;
    speedx::Protograph p;
    speedx::BaseMatrix current;
    if (std::getenv("LDPC_RELIFT") && speedx::baseMatrix(256, current)) {
        // keep the protograph of the tables built in, lift it again
        p.assign(static_cast<std::size_t>(speedx::kRows * speedx::kCols), 0);
        for (std::size_t i = 0; i < p.size(); ++i) p[i] = current.shift[i] >= 0 ? 1 : 0;
        report.threshold.assign(static_cast<std::size_t>(speedx::kRows + 1), 0);
        for (int r = speedx::kCoreRows; r <= speedx::kRows; ++r) report.threshold[static_cast<std::size_t>(r)] = speedx::pexitThreshold(p, r);
        std::printf("relifting the protograph of the current tables\n");
    } else {
        p = speedx::designProtograph(seed, report, coreN, rowN, [](const std::string& s) {
            std::printf("%s\n", s.c_str());
            std::fflush(stdout);
        });
    }
    std::vector<speedx::BaseMatrix> lifted;
    const int sizes[2] = {64, 256};
    for (int i = 0; i < 2; ++i) {
        int cycles = 0;
        lifted.push_back(speedx::lift(p, sizes[i], seed + static_cast<std::uint32_t>(sizes[i]), cycles));
        std::printf("Z = %d: %d four-cycles left (six-cycles minimised)\n", sizes[i], cycles);
    }
    std::ofstream out(argv[1]);
    out << speedx::tablesSource(p, lifted, report);
    if (!out) {
        std::fprintf(stderr, "cannot write %s\n", argv[1]);
        return 1;
    }
    std::printf("wrote %s\n", argv[1]);
    return 0;
}

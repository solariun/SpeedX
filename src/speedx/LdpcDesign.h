// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/LdpcDesign.h
//  Layer:  SpeedX (designing the LDPC family)
//
//  What this file does
//  -------------------
//  The tools that design SpeedX's LDPC code (tools/ldpc-design.cpp runs
//  them and writes LdpcTables.cpp), kept as a library so they can be tested
//  and reused:
//    - pexitThreshold(): the decoding threshold of a protograph on the
//      binary-input AWGN channel (Eb/N0, dB), by protograph EXIT analysis
//      (Liva and Chiani) with the usual J-function approximation;
//    - designProtograph(): the core's information part by random search,
//      then each extension row in turn by a greedy search (the candidate
//      that lowers the threshold at that row's rate the most), each row
//      taking up to three information columns still on fewer than 4 rows
//      (low-degree information columns cause an error floor);
//    - lift(): circulant shifts for a lifting size: each shift chosen, in
//      turn, to close no 4-cycle and as few 6-cycles as possible with the
//      shifts already placed;
//    - tablesSource(): LdpcTables.cpp for a protograph and its liftings.
// ============================================================================
#ifndef SPEEDX_SPEEDX_LDPCDESIGN_H
#define SPEEDX_SPEEDX_LDPCDESIGN_H

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "Ldpc.h"

namespace speedx {

// A protograph: kRows x kCols, 1 = an edge (row-major).
typedef std::vector<std::uint8_t> Protograph;

// The parts every SpeedX protograph has: the core parity structure and the
// extension parity diagonal.
Protograph fixedProtograph();

// The threshold (Eb/N0 dB) of the sub-protograph made of the first
// `rowsUsed` rows (and the columns they reach): punctured columns get no
// channel; the rate is 16 / the columns sent.  Searched in [lo, hi] dB to
// `step`; hi + 1 when it does not converge at hi.
double pexitThreshold(const Protograph& p, int rowsUsed, double lo = -2, double hi = 12, double step = 0.02);
// The rate of the first rowsUsed rows: 16 / (columns sent).
double protographRate(int rowsUsed);

struct DesignReport {
    std::vector<double> threshold;  // per rowsUsed (index = rows used, from kCoreRows)
};
// Designs the information part of the core and the extension rows.
// progress, when given, is told each row's result.
Protograph designProtograph(std::uint32_t seed, DesignReport& report, int coreCandidates = 3000, int rowCandidates = 400,
                            std::function<void(const std::string&)> progress = std::function<void(const std::string&)>());

// Shifts for each edge (BaseMatrix.shift, -1 elsewhere).  fourCycles gets
// the number that could not be avoided.
BaseMatrix lift(const Protograph& p, int z, std::uint32_t seed, int& fourCycles);

// The C++ source of LdpcTables.cpp.
std::string tablesSource(const Protograph& p, const std::vector<BaseMatrix>& lifted, const DesignReport& report);

}  // namespace speedx

#endif

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Ladder.h
//  Layer:  Link (SpeedX's link layer)
//
//  What this file does
//  -------------------
//  The SpeedX levels the link chooses from, as one ladder, slowest first:
//  the floor levels F0-F4, then the OFDM levels 3-14 (level 2 is left out:
//  F4 is faster and works lower).  Each rung: the SNR (2.5 kHz, AWGN) at
//  which about 90 % of its codewords arrive (measured: docs/SPEEDX-
//  RESULTS.md), how many 116-byte slots a codeword carries, burst
//  durations, and the short burst that answers it (OFDM 0.48 s, or the
//  floor level's own after a floor burst).
// ============================================================================
#ifndef SPEEDX_LINK_LADDER_H
#define SPEEDX_LINK_LADDER_H

#include <vector>

#include "speedx/Ofdm.h"

namespace sxlink {

struct Rung {
    bool floor;          // a floor level (speedx::FloorLevel) or an OFDM one (speedx::Level)
    int level;           // its number
    double thresholdDb;  // SNR in 2.5 kHz for about 90 % of codewords (AWGN)
    int slots;           // 116-byte slots a codeword carries (1, or 4 on z = 256 levels)
    bool single;         // one codeword a burst (F0-F2)
    const char* name;
};

const int kSlotBytes = 116;

// Slowest first, for a profile: HF-2750 the floor levels and OFDM 3-14; the FM profiles OFDM 2-14 (FM has
// no use for the floor: below its threshold the receiver hears only noise), with their own thresholds.
const std::vector<Rung>& ladder(const speedx::Profile& p = speedx::hf2750());
// The rung index for an SNR and a margin: the fastest whose threshold + margin <= snr (0 if none).
int rungFor(double snrDb, double marginDb, const speedx::Profile& p = speedx::hf2750());
// Seconds a burst of n codewords at the rung lasts.
double burstSeconds(const Rung& r, int codewords, const speedx::Profile& p = speedx::hf2750());
// Codewords in a burst of at most `seconds` (at least 1; 1 on single-codeword rungs).
int codewordsFor(const Rung& r, double seconds, const speedx::Profile& p = speedx::hf2750());
// The short burst answering a burst at this rung: the floor level's own after a floor
// burst (the OFDM short burst holds only down to about -1 dB), else the OFDM one; seconds.
bool answerIsFloor(const Rung& r);
double answerSeconds(const Rung& r, const speedx::Profile& p = speedx::hf2750());
// The rung's LDPC lifting size (64 or 256) and the mother-codeword bits one sending of a codeword brings.
int rungZ(const Rung& r);
int rungCodedBits(const Rung& r);

}  // namespace sxlink

#endif

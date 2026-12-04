// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Ladder.cpp
//  Layer:  Link (SpeedX's link layer)
//
//  What this file does
//  -------------------
//  Ladder.h: the rungs and their timing, from src/speedx's own durations.
// ============================================================================
#include "Ladder.h"

#include "speedx/Floor.h"
#include "speedx/Ldpc.h"
#include "speedx/Ofdm.h"

namespace sxlink {

namespace {

const std::vector<Rung>& hfLadder() {
    // thresholds: the floor's from docs/RESULTS.md (X3b, 90 % or more), the OFDM levels' from
    // tests/test_ofdm.cpp's targets less their 3 dB margin
    static const std::vector<Rung> v = {
        {true, 0, -14.0, 1, true, "F0 BPSK 1/48"},   {true, 1, -12.0, 1, true, "F1 BPSK 1/24"},
        {true, 2, -10.0, 1, true, "F2 BPSK 1/16"},   {true, 3, -5.0, 1, false, "F3 BPSK 1/6"},
        {true, 4, -1.5, 1, false, "F4 QPSK 1/4"},    {false, 3, 1.0, 1, false, "3 QPSK 1/3"},
        {false, 4, 3.0, 1, false, "4 QPSK 1/2"},     {false, 5, 5.0, 1, false, "5 16QAM 1/3"},
        {false, 6, 6.0, 1, false, "6 16QAM 2/5"},     {false, 7, 8.0, 4, false, "7 16QAM 1/2"},
        {false, 8, 10.0, 4, false, "8 16QAM 2/3"},   {false, 9, 12.0, 4, false, "9 16QAM 3/4"},
        {false, 10, 15.0, 4, false, "10 64QAM 2/3"}, {false, 11, 18.0, 4, false, "11 64QAM 3/4"},
        {false, 12, 21.0, 4, false, "12 64QAM 5/6"}, {false, 13, 25.0, 4, false, "13 256QAM 3/4"},
        {false, 14, 29.0, 4, false, "14 256QAM 7/8"},
    };
    return v;
}

// FM: OFDM levels 2-14 with the thresholds measured on the simulator's FM paths (docs/RESULTS.md: about
// 90 % of codewords; levels that never reach it are left out).
const std::vector<Rung>& fmVoiceLadder() {
    static const std::vector<Rung> v = {
        {false, 2, 0.0, 1, false, "2 BPSK 1/4"},     {false, 3, 5.0, 1, false, "3 QPSK 1/3"},
        {false, 4, 5.0, 1, false, "4 QPSK 1/2"},     {false, 5, 5.0, 1, false, "5 16QAM 1/3"},
        {false, 6, 10.0, 1, false, "6 16QAM 2/5"},   {false, 7, 10.0, 4, false, "7 16QAM 1/2"},
        {false, 8, 10.0, 4, false, "8 16QAM 2/3"},   {false, 9, 15.0, 4, false, "9 16QAM 3/4"},
        {false, 10, 20.0, 4, false, "10 64QAM 2/3"}, {false, 11, 20.0, 4, false, "11 64QAM 3/4"},
        {false, 12, 25.0, 4, false, "12 64QAM 5/6"},  // (256QAM never decodes through a 6 dB limiter)
    };
    return v;
}

const std::vector<Rung>& fmDataLadder() {
    static const std::vector<Rung> v = {
        {false, 2, 0.0, 1, false, "2 BPSK 1/4"},     {false, 3, 0.0, 1, false, "3 QPSK 1/3"},
        {false, 4, 5.0, 1, false, "4 QPSK 1/2"},     {false, 5, 5.0, 1, false, "5 16QAM 1/3"},
        {false, 6, 5.0, 1, false, "6 16QAM 2/5"},    {false, 7, 10.0, 4, false, "7 16QAM 1/2"},
        {false, 8, 10.0, 4, false, "8 16QAM 2/3"},   {false, 9, 10.0, 4, false, "9 16QAM 3/4"},
        {false, 10, 15.0, 4, false, "10 64QAM 2/3"}, {false, 11, 15.0, 4, false, "11 64QAM 3/4"},
        {false, 12, 20.0, 4, false, "12 64QAM 5/6"}, {false, 13, 20.0, 4, false, "13 256QAM 3/4"},
        {false, 14, 25.0, 4, false, "14 256QAM 7/8"},
    };
    return v;
}

// SDR (complex baseband, no fading): OFDM levels 2-14, thresholds measured on noise (docs/RESULTS.md, X5:
// the lowest 5 dB step where 90 % or more is delivered, the same for sdr-25, sdr-50 and sdr-100).
const std::vector<Rung>& sdrLadder() {
    static const std::vector<Rung> v = {
        {false, 2, 0.0, 1, false, "2 BPSK 1/4"},     {false, 3, 5.0, 1, false, "3 QPSK 1/3"},
        {false, 4, 5.0, 1, false, "4 QPSK 1/2"},     {false, 5, 5.0, 1, false, "5 16QAM 1/3"},
        {false, 6, 5.0, 1, false, "6 16QAM 2/5"},     {false, 7, 10.0, 4, false, "7 16QAM 1/2"},
        {false, 8, 10.0, 4, false, "8 16QAM 2/3"},   {false, 9, 15.0, 4, false, "9 16QAM 3/4"},
        {false, 10, 15.0, 4, false, "10 64QAM 2/3"}, {false, 11, 20.0, 4, false, "11 64QAM 3/4"},
        {false, 12, 20.0, 4, false, "12 64QAM 5/6"}, {false, 13, 25.0, 4, false, "13 256QAM 3/4"},
        {false, 14, 25.0, 4, false, "14 256QAM 7/8"},
    };
    return v;
}

// The other HF profiles: OFDM levels only (the floor levels are HF-2750's).  HF-2300 and HF-Robust take
// HF-2750's OFDM thresholds moved by how their power spreads per carrier (46 carriers: 0.7 dB more each,
// 96: 2.5 dB less); HF-500's are measured (docs/RESULTS.md, X5: noise only, 90 %).
std::vector<Rung> shifted(double dB, double level2) {
    std::vector<Rung> v;
    Rung two = {false, 2, level2, 1, false, "2 BPSK 1/4"};
    v.push_back(two);
    const std::vector<Rung>& hf = hfLadder();
    for (std::size_t i = 0; i < hf.size(); ++i)
        if (!hf[i].floor) {
            Rung r = hf[i];
            r.thresholdDb += dB;
            v.push_back(r);
        }
    return v;
}

const std::vector<Rung>& hf2300Ladder() {
    static const std::vector<Rung> v = shifted(-0.7, -1.7);
    return v;
}

const std::vector<Rung>& hfRobustLadder() {
    static const std::vector<Rung> v = shifted(2.5, 1.5);
    return v;
}

const std::vector<Rung>& hf500Ladder() {
    static const std::vector<Rung> v = {
        {false, 2, -3.0, 1, false, "2 BPSK 1/4"},    {false, 3, 0.0, 1, false, "3 QPSK 1/3"},
        {false, 4, 0.0, 1, false, "4 QPSK 1/2"},     {false, 5, 0.0, 1, false, "5 16QAM 1/3"},
        {false, 6, 5.0, 1, false, "6 16QAM 2/5"},     {false, 7, 5.0, 4, false, "7 16QAM 1/2"},
        {false, 8, 5.0, 4, false, "8 16QAM 2/3"},    {false, 9, 10.0, 4, false, "9 16QAM 3/4"},
        {false, 10, 10.0, 4, false, "10 64QAM 2/3"}, {false, 11, 10.0, 4, false, "11 64QAM 3/4"},
        {false, 12, 15.0, 4, false, "12 64QAM 5/6"}, {false, 13, 20.0, 4, false, "13 256QAM 3/4"},
        {false, 14, 20.0, 4, false, "14 256QAM 7/8"},
    };
    return v;
}

}  // namespace

const std::vector<Rung>& ladder(const speedx::Profile& p) {
    if (&p == &speedx::fmVoice()) return fmVoiceLadder();
    if (&p == &speedx::fmData()) return fmDataLadder();
    if (p.iq) return sdrLadder();
    if (&p == &speedx::hf2300()) return hf2300Ladder();
    if (&p == &speedx::hf500()) return hf500Ladder();
    if (&p == &speedx::hfRobust()) return hfRobustLadder();
    return hfLadder();
}

int rungFor(double snrDb, double marginDb, const speedx::Profile& p) {
    const std::vector<Rung>& l = ladder(p);
    int best = 0;
    for (std::size_t i = 0; i < l.size(); ++i)
        if (l[i].thresholdDb + marginDb <= snrDb) best = static_cast<int>(i);
    return best;
}

double burstSeconds(const Rung& r, int codewords, const speedx::Profile& p) {
    if (r.floor) return speedx::FloorModulator::duration(*speedx::floorLevelByNumber(r.level), codewords);
    return speedx::Modulator::duration(*speedx::levelByNumber(r.level), codewords, p);
}

int codewordsFor(const Rung& r, double seconds, const speedx::Profile& p) {
    if (r.single) return 1;
    int n = 1;
    while (n < 63 && burstSeconds(r, n + 1, p) <= seconds) ++n;
    return n;
}

bool answerIsFloor(const Rung& r) { return r.floor; }

double answerSeconds(const Rung& r, const speedx::Profile& p) {
    if (answerIsFloor(r)) return speedx::FloorModulator::shortDuration(*speedx::floorLevelByNumber(r.level));
    return speedx::Modulator::shortDuration(p);
}

int rungZ(const Rung& r) { return r.floor ? 64 : speedx::levelByNumber(r.level)->z; }

int rungCodedBits(const Rung& r) {
    if (r.floor) {
        const speedx::FloorLevel& l = *speedx::floorLevelByNumber(r.level);
        return speedx::LdpcCode(64).txBits(l.num, l.den);
    }
    const speedx::Level& l = *speedx::levelByNumber(r.level);
    return speedx::LdpcCode(l.z).txBits(l.num, l.den);
}

}  // namespace sxlink

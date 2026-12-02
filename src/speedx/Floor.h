// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Floor.h
//  Layer:  SpeedX (the physical layer)
//
//  What this file does
//  -------------------
//  SpeedX's floor levels: bursts for signals far below the noise, on the
//  same HF-2750 grid as the OFDM levels (50 Hz carriers, 200-2850 Hz, a
//  5 ms cyclic prefix) but built to be found and decoded where the OFDM
//  levels' preamble and header are lost:
//
//      preamble (Np symbols) | header (Hs symbols) | data symbols
//
//    preamble  one known symbol (all 54 carriers, QPSK from SpeedX's floor
//              seed) sent Np times with a +-1 sign each; the sign sequence
//              tells the level.  Found by correlating with that symbol and
//              adding the Np correlations coherently (searched over
//              +-50 Hz in 1.25 Hz steps): about 18 dB of gain at Np = 24.
//              It is also the first channel estimate.
//    header    the OFDM levels' header (56 bits, K = 7 convolutional
//              code) repeated, BPSK, its cells spread evenly over the first
//              codeword's span (a fade cannot take all of it).  The three
//              slowest levels have none: a burst is one codeword, whose
//              first 4 bytes carry the header's fields, so only the LDPC
//              code (about 4 dB stronger than the header's) has to hold.
//    data      the codewords (LDPC z = 64: 121 bytes each, the level's
//              rate), each coded bit sent `repeat` times (fractions
//              allowed: the first bits again), interleaved over the burst,
//              scrambled, BPSK or QPSK; the channel from the pilots and the preamble, averaged
//              in time and denoised in the delay domain.
//
//  FloorModulator::burst() builds one; FloorDemodulator::receive() finds
//  every floor burst in a stretch of audio.
// ============================================================================
#ifndef SPEEDX_SPEEDX_FLOOR_H
#define SPEEDX_SPEEDX_FLOOR_H

#include <memory>
#include <string>
#include <vector>

#include "Ofdm.h"

namespace speedx {

struct FloorLevel {
    int number;        // the header's level field (floor bursts number their own levels): 0..4
    int bps;           // bits a cell: 1 BPSK, 2 QPSK
    int num, den;      // LDPC rate (z = 64)
    double repeat;     // each coded bit sent this many times (fractions: the first bits again)
    int preamble;      // preamble symbols
    int window;        // channel averaging, symbols each side
    bool single;       // one codeword a burst, the header's fields inside it (no header cells)
    const char* name;
};
// Floor levels, slowest first: F0 BPSK 1/48, F1 BPSK 1/24, F2 BPSK 1/16 (these three: one
// codeword a burst, no header cells), F3 BPSK 1/6, F4 QPSK 1/4.
const std::vector<FloorLevel>& floorLevels();
const FloorLevel* floorLevelByNumber(int n);
// Bytes of data one floor codeword carries: 121, or 117 on the single-codeword
// levels (their first 4 bytes carry version, flags, source and destination).
int floorCodewordCapacity(const FloorLevel& l);

class FloorModulator {
public:
    // A floor burst as audio (peak `amplitude`): h.level picks the floor
    // level.  false + error when the level is unknown, there are 0 or more
    // than 63 codewords, or one is too long.
    bool burst(const Header& h, const std::vector<Codeword>& codewords, Audio& out, std::string& error, float amplitude = 0.5f) const;
    // A short burst at a floor level (for ACKs below the OFDM short burst's
    // reach): its own preamble signs, the header's fields and kShortBytes
    // bytes under one CRC-16, convolutionally coded and repeated (twice the
    // level's header energy).  Received as a Burst with header.codewords 0.
    bool shortBurst(const Header& h, const std::vector<std::uint8_t>& data, Audio& out, std::string& error, float amplitude = 0.5f) const;
    static double shortDuration(const FloorLevel& l);
    static double duration(const FloorLevel& l, int codewords);
    static double netRate(const FloorLevel& l, int codewords);
};

// A floor preamble found (detect()): where it starts, which level, data or short.
struct FloorDetection {
    FloorDetection() : when(0), level(0), isShort(false), offsetHz(0), gain(0) {}
    double when;      // seconds from the start of the audio given (the first preamble symbol's prefix)
    int level;
    bool isShort;
    double offsetHz;
    double gain;      // the preamble's coherent gain over the noise
};

class FloorDemodulator {
public:
    FloorDemodulator();
    ~FloorDemodulator();
    // Every floor burst in x (48 kHz audio), in order.  With startSeconds > 0, only bursts whose
    // preamble starts in x's first startSeconds (a receiver that knows where a burst begins: the
    // preamble search then covers only that much, not the whole burst - many times faster).
    std::vector<Burst> receive(const Audio& x, double startSeconds = 0) const;
    // Only the preambles in x (no decoding: for a receiver that waits for each burst's end); with
    // newSeconds > 0, only those ending in x's last newSeconds (what earlier looks could not see).
    std::vector<FloorDetection> detect(const Audio& x, double newSeconds = 0) const;

private:
    std::vector<Burst> run(const Audio& x, std::vector<FloorDetection>* only, long newSamples, long startSamples = 0) const;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace speedx

#endif

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Ofdm.h
//  Layer:  SpeedX (the physical layer)
//
//  What this file does
//  -------------------
//  SpeedX bursts as 48 kHz USB audio (docs/SPEEDX.md §3), profile HF-2750:
//  50 Hz carrier spacing (FFT 960), 54 carriers from 200 to 2850 Hz, a cyclic
//  prefix of 5 ms (2.5 ms on the fastest levels).  A burst is
//
//      P1 | P2 | header (6 symbols) | data symbols
//
//    P1   even carriers only, so its two halves repeat: detection and the
//         frequency offset (+-50 Hz) by Schmidl-Cox;
//    P2   every carrier known: exact timing, the first channel estimate;
//    header  BPSK, convolutional code (K = 7, rate 1/2) repeated over the
//         six symbols, CRC-16: version, level, codeword count, flags, source
//         and destination (12-bit hashes);
//    data the level's codewords (our LDPC, src/speedx/Ldpc.h), interleaved
//         across the burst, scrambled, Gray-mapped QAM; scattered pilots
//         (every 8th carrier, staggered by 2 each symbol, and both edges).
//  A codeword carries [sequence (1)] [length (2)] [data] [padding] [CRC-32],
//  so each one can be acknowledged and sent again on its own.
//
//  Modulator::burst() builds one; Demodulator::receive() finds every burst
//  in a stretch of audio and decodes it.  The seeds of the pilot, scrambling
//  and preamble sequences are SpeedX's own.
// ============================================================================
#ifndef SPEEDX_SPEEDX_OFDM_H
#define SPEEDX_SPEEDX_OFDM_H

#include <complex>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace speedx {

typedef std::complex<double> Cx;
typedef std::vector<float> Audio;  // 48 kHz, real

// ---- the profile -----------------------------------------------------------------
struct Profile {
    int rate;        // 48000
    int fftSize;     // 960 (50 Hz)
    int firstBin;    // 4 (200 Hz)
    int carriers;    // 54
    int cpNormal;    // 240 samples (5 ms)
    int cpShort;     // 120 (2.5 ms)
    int headerSymbols;  // 6
};
const Profile& hf2750();

struct Level {
    int number;      // 2..14
    int bps;         // bits per carrier: 1, 2, 4, 6, 8
    int num, den;    // code rate
    bool shortCp;
    int z;           // LDPC lifting size (64: 1024 bits, 256: 4096 bits)
    const char* name;
};
// HF-2750 levels 2..14 (index 0 = level 2): BPSK 1/4; QPSK 1/3, 1/2, 2/3, 3/4;
// 16QAM 1/2, 2/3, 3/4; 64QAM 2/3, 3/4, 5/6; 256QAM 3/4, 7/8 (the last three
// with the short cyclic prefix).
const std::vector<Level>& levels();
const Level* levelByNumber(int n);
// Bytes of data one codeword of the level carries.
int codewordCapacity(const Level& l);
// Data cells in symbol s (after the header), carriers minus pilots.
bool isPilot(int s, int c);

// ---- what a burst carries ------------------------------------------------------------
struct Header {
    Header() : version(0), level(0), codewords(0), flags(0), source(0), destination(0) {}
    int version;          // 0..3 (0)
    int level;            // 2..14
    int codewords;        // 1..63 (0: a short burst)
    unsigned flags;       // 4 bits; bit 2 (kIncrement): the codewords are increments (not decoded: soft values only)
    unsigned source, destination;  // 12-bit station hashes (0xFFF = everyone)
};
struct Codeword {
    Codeword() : sequence(0), offset(0), ok(false), iterations(0) {}
    int sequence;                     // 0..255
    std::vector<std::uint8_t> data;   // at most codewordCapacity()
    // transmit: where in the mother codeword (rate 1/4, read as a circle) its bits start: 0 the first
    // sending, the bits sent so far for an increment (IR-HARQ, src/speedx/Harq.h)
    int offset;
    // receive: the LLRs of the bits received (positive = 0), when it did not decode or is an increment
    std::vector<float> soft;
    bool ok;                          // receive: the CRC held
    int iterations;                   // receive: LDPC iterations
};
const unsigned kIncrement = 4;

// 12-bit hash of a callsign (upper-cased), 0xFFF reserved for "everyone".
unsigned stationHash(const std::string& callsign);

// A short burst's payload, bytes.
const int kShortBytes = 12;

// ---- transmit -------------------------------------------------------------------------
class Modulator {
public:
    Modulator();
    // A burst as audio (peak `amplitude`).  false + error when the level is
    // unknown, there are 0 or more than 63 codewords, or one is too long.
    bool burst(const Header& h, const std::vector<Codeword>& codewords, Audio& out, std::string& error, float amplitude = 0.5f) const;
    // A short burst (about 0.48 s): the header (level 2, 0 codewords) and
    // kShortBytes bytes, convolutionally coded with a CRC-16 - for ACKs and
    // other control messages.  false + error when data is not kShortBytes long.
    bool shortBurst(const Header& h, const std::vector<std::uint8_t>& data, Audio& out, std::string& error, float amplitude = 0.5f) const;
    static double shortDuration();
    // How long a burst of n codewords at a level lasts, seconds.
    static double duration(const Level& l, int codewords);
    // Net payload rate of a level while sending a burst of n codewords, bits/s.
    static double netRate(const Level& l, int codewords);
};

// ---- receive --------------------------------------------------------------------------
struct Burst {
    Burst() : when(0), offsetHz(0), snrDb(0), headerOk(false), shortOk(false) {}
    double when;          // seconds from the start of the audio given (P1's start)
    double offsetHz;      // frequency offset found
    double snrDb;         // estimated from the pilots, in 2.5 kHz
    bool headerOk;
    Header header;
    std::vector<Codeword> codewords;
    bool shortOk;                       // a short burst (header.codewords 0): its payload's CRC held
    std::vector<std::uint8_t> shortData;  // kShortBytes, when shortOk
};

class Demodulator {
public:
    Demodulator();
    ~Demodulator();
    // Every burst in x (48 kHz audio), in order.
    std::vector<Burst> receive(const Audio& x) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace speedx

#endif

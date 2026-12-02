// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Ofdm.h
//  Layer:  SpeedX (the physical layer)
//
//  What this file does
//  -------------------
//  SpeedX bursts as 48 kHz USB audio (docs/PROTOCOL.md §3), profile HF-2750:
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
typedef std::vector<std::complex<float> > IQ;  // complex baseband (an SDR profile's rate)

// ---- the profile -----------------------------------------------------------------
struct Profile {
    int rate;        // 48000
    int fftSize;     // 960 (50 Hz)
    int firstBin;    // 4 (200 Hz)
    int carriers;    // 54
    int cpNormal;    // 240 samples (5 ms)
    int cpShort;     // 120 (2.5 ms)
    int headerSymbols;  // 6
    int shortSymbols;   // 11: a short burst's data symbols
    const char* name;
    bool iq;         // complex baseband for an SDR (else real audio for a transceiver)
    double lowHz() const { return static_cast<double>(firstBin) * rate / fftSize; }
    double highHz() const { return static_cast<double>(firstBin + carriers) * rate / fftSize; }
};
// HF through an SSB transceiver: 54 carriers 50 Hz apart, 200-2900 Hz, 5 ms prefix.
const Profile& hf2750();
// An FM transceiver's microphone and speaker: 32 carriers 75 Hz apart, 450-2850 Hz, 1 ms prefix
// (FM has no multipath worth a longer one); the channel estimate absorbs pre- and de-emphasis.
const Profile& fmVoice();
// An FM transceiver's 9600 data port (flat audio): 55 carriers 100 Hz apart, 300-5800 Hz, 1 ms prefix.
const Profile& fmData();
// For an SDR (the HackRF) with no transceiver: complex baseband, the carriers above 0 Hz (an SDR's
// LO leak and DC offset sit there), a 0.5 ms prefix; each rate divides the HackRF's 2.016 MS/s.
//   SDR-25:  96 kS/s,  62 carriers 400 Hz apart, 2-26.8 kHz
//   SDR-50:  144 kS/s, 100 carriers 500 Hz apart, 3-53 kHz
//   SDR-100: 252 kS/s, 100 carriers 1 kHz apart, 5-105 kHz
const Profile& sdr25();
const Profile& sdr50();
const Profile& sdr100();
// HF through narrower SSB filters: 46 carriers 50 Hz apart, 350-2650 Hz, 5 ms prefix.
const Profile& hf2300();
// HF in 500 Hz (crowded bands, CW filters): 10 carriers 50 Hz apart, 1250-1750 Hz, 5 ms
// prefix; a longer header (36 symbols) and short burst (66) for the same repetition.
const Profile& hf500();
// HF, robust (NVIS, disturbed, high latitude): 96 carriers 25 Hz apart, 300-2700 Hz,
// an 8 ms prefix (no short prefix): 7 ms of delay spread tolerated.
const Profile& hfRobust();
// By name ("hf2750", "fm-voice", "fm-data", "sdr-25", "sdr-50", "sdr-100"); null if none.
const Profile* profileNamed(const std::string& name);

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
// Whether carrier c of symbol s (counted after the preambles) is a pilot: both edges and every 8th,
// staggered by 2 a symbol.  (The 2-argument form: HF-2750's 54 carriers.)
bool isPilot(int s, int c, int carriers);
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
    explicit Modulator(const Profile& p = hf2750());
    const Profile& profile() const { return *p_; }
    // A burst as audio (peak `amplitude`; an SDR profile: its real form, the
    // IQ's real part at its rate).  false + error when the level is
    // unknown, there are 0 or more than 63 codewords, or one is too long.
    bool burst(const Header& h, const std::vector<Codeword>& codewords, Audio& out, std::string& error, float amplitude = 0.5f) const;
    // A short burst (about 0.48 s): the header (level 2, 0 codewords) and
    // kShortBytes bytes, convolutionally coded with a CRC-16 - for ACKs and
    // other control messages.  false + error when data is not kShortBytes long.
    bool shortBurst(const Header& h, const std::vector<std::uint8_t>& data, Audio& out, std::string& error, float amplitude = 0.5f) const;
    // The same as complex baseband (an SDR profile; peak |z| = amplitude).
    bool burstIQ(const Header& h, const std::vector<Codeword>& codewords, IQ& out, std::string& error, float amplitude = 0.5f) const;
    bool shortBurstIQ(const Header& h, const std::vector<std::uint8_t>& data, IQ& out, std::string& error, float amplitude = 0.5f) const;
    static double shortDuration(const Profile& p = hf2750());
    // How long a burst of n codewords at a level lasts, seconds.
    static double duration(const Level& l, int codewords, const Profile& p = hf2750());
    // Net payload rate of a level while sending a burst of n codewords, bits/s.
    static double netRate(const Level& l, int codewords, const Profile& p = hf2750());

private:
    const Profile* p_;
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
    explicit Demodulator(const Profile& p = hf2750());
    const Profile& profile() const;
    ~Demodulator();
    // Every burst in x, in order: audio at the profile's rate (48 kHz), or for an SDR
    // profile its real form (the IQ's real part, the band wholly above 0 Hz).
    std::vector<Burst> receive(const Audio& x) const;
    // Every burst in complex baseband (an SDR profile, at its rate).
    std::vector<Burst> receiveIQ(const IQ& x) const;

private:
    std::vector<Burst> receiveBaseband(const std::vector<Cx>& z0) const;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace speedx

#endif

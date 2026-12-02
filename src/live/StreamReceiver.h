// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/live/StreamReceiver.h
//  Layer:  Live (SpeedX on a running radio)
//
//  What this file does
//  -------------------
//  SpeedX's receiver for a continuous stream of audio: each burst is
//  decoded once, as soon as its end has arrived, so a station can answer it
//  within its ACK gap.
//
//    push()  appends audio (mono, at the profile's rate: 48 kHz, or an SDR
//            profile's real form at its own); the stream's clock is the number
//            of samples pushed (seconds since the first one).
//    poll()  every `hop` seconds of new audio, looks for bursts beginning:
//            the OFDM preamble and header (in the last hop + 0.45 s) and
//            the floor preambles (in the last hop + 1.1 s), which tell each
//            burst's level, kind and length (floor preambles are looked for
//            every floorHop: only their ends must be met on time) (a floor data burst of several
//            codewords: once its first codeword's span, which holds its
//            header, has arrived).  When a burst's end has arrived, its span
//            alone is decoded; poll() returns what was heard, each burst
//            once, with its end on the stream's clock.
//    busy()  a burst under way (found, not yet ended) or the energy in
//            SpeedX's band (250-2800 Hz) busyDb over its floor: the link's
//            carrier sense (measured in the band, a signal 12 dB over the
//            noise in 2.5 kHz shows 12 dB, not the 2-3 dB it adds to the whole
//            0-24 kHz).
//
//  Audio is kept for `keepSeconds` (enough for the longest burst).
// ============================================================================
#ifndef SPEEDX_LIVE_STREAMRECEIVER_H
#define SPEEDX_LIVE_STREAMRECEIVER_H

#include <cstddef>
#include <deque>
#include <vector>

#include "link/Engine.h"
#include "link/Phy.h"

namespace sxlive {

class StreamReceiver {
public:
    struct Config {
        Config() : hop(0.1), floorHop(0.5), floor(true), keepSeconds(45), busyDb(4), profile(&speedx::hf2750()) {}
        double hop;          // s of new audio between looks for OFDM bursts
        double floorHop;     // ... and for floor bursts (their preambles are long; only the end must be on time)
        bool floor;          // look for floor bursts too
        double keepSeconds;  // audio kept
        double busyDb;       // energy in the profile's band over its noise floor that counts as busy
        const speedx::Profile* profile;  // HF-2750 (floor levels too), FM voice or FM data
    };

    explicit StreamReceiver(const Config& c = Config());
    void push(const float* x, std::size_t n);
    // n samples of nothing heard (while transmitting): the clock goes on, the noise estimate is kept.
    void pushDeaf(std::size_t n);
    std::vector<sxlink::Rx> poll();
    bool busy() const;
    double now() const { return static_cast<double>(total_) / rate_; }
    // Samples a second: the profile's rate (48 kHz; an SDR profile's real form at its own).
    double rate() const { return rate_; }
    // Bursts found and not yet decoded (for a display).
    std::size_t pending() const { return pending_.size(); }

private:
    struct Pending {
        double start, end;  // stream seconds
        bool floor, isShort, needHeader;
        int level;
    };
    void lookOfdm();
    void lookFloor();
    bool known(const struct Pending& p) const;
    speedx::Audio slice(double from, double to) const;
    void add(const Pending& p);

    Config cfg_;
    double rate_;              // the profile's rate
    std::deque<float> ring_;   // the last keepSeconds
    long long total_;          // samples pushed
    long long lastLook_, lastFloorLook_;
    std::vector<Pending> pending_;
    std::vector<Pending> done_;  // bursts decoded or dropped lately
    sxlink::Phy phy_;
    speedx::Demodulator ofdm_;
    const speedx::Profile& prof() const { return *cfg_.profile; }
    speedx::FloorDemodulator floorDemod_;
    double shortPower_, noiseFloor_;
    double deafUntil_;  // the end of the last stretch pushed deaf (stream seconds)
    struct Biquad {
        double b0, b1, b2, a1, a2, x1, x2, y1, y2;
        double run(double x) {
            const double y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1, x1 = x, y2 = y1, y1 = y;
            return y;
        }
    };
    Biquad hp_[2], lp_[2];  // the energy's band: two high-pass at 250 Hz, two low-pass at 2800 Hz
};

}  // namespace sxlive

#endif

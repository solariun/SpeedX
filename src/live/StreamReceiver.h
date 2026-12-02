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
//    push()  appends audio (48 kHz mono); the stream's clock is the number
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
//    busy()  a burst under way (found, not yet ended) or energy well above
//            the noise floor: the link's carrier sense.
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
        Config() : hop(0.1), floorHop(0.5), floor(true), keepSeconds(45), busyDb(8) {}
        double hop;          // s of new audio between looks for OFDM bursts
        double floorHop;     // ... and for floor bursts (their preambles are long; only the end must be on time)
        bool floor;          // look for floor bursts too
        double keepSeconds;  // audio kept
        double busyDb;       // energy over the noise floor that counts as busy
    };

    explicit StreamReceiver(const Config& c = Config());
    void push(const float* x, std::size_t n);
    // n samples of nothing heard (while transmitting): the clock goes on, the noise estimate is kept.
    void pushDeaf(std::size_t n);
    std::vector<sxlink::Rx> poll();
    bool busy() const;
    double now() const { return static_cast<double>(total_) / kRate; }
    // Bursts found and not yet decoded (for a display).
    std::size_t pending() const { return pending_.size(); }

private:
    static const int kRate = 48000;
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
    std::deque<float> ring_;   // the last keepSeconds
    long long total_;          // samples pushed
    long long lastLook_, lastFloorLook_;
    std::vector<Pending> pending_;
    std::vector<Pending> done_;  // bursts decoded or dropped lately
    sxlink::Phy phy_;
    speedx::Demodulator ofdm_;
    speedx::FloorDemodulator floorDemod_;
    double shortPower_, noiseFloor_;
};

}  // namespace sxlive

#endif

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/live/Station.h
//  Layer:  Live (SpeedX on a running radio)
//
//  What this file does
//  -------------------
//  A SpeedX station on air: the link engine (src/link/Engine.h), the
//  streaming receiver (StreamReceiver.h) and the transmitter, on one clock -
//  the received audio's (seconds of samples received).
//
//    Core     the station without threads or devices: give it the received
//             audio (receive()), ask it what to send (next(): a whole burst
//             as audio, starting now).  While it transmits, what it is
//             given is dropped (half duplex).  Tests run two cores over
//             simulated audio in simulated time.
//    Station  a Core on a radio::Link (a sound card and its PTT): the
//             link's receive thread feeds it, a station thread asks it
//             every 10 ms and transmits what it gives (the link keys,
//             plays, unkeys).  Its engine is reached under a lock (with()).
//
//  Live defaults differ from the engine's: a 0.5 s ACK gap and 1 s grace,
//  room for the receiver's latency (a burst is decoded within about
//  0.25 s of its end) and the radio's switch-over.
// ============================================================================
#ifndef SPEEDX_LIVE_STATION_H
#define SPEEDX_LIVE_STATION_H

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "StreamReceiver.h"
#include "link/Engine.h"
#include "link/Phy.h"
#include "radio/Link.h"

namespace sxlive {

struct Config {
    Config() : amplitude(0.5f) {
        link.ackGap = 0.5;
        link.ackGrace = 1.0;
    }
    // The radio path for both the link and the receiver: HF-2750, FM voice, FM data.
    void setProfile(const speedx::Profile& p) {
        link.profile = &p;
        receiver.profile = &p;
        if (&p != &speedx::hf2750()) link.startRung = 0, link.broadcastRung = 0;  // (no floor levels: the ladder starts at OFDM 2)
    }
    sxlink::Engine::Config link;
    StreamReceiver::Config receiver;
    float amplitude;  // the bursts' peak, 0..1 (the sound card's drive scales it again)
};

class Core {
public:
    explicit Core(const Config& c);
    sxlink::Engine& engine() { return engine_; }
    const StreamReceiver& receiver() const { return rx_; }
    void receive(const float* x, std::size_t n);
    // A burst to send now (its audio), false when nothing; tx gets what it is.
    bool next(speedx::Audio& out, sxlink::Tx* tx = 0);
    double now() const { return rx_.now(); }
    double rate() const { return rx_.rate(); }  // samples a second (the profile's)
    bool transmitting() const { return now() < txEnd_; }
    unsigned heard() const { return heard_; }
    // The bursts heard since the last call (for a display).
    std::vector<sxlink::Rx> takeHeard() {
        std::vector<sxlink::Rx> h;
        h.swap(heardLog_);
        return h;
    }

private:
    Config cfg_;
    sxlink::Engine engine_;
    StreamReceiver rx_;
    sxlink::Phy phy_;
    double txEnd_;
    unsigned heard_;
    std::vector<sxlink::Rx> heardLog_;
};

class Station {
public:
    // A line for a log: "heard", "sent", errors.
    typedef std::function<void(const std::string&)> Log;
    // Each burst heard, each burst sent (with its start on the station's clock), the received audio:
    // on the station's threads; keep them short.
    typedef std::function<void(const sxlink::Rx&)> Heard;
    typedef std::function<void(const sxlink::Tx&, double start)> Sent;
    typedef std::function<void(const float*, std::size_t)> Tap;

    Station(std::unique_ptr<radio::Link> link, const Config& c);
    ~Station();
    void setLog(Log log) { log_ = log; }
    void setHeard(Heard h) { heard_ = h; }
    void setSent(Sent s) { sent_ = s; }
    void setTap(Tap t) { tap_ = t; }
    // The receiver: carrier sensed (a burst under way or energy), bursts found and awaited.
    bool busy() const;
    std::size_t pending() const;
    bool start(std::string& error);
    void stop();
    // Runs f on the engine under the station's lock (send, broadcast, peers, stats ...).
    void with(const std::function<void(sxlink::Engine&)>& f);
    double now() const;
    bool transmitting() const;
    radio::Link& link() { return *link_; }

private:
    Station(const Station&);
    Station& operator=(const Station&);
    void loop();

    std::unique_ptr<radio::Link> link_;
    Core core_;
    mutable std::mutex mutex_;
    std::thread thread_;
    std::atomic<bool> quit_;
    bool started_;
    Log log_;
    Heard heard_;
    Sent sent_;
    Tap tap_;
};

}  // namespace sxlive

#endif

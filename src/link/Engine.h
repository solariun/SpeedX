// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Engine.h
//  Layer:  Link (SpeedX's link layer)
//
//  What this file does
//  -------------------
//  One station's SpeedX link layer (docs/PROTOCOL.md §5, §5.1), as a machine
//  driven by its caller's clock: no threads, no audio, so it runs the same
//  on a radio, in a simulation of many stations, or in a test.
//
//    Datagrams (e.g. AX.25 frames from a KISS client) go to a station
//    reliably and in order (send) or to everyone once (broadcast).
//
//    Reliability: per peer, the datagrams become a stream ([length 2]
//    [bytes]; a datagram starts only where 3 bytes or more are left in a
//    slot, else the slot ends in zeros) cut into 116-byte slots numbered
//    from 0; a codeword carries 1 or 4 slots, each [slot number & 0xFF]
//    [116 bytes].  The receiver answers every data burst for it with a
//    short burst (ACK, 12 bytes): the next slot it expects, a bitmap of
//    the 64 after it, and the SNR it measured.  Selective repeat: the
//    slots the ACK misses go again first; no ACK by its deadline: all of
//    them, after a backoff.
//
//    Rate: per peer, the fastest rung (src/link/Ladder.h) whose threshold
//    plus a margin fits the SNR the peer reported (until it has: the SNR we
//    hear it at, or F4 as if 3 dB above it); the margin falls 0.5 dB on each clean burst and
//    rises on losses (0.75 dB, 1.5 dB when a third or more of the burst was lost) and
//    timeouts (2 dB), within 1-12 dB.
//
//    Channel access (many stations on one channel): listen before talk
//    (the receiver's carrier sense and every burst heard: a data burst
//    holds the channel until its ACK is over, as a reservation); after the
//    channel clears, a gap longer than the ACK gap (ACKs always go first),
//    then KISS-style p-persistence each slot time, with p no more than 1 /
//    the stations heard lately; a burst without an ACK backs off a random
//    number of slots, the range doubling with each retry.  A station that
//    has just sent an ACK may follow it with its own data one ACK gap
//    later, without contending (the turn passes, as in a conversation):
//    the other station is still in its gap and hears it start.
//
//    Incremental redundancy: when an ACK reports codewords of the last
//    data burst missing, the next burst to that peer (flagged
//    speedx::kIncrement) starts with all of them, in the same order, each
//    from where its bits stopped in its rate-1/4 mother codeword, then new
//    codewords if there is room (the receiver knows how many it kept); the
//    receiver adds them to the soft values it kept and decodes.  After a timeout, or when the rate
//    moves to a level of another LDPC size, the slots go again as new
//    codewords.
//
//    Sessions: data to a station goes only in a session.  send() opens it:
//    a CALL (short burst, the floor level the rate would choose: each
//    unanswered CALL steps down) with a session id and the caller's
//    callsign; the ACCEPT gives the callee's callsign and the SNR the CALL
//    was heard at (the first data burst's rate).  A CALL with a new session
//    id starts both directions afresh (datagrams not known delivered are
//    queued again whole: one may arrive twice).  A station that gets data
//    without a session answers RESET, and the sender calls again (so a
//    restarted station recovers).  Two stations calling each other: the
//    one with the lower hash keeps its CALL.  BYE closes a session.
//
//  Header flags (speedx::Header::flags, 4 bits): bits 0-1 the kind (0
//  data, 1 ACK, 2 broadcast, 3 control); bit 2 speedx::kIncrement; bit 3
//  kMore (data: more follows).
//
//  Hidden stations: a station that hears an ACK not meant for it keeps off
//  the channel for the hold the ACK carries (the sender's next burst and its
//  ACK, when the sender said more follows) - so a station that cannot hear
//  the sender, only the receiver, does not talk over the sender's next burst.
// ============================================================================
#ifndef SPEEDX_LINK_ENGINE_H
#define SPEEDX_LINK_ENGINE_H

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "Ladder.h"
#include "speedx/Harq.h"
#include "speedx/Ofdm.h"

namespace sxlink {

enum Kind { kData = 0, kAck = 1, kBroadcast = 2, kControl = 3 };
// Control messages (short bursts of kind kControl).
enum ControlType { kCall = 1, kAccept = 2, kReset = 3, kBye = 4 };
struct Control {
    Control() : type(0), session(0), snrDb(0) {}
    int type;
    unsigned session;      // 1..255
    std::string callsign;  // the sender's, up to 7 characters (A-Z 0-9 / -)
    double snrDb;          // ACCEPT: the SNR the CALL was heard at
};
std::vector<std::uint8_t> encodeControl(const Control& c);
bool decodeControl(const std::vector<std::uint8_t>& d, Control& c);

// A burst the engine wants sent (from now, for `duration` seconds).
struct Tx {
    Tx() : floor(false), isShort(false), kind(kData), peer(0), rung(0), duration(0) {}
    bool floor;                             // floor modulator (else OFDM)
    bool isShort;                           // a short burst (shortData) instead of codewords
    speedx::Header header;
    std::vector<speedx::Codeword> codewords;
    std::vector<std::uint8_t> shortData;    // speedx::kShortBytes
    int kind;
    unsigned peer;                          // destination hash (0xFFF: everyone)
    int rung;                               // index in ladder() (data and broadcast)
    double duration;
};

// A burst heard.
struct Rx {
    Rx() : floor(false), end(0) {}
    bool floor;           // from the floor demodulator
    speedx::Burst burst;
    double end;           // when it ended, on the engine's clock
};

struct Stats {
    Stats()
        : bursts(0), acksSent(0), acksHeard(0), timeouts(0), slotsSent(0), slotsResent(0), datagramsSent(0), datagramsIn(0), broadcastsIn(0),
          linkFailures(0), increments(0), incrementsDecoded(0), calls(0), accepts(0), resets(0), authRejected(0), idleClosed(0), airSeconds(0) {}
    unsigned bursts, acksSent, acksHeard, timeouts, slotsSent, slotsResent, datagramsSent, datagramsIn, broadcastsIn, linkFailures;
    unsigned increments, incrementsDecoded;  // codewords sent as increments; increments that completed a codeword here
    unsigned calls, accepts, resets;         // CALLs sent, CALLs accepted here, sessions started afresh
    unsigned authRejected, idleClosed;       // control messages without the right tag; sessions closed idle
    double airSeconds;
};

struct PeerInfo {
    unsigned hash;
    double snrDb;       // what it reported of us (NaN: not yet)
    double marginDb;
    int rung;           // the rung the next burst would use
    std::size_t queuedBytes, slotsInFlight;
};

class Engine {
public:
    struct Config {
        Config()
            : slotTime(0.1), persistence(128), ackGap(0.3), ackGrace(0.6), maxBurst(4.0), maxBurstAlone(8.0), window(64), maxRetries(20), broadcastRung(4),
              startRung(4), harq(true), harqStep(2), maxCalls(8), seed(1), profile(&speedx::hf2750()), idleTimeout(0), callJitter(1.0), ackReservation(true) {}
        std::string callsign;   // required
        double slotTime;        // s (KISS SLOTTIME)
        int persistence;        // 0..255 (KISS P): p = (P + 1) / 256
        double ackGap;          // s from a burst's end to its ACK (PTT turnaround and decoding)
        double ackGrace;        // s added to an ACK's expected end before it counts as lost
        double maxBurst;        // s of data a burst
        double maxBurstAlone;   // s of data a burst while no third station has been heard for a minute
        int window;             // slots in flight per peer (<= 64)
        int maxRetries;         // bursts without an ACK in a row before the peer's queue is dropped
        int broadcastRung;      // ladder() index for broadcasts
        int startRung;          // ladder() index before anything is known of a peer
        bool harq;              // incremental redundancy for the codewords an ACK reports missing
        int harqStep;           // increments go up to this many rungs faster (same LDPC size): shorter
        int maxCalls;           // CALLs without an answer before the peer's queue is dropped
        unsigned seed;
        const speedx::Profile* profile;  // the radio path: HF-2750, FM voice or FM data (its ladder, its bursts)
        // Signed sessions (Auth.h): with a key, CALL / ACCEPT / RESET / BYE carry a tag and those without
        // the right one are ignored (Stats::authRejected).  Empty: off.
        std::string authKey;
        // The UTC minute for the tags (default: the system clock; tests set their own).
        std::function<long long()> utcMinute;
        double idleTimeout;     // s with nothing sent or heard before a session is closed (BYE); 0: never
        double callJitter;      // s: a session's first CALL waits a random 0..this (two stations starting at once)
        bool ackReservation;    // ACKs carry a hold for the sender's next burst, and others honour it (hidden stations)
    };
    typedef std::function<void(unsigned from, const std::vector<std::uint8_t>& datagram, bool broadcast)> Deliver;

    explicit Engine(const Config& config);
    unsigned address() const { return self_; }
    const Config& config() const { return cfg_; }
    void setDeliver(Deliver d) { deliver_ = d; }
    // KISS P (0..255) and SLOTTIME (s), as a KISS client sets them.
    void setChannelAccess(int persistence, double slotTime) {
        cfg_.persistence = persistence < 0 ? 0 : persistence > 255 ? 255 : persistence;
        cfg_.slotTime = slotTime < 0.01 ? 0.01 : slotTime > 2.55 ? 2.55 : slotTime;
    }

    // Queue a datagram (1..65535 bytes) for a station (its callsign or its hash), or for everyone.
    bool send(const std::string& to, const std::vector<std::uint8_t>& datagram, std::string& error);
    bool sendTo(unsigned hash, const std::vector<std::uint8_t>& datagram, std::string& error);
    bool broadcast(const std::vector<std::uint8_t>& datagram, std::string& error);

    // The radio side.  heard(): a burst decoded (never one of ours).  carrier(): the receiver's
    // carrier sense.  poll(): call whenever not transmitting; true = send `out` now.
    void heard(const Rx& rx, double now);
    void carrier(bool busy, double now);
    bool poll(double now, Tx& out);

    // Sessions: send() opens one (CALL / ACCEPT) by itself; the callsign a station gave in its CALL or
    // ACCEPT ("" if none yet); whether a session is up; close one (BYE; what is queued for it is dropped).
    std::string callsignOf(unsigned hash) const;
    bool connected(const std::string& callsign) const;
    void disconnect(const std::string& callsign);

    // Nothing queued, in flight or owed.
    bool idle() const;
    Stats stats() const { return stats_; }
    std::vector<PeerInfo> peers() const;

private:
    struct Slot {
        Slot() : need(true), sends(0) {}
        std::vector<std::uint8_t> data;  // kSlotBytes
        bool need;                       // to be sent (again)
        int sends;
    };
    struct Group {  // one codeword of the last data burst: its slots, the mother bits sent so far, its z
        std::vector<std::uint32_t> slots;
        int sent, z;
    };
    struct Peer {
        Peer()
            : hash(0), headOffset(0), nextSlot(0), reported(0), heardSnr(0), haveReported(false), haveHeard(false), state(0), session(0), bye(false),
              margin(3), retries(0), lastActive(-1), callSession(0), callNotBefore(0),
              expect(0), inDatagram(false), want(0) {}
        unsigned hash;
        // sending
        std::deque<std::vector<std::uint8_t> > queue;  // datagrams not yet in slots
        std::size_t headOffset;                         // bytes of queue.front() already in slots
        std::map<std::uint32_t, Slot> out;              // slots sent, not yet acknowledged
        std::uint32_t nextSlot;
        double reported, heardSnr;                      // SNR it reported of us / we heard it at
        bool haveReported, haveHeard;
        int state;          // 0 no session, 1 calling, 2 connected
        unsigned session;   // 1..255 (0: none)
        bool bye;           // a BYE to send
        std::string callsign;
        std::deque<std::pair<std::uint32_t, std::vector<std::uint8_t> > > sent;  // datagrams in slots (last slot), not yet known delivered
        double margin;
        int retries;
        double lastActive;       // the last data or control sent or heard (idle timeout); -1: not yet
        unsigned callSession;    // the session its first-CALL delay was drawn for
        double callNotBefore;    // ... and when that CALL may go
        std::vector<Group> lastGroups;  // the last data burst's codewords
        std::vector<Group> irPending;   // those its ACK reported missing: the next burst completes them
        // receiving
        std::vector<speedx::SoftCodeword> stored;  // the last data burst's failed codewords (z 0: nothing kept)
        std::uint32_t expect;
        std::map<std::uint32_t, std::vector<std::uint8_t> > got;
        bool inDatagram;
        std::size_t want;
        std::vector<std::uint8_t> partial;
    };
    struct Pending {  // an answer owed: an ACK or a control message
        Pending() : at(0), peer(0), floor(false), level(0), kind(kAck) {}
        double at;
        unsigned peer;
        bool floor;
        int level;
        int kind;
        std::vector<std::uint8_t> data;
    };

    Peer& peer(unsigned hash);
    const speedx::Profile& prof() const { return *cfg_.profile; }
    int rungOf(const Peer& p) const;
    bool hasWork() const;
    static bool peerWork(const Peer& p);
    bool buildData(Peer& p, double now, Tx& out);
    bool buildBroadcast(double now, Tx& out);
    void onData(const Rx& rx, double now);
    void onAck(const Rx& rx, double now);
    void onBroadcast(const Rx& rx);
    void onControl(const Rx& rx, double now);
    void answer(const Rx& rx, int kind, const std::vector<std::uint8_t>& data);
    void resetSession(Peer& p);
    bool buildControl(Peer& p, int type, double now, Tx& out);
    void deliverSlots(Peer& p);
    std::vector<std::uint8_t> nextSlotBytes(Peer& p);
    void timeout(double now);
    long long minuteNow() const;
    void sign(std::vector<std::uint8_t>& d, unsigned destination) const;
    void reserve(double until) {
        if (until > nav_) nav_ = until;
    }

    Config cfg_;
    unsigned self_;
    Deliver deliver_;
    std::map<unsigned, Peer> peers_;
    std::deque<std::vector<std::uint8_t> > bcast_;
    std::vector<Pending> acks_;
    std::map<unsigned, double> lastHeard_;  // stations heard, when
    std::mt19937 rng_;
    // channel
    bool carrier_;
    double nav_, txEnd_, contendFrom_, nextDraw_, backoffUntil_;
    double chainFrom_, chainUntil_;  // just after an ACK of ours: our data may follow without contending
    bool contending_;
    // a data burst waiting for its ACK
    bool awaiting_, awaitCall_;
    unsigned awaitPeer_;
    double ackDeadline_;
    std::vector<std::uint32_t> inFlight_;
    unsigned turn_;
    Stats stats_;
};

// The ACK's 12 bytes: next expected slot & 0xFF, 64-bit bitmap of the slots after it (bit i: slot
// expect + 1 + i, byte 1 bit 7 first), the SNR heard ((dB + 20) x 4, 0..255), 3 reserved.
// holdSeconds (byte 10, 0.1 s steps, up to 25.5 s): how long others should keep off after the ACK - the
// sender's next burst and its ACK, when its last burst said more follows (kMore); 0 otherwise.
std::vector<std::uint8_t> encodeAck(std::uint32_t expect, std::uint64_t bitmap, double snrDb, double holdSeconds = 0);
double ackHold(const std::vector<std::uint8_t>& d);
// Header flag bit 3 on a data burst: the sender has more queued for this peer after it.
const unsigned kMore = 8;
bool decodeAck(const std::vector<std::uint8_t>& d, std::uint8_t& expectLow, std::uint64_t& bitmap, double& snrDb);

}  // namespace sxlink

#endif

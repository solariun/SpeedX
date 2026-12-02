// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Engine.cpp
//  Layer:  Link (SpeedX's link layer)
//
//  What this file does
//  -------------------
//  Engine.h: queues, slots, ACKs, the rate and the channel access.
// ============================================================================
#include "Engine.h"

#include <ctime>

#include "Auth.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "speedx/Floor.h"

namespace sxlink {

namespace {

const unsigned kEveryone = 0xFFF;
const double kNaN = std::numeric_limits<double>::quiet_NaN();

double shortSeconds(bool floor, int level, const speedx::Profile& p) {
    const speedx::FloorLevel* l = floor ? speedx::floorLevelByNumber(level) : 0;
    return l ? speedx::FloorModulator::shortDuration(*l) : speedx::Modulator::shortDuration(p);
}

int rungIndex(bool floor, int level, const speedx::Profile& p) {
    const std::vector<Rung>& l = ladder(p);
    for (std::size_t i = 0; i < l.size(); ++i)
        if (l[i].floor == floor && l[i].level == level) return static_cast<int>(i);
    return -1;
}

}  // namespace

std::vector<std::uint8_t> encodeAck(std::uint32_t expect, std::uint64_t bitmap, double snrDb, double holdSeconds) {
    std::vector<std::uint8_t> d(static_cast<std::size_t>(speedx::kShortBytes), 0);
    d[0] = static_cast<std::uint8_t>(expect & 0xFF);
    for (int i = 0; i < 8; ++i) d[static_cast<std::size_t>(1 + i)] = static_cast<std::uint8_t>(bitmap >> (56 - 8 * i));
    const double q = std::max(0.0, std::min(255.0, std::floor((snrDb + 20) * 4 + 0.5)));
    d[9] = static_cast<std::uint8_t>(q);
    d[10] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, std::ceil(holdSeconds * 10))));
    return d;
}

double ackHold(const std::vector<std::uint8_t>& d) { return d.size() > 10 ? d[10] / 10.0 : 0; }

bool decodeAck(const std::vector<std::uint8_t>& d, std::uint8_t& expectLow, std::uint64_t& bitmap, double& snrDb) {
    if (d.size() != static_cast<std::size_t>(speedx::kShortBytes)) return false;
    expectLow = d[0];
    bitmap = 0;
    for (int i = 0; i < 8; ++i) bitmap = (bitmap << 8) | d[static_cast<std::size_t>(1 + i)];
    snrDb = d[9] / 4.0 - 20;
    return true;
}

namespace {

// 6-bit callsign characters: 0 none, 1-26 A-Z, 27-36 0-9, 37 '/', 38 '-'.
unsigned charCode(char ch) {
    if (ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 'a' + 'A');
    if (ch >= 'A' && ch <= 'Z') return static_cast<unsigned>(ch - 'A' + 1);
    if (ch >= '0' && ch <= '9') return static_cast<unsigned>(ch - '0' + 27);
    if (ch == '/') return 37;
    if (ch == '-') return 38;
    return 0;
}

char codeChar(unsigned v) {
    if (v >= 1 && v <= 26) return static_cast<char>('A' + v - 1);
    if (v >= 27 && v <= 36) return static_cast<char>('0' + v - 27);
    if (v == 37) return '/';
    if (v == 38) return '-';
    return 0;
}

}  // namespace

std::vector<std::uint8_t> encodeControl(const Control& c) {
    std::vector<std::uint8_t> d(static_cast<std::size_t>(speedx::kShortBytes), 0);
    d[0] = static_cast<std::uint8_t>(c.type);
    d[1] = static_cast<std::uint8_t>(c.session & 0xFF);
    // [2..7]: 7 characters x 6 bits, the first character in the top bits of byte 2
    std::uint64_t v = 0;
    for (int i = 0; i < 7; ++i) v = (v << 6) | (i < static_cast<int>(c.callsign.size()) ? charCode(c.callsign[static_cast<std::size_t>(i)]) : 0);
    v <<= 6;  // (48 bits, the last 6 zero)
    for (int i = 0; i < 6; ++i) d[static_cast<std::size_t>(2 + i)] = static_cast<std::uint8_t>(v >> (40 - 8 * i));
    d[8] = static_cast<std::uint8_t>(std::max(0.0, std::min(255.0, std::floor((c.snrDb + 20) * 4 + 0.5))));
    return d;
}

bool decodeControl(const std::vector<std::uint8_t>& d, Control& c) {
    if (d.size() != static_cast<std::size_t>(speedx::kShortBytes) || d[0] < kCall || d[0] > kBye) return false;
    c = Control();
    c.type = d[0];
    c.session = d[1];
    std::uint64_t v = 0;
    for (int i = 0; i < 6; ++i) v = (v << 8) | d[static_cast<std::size_t>(2 + i)];
    v >>= 6;
    for (int i = 6; i >= 0; --i) {
        const char ch = codeChar(static_cast<unsigned>((v >> (6 * i)) & 63));
        if (!ch) break;
        c.callsign += ch;
    }
    c.snrDb = d[8] / 4.0 - 20;
    return true;
}

Engine::Engine(const Config& c)
    : cfg_(c), self_(speedx::stationHash(c.callsign)), rng_(c.seed), carrier_(false), nav_(-1e9), txEnd_(-1e9), contendFrom_(0), nextDraw_(0),
      backoffUntil_(-1e9), chainFrom_(-1), chainUntil_(-1), contending_(false), awaiting_(false), awaitCall_(false), awaitPeer_(0), ackDeadline_(0), turn_(0) {
    cfg_.window = std::max(1, std::min(64, cfg_.window));
}

Engine::Peer& Engine::peer(unsigned hash) {
    Peer& p = peers_[hash];
    p.hash = hash;
    return p;
}

bool Engine::send(const std::string& to, const std::vector<std::uint8_t>& d, std::string& error) {
    return sendTo(speedx::stationHash(to), d, error);
}

bool Engine::sendTo(unsigned hash, const std::vector<std::uint8_t>& d, std::string& error) {
    if (d.empty() || d.size() > 65535) {
        error = "a datagram is 1 to 65535 bytes";
        return false;
    }
    if (hash == self_ || hash >= kEveryone) {
        error = "not a station to send to";
        return false;
    }
    Peer& p = peer(hash);
    p.queue.push_back(d);
    if (p.state == 0) {  // no session yet: CALL first
        p.state = 1;
        p.retries = 0;
        p.session = 1 + static_cast<unsigned>(std::uniform_int_distribution<int>(0, 254)(rng_));
    }
    return true;
}

std::string Engine::callsignOf(unsigned hash) const {
    std::map<unsigned, Peer>::const_iterator i = peers_.find(hash);
    return i == peers_.end() ? std::string() : i->second.callsign;
}

bool Engine::connected(const std::string& callsign) const {
    std::map<unsigned, Peer>::const_iterator i = peers_.find(speedx::stationHash(callsign));
    return i != peers_.end() && i->second.state == 2;
}

void Engine::disconnect(const std::string& callsign) {
    std::map<unsigned, Peer>::iterator i = peers_.find(speedx::stationHash(callsign));
    if (i == peers_.end()) return;
    Peer& p = i->second;
    if (p.state == 2) {
        p.bye = true;
    } else {  // (calling, or nothing: just stop)
        p.queue.clear();
        p.sent.clear();
        resetSession(p);
        p.queue.clear();
        p.state = 0;
        p.session = 0;
    }
}

bool Engine::broadcast(const std::vector<std::uint8_t>& d, std::string& error) {
    if (d.empty() || d.size() > 4000) {
        error = "a broadcast datagram is 1 to 4000 bytes";
        return false;
    }
    bcast_.push_back(d);
    return true;
}

int Engine::rungOf(const Peer& p) const {
    if (p.haveReported) return rungFor(p.reported, p.margin, prof());
    if (p.haveHeard) return rungFor(p.heardSnr, p.margin, prof());
    // nothing known yet: as if the start rung had 3 dB to spare; each timeout's margin moves it down
    const int start = std::max(0, std::min(cfg_.startRung, static_cast<int>(ladder(prof()).size()) - 1));
    return rungFor(ladder(prof())[static_cast<std::size_t>(start)].thresholdDb + 3.0, p.margin, prof());
}

// Something to send to this peer: a BYE, a CALL, or (in a session) data.
bool Engine::peerWork(const Peer& p) {
    if (p.bye || p.state == 1) return true;
    if (p.state != 2) return false;
    if (!p.queue.empty()) return true;
    for (std::map<std::uint32_t, Slot>::const_iterator s = p.out.begin(); s != p.out.end(); ++s)
        if (s->second.need) return true;
    return false;
}

bool Engine::hasWork() const {
    if (!bcast_.empty()) return true;
    for (std::map<unsigned, Peer>::const_iterator i = peers_.begin(); i != peers_.end(); ++i)
        if (peerWork(i->second)) return true;
    return false;
}

bool Engine::idle() const {
    if (hasWork() || awaiting_ || !acks_.empty()) return false;
    for (std::map<unsigned, Peer>::const_iterator i = peers_.begin(); i != peers_.end(); ++i)
        if (!i->second.out.empty()) return false;
    return true;
}

std::vector<PeerInfo> Engine::peers() const {
    std::vector<PeerInfo> v;
    for (std::map<unsigned, Peer>::const_iterator i = peers_.begin(); i != peers_.end(); ++i) {
        PeerInfo pi;
        pi.hash = i->first;
        pi.snrDb = i->second.haveReported ? i->second.reported : kNaN;
        pi.marginDb = i->second.margin;
        pi.rung = rungOf(i->second);
        pi.queuedBytes = 0;
        for (std::size_t k = 0; k < i->second.queue.size(); ++k) pi.queuedBytes += i->second.queue[k].size();
        pi.slotsInFlight = i->second.out.size();
        v.push_back(pi);
    }
    return v;
}

// ---- the stream in slots ----------------------------------------------------------------------

std::vector<std::uint8_t> Engine::nextSlotBytes(Peer& p) {
    std::vector<std::uint8_t> s;
    s.reserve(static_cast<std::size_t>(kSlotBytes));
    while (static_cast<int>(s.size()) < kSlotBytes) {
        if (p.queue.empty()) break;
        if (p.headOffset == 0) {  // a datagram starts: its length and at least one byte (else padding)
            if (kSlotBytes - static_cast<int>(s.size()) < 3) break;
            const std::size_t n = p.queue.front().size();
            s.push_back(static_cast<std::uint8_t>(n >> 8));
            s.push_back(static_cast<std::uint8_t>(n & 0xFF));
        }
        const std::vector<std::uint8_t>& d = p.queue.front();
        const std::size_t take = std::min(d.size() - p.headOffset, static_cast<std::size_t>(kSlotBytes) - s.size());
        s.insert(s.end(), d.begin() + static_cast<long>(p.headOffset), d.begin() + static_cast<long>(p.headOffset + take));
        p.headOffset += take;
        if (p.headOffset == d.size()) {
            p.sent.push_back(std::make_pair(p.nextSlot, d));  // (until its last slot is acknowledged)
            p.queue.pop_front();
            p.headOffset = 0;
            ++stats_.datagramsSent;
        }
    }
    s.resize(static_cast<std::size_t>(kSlotBytes), 0);  // (padding: a zero length, or fewer than 3 bytes left)
    return s;
}

void Engine::deliverSlots(Peer& p) {
    while (true) {
        std::map<std::uint32_t, std::vector<std::uint8_t> >::iterator it = p.got.find(p.expect);
        if (it == p.got.end()) break;
        const std::vector<std::uint8_t>& s = it->second;
        std::size_t at = 0;
        while (at < s.size()) {
            if (!p.inDatagram) {
                if (s.size() - at < 3) break;
                const std::size_t n = (static_cast<std::size_t>(s[at]) << 8) | s[at + 1];
                at += 2;
                if (n == 0) break;  // padding
                p.inDatagram = true;
                p.want = n;
                p.partial.clear();
            }
            const std::size_t take = std::min(p.want - p.partial.size(), s.size() - at);
            p.partial.insert(p.partial.end(), s.begin() + static_cast<long>(at), s.begin() + static_cast<long>(at + take));
            at += take;
            if (p.partial.size() == p.want) {
                p.inDatagram = false;
                ++stats_.datagramsIn;
                if (deliver_) deliver_(p.hash, p.partial, false);
            }
        }
        p.got.erase(it);
        ++p.expect;
    }
}

// ---- building bursts ---------------------------------------------------------------------------

// A data burst: first, when the last ACK reported codewords missing, increments for them (in their order,
// each from where its bits stopped); then new codewords: slots to send again, then new slots.
bool Engine::buildData(Peer& p, double now, Tx& out) {
    p.lastActive = now;
    int ri = rungOf(p);
    // increments may go some rungs faster (fewer bits: a codeword that just missed needs only a little more),
    // at a rung of the same LDPC size; new codewords then wait for the next burst
    bool faster = false;
    if (cfg_.harq && cfg_.harqStep > 0 && !p.irPending.empty()) {
        int up = ri;
        for (int k = ri + 1; k < static_cast<int>(ladder(prof()).size()) && k <= ri + cfg_.harqStep; ++k)
            if (!ladder(prof())[static_cast<std::size_t>(k)].single && rungZ(ladder(prof())[static_cast<std::size_t>(k)]) == p.irPending[0].z) up = k;
        faster = up != ri;
        ri = up;
    }
    const Rung& r = ladder(prof())[static_cast<std::size_t>(ri)];
    // longer bursts while no third station has been heard lately (two stations alone: fewer turnarounds)
    bool alone = true;
    for (std::map<unsigned, double>::const_iterator i = lastHeard_.begin(); i != lastHeard_.end(); ++i)
        if (i->first != p.hash && now - i->second < 60) alone = false;
    const int maxCw = codewordsFor(r, alone ? std::max(cfg_.maxBurst, cfg_.maxBurstAlone) : cfg_.maxBurst, prof());
    out = Tx();
    out.kind = kData;
    out.peer = p.hash;
    out.rung = ri;
    out.floor = r.floor;
    out.header.level = r.level;
    out.header.flags = kData;
    out.header.source = self_;
    out.header.destination = p.hash;
    std::vector<Group> groups;
    std::vector<std::uint32_t> chosen;
    bool fresh = true;  // new codewords may follow (the receiver tells increments from new ones by count)
    const int bits = rungCodedBits(r), z = rungZ(r);
    if (cfg_.harq && !p.irPending.empty() && !r.single && z == p.irPending[0].z) {
        out.header.flags |= speedx::kIncrement;
        for (std::size_t g = 0; g < p.irPending.size(); ++g) {
            Group G = p.irPending[g];
            bool whole = static_cast<int>(out.codewords.size()) < maxCw;
            for (std::size_t k = 0; k < G.slots.size() && whole; ++k) whole = p.out.count(G.slots[k]) != 0;
            if (!whole) {  // (no room, or cannot be rebuilt: no new codewords after these)
                fresh = false;
                break;
            }
            speedx::Codeword cw;
            cw.sequence = static_cast<int>(G.slots[0] & 0xFF);
            for (std::size_t k = 0; k < G.slots.size(); ++k) {
                Slot& s = p.out[G.slots[k]];
                cw.data.push_back(static_cast<std::uint8_t>(G.slots[k] & 0xFF));
                cw.data.insert(cw.data.end(), s.data.begin(), s.data.end());
                ++s.sends;
                s.need = false;
                ++stats_.slotsResent;
                ++stats_.slotsSent;
                chosen.push_back(G.slots[k]);
            }
            cw.offset = G.sent;
            G.sent += bits;
            out.codewords.push_back(cw);
            groups.push_back(G);
            ++stats_.increments;
        }
    }
    p.irPending.clear();
    if (faster && !out.codewords.empty()) fresh = false;
    if (fresh && static_cast<int>(out.codewords.size()) < maxCw) {
        const std::size_t cap = static_cast<std::size_t>((maxCw - static_cast<int>(out.codewords.size())) * r.slots);
        std::vector<std::uint32_t> pick;
        for (std::map<std::uint32_t, Slot>::iterator s = p.out.begin(); s != p.out.end() && pick.size() < cap; ++s)
            if (s->second.need) pick.push_back(s->first);
        const std::uint32_t base = p.out.empty() ? p.nextSlot : p.out.begin()->first;
        while (pick.size() < cap && !p.queue.empty() && p.nextSlot - base < static_cast<std::uint32_t>(cfg_.window)) {
            Slot s;
            s.data = nextSlotBytes(p);
            p.out[p.nextSlot] = s;
            pick.push_back(p.nextSlot++);
        }
        for (std::size_t i = 0; i < pick.size(); i += static_cast<std::size_t>(r.slots)) {
            speedx::Codeword cw;
            cw.sequence = static_cast<int>(pick[i] & 0xFF);  // (the same codeword the same bits, should it go again as an increment)
            Group g;
            g.sent = bits;
            g.z = z;
            for (std::size_t k = i; k < pick.size() && k < i + static_cast<std::size_t>(r.slots); ++k) {
                Slot& s = p.out[pick[k]];
                cw.data.push_back(static_cast<std::uint8_t>(pick[k] & 0xFF));
                cw.data.insert(cw.data.end(), s.data.begin(), s.data.end());
                if (s.sends) ++stats_.slotsResent;
                ++s.sends;
                s.need = false;
                ++stats_.slotsSent;
                g.slots.push_back(pick[k]);
                chosen.push_back(pick[k]);
            }
            out.codewords.push_back(cw);
            groups.push_back(g);
        }
    }
    if (out.codewords.empty()) return false;
    p.lastGroups = groups;
    if (!p.queue.empty() || p.out.size() > chosen.size()) out.header.flags |= kMore;  // (datagrams queued, or slots not in this burst)
    out.duration = burstSeconds(r, static_cast<int>(out.codewords.size()), prof());
    awaiting_ = true;
    awaitPeer_ = p.hash;
    inFlight_ = chosen;
    ackDeadline_ = now + out.duration + cfg_.ackGap + answerSeconds(r, prof()) + cfg_.ackGrace;
    return true;
}

// A CALL or a BYE: a short burst at the floor level the rate would choose (else the OFDM one).
bool Engine::buildControl(Peer& p, int type, double now, Tx& out) {
    const Rung& r = ladder(prof())[static_cast<std::size_t>(rungOf(p))];
    Control c;
    c.type = type;
    c.session = p.session;
    c.callsign = cfg_.callsign;
    out = Tx();
    out.kind = kControl;
    out.isShort = true;
    out.peer = p.hash;
    out.floor = r.floor;
    out.header.level = r.floor ? r.level : 2;
    out.header.flags = kControl;
    out.header.source = self_;
    out.header.destination = p.hash;
    if (type == kCall) {  // a session's first CALL waits a random 0..callJitter (two stations starting at once)
        if (p.callSession != p.session) {
            p.callSession = p.session;
            p.callNotBefore = now + std::uniform_real_distribution<double>(0, std::max(0.0, cfg_.callJitter))(rng_);
        }
        if (now < p.callNotBefore) return false;
    }
    out.shortData = encodeControl(c);
    sign(out.shortData, p.hash);
    p.lastActive = now;
    out.duration = r.floor ? speedx::FloorModulator::shortDuration(*speedx::floorLevelByNumber(r.level)) : speedx::Modulator::shortDuration(prof());
    if (type == kCall) {
        awaiting_ = true;
        awaitCall_ = true;
        awaitPeer_ = p.hash;
        inFlight_.clear();
        ackDeadline_ = now + out.duration + cfg_.ackGap + out.duration + cfg_.ackGrace;  // (the ACCEPT is as long as the CALL)
        ++stats_.calls;
    } else {  // BYE: the session ends here, and what was for it with it
        p.bye = false;
        p.queue.clear();
        p.sent.clear();
        resetSession(p);
        p.queue.clear();
        p.state = 0;
        p.session = 0;
    }
    return true;
}

// Both directions afresh: datagrams not known delivered queued again whole (ahead of the rest), the slots
// and what was kept of the other side's codewords forgotten.
void Engine::resetSession(Peer& p) {
    std::deque<std::vector<std::uint8_t> > q;
    for (std::size_t i = 0; i < p.sent.size(); ++i) q.push_back(p.sent[i].second);
    q.insert(q.end(), p.queue.begin(), p.queue.end());
    p.queue.swap(q);
    p.headOffset = 0;
    p.sent.clear();
    p.out.clear();
    p.nextSlot = 0;
    p.irPending.clear();
    p.lastGroups.clear();
    if (awaiting_ && awaitPeer_ == p.hash) {
        awaiting_ = false;
        awaitCall_ = false;
        inFlight_.clear();
    }
    p.expect = 0;
    p.got.clear();
    p.inDatagram = false;
    p.want = 0;
    p.partial.clear();
    p.stored.clear();
    for (std::size_t i = 0; i < acks_.size(); ++i)
        if (acks_[i].peer == p.hash) acks_.erase(acks_.begin() + static_cast<long>(i)), --i;
    ++stats_.resets;
}

// An answer (ACK or control message) one ACK gap after rx, as the burst answered was sent (floor or OFDM, its
// level); it replaces an older answer owed to the same station.
void Engine::answer(const Rx& rx, int kind, const std::vector<std::uint8_t>& data) {
    Pending a;
    a.at = rx.end + cfg_.ackGap;
    a.peer = rx.burst.header.source;
    a.floor = rx.floor;
    a.level = rx.burst.header.level;
    // A floor burst heard well above its level's threshold: answer at a faster floor level, or as an OFDM
    // short burst (good from about 0 dB), with 3 dB to spare for the way back - shorter answers (an F0
    // answer lasts 17.7 s).  The sender hears every level.
    if (rx.floor && rx.burst.headerOk) {
        const std::vector<Rung>& l = ladder(prof());
        const double snr = rx.burst.snrDb - 3;
        if (snr >= 0) {
            a.floor = false;
            a.level = 2;
        } else {
            for (std::size_t i = 0; i < l.size(); ++i)
                if (l[i].floor && l[i].level > a.level && l[i].thresholdDb <= snr) a.level = l[i].level;
        }
    }
    a.kind = kind;
    a.data = data;
    for (std::size_t i = 0; i < acks_.size(); ++i)
        if (acks_[i].peer == a.peer) acks_.erase(acks_.begin() + static_cast<long>(i)), --i;
    acks_.push_back(a);
}

bool Engine::buildBroadcast(double now, Tx& out) {
    (void)now;
    const int ri = std::max(0, std::min(cfg_.broadcastRung, static_cast<int>(ladder(prof()).size()) - 1));
    const Rung& r = ladder(prof())[static_cast<std::size_t>(ri)];
    const int maxCw = codewordsFor(r, cfg_.maxBurst, prof());
    const std::size_t cap = static_cast<std::size_t>(r.floor ? speedx::floorCodewordCapacity(*speedx::floorLevelByNumber(r.level))
                                                             : speedx::codewordCapacity(*speedx::levelByNumber(r.level)));
    out = Tx();
    out.kind = kBroadcast;
    out.peer = kEveryone;
    out.rung = ri;
    out.floor = r.floor;
    out.header.level = r.level;
    out.header.flags = kBroadcast;
    out.header.source = self_;
    out.header.destination = kEveryone;
    speedx::Codeword cw;
    // entries [length 2 (bit 15: continues in the next codeword)][bytes], never across codewords; a datagram
    // always ends in the burst it starts in (the burst grows past maxBurst for it, to 63 codewords)
    while (!bcast_.empty() && static_cast<int>(out.codewords.size()) + (cw.data.empty() ? 0 : 1) <= maxCw) {
        const std::vector<std::uint8_t> d = bcast_.front();
        std::size_t pieces = 0, room = cap - cw.data.size(), left = d.size();
        while (left > 0) {
            if (room < 3) room = cap, ++pieces;
            const std::size_t take = std::min(left, room - 2);
            left -= take;
            room -= take + 2;
        }
        const int need = static_cast<int>(out.codewords.size()) + static_cast<int>(pieces) + 1;
        if (need > (r.single ? 1 : 63)) {
            if (out.codewords.empty() && cw.data.empty()) bcast_.pop_front();  // (cannot go at this rung at all)
            break;
        }
        bcast_.pop_front();
        std::size_t at = 0;
        while (at < d.size()) {
            if (cap - cw.data.size() < 3) {
                cw.sequence = static_cast<int>(out.codewords.size());
                out.codewords.push_back(cw);
                cw = speedx::Codeword();
            }
            const std::size_t take = std::min(d.size() - at, cap - cw.data.size() - 2);
            const bool more = at + take < d.size();
            const unsigned len = static_cast<unsigned>(take) | (more ? 0x8000u : 0u);
            cw.data.push_back(static_cast<std::uint8_t>(len >> 8));
            cw.data.push_back(static_cast<std::uint8_t>(len & 0xFF));
            cw.data.insert(cw.data.end(), d.begin() + static_cast<long>(at), d.begin() + static_cast<long>(at + take));
            at += take;
            if (more) {
                cw.sequence = static_cast<int>(out.codewords.size());
                out.codewords.push_back(cw);
                cw = speedx::Codeword();
            }
        }
        if (r.single) break;
    }
    if (!cw.data.empty()) {
        cw.sequence = static_cast<int>(out.codewords.size());
        out.codewords.push_back(cw);
    }
    if (out.codewords.empty()) return false;
    out.duration = burstSeconds(r, static_cast<int>(out.codewords.size()), prof());
    return true;
}

// ---- what is heard --------------------------------------------------------------------------

void Engine::heard(const Rx& rx, double now) {
    const speedx::Burst& b = rx.burst;
    if (!b.headerOk) return;
    const unsigned src = b.header.source, dst = b.header.destination;
    if (src == self_) return;
    lastHeard_[src] = now;
    const int kind = static_cast<int>(b.header.flags & 3);
    const int ri = b.header.codewords > 0 ? rungIndex(rx.floor, b.header.level, prof()) : -1;
    if (kind == kData && b.header.codewords > 0) {
        // the channel is held until this burst's ACK is over (ours to send, or another station's)
        const Rung& r = ladder(prof())[static_cast<std::size_t>(ri >= 0 ? ri : 0)];
        reserve(rx.end + cfg_.ackGap + answerSeconds(r, prof()) + 0.2);
        if (dst == self_) onData(rx, now);
    } else if (kind == kAck && b.shortOk) {
        // an ACK for others: keep off for the hold it carries (the sender's next burst, which we may not hear)
        reserve(rx.end + 0.2 + (dst != self_ && cfg_.ackReservation ? ackHold(b.shortData) : 0));
        if (dst == self_) onAck(rx, now);
    } else if (kind == kBroadcast && b.header.codewords > 0) {
        reserve(rx.end + 0.2);
        onBroadcast(rx);
    } else if (kind == kControl && b.shortOk) {
        Control c;
        // a CALL holds the channel until its ACCEPT (as long as the CALL) is over
        const bool known = decodeControl(b.shortData, c);
        if (known && c.type == kCall) reserve(rx.end + cfg_.ackGap + shortSeconds(rx.floor, rx.burst.header.level, prof()) + 0.2);
        // an ACCEPT for others: the caller's first data burst follows, which we may not hear (hidden stations)
        else if (known && c.type == kAccept && dst != self_ && cfg_.ackReservation)
            reserve(rx.end + cfg_.ackGap + cfg_.maxBurst + cfg_.ackGap + shortSeconds(rx.floor, rx.burst.header.level, prof()) + 0.2);
        else reserve(rx.end + 0.2);
        if (dst == self_) onControl(rx, now);
    }
}

void Engine::onControl(const Rx& rx, double now) {
    Control c;
    if (!decodeControl(rx.burst.shortData, c)) return;
    const unsigned src = rx.burst.header.source;
    if (!cfg_.authKey.empty() && !controlSigned(rx.burst.shortData, cfg_.authKey, src, self_, minuteNow())) {
        ++stats_.authRejected;
        return;
    }
    Peer& p = peer(src);
    p.lastActive = now;
    if (!c.callsign.empty()) p.callsign = c.callsign;
    p.haveHeard = true;
    p.heardSnr = rx.burst.snrDb;
    if (c.type == kCall) {
        if (p.state == 1 && self_ < src) return;  // (both calling: the lower hash keeps its CALL; ours stands)
        if (p.state != 2 || p.session != c.session) {
            resetSession(p);
            p.session = c.session;
        }
        p.state = 2;
        p.retries = 0;
        p.margin = 3;  // (our own CALLs' timeouts said nothing about the data's rate)
        if (awaiting_ && awaitCall_ && awaitPeer_ == src) awaiting_ = awaitCall_ = false;
        Control a;
        a.type = kAccept;
        a.session = c.session;
        a.callsign = cfg_.callsign;
        a.snrDb = rx.burst.snrDb;
        answer(rx, kControl, encodeControl(a));
        ++stats_.accepts;
    } else if (c.type == kAccept) {
        if (p.state != 1 || c.session != p.session || !awaiting_ || !awaitCall_ || awaitPeer_ != src) return;
        p.state = 2;
        p.haveReported = true;
        p.reported = c.snrDb;
        p.margin = 3;
        p.retries = 0;
        awaiting_ = awaitCall_ = false;
        backoffUntil_ = -1e9;
    } else if (c.type == kReset) {  // it has no session with us: start one again
        if (p.state == 0) return;
        resetSession(p);
        p.state = p.queue.empty() ? 0 : 1;
        p.session = p.state ? 1 + static_cast<unsigned>(std::uniform_int_distribution<int>(0, 254)(rng_)) : 0;
        p.retries = 0;
    } else if (c.type == kBye) {
        if (p.state != 2 || c.session != p.session) return;
        resetSession(p);
        p.state = p.queue.empty() ? 0 : 1;
        p.session = p.state ? 1 + static_cast<unsigned>(std::uniform_int_distribution<int>(0, 254)(rng_)) : 0;
    }
}

void Engine::onData(const Rx& rx, double now) {
    const speedx::Burst& b = rx.burst;
    Peer& p = peer(b.header.source);
    p.lastActive = now;
    p.haveHeard = true;
    p.heardSnr = b.snrDb;
    if (p.state != 2) {  // data without a session (we restarted, or never had one): ask for a new one
        Control c;
        c.type = kReset;
        c.callsign = cfg_.callsign;
        answer(rx, kControl, encodeControl(c));
        return;
    }
    auto take = [&p](const speedx::Codeword& cw) {
        for (std::size_t at = 0; at + 1 + static_cast<std::size_t>(kSlotBytes) <= cw.data.size(); at += 1 + static_cast<std::size_t>(kSlotBytes)) {
            const std::uint32_t d = (cw.data[at] - (p.expect & 0xFF)) & 0xFF;
            if (d >= 128) continue;  // (an old one again)
            const std::uint32_t abs = p.expect + d;
            if (!p.got.count(abs)) p.got[abs] = std::vector<std::uint8_t>(cw.data.begin() + static_cast<long>(at + 1), cw.data.begin() + static_cast<long>(at + 1 + kSlotBytes));
        }
    };
    // a burst of increments: codeword i completes the i-th codeword kept from the last data burst; what still
    // fails is kept, in order, for the next one (z 0: nothing to add to, kept only to hold the order)
    const bool increment = (b.header.flags & speedx::kIncrement) != 0;
    const int ri = rungIndex(rx.floor, b.header.level, prof());
    const int z = ri >= 0 ? rungZ(ladder(prof())[static_cast<std::size_t>(ri)]) : 0;
    std::vector<speedx::SoftCodeword> kept;
    const std::size_t increments = increment ? p.stored.size() : 0;  // (the first ones; new codewords after them)
    for (std::size_t i = 0; i < b.codewords.size(); ++i) {
        const speedx::Codeword& cw = b.codewords[i];
        if (cw.ok) {  // (decoded where it was heard)
            take(cw);
            continue;
        }
        if (i < increments) {
            if (i < p.stored.size() && p.stored[i].z() == z && z && !cw.soft.empty()) {
                speedx::SoftCodeword s = p.stored[i];
                s.keep(cw.soft);
                speedx::Codeword done;
                if (s.decode(done)) {
                    take(done);
                    ++stats_.incrementsDecoded;
                    continue;
                }
                kept.push_back(s);
            } else {
                kept.push_back(speedx::SoftCodeword(0));
            }
        } else if (!cw.soft.empty() && z) {
            speedx::SoftCodeword s(z);
            s.keep(cw.soft);
            kept.push_back(s);
        } else {
            kept.push_back(speedx::SoftCodeword(0));
        }
    }
    p.stored = kept;
    deliverSlots(p);
    std::uint64_t bitmap = 0;
    for (int i = 0; i < 64; ++i)
        if (p.got.count(p.expect + 1 + static_cast<std::uint32_t>(i))) bitmap |= 1ull << (63 - i);
    double hold = 0;
    if (cfg_.ackReservation && (b.header.flags & kMore)) {  // the next burst like this one, then its ACK
        const int ri = rungIndex(rx.floor, b.header.level, prof());
        const Rung& r = ladder(prof())[static_cast<std::size_t>(ri >= 0 ? ri : 0)];
        hold = cfg_.ackGap + burstSeconds(r, b.header.codewords, prof()) + cfg_.ackGap + answerSeconds(r, prof());
    }
    answer(rx, kAck, encodeAck(p.expect, bitmap, b.snrDb, hold));
}

void Engine::onAck(const Rx& rx, double now) {
    std::uint8_t e = 0;
    std::uint64_t bitmap = 0;
    double snr = 0;
    if (!decodeAck(rx.burst.shortData, e, bitmap, snr)) return;
    Peer& p = peer(rx.burst.header.source);
    p.lastActive = now;
    ++stats_.acksHeard;
    p.haveReported = true;
    p.reported = snr;
    // the slot number the ACK means: within what we have sent
    const std::uint32_t base = p.out.empty() ? p.nextSlot : p.out.begin()->first;
    const std::uint32_t expect = base + ((e - (base & 0xFF)) & 0xFF);
    if (expect > p.nextSlot) return;  // (makes no sense)
    for (std::map<std::uint32_t, Slot>::iterator s = p.out.begin(); s != p.out.end();) {
        const std::uint32_t k = s->first;
        bool ok = k < expect;
        if (!ok && k > expect && k - expect - 1 < 64) ok = (bitmap >> (63 - (k - expect - 1))) & 1;
        if (ok) p.out.erase(s++);
        else ++s;
    }
    {  // datagrams whose last slot is below the lowest slot not acknowledged: delivered
        const std::uint32_t low = p.out.empty() ? p.nextSlot : p.out.begin()->first;
        while (!p.sent.empty() && p.sent.front().first < low) p.sent.pop_front();
    }
    if (awaiting_ && awaitPeer_ == p.hash && !awaitCall_) {
        int lost = 0;
        for (std::size_t i = 0; i < inFlight_.size(); ++i) {
            std::map<std::uint32_t, Slot>::iterator s = p.out.find(inFlight_[i]);
            if (s != p.out.end()) s->second.need = true, ++lost;
        }
        // the codewords of that burst still missing: completed by increments next (in their order)
        p.irPending.clear();
        if (cfg_.harq && lost)
            for (std::size_t g = 0; g < p.lastGroups.size(); ++g) {
                bool missing = false;
                for (std::size_t k = 0; k < p.lastGroups[g].slots.size(); ++k) missing = missing || p.out.count(p.lastGroups[g].slots[k]);
                if (missing) p.irPending.push_back(p.lastGroups[g]);
            }
        if (lost == 0) p.margin = std::max(1.0, p.margin - 0.5);
        else p.margin = std::min(12.0, p.margin + (lost * 3 >= static_cast<int>(inFlight_.size()) ? 1.5 : 0.75));
        p.retries = 0;
        awaiting_ = false;
        inFlight_.clear();
        backoffUntil_ = -1e9;
    }
}

void Engine::onBroadcast(const Rx& rx) {
    std::vector<std::uint8_t> partial;
    bool inPiece = false, afterLoss = false;
    for (std::size_t i = 0; i < rx.burst.codewords.size(); ++i) {
        const speedx::Codeword& cw = rx.burst.codewords[i];
        if (!cw.ok) {
            inPiece = false;
            afterLoss = true;
            partial.clear();
            continue;
        }
        std::size_t at = 0;
        // after a lost codeword this one's first entry may be the tail of a datagram whose start was lost
        // (an entry does not say it continues one): drop it, and the rest of that datagram, unseen
        bool dropping = afterLoss;
        afterLoss = false;
        while (at + 2 <= cw.data.size()) {
            const unsigned len = (static_cast<unsigned>(cw.data[at]) << 8) | cw.data[at + 1];
            const std::size_t n = len & 0x7FFF;
            at += 2;
            if (n == 0 || at + n > cw.data.size()) break;
            if (dropping) {
                at += n;
                dropping = false;
                if (len & 0x8000) afterLoss = true;  // (it goes on into the next codeword: drop that piece too)
                continue;
            }
            if (!inPiece) partial.clear();
            partial.insert(partial.end(), cw.data.begin() + static_cast<long>(at), cw.data.begin() + static_cast<long>(at + n));
            at += n;
            inPiece = (len & 0x8000) != 0;
            if (!inPiece) {
                ++stats_.broadcastsIn;
                if (deliver_) deliver_(rx.burst.header.source, partial, true);
                partial.clear();
            }
        }
    }
}

void Engine::carrier(bool busy, double now) {
    (void)now;
    carrier_ = busy;
}

void Engine::timeout(double now) {
    ++stats_.timeouts;
    Peer& p = peer(awaitPeer_);
    if (awaitCall_) {  // a CALL unanswered: the next one goes lower (the margin moves the floor level down)
        awaiting_ = awaitCall_ = false;
        p.margin = std::min(12.0, p.margin + 2);
        if (++p.retries >= cfg_.maxCalls) {
            ++stats_.linkFailures;
            p.queue.clear();
            p.sent.clear();
            p.headOffset = 0;
            p.out.clear();
            p.state = 0;
            p.session = 0;
            p.retries = 0;
        }
        // back off a random 0..2^retries CALLs' time (at most 4) (a CALL at the floor levels lasts seconds: two stations
        // that cannot hear each other would otherwise call again together and collide again at the callee)
        const Rung& r = ladder(prof())[static_cast<std::size_t>(rungOf(p))];
        const double call = shortSeconds(r.floor, r.floor ? r.level : 2, prof()) + cfg_.ackGap;
        const double range = std::max(4 * cfg_.slotTime, call * static_cast<double>(1 << std::min(p.retries, 2)));
        backoffUntil_ = now + std::uniform_real_distribution<double>(0, range)(rng_);
        return;
    }
    for (std::size_t i = 0; i < inFlight_.size(); ++i) {
        std::map<std::uint32_t, Slot>::iterator s = p.out.find(inFlight_[i]);
        if (s != p.out.end()) s->second.need = true;
    }
    inFlight_.clear();
    awaiting_ = false;
    p.irPending.clear();  // (the other station may not have heard that burst: start the codewords afresh)
    p.lastGroups.clear();
    p.margin = std::min(12.0, p.margin + 2);
    if (++p.retries > cfg_.maxRetries) {  // the link is gone: drop what was for it
        ++stats_.linkFailures;
        p.queue.clear();
        p.sent.clear();
        p.headOffset = 0;
        p.out.clear();
        p.retries = 0;
        p.state = 0;
        p.session = 0;
    }
    // back off a random number of slots, the range doubling with each retry in a row
    const int range = 4 << std::min(p.retries, 5);
    backoffUntil_ = now + cfg_.slotTime * std::uniform_int_distribution<int>(0, range)(rng_);
}

// ---- the channel ---------------------------------------------------------------------------------

long long Engine::minuteNow() const {
    if (cfg_.utcMinute) return cfg_.utcMinute();
    return static_cast<long long>(std::time(0)) / 60;
}

void Engine::sign(std::vector<std::uint8_t>& d, unsigned destination) const {
    if (!cfg_.authKey.empty()) signControl(d, cfg_.authKey, self_, destination, minuteNow());
}

bool Engine::poll(double now, Tx& out) {
    if (now < txEnd_) return false;
    // sessions idle for idleTimeout (nothing to send, nothing sent or heard) are closed with a BYE
    if (cfg_.idleTimeout > 0)
        for (std::map<unsigned, Peer>::iterator i = peers_.begin(); i != peers_.end(); ++i) {
            Peer& p = i->second;
            if (p.state == 2 && !p.bye && p.queue.empty() && p.out.empty() && p.lastActive >= 0 && now - p.lastActive > cfg_.idleTimeout) {
                p.bye = true;
                ++stats_.idleClosed;
            }
        }
    // an ACK owed goes at its time, whatever the channel (the channel is reserved for it)
    for (std::size_t i = 0; i < acks_.size(); ++i) {
        if (now < acks_[i].at) continue;
        const Pending a = acks_[i];
        acks_.erase(acks_.begin() + static_cast<long>(i));
        if (now > a.at + 1.0) {  // (too late: the sender has given up on it)
            --i;
            continue;
        }
        out = Tx();
        out.kind = a.kind;
        out.isShort = true;
        out.peer = a.peer;
        out.floor = a.floor;
        out.header.level = a.floor ? a.level : 2;
        out.header.flags = static_cast<unsigned>(a.kind);
        out.header.source = self_;
        out.header.destination = a.peer;
        out.shortData = a.data;
        if (a.kind == kControl) sign(out.shortData, a.peer);
        out.duration = a.floor ? speedx::FloorModulator::shortDuration(*speedx::floorLevelByNumber(a.level)) : speedx::Modulator::shortDuration(prof());
        txEnd_ = now + out.duration;
        contending_ = false;
        // the turn passes to us: data of ours may follow the ACK without contending
        chainFrom_ = txEnd_ + cfg_.ackGap;
        chainUntil_ = chainFrom_ + cfg_.slotTime;
        if (a.kind == kAck) ++stats_.acksSent;
        stats_.airSeconds += out.duration;
        return true;
    }
    if (awaiting_) {
        if (now < ackDeadline_) return false;
        timeout(now);
    }
    if (!hasWork()) {
        contending_ = false;
        return false;
    }
    const bool chained = now >= chainFrom_ && now <= chainUntil_ && !carrier_;
    if (!chained && (carrier_ || now < nav_)) {
        contending_ = false;
        return false;
    }
    if (!contending_) {  // the channel has just cleared: a gap longer than the ACK gap first
        contending_ = true;
        contendFrom_ = now + cfg_.ackGap + cfg_.slotTime;
        nextDraw_ = contendFrom_;
    }
    if (!chained) {
        if (now < contendFrom_ || now < backoffUntil_ || now < nextDraw_) return false;
        nextDraw_ = now + cfg_.slotTime;
        // p-persistence, p no more than 1 / the stations active in the last minute (us included)
        int active = 1;
        for (std::map<unsigned, double>::const_iterator i = lastHeard_.begin(); i != lastHeard_.end(); ++i) active += now - i->second < 60;
        const double p = std::min((cfg_.persistence + 1) / 256.0, 1.0 / active);
        if (std::uniform_real_distribution<double>(0, 1)(rng_) >= p) return false;
    }
    // whose turn: round robin over the broadcast queue and the peers with something to send
    std::vector<unsigned> who;
    if (!bcast_.empty()) who.push_back(kEveryone);
    for (std::map<unsigned, Peer>::iterator i = peers_.begin(); i != peers_.end(); ++i)
        if (peerWork(i->second)) who.push_back(i->first);
    for (std::size_t k = 0; k < who.size(); ++k) {
        const unsigned w = who[(turn_ + k) % who.size()];
        bool built;
        if (w == kEveryone) built = buildBroadcast(now, out);
        else if (peers_[w].bye) built = buildControl(peers_[w], kBye, now, out);
        else if (peers_[w].state == 1) built = buildControl(peers_[w], kCall, now, out);
        else built = buildData(peers_[w], now, out);
        if (!built) continue;
        turn_ = static_cast<unsigned>((turn_ + k + 1) % who.size());
        txEnd_ = now + out.duration;
        contending_ = false;
        chainUntil_ = -1;
        ++stats_.bursts;
        stats_.airSeconds += out.duration;
        return true;
    }
    return false;
}

}  // namespace sxlink

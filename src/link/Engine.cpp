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

#include <algorithm>
#include <cmath>
#include <limits>

#include "speedx/Floor.h"

namespace sxlink {

namespace {

const unsigned kEveryone = 0xFFF;
const double kNaN = std::numeric_limits<double>::quiet_NaN();

int rungIndex(bool floor, int level) {
    const std::vector<Rung>& l = ladder();
    for (std::size_t i = 0; i < l.size(); ++i)
        if (l[i].floor == floor && l[i].level == level) return static_cast<int>(i);
    return -1;
}

}  // namespace

std::vector<std::uint8_t> encodeAck(std::uint32_t expect, std::uint64_t bitmap, double snrDb) {
    std::vector<std::uint8_t> d(static_cast<std::size_t>(speedx::kShortBytes), 0);
    d[0] = static_cast<std::uint8_t>(expect & 0xFF);
    for (int i = 0; i < 8; ++i) d[static_cast<std::size_t>(1 + i)] = static_cast<std::uint8_t>(bitmap >> (56 - 8 * i));
    const double q = std::max(0.0, std::min(255.0, std::floor((snrDb + 20) * 4 + 0.5)));
    d[9] = static_cast<std::uint8_t>(q);
    return d;
}

bool decodeAck(const std::vector<std::uint8_t>& d, std::uint8_t& expectLow, std::uint64_t& bitmap, double& snrDb) {
    if (d.size() != static_cast<std::size_t>(speedx::kShortBytes)) return false;
    expectLow = d[0];
    bitmap = 0;
    for (int i = 0; i < 8; ++i) bitmap = (bitmap << 8) | d[static_cast<std::size_t>(1 + i)];
    snrDb = d[9] / 4.0 - 20;
    return true;
}

Engine::Engine(const Config& c)
    : cfg_(c), self_(speedx::stationHash(c.callsign)), rng_(c.seed), carrier_(false), nav_(-1e9), txEnd_(-1e9), contendFrom_(0), nextDraw_(0),
      backoffUntil_(-1e9), chainFrom_(-1), chainUntil_(-1), contending_(false), awaiting_(false), awaitPeer_(0), ackDeadline_(0), turn_(0) {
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
    peer(hash).queue.push_back(d);
    return true;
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
    if (p.haveReported) return rungFor(p.reported, p.margin);
    if (p.haveHeard) return rungFor(p.heardSnr, p.margin);
    // nothing known yet: as if the start rung had 3 dB to spare; each timeout's margin moves it down
    const int start = std::max(0, std::min(cfg_.startRung, static_cast<int>(ladder().size()) - 1));
    return rungFor(ladder()[static_cast<std::size_t>(start)].thresholdDb + 3.0, p.margin);
}

bool Engine::hasWork() const {
    if (!bcast_.empty()) return true;
    for (std::map<unsigned, Peer>::const_iterator i = peers_.begin(); i != peers_.end(); ++i) {
        const Peer& p = i->second;
        if (!p.queue.empty()) return true;
        for (std::map<std::uint32_t, Slot>::const_iterator s = p.out.begin(); s != p.out.end(); ++s)
            if (s->second.need) return true;
    }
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
    int ri = rungOf(p);
    // increments may go some rungs faster (fewer bits: a codeword that just missed needs only a little more),
    // at a rung of the same LDPC size; new codewords then wait for the next burst
    bool faster = false;
    if (cfg_.harq && cfg_.harqStep > 0 && !p.irPending.empty()) {
        int up = ri;
        for (int k = ri + 1; k < static_cast<int>(ladder().size()) && k <= ri + cfg_.harqStep; ++k)
            if (!ladder()[static_cast<std::size_t>(k)].single && rungZ(ladder()[static_cast<std::size_t>(k)]) == p.irPending[0].z) up = k;
        faster = up != ri;
        ri = up;
    }
    const Rung& r = ladder()[static_cast<std::size_t>(ri)];
    // longer bursts while no third station has been heard lately (two stations alone: fewer turnarounds)
    bool alone = true;
    for (std::map<unsigned, double>::const_iterator i = lastHeard_.begin(); i != lastHeard_.end(); ++i)
        if (i->first != p.hash && now - i->second < 60) alone = false;
    const int maxCw = codewordsFor(r, alone ? std::max(cfg_.maxBurst, cfg_.maxBurstAlone) : cfg_.maxBurst);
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
    out.duration = burstSeconds(r, static_cast<int>(out.codewords.size()));
    awaiting_ = true;
    awaitPeer_ = p.hash;
    inFlight_ = chosen;
    ackDeadline_ = now + out.duration + cfg_.ackGap + answerSeconds(r) + cfg_.ackGrace;
    return true;
}

bool Engine::buildBroadcast(double now, Tx& out) {
    (void)now;
    const int ri = std::max(0, std::min(cfg_.broadcastRung, static_cast<int>(ladder().size()) - 1));
    const Rung& r = ladder()[static_cast<std::size_t>(ri)];
    const int maxCw = codewordsFor(r, cfg_.maxBurst);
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
    out.duration = burstSeconds(r, static_cast<int>(out.codewords.size()));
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
    const int ri = b.header.codewords > 0 ? rungIndex(rx.floor, b.header.level) : -1;
    if (kind == kData && b.header.codewords > 0) {
        // the channel is held until this burst's ACK is over (ours to send, or another station's)
        const Rung& r = ladder()[static_cast<std::size_t>(ri >= 0 ? ri : 0)];
        reserve(rx.end + cfg_.ackGap + answerSeconds(r) + 0.2);
        if (dst == self_) onData(rx, now);
    } else if (kind == kAck && b.shortOk) {
        reserve(rx.end + 0.2);
        if (dst == self_) onAck(rx, now);
    } else if (kind == kBroadcast && b.header.codewords > 0) {
        reserve(rx.end + 0.2);
        onBroadcast(rx);
    }
}

void Engine::onData(const Rx& rx, double now) {
    (void)now;
    const speedx::Burst& b = rx.burst;
    Peer& p = peer(b.header.source);
    p.haveHeard = true;
    p.heardSnr = b.snrDb;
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
    const int ri = rungIndex(rx.floor, b.header.level);
    const int z = ri >= 0 ? rungZ(ladder()[static_cast<std::size_t>(ri)]) : 0;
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
    // the ACK: this answer replaces an older one owed to the same station
    Pending a;
    a.at = rx.end + cfg_.ackGap;
    a.peer = p.hash;
    a.floor = rx.floor;
    a.level = b.header.level;
    a.data = encodeAck(p.expect, bitmap, b.snrDb);
    for (std::size_t i = 0; i < acks_.size(); ++i)
        if (acks_[i].peer == p.hash) acks_.erase(acks_.begin() + static_cast<long>(i)), --i;
    acks_.push_back(a);
}

void Engine::onAck(const Rx& rx, double now) {
    (void)now;
    std::uint8_t e = 0;
    std::uint64_t bitmap = 0;
    double snr = 0;
    if (!decodeAck(rx.burst.shortData, e, bitmap, snr)) return;
    Peer& p = peer(rx.burst.header.source);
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
    if (awaiting_ && awaitPeer_ == p.hash) {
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
    bool inPiece = false;
    for (std::size_t i = 0; i < rx.burst.codewords.size(); ++i) {
        const speedx::Codeword& cw = rx.burst.codewords[i];
        if (!cw.ok) {
            inPiece = false;
            partial.clear();
            continue;
        }
        std::size_t at = 0;
        while (at + 2 <= cw.data.size()) {
            const unsigned len = (static_cast<unsigned>(cw.data[at]) << 8) | cw.data[at + 1];
            const std::size_t n = len & 0x7FFF;
            at += 2;
            if (n == 0 || at + n > cw.data.size()) break;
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
        p.headOffset = 0;
        p.out.clear();
        p.retries = 0;
    }
    // back off a random number of slots, the range doubling with each retry in a row
    const int range = 4 << std::min(p.retries, 5);
    backoffUntil_ = now + cfg_.slotTime * std::uniform_int_distribution<int>(0, range)(rng_);
}

// ---- the channel ---------------------------------------------------------------------------------

bool Engine::poll(double now, Tx& out) {
    if (now < txEnd_) return false;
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
        out.kind = kAck;
        out.isShort = true;
        out.peer = a.peer;
        out.floor = a.floor;
        out.header.level = a.floor ? a.level : 2;
        out.header.flags = kAck;
        out.header.source = self_;
        out.header.destination = a.peer;
        out.shortData = a.data;
        out.duration = a.floor ? speedx::FloorModulator::shortDuration(*speedx::floorLevelByNumber(a.level)) : speedx::Modulator::shortDuration();
        txEnd_ = now + out.duration;
        contending_ = false;
        // the turn passes to us: data of ours may follow the ACK without contending
        chainFrom_ = txEnd_ + cfg_.ackGap;
        chainUntil_ = chainFrom_ + cfg_.slotTime;
        ++stats_.acksSent;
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
    for (std::map<unsigned, Peer>::iterator i = peers_.begin(); i != peers_.end(); ++i) {
        bool work = !i->second.queue.empty();
        for (std::map<std::uint32_t, Slot>::iterator s = i->second.out.begin(); !work && s != i->second.out.end(); ++s) work = s->second.need;
        if (work) who.push_back(i->first);
    }
    for (std::size_t k = 0; k < who.size(); ++k) {
        const unsigned w = who[(turn_ + k) % who.size()];
        const bool built = w == kEveryone ? buildBroadcast(now, out) : buildData(peers_[w], now, out);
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

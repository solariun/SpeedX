// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/live/StreamReceiver.cpp
//  Layer:  Live (SpeedX on a running radio)
//
//  What this file does
//  -------------------
//  StreamReceiver.h: short looks for burst starts, one decode per burst at
//  its end, an energy-based carrier sense.
// ============================================================================
#include "StreamReceiver.h"

#include <algorithm>
#include <cmath>

namespace sxlive {

namespace {

const double kMargin = 0.15;  // s of audio either side of a burst's span when it is decoded

}  // namespace

namespace {

// RBJ cookbook Butterworth sections (Q = 0.7071).
void design(double f, double rate, bool high, double& b0, double& b1, double& b2, double& a1, double& a2) {
    const double w = 2 * 3.14159265358979323846 * f / rate, cw = std::cos(w), al = std::sin(w) / (2 * 0.70710678);
    const double a0 = 1 + al;
    if (high) b0 = (1 + cw) / 2, b1 = -(1 + cw), b2 = (1 + cw) / 2;
    else b0 = (1 - cw) / 2, b1 = 1 - cw, b2 = (1 - cw) / 2;
    b0 /= a0, b1 /= a0, b2 /= a0;
    a1 = -2 * cw / a0;
    a2 = (1 - al) / a0;
}

}  // namespace

StreamReceiver::StreamReceiver(const Config& c)
    : cfg_(c), rate_(c.profile->rate), total_(0), lastLook_(0), lastFloorLook_(0), phy_(*c.profile), ofdm_(*c.profile), shortPower_(0), noiseFloor_(-1), deafUntil_(-1) {
    for (int i = 0; i < 2; ++i) {
        Biquad h = {0, 0, 0, 0, 0, 0, 0, 0, 0}, l = h;
        design(c.profile->lowHz() + 50, c.profile->rate, true, h.b0, h.b1, h.b2, h.a1, h.a2);
        design(c.profile->highHz() - 50, c.profile->rate, false, l.b0, l.b1, l.b2, l.a1, l.a2);
        hp_[i] = h;
        lp_[i] = l;
    }
}

void StreamReceiver::push(const float* x, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
        ring_.push_back(x[i]);
        // energy: 20 ms average power, against a floor that follows the quietest level (rises slowly)
        const double v = lp_[1].run(lp_[0].run(hp_[1].run(hp_[0].run(x[i]))));
        shortPower_ += (v * v - shortPower_) / (0.02 * rate_);
        // the floor: the first 20 ms seed it, then it follows the quietest level, rising e-fold in 2 s
        if (total_ + static_cast<long long>(i) < static_cast<long long>(0.02 * rate_)) noiseFloor_ = std::max(shortPower_, 1e-12);
        else noiseFloor_ = std::min(noiseFloor_ * (1 + 1.0 / (2.0 * rate_)), std::max(shortPower_, 1e-12));
    }
    total_ += static_cast<long long>(n);
    const std::size_t keep = static_cast<std::size_t>(cfg_.keepSeconds * rate_);
    while (ring_.size() > keep) ring_.pop_front();
}

void StreamReceiver::pushDeaf(std::size_t n) {
    ring_.insert(ring_.end(), n, 0.0f);
    total_ += static_cast<long long>(n);
    deafUntil_ = now();
    const std::size_t keep = static_cast<std::size_t>(cfg_.keepSeconds * rate_);
    while (ring_.size() > keep) ring_.pop_front();
}

speedx::Audio StreamReceiver::slice(double from, double to) const {
    const long long first = total_ - static_cast<long long>(ring_.size());
    long long a = static_cast<long long>(std::floor(from * rate_)), b = static_cast<long long>(std::ceil(to * rate_));
    a = std::max(a, first);
    b = std::min(b, total_);
    speedx::Audio out;
    if (b <= a) return out;
    out.reserve(static_cast<std::size_t>(b - a));
    for (long long i = a; i < b; ++i) out.push_back(ring_[static_cast<std::size_t>(i - first)]);
    return out;
}

// The same burst: the same start, kind and level (a look that saw only part of a long preamble may
// take it for a shorter one of another level; both are kept, the wrong one fails to decode).
bool StreamReceiver::known(const Pending& p) const {
    for (std::size_t i = 0; i < pending_.size(); ++i)
        if (pending_[i].floor == p.floor && pending_[i].isShort == p.isShort && pending_[i].level == p.level && std::fabs(pending_[i].start - p.start) < 0.04)
            return true;
    for (std::size_t i = 0; i < done_.size(); ++i)
        if (done_[i].floor == p.floor && done_[i].isShort == p.isShort && done_[i].level == p.level && std::fabs(done_[i].start - p.start) < 0.04) return true;
    return false;
}

void StreamReceiver::add(const Pending& p) {
    // a preamble cannot have been heard while deaf: what seems to start there is the edge of the silence
    if (p.start < deafUntil_ + 0.1) return;
    if (!known(p)) pending_.push_back(p);
}

void StreamReceiver::lookOfdm() {
    const double to = now(), from = std::max(0.0, to - cfg_.hop - 0.45);
    const speedx::Audio x = slice(from, to);
    if (x.size() < 4800) return;
    const std::vector<speedx::Burst> got = ofdm_.receive(x);
    for (std::size_t i = 0; i < got.size(); ++i) {
        if (!got[i].headerOk) continue;
        const double start = from + got[i].when, len = sxlink::Phy::lengthOf(got[i], false, prof());
        if (len <= 0) continue;
        Pending p = {start, start + len, false, got[i].header.codewords == 0, false, got[i].header.level};
        add(p);
    }
}

void StreamReceiver::lookFloor() {
    const double to = now(), from = std::max(0.0, to - cfg_.floorHop - 1.1);
    const speedx::Audio x = slice(from, to);
    if (x.size() < 9600) return;
    const std::vector<speedx::FloorDetection> got = floorDemod_.detect(x, cfg_.floorHop + 0.1);
    for (std::size_t i = 0; i < got.size(); ++i) {
        const speedx::FloorLevel* l = speedx::floorLevelByNumber(got[i].level);
        if (!l) continue;
        const double start = from + got[i].when;
        Pending p = {start, 0, true, got[i].isShort, false, got[i].level};
        if (got[i].isShort) {
            p.end = start + speedx::FloorModulator::shortDuration(*l);
        } else {
            // the first codeword's span holds the header (or, on single-codeword levels, is the burst)
            p.end = start + speedx::FloorModulator::duration(*l, 1);
            p.needHeader = !l->single;
        }
        add(p);
    }
}

std::vector<sxlink::Rx> StreamReceiver::poll() {
    std::vector<sxlink::Rx> out;
    if (total_ - lastLook_ >= static_cast<long long>(cfg_.hop * rate_)) {
        lastLook_ = total_;
        lookOfdm();
    }
    if (cfg_.floor && cfg_.profile == &speedx::hf2750() && total_ - lastFloorLook_ >= static_cast<long long>(cfg_.floorHop * rate_)) {
        lastFloorLook_ = total_;
        lookFloor();
    }
    const double t = now();
    for (std::size_t i = 0; i < pending_.size();) {
        if (t < pending_[i].end + kMargin) {
            ++i;
            continue;
        }
        Pending p = pending_[i];  // (a copy: other entries may be erased below)
        const speedx::Audio x = slice(p.start - kMargin, p.end + kMargin);
        const double base = std::max(0.0, p.start - kMargin);
        // (a floor burst's preamble starts kMargin into the slice: the search needs to cover only that)
        std::vector<sxlink::Rx> rx = phy_.hear(x, base, p.floor, p.floor ? p.start - base + 0.25 : 0);
        bool used = false, extended = false;
        for (std::size_t k = 0; k < rx.size() && !used; ++k) {
            if (rx[k].floor != p.floor) continue;
            const double start = base + rx[k].burst.when;
            if (std::fabs(start - p.start) > 0.04) continue;
            if (p.needHeader && rx[k].burst.header.codewords > 1 && rx[k].burst.codewords.empty()) {
                // now the length is known: wait for the rest
                pending_[i].end = start + sxlink::Phy::lengthOf(rx[k].burst, true, prof());
                pending_[i].needHeader = false;
                extended = true;
                break;
            }
            out.push_back(rx[k]);
            used = true;
            // other looks' detections inside this burst were parts of it: drop them
            const double bs = start, be = start + sxlink::Phy::lengthOf(rx[k].burst, rx[k].floor, prof());
            for (std::size_t j = 0; j < pending_.size(); ++j)
                if (j != i && pending_[j].start > bs - 0.05 && pending_[j].start < be) {
                    done_.push_back(pending_[j]);
                    pending_.erase(pending_.begin() + static_cast<long>(j));
                    if (j < i) --i;
                    --j;
                }
        }
        if (extended) {
            ++i;
            continue;
        }
        done_.push_back(p);
        pending_.erase(pending_.begin() + static_cast<long>(i));
    }
    // forget what is long past
    for (std::size_t i = 0; i < done_.size();)
        if (done_[i].start < t - 60) done_.erase(done_.begin() + static_cast<long>(i));
        else ++i;
    return out;
}

bool StreamReceiver::busy() const {
    const double t = now();
    for (std::size_t i = 0; i < pending_.size(); ++i)
        if (pending_[i].start <= t && t <= pending_[i].end + 0.05) return true;
    return noiseFloor_ > 0 && 10 * std::log10((shortPower_ + 1e-15) / noiseFloor_) > cfg_.busyDb;
}

}  // namespace sxlive

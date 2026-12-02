// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/live/Station.cpp
//  Layer:  Live (SpeedX on a running radio)
//
//  What this file does
//  -------------------
//  Station.h: the core's receive / next cycle, and its threads on a link.
// ============================================================================
#include "Station.h"

#include <cmath>

#include <chrono>
#include <cstdio>

namespace sxlive {

Core::Core(const Config& c) : cfg_(c), engine_(c.link), rx_(c.receiver), phy_(*c.link.profile), txEnd_(-1), heard_(0) {}

void Core::receive(const float* x, std::size_t n) {
    if (!transmitting()) {
        rx_.push(x, n);
        return;
    }
    rx_.pushDeaf(n);  // (half duplex: the clock goes on, nothing is heard)
}

bool Core::next(speedx::Audio& out, sxlink::Tx* txOut) {
    const std::vector<sxlink::Rx> rx = rx_.poll();
    const double t = now();
    for (std::size_t i = 0; i < rx.size(); ++i) {
        engine_.heard(rx[i], t);
        ++heard_;
        if (heardLog_.size() < 64) heardLog_.push_back(rx[i]);
    }
    engine_.carrier(rx_.busy(), t);
    if (transmitting()) return false;
    sxlink::Tx tx;
    if (!engine_.poll(t, tx)) return false;
    std::string error;
    if (!phy_.render(tx, out, error, cfg_.amplitude)) return false;
    txEnd_ = t + static_cast<double>(out.size()) / rx_.rate();
    if (txOut) *txOut = tx;
    return true;
}

Station::Station(std::unique_ptr<radio::Link> link, const Config& c) : link_(std::move(link)), core_(c), quit_(false), started_(false) {}

Station::~Station() { stop(); }

bool Station::start(std::string& error) {
    if (started_) return true;
    if (std::fabs(link_->rate() - core_.rate()) > 0.5) {
        error = "the radio link runs at " + std::to_string(static_cast<int>(link_->rate())) + " samples a second, the profile at " +
                std::to_string(static_cast<int>(core_.rate()));
        return false;
    }
    quit_ = false;
    if (!link_->startReceive(
            [this](const float* x, std::size_t n) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    core_.receive(x, n);
                }
                if (tap_) tap_(x, n);
            },
            error))
        return false;
    started_ = true;
    thread_ = std::thread([this]() { loop(); });
    return true;
}

void Station::stop() {
    if (!started_) return;
    quit_ = true;
    link_->abort();
    if (thread_.joinable()) thread_.join();
    link_->stopReceive();
    started_ = false;
}

void Station::with(const std::function<void(sxlink::Engine&)>& f) {
    std::lock_guard<std::mutex> lock(mutex_);
    f(core_.engine());
}

bool Station::busy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return core_.receiver().busy();
}

std::size_t Station::pending() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return core_.receiver().pending();
}

double Station::now() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return core_.now();
}

bool Station::transmitting() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return core_.transmitting();
}

void Station::loop() {
    static const char* kinds[] = {"data", "ACK", "broadcast", "control"};
    while (!quit_) {
        speedx::Audio audio;
        sxlink::Tx tx;
        bool send;
        double start;
        std::vector<sxlink::Rx> heard;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            send = core_.next(audio, &tx);
            start = core_.now();
            heard = core_.takeHeard();
        }
        if (heard_)
            for (std::size_t i = 0; i < heard.size(); ++i) heard_(heard[i]);
        if (send && sent_) sent_(tx, start);
        if (!send) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        if (log_) {
            char line[160];
            std::snprintf(line, sizeof line, "sending %s to %03X, %s %d, %.2f s", kinds[tx.kind & 3], tx.peer, tx.floor ? "floor" : "level", tx.header.level,
                          tx.duration);
            log_(line);
        }
        std::string error;
        if (!link_->transmit(audio, error) && log_ && !quit_) log_("transmit failed: " + error);
    }
}

}  // namespace sxlive

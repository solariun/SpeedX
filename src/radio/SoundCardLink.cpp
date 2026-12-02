// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/SoundCardLink.cpp
//  Layer:  Radio (any transceiver, through its sound card)
//
//  What this file does
//  -------------------
//  SoundCardLink.h.  Rates other than 48 kHz (a card that will only run at
//  44.1 kHz) are converted by a windowed-sinc interpolator (16 taps a side,
//  Blackman), good to well beyond the 2.85 kHz SpeedX uses.
// ============================================================================
#include "SoundCardLink.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace radio {

namespace {

const double kPi = 3.14159265358979323846;
const int kLinkRate = 48000;

// Streaming rate change by windowed-sinc interpolation.
class RateChanger {
public:
    RateChanger(double from, double to) : step_(from / to), pos_(0), cut_(std::min(1.0, to / from)) {}
    bool identity() const { return std::fabs(step_ - 1) < 1e-9; }
    void run(const float* in, std::size_t n, std::vector<float>& out) {
        hist_.insert(hist_.end(), in, in + n);
        const int taps = 16;
        while (pos_ + taps + 1 < hist_.size()) {
            if (pos_ < taps) {  // (the first samples: wait for history)
                pos_ += step_;
                continue;
            }
            const long i0 = static_cast<long>(std::floor(pos_));
            const double frac = pos_ - i0;
            double acc = 0, wsum = 0;
            for (int k = -taps + 1; k <= taps; ++k) {
                const double x = k - frac;
                const double s = x == 0 ? 1.0 : std::sin(kPi * x * cut_) / (kPi * x * cut_);
                const double w = 0.42 + 0.5 * std::cos(kPi * x / taps) + 0.08 * std::cos(2 * kPi * x / taps);
                acc += hist_[static_cast<std::size_t>(i0 + k)] * s * w;
                wsum += s * w;
            }
            out.push_back(static_cast<float>(wsum != 0 ? acc / wsum : 0));
            pos_ += step_;
        }
        // drop what is no longer needed
        const std::size_t keep = static_cast<std::size_t>(std::max(0.0, std::floor(pos_) - taps));
        if (keep > 0) {
            hist_.erase(hist_.begin(), hist_.begin() + static_cast<long>(keep));
            pos_ -= keep;
        }
    }

private:
    double step_, pos_, cut_;
    std::vector<float> hist_;
};

}  // namespace

SoundCardLink::SoundCardLink(std::unique_ptr<audio::AudioInput> input, std::unique_ptr<audio::AudioOutput> output,
                             std::unique_ptr<Ptt> ptt, const Config& config)
    : input_(std::move(input)), output_(std::move(output)), ptt_(std::move(ptt)), config_(config), transmitting_(false), abort_(false),
      outputOpen_(false) {
    if (!ptt_) ptt_.reset(new NullPtt());
    config_.drive = std::max(0.0f, std::min(1.0f, config_.drive));
}

std::unique_ptr<SoundCardLink> SoundCardLink::open(const std::string& inputDevice, const std::string& outputDevice,
                                                   std::unique_ptr<Ptt> ptt, const Config& config, std::string& error) {
    std::unique_ptr<audio::AudioInput> in = audio::AudioInput::create(inputDevice);
    std::unique_ptr<audio::AudioOutput> out = audio::AudioOutput::create(outputDevice);
    if (!in || !out) {
        error = "no sound support on this system";
        return std::unique_ptr<SoundCardLink>();
    }
    return std::unique_ptr<SoundCardLink>(new SoundCardLink(std::move(in), std::move(out), std::move(ptt), config));
}

SoundCardLink::~SoundCardLink() {
    abort();
    stopReceive();
    {
        std::lock_guard<std::mutex> lock(txMutex_);  // (a transmit in progress has returned)
    }
    if (ptt_) ptt_->key(false);
    if (outputOpen_) output_->close();
}

std::string SoundCardLink::name() const {
    return "sound card: in " + (input_ ? input_->name() : std::string("-")) + ", out " + (output_ ? output_->name() : std::string("-")) +
           ", PTT " + (ptt_ ? ptt_->name() : std::string("none"));
}

void SoundCardLink::setDrive(float drive) { config_.drive = std::max(0.0f, std::min(1.0f, drive)); }

bool SoundCardLink::startReceive(Receiver receiver, std::string& error) {
    if (!input_) {
        error = "no sound input";
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(rxMutex_);
        receiver_ = receiver;
    }
    input_->stop();
    std::shared_ptr<RateChanger> conv;  // made once the card's rate is known
    std::shared_ptr<std::vector<float> > mono(new std::vector<float>), out48(new std::vector<float>);
    const bool ok = input_->start(kLinkRate, 1, error, [this, conv, mono, out48](const float* x, std::size_t frames, int channels) mutable {
        // half duplex: while transmitting our own signal is not received - silence goes on instead, so a
        // receiver counting samples keeps its clock
        const bool mute = transmitting_;
        mono->resize(frames);
        for (std::size_t i = 0; i < frames; ++i) {
            double s = 0;
            if (!mute)
                for (int c = 0; c < channels; ++c) s += x[i * static_cast<std::size_t>(channels) + static_cast<std::size_t>(c)];
            (*mono)[i] = static_cast<float>(s / (channels > 0 ? channels : 1));
        }
        const int rate = input_->rate();
        const float* data = mono->empty() ? 0 : &(*mono)[0];
        std::size_t n = frames;
        if (rate > 0 && rate != kLinkRate) {
            if (!conv) conv.reset(new RateChanger(rate, kLinkRate));
            out48->clear();
            conv->run(data, frames, *out48);
            data = out48->empty() ? 0 : &(*out48)[0];
            n = out48->size();
        }
        std::lock_guard<std::mutex> lock(rxMutex_);
        if (receiver_ && n) receiver_(data, n);
    });
    return ok;
}

void SoundCardLink::stopReceive() {
    if (input_) input_->stop();
    std::lock_guard<std::mutex> lock(rxMutex_);
    receiver_ = Receiver();
}

void SoundCardLink::abort() {
    abort_ = true;
    if (ptt_ && transmitting_) ptt_->key(false);
}

bool SoundCardLink::transmit(const std::vector<float>& audio, std::string& error) {
    std::lock_guard<std::mutex> lock(txMutex_);
    if (!output_) {
        error = "no sound output";
        return false;
    }
    if (!outputOpen_) {
        if (!output_->open(kLinkRate, error)) return false;
        outputOpen_ = true;
    }
    // to the card's rate, as stereo at the drive level
    std::vector<float> mono(audio.size());
    for (std::size_t i = 0; i < audio.size(); ++i) mono[i] = std::max(-1.0f, std::min(1.0f, audio[i])) * config_.drive;
    const int rate = output_->rate() > 0 ? output_->rate() : kLinkRate;
    std::vector<float> atRate;
    if (rate != kLinkRate) {
        RateChanger conv(kLinkRate, rate);
        std::vector<float> pad(mono);
        pad.insert(pad.end(), 64, 0.0f);  // (flush the interpolator)
        conv.run(pad.empty() ? 0 : &pad[0], pad.size(), atRate);
    } else {
        atRate.swap(mono);
    }
    abort_ = false;
    transmitting_ = true;
    output_->flush();
    if (!ptt_->key(true)) {
        transmitting_ = false;
        error = "PTT: " + ptt_->lastError();
        return false;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(config_.txDelay * 1e6)));
    // fed a little at a time: never more than half a second queued, so an abort is quick
    const std::size_t chunk = static_cast<std::size_t>(rate / 50);  // 20 ms
    std::vector<float> stereo(chunk * 2);
    std::size_t at = 0;
    bool ok = true;
    // Paced by the clock as well as by the card's queue (a card with a deep buffer, or the null output, would
    // otherwise take it all at once): never more than half a second ahead of when it plays.
    const auto start = std::chrono::steady_clock::now();
    auto playedBy = [&](std::size_t samples) {
        return start + std::chrono::microseconds(static_cast<long long>(samples * 1e6 / rate));
    };
    while (at < atRate.size()) {
        if (abort_ || !ptt_->keyed()) {  // (aborted, or the watchdog unkeyed)
            ok = false;
            error = abort_ ? "aborted" : "PTT dropped (watchdog?)";
            break;
        }
        if (output_->queuedSeconds() > 0.5 || playedBy(at) > std::chrono::steady_clock::now() + std::chrono::milliseconds(500)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        const std::size_t n = std::min(chunk, atRate.size() - at);
        for (std::size_t i = 0; i < n; ++i) stereo[2 * i] = stereo[2 * i + 1] = atRate[at + i];
        output_->write(&stereo[0], n);
        at += n;
    }
    // until it has all been played (bounded: the queue plus a second)
    if (ok) {
        const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<long>((output_->queuedSeconds() + 1) * 1000));
        while (output_->queuedSeconds() > 0.001 && !abort_ && std::chrono::steady_clock::now() < until)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        while (!abort_ && std::chrono::steady_clock::now() < playedBy(atRate.size()))  // (the clock's view of the end)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(config_.txTail * 1e6)));
    } else {
        output_->flush();
    }
    ptt_->key(false);
    transmitting_ = false;
    return ok;
}

}  // namespace radio

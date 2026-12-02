// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/audio/AudioInput.cpp
//  Layer:  Sound input
//
//  What this file does
//  -------------------
//  The platform-independent parts of audio::AudioInput: the SampleRing, the
//  delivery of captured blocks (callback or ring), the null input fed from
//  a buffer, and audio::findDevice() (device selector -> one device).
//
//  Contributing
//  ------------
//  deliver() runs on the audio thread and read() on the caller's: they
//  meet only in the ring (mutex) and the atomic counters.  The callback is
//  set before the capture thread starts and cleared after it stopped, never
//  while it runs.
// ============================================================================
#include "AudioInput.h"

#include <algorithm>
#include <cctype>

namespace audio {

// ---------------------------------------------------------------- SampleRing

SampleRing::SampleRing(std::size_t capacityFrames, int channels)
    : capacity_(0), read_(0), count_(0), channels_(1), overruns_(0), dropped_(0) {
    reset(capacityFrames, channels);
}

void SampleRing::reset(std::size_t capacityFrames, int channels) {
    std::lock_guard<std::mutex> lock(mutex_);
    capacity_ = capacityFrames > 0 ? capacityFrames : 1;
    channels_ = channels > 0 ? channels : 1;
    data_.assign(capacity_ * static_cast<std::size_t>(channels_), 0.0f);
    read_ = count_ = 0;
}

void SampleRing::push(const float* in, std::size_t frames) {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::size_t ch = static_cast<std::size_t>(channels_);
    std::size_t lost = 0;
    if (frames > capacity_) {  // more than fits: keep the newest
        lost += frames - capacity_;
        in += (frames - capacity_) * ch;
        frames = capacity_;
    }
    if (count_ + frames > capacity_) {
        std::size_t drop = count_ + frames - capacity_;
        read_ = (read_ + drop) % capacity_;
        count_ -= drop;
        lost += drop;
    }
    if (lost) {
        ++overruns_;
        dropped_ += lost;
    }
    std::size_t w = (read_ + count_) % capacity_;
    for (std::size_t i = 0; i < frames; ++i) {
        for (std::size_t c = 0; c < ch; ++c) data_[w * ch + c] = in[i * ch + c];
        w = w + 1 == capacity_ ? 0 : w + 1;
    }
    count_ += frames;
}

std::size_t SampleRing::pop(float* out, std::size_t maxFrames) {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::size_t ch = static_cast<std::size_t>(channels_);
    std::size_t n = std::min(maxFrames, count_);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t c = 0; c < ch; ++c) out[i * ch + c] = data_[read_ * ch + c];
        read_ = read_ + 1 == capacity_ ? 0 : read_ + 1;
    }
    count_ -= n;
    return n;
}

std::size_t SampleRing::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return count_;
}

std::size_t SampleRing::capacity() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return capacity_;
}

int SampleRing::channels() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return channels_;
}

void SampleRing::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    read_ = count_ = 0;
}

unsigned SampleRing::overruns() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return overruns_;
}

unsigned long long SampleRing::dropped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}

// ---------------------------------------------------------------- AudioInput

AudioInput::AudioInput() : ringSeconds_(2.0), ring_(1, 1), deviceOverruns_(0) {}

std::size_t AudioInput::read(float* out, std::size_t maxFrames) { return out ? ring_.pop(out, maxFrames) : 0; }
std::size_t AudioInput::available() const { return ring_.size(); }
unsigned AudioInput::overruns() const { return ring_.overruns() + deviceOverruns_; }
unsigned long long AudioInput::droppedFrames() const { return ring_.dropped(); }
void AudioInput::flush() { ring_.clear(); }

std::vector<DeviceInfo> AudioInput::devices() { return listDevices(); }

void AudioInput::prepare(int rate, int channels, const Callback& callback) {
    double seconds = ringSeconds_ > 0.05 ? ringSeconds_ : 0.05;
    std::size_t frames = static_cast<std::size_t>(seconds * (rate > 0 ? rate : 48000));
    if (ring_.capacity() != frames || ring_.channels() != channels) ring_.reset(frames, channels);
    callback_ = callback;
}

void AudioInput::deliver(const float* interleaved, std::size_t frames) {
    if (!frames) return;
    if (callback_)
        callback_(interleaved, frames, ring_.channels());
    else
        ring_.push(interleaved, frames);
}

// ---------------------------------------------------------------- NullInput

NullInput::NullInput(double ringSeconds) : running_(false), rate_(48000), channels_(1) { ringSeconds_ = ringSeconds; }
NullInput::~NullInput() { stop(); }

bool NullInput::start(int rate, int channels, std::string& error, const Callback& callback) {
    stop();
    if (channels < 1 || channels > 8) {
        error = "channels must be 1..8";
        return false;
    }
    rate_ = rate > 0 ? rate : 48000;
    channels_ = channels;
    prepare(rate_, channels_, callback);
    running_ = true;
    return true;
}

void NullInput::stop() { running_ = false; }
bool NullInput::running() const { return running_; }
int NullInput::rate() const { return rate_; }
int NullInput::channels() const { return channels_; }
std::string NullInput::name() const { return "none"; }

bool NullInput::feed(const float* interleaved, std::size_t frames) {
    if (!running_ || !interleaved) return false;
    deliver(interleaved, frames);
    return true;
}

std::unique_ptr<NullInput> AudioInput::createNull(double ringSeconds) {
    return std::unique_ptr<NullInput>(new NullInput(ringSeconds));
}

// ---------------------------------------------------------------- findDevice

namespace {

std::string lower(const std::string& s) {
    std::string r(s);
    for (std::size_t i = 0; i < r.size(); ++i) r[i] = static_cast<char>(std::tolower(static_cast<unsigned char>(r[i])));
    return r;
}

}  // namespace

bool findDevice(const std::string& selector, bool input, DeviceInfo& out, std::string& error) {
    const std::vector<DeviceInfo> all = listDevices();
    std::vector<DeviceInfo> usable;
    for (std::size_t i = 0; i < all.size(); ++i)
        if ((input ? all[i].inputChannels : all[i].outputChannels) > 0) usable.push_back(all[i]);
    const char* what = input ? "input" : "output";
    if (selector.empty()) {
        for (std::size_t i = 0; i < usable.size(); ++i)
            if (input ? usable[i].defaultInput : usable[i].defaultOutput) {
                out = usable[i];
                return true;
            }
        error = std::string("no default sound ") + what + " device";
        return false;
    }
    for (std::size_t i = 0; i < usable.size(); ++i)
        if (usable[i].id == selector) {
            out = usable[i];
            return true;
        }
    const std::string want = lower(selector);
    for (std::size_t i = 0; i < usable.size(); ++i)
        if (lower(usable[i].name).find(want) != std::string::npos) {
            out = usable[i];
            return true;
        }
    error = std::string("no sound ") + what + " device matches \"" + selector + "\"";
    return false;
}

}  // namespace audio

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/audio/AudioInput.h
//  Layer:  Sound input
//
//  What this file does
//  -------------------
//  Declares audio::AudioInput: captures interleaved float samples (-1..1)
//  from a sound card - the receive audio of the radio.  The capture thread
//  (or the OS callback) hands each block either to the caller's callback or
//  to a ring buffer the caller drains with read() from its own thread.  When
//  the ring is full the oldest samples are dropped and an overrun counted:
//  the capture side never blocks.
//
//  How it fits in
//  --------------
//  Implementations, chosen at compile time:
//    AudioInputMac.cpp    macOS AudioQueue input (AudioToolbox, part of the OS)
//    AudioInputLinux.cpp  Linux: the kernel's ALSA PCM capture interface
//                         directly (ioctl on /dev/snd/pcmC*D*c, no alsa-lib);
//                         when the device is busy it reads raw sound from
//                         pw-record/pw-cat, parec or arecord.
//    NullInput            (AudioInput.cpp) no sound card: tests and replay
//                         feed it from a buffer with feed().
//  Device selectors are those of audio::findDevice() (AudioDevice.h); on
//  Linux also "hw:C,D" and "pipe:<command>" (the command writes raw S16_LE
//  interleaved samples at the rate and channel count to its standard output).
//
//  Contract
//  --------
//  - start() and stop() are called from one controlling thread; read(),
//    available(), overruns() and the counters may be called from any thread.
//  - The callback runs on the audio thread: keep it short, never block,
//    never call start()/stop() from it.  With a callback the ring is unused.
//  - After stop() returns no callback is running or will run.
//  - Destroying a running input stops it.
// ============================================================================
#ifndef SPEEDX_AUDIO_AUDIOINPUT_H
#define SPEEDX_AUDIO_AUDIOINPUT_H

#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "AudioDevice.h"

namespace audio {

// Thread-safe ring of interleaved frames of a fixed channel count.
class SampleRing {
public:
    explicit SampleRing(std::size_t capacityFrames = 96000, int channels = 1);
    // Drops the contents and changes the shape (capacity >= 1, channels >= 1).
    void reset(std::size_t capacityFrames, int channels);
    // Appends frames; when they do not fit the oldest are dropped, one
    // overrun is counted and the dropped frames are added to dropped().
    void push(const float* interleaved, std::size_t frames);
    // Copies up to maxFrames frames out; returns how many.
    std::size_t pop(float* interleaved, std::size_t maxFrames);
    std::size_t size() const;  // frames held
    std::size_t capacity() const;
    int channels() const;
    void clear();  // (the counters stay)
    unsigned overruns() const;
    unsigned long long dropped() const;

private:
    mutable std::mutex mutex_;
    std::vector<float> data_;
    std::size_t capacity_, read_, count_;
    int channels_;
    unsigned overruns_;
    unsigned long long dropped_;
};

class NullInput;

class AudioInput {
public:
    // samples: `frames` interleaved frames of `channels` floats.
    typedef std::function<void(const float* samples, std::size_t frames, int channels)> Callback;

    virtual ~AudioInput() {}

    // The capture device for this system.  device: see the file header (""
    // = the default input).  ringSeconds: how much the ring holds at the
    // started rate (default 2 s, at least 0.05 s).  Never null; a bad device
    // shows up as an error from start().
    static std::unique_ptr<AudioInput> create(const std::string& device = std::string(), double ringSeconds = 2.0);
    // An input with no device: samples come only from NullInput::feed().
    static std::unique_ptr<NullInput> createNull(double ringSeconds = 2.0);
    // Every sound device, inputs and outputs (same as audio::listDevices()).
    static std::vector<DeviceInfo> devices();

    // Starts capturing about `rate` frames per second of `channels` channels
    // (1 or 2 usually; 1..8 accepted).  The device may run at another rate
    // or channel count: rate() and channels() tell what is delivered.  With
    // a callback every block goes to it; without, to the ring for read().
    // Starting a running input restarts it.  false + error on failure.
    virtual bool start(int rate, int channels, std::string& error, const Callback& callback = Callback()) = 0;
    // Stops capturing (no-op when stopped).  The ring keeps what it holds.
    virtual void stop() = 0;
    virtual bool running() const = 0;
    virtual int rate() const = 0;
    virtual int channels() const = 0;
    // What was opened ("CoreAudio <device>", "ALSA hw:1,0 48000 Hz", ...).
    virtual std::string name() const = 0;

    // Copies up to maxFrames captured frames (maxFrames * channels() floats)
    // into out; returns the number of frames.  Never blocks.
    std::size_t read(float* out, std::size_t maxFrames);
    std::size_t available() const;  // frames waiting in the ring
    // Times samples were lost: the ring was full, or the device itself
    // overran (the application did not keep up).
    unsigned overruns() const;
    unsigned long long droppedFrames() const;  // frames lost in the ring
    void flush();                               // drops what is in the ring

protected:
    AudioInput();
    // For implementations, on the audio thread: hands one block on.
    void deliver(const float* interleaved, std::size_t frames);
    // For implementations: prepares the ring and callback before capture.
    void prepare(int rate, int channels, const Callback& callback);
    void countDeviceOverrun() { ++deviceOverruns_; }

    double ringSeconds_;

private:
    AudioInput(const AudioInput&);
    AudioInput& operator=(const AudioInput&);

    SampleRing ring_;
    Callback callback_;
    std::atomic<unsigned> deviceOverruns_;
};

// A device-less input: start() always succeeds, feed() delivers samples as
// if captured (to the callback or the ring).  Use it in tests, or to run the
// receiver from a recording.
class NullInput : public AudioInput {
public:
    explicit NullInput(double ringSeconds = 2.0);
    ~NullInput();
    bool start(int rate, int channels, std::string& error, const Callback& callback = Callback());
    void stop();
    bool running() const;
    int rate() const;
    int channels() const;
    std::string name() const;
    // Delivers `frames` interleaved frames of channels() floats.  Ignored
    // (returns false) while stopped.
    bool feed(const float* interleaved, std::size_t frames);

private:
    std::atomic<bool> running_;
    int rate_, channels_;
};

}  // namespace audio

#endif

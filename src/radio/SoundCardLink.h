// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/SoundCardLink.h
//  Layer:  Radio (any transceiver, through its sound card)
//
//  What this file does
//  -------------------
//  radio::SoundCardLink: a radio::Link over a sound card (the transceiver's
//  USB codec, a SignaLink, any interface) and a radio::Ptt (serial RTS/DTR,
//  CAT, or none for VOX).  The transceiver is set by its user to USB on the
//  dial wanted.
//    transmit: key, wait `txDelay` (the radio switching over), play the
//    audio at `drive` (0..1), wait until the sound card has played it all,
//    then `txTail`, unkey.  The audio is fed a little at a time, never more
//    than half a second ahead, so abort() stops it quickly.
//    receive: the capture at 48 kHz mono to the callback (other rates are
//    converted), nothing while transmitting.
//  The parts are given to it (open() makes them from device names), so the
//  same class runs on real devices and on the null ones in tests.
// ============================================================================
#ifndef SPEEDX_RADIO_SOUNDCARDLINK_H
#define SPEEDX_RADIO_SOUNDCARDLINK_H

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "Link.h"
#include "Ptt.h"
#include "audio/AudioInput.h"
#include "audio/AudioOutput.h"

namespace radio {

class SoundCardLink : public Link {
public:
    struct Config {
        Config() : txDelay(0.05), txTail(0.03), drive(0.8f) {}
        double txDelay;  // seconds between keying and the first sample (the radio's switch-over)
        double txTail;   // seconds after the last sample before unkeying
        float drive;     // the audio level sent, 0..1 of full scale
    };

    // From parts (any of them may be the null kind).
    SoundCardLink(std::unique_ptr<audio::AudioInput> input, std::unique_ptr<audio::AudioOutput> output, std::unique_ptr<Ptt> ptt,
                  const Config& config = Config());
    // From device names ("" = the system's default; see audio::findDevice)
    // and a PTT made by the caller (null: VOX).  Null + error when a device
    // cannot be opened.
    static std::unique_ptr<SoundCardLink> open(const std::string& inputDevice, const std::string& outputDevice, std::unique_ptr<Ptt> ptt,
                                               const Config& config, std::string& error);
    ~SoundCardLink();

    std::string name() const;
    bool startReceive(Receiver receiver, std::string& error);
    void stopReceive();
    bool transmit(const std::vector<float>& audio, std::string& error);
    void abort();
    bool transmitting() const { return transmitting_; }

    const Config& config() const { return config_; }
    void setDrive(float drive);
    Ptt* ptt() { return ptt_.get(); }

private:
    SoundCardLink(const SoundCardLink&);
    SoundCardLink& operator=(const SoundCardLink&);

    std::unique_ptr<audio::AudioInput> input_;
    std::unique_ptr<audio::AudioOutput> output_;
    std::unique_ptr<Ptt> ptt_;
    Config config_;
    std::mutex txMutex_;               // one transmit at a time
    std::atomic<bool> transmitting_, abort_, outputOpen_;
    std::mutex rxMutex_;
    Receiver receiver_;
};

}  // namespace radio

#endif

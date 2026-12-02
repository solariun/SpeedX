// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/Link.h
//  Layer:  Radio (the path to the air)
//
//  What this file does
//  -------------------
//  radio::Link, what the modem needs from a radio, whatever it is:
//    receive   audio as a USB receiver gives it (48 kHz mono, the signal
//              where the modem expects it: SpeedX in 200-2850 Hz), to a
//              callback on the link's own thread;
//    transmit  audio of the same kind, sent on air: blocks until it has
//              gone (or abort() is called), keys and unkeys the radio;
//              half duplex: what is received while transmitting is
//              replaced by silence (the received stream keeps its clock).
//  SoundCardLink: a transceiver's audio in and out, PTT by serial line, CAT
//  or VOX.  (An SDR link - the HackRF One, no sound card - is planned.)
// ============================================================================
#ifndef SPEEDX_RADIO_LINK_H
#define SPEEDX_RADIO_LINK_H

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace radio {

class Link {
public:
    // Received audio: n mono samples at rate() (48 kHz; a HackRF in IQ mode: the
    // real form of complex baseband at a SpeedX SDR profile's rate).
    typedef std::function<void(const float* audio, std::size_t n)> Receiver;

    virtual ~Link() {}
    virtual std::string name() const = 0;
    // Starts delivering received audio to `receiver`.  false + error.
    virtual bool startReceive(Receiver receiver, std::string& error) = 0;
    virtual void stopReceive() = 0;
    // Samples a second, both ways.
    virtual double rate() const { return 48000; }
    // Sends mono audio at rate() (peak at most 1): keys, plays, unkeys.  Blocks
    // until done; false + error (nothing or part sent) on failure or abort().
    virtual bool transmit(const std::vector<float>& audio, std::string& error) = 0;
    // Stops a transmit() in progress (any thread): unkeys at once.
    virtual void abort() = 0;
    virtual bool transmitting() const = 0;
    // Where the dial is, Hz (0 when the link does not know: a sound card).
    virtual double dialHz() const { return 0; }
    // Retunes (an SDR link); false when the link cannot (a sound card).
    virtual bool setDialHz(double hz, std::string& error) {
        (void)hz;
        error = "this link cannot tune (set the transceiver's dial)";
        return false;
    }
};

}  // namespace radio

#endif

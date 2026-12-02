// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/HackRfAirLink.h
//  Layer:  Radio (the HackRF One, no sound card)
//
//  What this file does
//  -------------------
//  radio::HackRfAirLink: a radio::Link straight on a HackRF One.  The modem's
//  USB audio becomes an upper-sideband signal at the dial (HackRfRadio.h:
//  SsbModulator, Upconverter) and the board's samples become USB audio
//  again (Downconverter, SsbDemodulator), so the modem works the same as
//  through a transceiver's sound card.  In IQ mode (Config::iqRate, for
//  SpeedX's SDR profiles) the samples are the real form of complex baseband
//  at that rate instead (AnalyticFilter), no SSB.  Half duplex: receiving
//  stops while transmitting; the receiver is then given as many samples of
//  silence as were sent, so a station's clock (the samples received) goes
//  on, and receiving starts again.
//
//  Safety: nothing is sent unless Config::txAllowed is true; the TX gain
//  starts at 0 dB and the RF amplifier off (a HackRF gives about -40 dBm to
//  +10 dBm across its range: use a filter and an amplifier rated for the
//  band, and transmit only where your licence allows); a watchdog ends a
//  transmission after Config::maxTxSeconds.
// ============================================================================
#ifndef SPEEDX_RADIO_HACKRFAIRLINK_H
#define SPEEDX_RADIO_HACKRFAIRLINK_H

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "HackRfRadio.h"
#include "Link.h"
#include "hackrf/HackRf.h"

namespace radio {

class HackRfAirLink : public Link {
public:
    struct Config {
        Config() : dialHz(0), txAllowed(false), txGainDb(0), txAmp(false), txLevel(0.5f), rxGainDb(-1), ppm(0), maxTxSeconds(120), iqRate(0), iqTransitionHz(0) {}
        double dialHz;       // the suppressed carrier (as a transceiver's USB dial); IQ mode: the baseband's 0 Hz
        bool txAllowed;      // false: transmit() refuses
        int txGainDb;        // 0..47
        bool txAmp;          // the +14 dB RF amplifier on transmit
        float txLevel;       // the baseband peak, 0..1
        double rxGainDb;     // < 0 = automatic
        double ppm;          // the board's frequency error
        double maxTxSeconds; // the watchdog
        // IQ mode (SpeedX's SDR profiles): 0 = SSB audio at 48 kHz; else the link's
        // samples are the real form at this rate (the IQ's real part, the band wholly
        // above 0 Hz, from dialHz + its lowest to dialHz + its highest frequency), and
        // iqTransitionHz is the analytic filter's transition (under twice the band's
        // lowest frequency).
        double iqRate;
        double iqTransitionHz;
    };

    // Opens the board whose serial number ends with `serial` ("" = the
    // first one).  Null + error when there is none or it will not open.
    static std::unique_ptr<HackRfAirLink> open(const std::string& serial, const Config& config, std::string& error);
    // On a board opened by the caller (tests: one on a fake USB device).
    HackRfAirLink(std::unique_ptr<hackrf::HackRf> rf, const Config& config);
    ~HackRfAirLink();

    std::string name() const;
    bool startReceive(Receiver receiver, std::string& error);
    void stopReceive();
    bool transmit(const std::vector<float>& audio, std::string& error);
    void abort();
    bool transmitting() const { return transmitting_; }
    double dialHz() const { return config_.dialHz; }
    double rate() const { return config_.iqRate > 0 ? config_.iqRate : 48000; }
    bool setDialHz(double hz, std::string& error);

    const Config& config() const { return config_; }
    // Changes the transmit settings (not while transmitting).
    bool setTxSettings(bool allowed, int gainDb, bool amp, std::string& error);
    hackrf::HackRf& board() { return *rf_; }

private:
    HackRfAirLink(const HackRfAirLink&);
    HackRfAirLink& operator=(const HackRfAirLink&);
    bool startRxLocked(std::string& error);

    std::unique_ptr<hackrf::HackRf> rf_;
    std::unique_ptr<HackRfLink> link_;
    Config config_;
    std::mutex mutex_;
    Receiver receiver_;
    bool receiving_;
    std::atomic<bool> transmitting_, abort_;
    std::shared_ptr<SsbDemodulator> demod_;
};

}  // namespace radio

#endif

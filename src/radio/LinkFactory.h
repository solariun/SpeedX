// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/LinkFactory.h
//  Layer:  Radio (a link from settings)
//
//  What this file does
//  -------------------
//  radio::LinkSpec, every setting of the path to the air in one struct, and
//  makeLink()/makePtt() that open what it describes.  PTT specs:
//      vox | none                   no keying (the radio's VOX)
//      rts:PORT  dtr:PORT  rtsdtr:PORT        a serial line (add ":inv" to invert)
//      civ:PORT[:ADDR[:BAUD]]       Icom CI-V (ADDR in hex, default 94 = IC-7300)
//      yaesu:PORT[:BAUD]            Yaesu CAT (TX1; / TX0;)
//      kenwood:PORT[:BAUD]          Kenwood CAT (TX; / RX;)
//  PORT: /dev/cu.usbserial-..., /dev/ttyUSB0 ...
// ============================================================================
#ifndef SPEEDX_RADIO_LINKFACTORY_H
#define SPEEDX_RADIO_LINKFACTORY_H

#include <memory>
#include <string>

#include "Link.h"
#include "Ptt.h"

namespace radio {

struct LinkSpec {
    LinkSpec()
        : kind("sound"), ptt("vox"), drive(0.8f), txDelay(0.05), txTail(0.03), dialHz(0), txAllowed(false), txGainDb(0), txAmp(false),
          rxGainDb(-1), ppm(0), iqRate(0), iqTransitionHz(0), maxTxSeconds(120) {}
    std::string kind;          // "sound" (a transceiver's sound card) or "hackrf" (a HackRF One)
    // sound card
    std::string input, output; // devices ("" = the default; a name or part of one)
    std::string ptt;           // see above
    float drive;               // audio level sent, 0..1
    double txDelay, txTail;    // seconds
    // HackRF
    double dialHz;             // the USB dial (SSB) or the baseband's 0 Hz (IQ mode)
    std::string hackrfSerial;  // "" = the first board (or the end of its serial number)
    bool txAllowed;            // false: receive only
    int txGainDb;              // 0..47
    bool txAmp;                // the +14 dB amplifier on transmit
    double rxGainDb;           // < 0 = automatic
    double ppm;                // the board's frequency error
    double iqRate;             // 0 = SSB audio; else IQ mode at this rate (an SDR profile's)
    double iqTransitionHz;     // IQ mode: the analytic filter's transition
    // both
    double maxTxSeconds;       // the PTT / transmit watchdog
};

// Checks a PTT spec without opening anything.  false + error.
bool checkPttSpec(const std::string& spec, std::string& error);
std::unique_ptr<Ptt> makePtt(const std::string& spec, double maxTxSeconds, std::string& error);
// Opens the link.  Null + error.
std::unique_ptr<Link> makeLink(const LinkSpec& spec, std::string& error);

}  // namespace radio

#endif

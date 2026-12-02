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
        : kind("sound"), ptt("vox"), drive(0.8f), txDelay(0.05), txTail(0.03), maxTxSeconds(120) {}
    std::string kind;          // "sound" (a transceiver's sound card)
    // sound card
    std::string input, output; // devices ("" = the default; a name or part of one)
    std::string ptt;           // see above
    float drive;               // audio level sent, 0..1
    double txDelay, txTail;    // seconds
    double maxTxSeconds;       // the PTT / transmit watchdog
};

// Checks a PTT spec without opening anything.  false + error.
bool checkPttSpec(const std::string& spec, std::string& error);
std::unique_ptr<Ptt> makePtt(const std::string& spec, double maxTxSeconds, std::string& error);
// Opens the link.  Null + error.
std::unique_ptr<Link> makeLink(const LinkSpec& spec, std::string& error);

}  // namespace radio

#endif

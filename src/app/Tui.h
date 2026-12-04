// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/app/Tui.h
//  Layer:  Program (speedx, the terminal interface)
//
//  What this file does
//  -------------------
//  speedx tui: the station of `speedx run`, with its KISS TNC, in a
//  terminal interface made of Graphicx widgets only (the program draws
//  nothing itself: make check-no-render):
//    - the received audio's spectrum (0-6 kHz, the profile's band marked) and
//      level;
//    - the stations: callsign, session, rate, the SNR each reports, margin,
//      what is queued and in flight;
//    - every burst heard and sent on a 2-minute timeline, and a log of them
//      with the datagrams delivered;
//    - commands: a text (an AX.25 UI frame to CQ, sent as a broadcast),
//      close a station's session, settings (a form: Apply saves and
//      restarts the station), quit.
// ============================================================================
#ifndef SPEEDX_APP_TUI_H
#define SPEEDX_APP_TUI_H

#include <string>

#include "Settings.h"

namespace app {

int runTui(Settings& settings, const std::string& path, bool trueColor = true);

}  // namespace app

#endif

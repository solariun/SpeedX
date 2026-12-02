// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/app/Settings.h
//  Layer:  Program (speedx)
//
//  What this file does
//  -------------------
//  speedx's settings: the keys (name, default, help), the INI file
//  (~/.config/speedx/speedx.ini, SPEEDX_CONFIG, --config), and what they
//  open: the station on its sound card and the KISS TNC.
// ============================================================================
#ifndef SPEEDX_APP_SETTINGS_H
#define SPEEDX_APP_SETTINGS_H

#include <map>
#include <memory>
#include <string>

#include "link/Kiss.h"
#include "live/Station.h"

namespace app {

struct Key {
    const char* name;
    const char* value;  // default
    const char* help;
};
const Key* keys(std::size_t& count);

typedef std::map<std::string, std::string> Settings;

std::string configPath(const Settings& commandLine);
bool known(const std::string& key);
bool readIni(const std::string& path, Settings& s, std::string& error);
bool writeIni(const std::string& path, const Settings& s, std::string& error);
std::string get(const Settings& s, const char* key);
double num(const Settings& s, const char* key);
bool yes(const Settings& s, const char* key);

// The station the settings describe (not started).  Null + error.
std::unique_ptr<sxlive::Station> openStation(const Settings& s, std::string& error);
// Its KISS TNC on TCP and/or a pseudo-terminal, as the settings say (made under the station's lock);
// info gets what was opened, ptyLink the symlink made ("" if none).
std::unique_ptr<sxlink::KissTnc> openTnc(sxlive::Station& station, const Settings& s, std::string& info, std::string& ptyLink, std::string& error);

// One line describing a burst heard (time, kind, addresses, level, SNR, codewords).
std::string describe(const sxlink::Rx& r);

}  // namespace app

#endif

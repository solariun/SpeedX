// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/app/Settings.cpp
//  Layer:  Program (speedx)
//
//  What this file does
//  -------------------
//  Settings.h: keys, INI reading and writing, the station and TNC they open.
// ============================================================================
#include "Settings.h"

#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

#include "radio/LinkFactory.h"

namespace app {

namespace {

const Key kKeys[] = {
    {"callsign", "", "your callsign (required to transmit)"},
    {"profile", "hf2750", "the radio path: hf2750 (SSB, HF), hf2300 (narrower SSB filters), hf500 (500 Hz), hf-robust (NVIS, disturbed paths), fm-voice (an FM radio's microphone and speaker), fm-data (its 9600 data port), sdr-25 / sdr-50 / sdr-100 (a HackRF, 25 / 50 / 100 kHz wide)"},
    {"radio", "sound", "sound (a transceiver's sound card) | hackrf (a HackRF One: hf2750 as upper sideband, or an sdr-* profile)"},
    {"frequency", "0", "HackRF: the dial in Hz (hf2750: the USB dial; sdr-*: the signal runs from here + 2/3/5 kHz up)"},
    {"hackrf_serial", "", "HackRF: the end of the board's serial number (empty: the first)"},
    {"tx_allowed", "no", "HackRF: transmitting allowed (yes/no; also needs a callsign). Use a band filter and transmit only where your licence allows"},
    {"tx_gain", "0", "HackRF: transmit gain, 0..47 dB"},
    {"tx_amp", "no", "HackRF: the +14 dB transmit amplifier (yes/no)"},
    {"rx_gain", "-1", "HackRF: receive gain 0..116 dB (-1: automatic)"},
    {"ppm", "0", "HackRF: the board's frequency error"},
    {"input", "", "sound input device (name, part of one, or id; empty: the system's default)"},
    {"output", "", "sound output device (as input)"},
    {"ptt", "vox", "vox | rts:PORT | dtr:PORT | rtsdtr:PORT (add :inv) | civ:PORT[:ADDR[:BAUD]] | yaesu:PORT[:BAUD] | kenwood:PORT[:BAUD]"},
    {"drive", "0.8", "audio level sent, 0..1"},
    {"tx_delay", "0.05", "seconds from keying to the first sample"},
    {"tx_tail", "0.03", "seconds from the last sample to unkeying"},
    {"max_tx_seconds", "120", "PTT watchdog"},
    {"kiss_port", "8001", "KISS over TCP port (0: none)"},
    {"kiss_bind", "127.0.0.1", "address the KISS port listens on"},
    {"kiss_pty", "no", "also a KISS pseudo-terminal (yes/no)"},
    {"kiss_link", "/tmp/speedx-kiss", "a symlink to the pseudo-terminal (empty: none)"},
    {"persistence", "128", "KISS P, 0..255"},
    {"slot_time", "0.1", "seconds"},
    {"ack_gap", "0.5", "seconds from a burst's end to its ACK"},
    {"max_burst", "4", "seconds of data a burst"},
    {"floor", "yes", "use and listen for the floor levels (yes/no)"},
    {"auth_key", "", "a key shared with the stations you accept sessions from: CALL, ACCEPT, RESET and BYE are signed (HMAC-SHA-256 tag; not encrypted) and unsigned ones ignored; needs the computer's clock within 2 minutes of UTC (empty: off)"},
    {"idle_timeout", "600", "seconds with nothing sent or heard before a session is closed (0: never)"},
    {"call_jitter", "1", "seconds: a session's first CALL waits a random 0..this"},
    {"status_seconds", "10", "a status line every this many seconds (0: none)"},
};

}  // namespace

const Key* keys(std::size_t& count) {
    count = sizeof kKeys / sizeof kKeys[0];
    return kKeys;
}


std::string configPath(const Settings& cmd) {
    Settings::const_iterator c = cmd.find("config");
    if (c != cmd.end()) return c->second;
    if (const char* e = std::getenv("SPEEDX_CONFIG")) return e;
    const char* home = std::getenv("HOME");
    return std::string(home ? home : ".") + "/.config/speedx/speedx.ini";
}

bool known(const std::string& k) {
    for (std::size_t i = 0; i < sizeof kKeys / sizeof kKeys[0]; ++i)
        if (k == kKeys[i].name) return true;
    return false;
}

std::string trim(const std::string& s) {
    const std::size_t a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

bool readIni(const std::string& path, Settings& s, std::string& error) {
    std::ifstream f(path.c_str());
    if (!f) return true;  // (no file: the defaults)
    std::string line;
    int n = 0;
    while (std::getline(f, line)) {
        ++n;
        line = trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';' || line[0] == '[') continue;
        const std::size_t eq = line.find('=');
        const std::string k = trim(line.substr(0, eq)), v = eq == std::string::npos ? std::string() : trim(line.substr(eq + 1));
        if (eq == std::string::npos || !known(k)) {
            error = path + ":" + std::to_string(n) + ": unknown setting \"" + k + "\"";
            return false;
        }
        s[k] = v;
    }
    return true;
}

bool writeIni(const std::string& path, const Settings& s, std::string& error) {
    const std::size_t slash = path.rfind('/');
    if (slash != std::string::npos) {
        std::string dir = path.substr(0, slash), part;
        std::stringstream ss(dir);
        std::string acc = dir[0] == '/' ? "" : ".";
        while (std::getline(ss, part, '/')) {
            if (part.empty()) continue;
            acc += "/" + part;
            ::mkdir(acc.c_str(), 0755);
        }
    }
    std::ofstream f(path.c_str());
    if (!f) {
        error = "cannot write " + path;
        return false;
    }
    f << "# speedx settings\n[speedx]\n";
    for (std::size_t i = 0; i < sizeof kKeys / sizeof kKeys[0]; ++i) {
        Settings::const_iterator v = s.find(kKeys[i].name);
        f << "# " << kKeys[i].help << "\n" << kKeys[i].name << " = " << (v == s.end() ? kKeys[i].value : v->second) << "\n";
    }
    return true;
}

std::string get(const Settings& s, const char* k) {
    Settings::const_iterator v = s.find(k);
    if (v != s.end()) return v->second;
    for (std::size_t i = 0; i < sizeof kKeys / sizeof kKeys[0]; ++i)
        if (std::string(kKeys[i].name) == k) return kKeys[i].value;
    return std::string();
}
double num(const Settings& s, const char* k) { return std::atof(get(s, k).c_str()); }
bool yes(const Settings& s, const char* k) {
    const std::string v = get(s, k);
    return v == "yes" || v == "true" || v == "1" || v == "on";
}

std::unique_ptr<sxlive::Station> openStation(const Settings& s, std::string& error) {
    radio::LinkSpec ls;
    ls.input = get(s, "input");
    ls.output = get(s, "output");
    ls.ptt = get(s, "ptt");
    ls.drive = static_cast<float>(num(s, "drive"));
    ls.txDelay = num(s, "tx_delay");
    ls.txTail = num(s, "tx_tail");
    ls.maxTxSeconds = num(s, "max_tx_seconds");
    const speedx::Profile* prof = speedx::profileNamed(get(s, "profile"));
    if (!prof) {
        error = "profile \"" + get(s, "profile") + "\": hf2750, hf2300, hf500, hf-robust, fm-voice, fm-data, sdr-25, sdr-50 or sdr-100";
        return std::unique_ptr<sxlive::Station>();
    }
    ls.kind = get(s, "radio");
    if (ls.kind == "hackrf") {
        if ((prof == &speedx::fmVoice() || prof == &speedx::fmData())) {
            error = "a HackRF carries the HF profiles (as upper sideband) or an sdr-* profile; fm-voice and fm-data need an FM radio's sound card";
            return std::unique_ptr<sxlive::Station>();
        }
        ls.dialHz = num(s, "frequency");
        ls.hackrfSerial = get(s, "hackrf_serial");
        ls.txAllowed = yes(s, "tx_allowed") && !get(s, "callsign").empty();
        ls.txGainDb = static_cast<int>(num(s, "tx_gain"));
        ls.txAmp = yes(s, "tx_amp");
        ls.rxGainDb = num(s, "rx_gain");
        ls.ppm = num(s, "ppm");
        if (prof->iq) {
            ls.iqRate = prof->rate;
            ls.iqTransitionHz = 1.6 * prof->lowHz();
        }
    } else if (prof->iq) {
        error = "the sdr-* profiles need radio = hackrf";
        return std::unique_ptr<sxlive::Station>();
    }
    std::unique_ptr<radio::Link> link = radio::makeLink(ls, error);
    if (!link) return std::unique_ptr<sxlive::Station>();
    sxlive::Config c;
    c.setProfile(*prof);
    c.link.callsign = get(s, "callsign");
    c.link.persistence = static_cast<int>(num(s, "persistence"));
    c.link.slotTime = num(s, "slot_time");
    c.link.ackGap = num(s, "ack_gap");
    c.link.maxBurst = num(s, "max_burst");
    c.link.authKey = get(s, "auth_key");
    c.link.idleTimeout = num(s, "idle_timeout");
    c.link.callJitter = num(s, "call_jitter");
    c.receiver.floor = yes(s, "floor");
    if (!c.receiver.floor && prof == &speedx::hf2750()) c.link.startRung = 5;  // (without the floor levels: start at the first OFDM one)
    return std::unique_ptr<sxlive::Station>(new sxlive::Station(std::move(link), c));
}

std::unique_ptr<sxlink::KissTnc> openTnc(sxlive::Station& station, const Settings& s, std::string& info, std::string& ptyLink, std::string& error) {
    std::unique_ptr<sxlink::KissTnc> tnc;
    station.with([&](sxlink::Engine& e) { tnc.reset(new sxlink::KissTnc(e)); });
    info.clear();
    ptyLink.clear();
    const int port = static_cast<int>(num(s, "kiss_port"));
    if (port > 0) {
        if (!tnc->listenTcp(port, error, get(s, "kiss_bind"))) return std::unique_ptr<sxlink::KissTnc>();
        info = "KISS TCP " + get(s, "kiss_bind") + ":" + std::to_string(tnc->tcpPort());
    }
    if (yes(s, "kiss_pty")) {
        std::string slave;
        if (!tnc->openPty(slave, error)) return std::unique_ptr<sxlink::KissTnc>();
        ptyLink = get(s, "kiss_link");
        if (!ptyLink.empty()) {
            ::unlink(ptyLink.c_str());
            if (::symlink(slave.c_str(), ptyLink.c_str()) != 0) ptyLink.clear();
        }
        info += std::string(info.empty() ? "" : ", ") + "KISS pty " + slave + (ptyLink.empty() ? "" : " -> " + ptyLink);
    }
    return tnc;
}

// One line for a burst heard.
std::string describe(const sxlink::Rx& r) {
    static const char* kinds[] = {"data", "ACK", "broadcast", "control"};
    char b[200];
    std::snprintf(b, sizeof b, "%8.2f s  %s %-9s %03X -> %03X  %s %d  SNR %5.1f dB", r.end, r.floor ? "floor" : "OFDM ", kinds[r.burst.header.flags & 3],
                  r.burst.header.source, r.burst.header.destination, r.floor ? "F" : "level", r.burst.header.level, r.burst.snrDb);
    std::string s = b;
    if (r.burst.header.codewords > 0) {
        int ok = 0;
        for (std::size_t i = 0; i < r.burst.codewords.size(); ++i) ok += r.burst.codewords[i].ok;
        s += "  codewords " + std::to_string(ok) + "/" + std::to_string(r.burst.codewords.size());
    } else {
        s += r.burst.shortOk ? "  short" : "  short (lost)";
    }
    return s;
}

}  // namespace app

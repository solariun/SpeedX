// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/LinkFactory.cpp
//  Layer:  Radio (a link from settings)
//
//  What this file does
//  -------------------
//  LinkFactory.h: parses the PTT spec and opens the link it describes.
// ============================================================================
#include "LinkFactory.h"

#include <cstdlib>
#include <vector>

#include "HackRfAirLink.h"
#include "SoundCardLink.h"

namespace radio {

namespace {

std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> out;
    std::size_t at = 0;
    while (true) {
        const std::size_t c = s.find(':', at);
        out.push_back(s.substr(at, c == std::string::npos ? std::string::npos : c - at));
        if (c == std::string::npos) break;
        at = c + 1;
    }
    return out;
}

struct Parsed {
    std::string kind, port;
    int lines;
    bool invert;
    int baud;
    unsigned civ;
};

bool parse(const std::string& spec, Parsed& p, std::string& error) {
    p = Parsed();
    p.lines = 0;
    p.invert = false;
    p.baud = 0;
    p.civ = 0x94;
    const std::vector<std::string> f = split(spec);
    p.kind = f[0];
    if (p.kind == "vox" || p.kind == "none" || p.kind.empty()) {
        p.kind = "vox";
        return true;
    }
    if (f.size() < 2 || f[1].empty()) {
        error = "PTT " + p.kind + ": give the serial port (" + p.kind + ":/dev/...)";
        return false;
    }
    p.port = f[1];
    if (p.kind == "rts" || p.kind == "dtr" || p.kind == "rtsdtr") {
        p.lines = p.kind == "rts" ? SerialPtt::kRts : p.kind == "dtr" ? SerialPtt::kDtr : SerialPtt::kRtsAndDtr;
        p.invert = f.size() > 2 && f[2] == "inv";
        if (f.size() > 2 && f[2] != "inv") {
            error = "PTT " + p.kind + ": only \":inv\" may follow the port";
            return false;
        }
        return true;
    }
    if (p.kind == "civ") {
        if (f.size() > 2 && !f[2].empty()) {
            char* end = 0;
            const unsigned long a = std::strtoul(f[2].c_str(), &end, 16);
            if (*end || a == 0 || a > 0xDF) {
                error = "PTT civ: the address is hex, 01 to DF (IC-7300 94, IC-705 A4, IC-9700 A2)";
                return false;
            }
            p.civ = static_cast<unsigned>(a);
        }
        if (f.size() > 3) p.baud = std::atoi(f[3].c_str());
    } else if (p.kind == "yaesu" || p.kind == "kenwood") {
        if (f.size() > 2) p.baud = std::atoi(f[2].c_str());
    } else {
        error = "PTT: vox, rts:PORT, dtr:PORT, rtsdtr:PORT, civ:PORT[:ADDR[:BAUD]], yaesu:PORT[:BAUD] or kenwood:PORT[:BAUD]";
        return false;
    }
    if (p.baud == 0) p.baud = p.kind == "kenwood" ? 9600 : p.kind == "yaesu" ? 38400 : 19200;
    if (p.baud < 1200 || p.baud > 115200) {
        error = "PTT: the baud rate is 1200 to 115200";
        return false;
    }
    return true;
}

}  // namespace

bool checkPttSpec(const std::string& spec, std::string& error) {
    Parsed p;
    return parse(spec, p, error);
}

std::unique_ptr<Ptt> makePtt(const std::string& spec, double maxTxSeconds, std::string& error) {
    Parsed p;
    if (!parse(spec, p, error)) return std::unique_ptr<Ptt>();
    if (p.kind == "vox") return std::unique_ptr<Ptt>(new NullPtt(maxTxSeconds));
    if (p.lines) return std::unique_ptr<Ptt>(SerialPtt::open(p.port, p.lines, error, p.invert, maxTxSeconds).release());
    CatPtt::Config c;
    c.protocol = p.kind == "civ" ? CatPtt::kIcomCiv : p.kind == "yaesu" ? CatPtt::kYaesu : CatPtt::kKenwood;
    c.civAddress = static_cast<unsigned char>(p.civ);
    c.serial.baud = p.baud;
    return std::unique_ptr<Ptt>(CatPtt::open(p.port, c, error, maxTxSeconds).release());
}

std::unique_ptr<Link> makeLink(const LinkSpec& s, std::string& error) {
    if (s.kind == "hackrf") {
        HackRfAirLink::Config c;
        c.dialHz = s.dialHz;
        c.txAllowed = s.txAllowed;
        c.txGainDb = s.txGainDb;
        c.txAmp = s.txAmp;
        c.txLevel = s.drive;
        c.rxGainDb = s.rxGainDb;
        c.ppm = s.ppm;
        c.maxTxSeconds = s.maxTxSeconds;
        c.iqRate = s.iqRate;
        c.iqTransitionHz = s.iqTransitionHz;
        return std::unique_ptr<Link>(HackRfAirLink::open(s.hackrfSerial, c, error).release());
    }
    if (s.kind != "sound") {
        error = "the link is \"sound\" (a transceiver's sound card) or \"hackrf\"";
        return std::unique_ptr<Link>();
    }
    std::unique_ptr<Ptt> ptt = makePtt(s.ptt, s.maxTxSeconds, error);
    if (!ptt) return std::unique_ptr<Link>();
    SoundCardLink::Config c;
    c.drive = s.drive;
    c.txDelay = s.txDelay;
    c.txTail = s.txTail;
    return std::unique_ptr<Link>(SoundCardLink::open(s.input, s.output, std::move(ptt), c, error).release());
}

}  // namespace radio

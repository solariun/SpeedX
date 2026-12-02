// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/app/main.cpp
//  Layer:  Program (speedx)
//
//  What this file does
//  -------------------
//  speedx, the SpeedX modem on a transceiver's sound card:
//
//    speedx devices                 the sound devices (pick input/output)
//    speedx run [--key value ...]   on air (--for S: for S seconds): the link and a KISS TNC (TCP
//                                   and/or a pseudo-terminal), headless,
//                                   a status line every status_seconds
//    speedx decode FILE.wav         every burst in a 48 kHz recording
//    speedx config                  the settings in use, as INI
//
//  Settings: ~/.config/speedx/speedx.ini (SPEEDX_CONFIG, or --config PATH),
//  then the command line (--callsign N0CALL --ptt rts:/dev/ttyUSB0 ...);
//  --save writes them back.  Nothing is sent without a callsign.
// ============================================================================
#include <signal.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "audio/AudioDevice.h"
#include "audio/AudioFile.h"
#include "audio/AudioInput.h"
#include "link/Kiss.h"
#include "link/Ladder.h"
#include "live/Station.h"
#include "radio/LinkFactory.h"

namespace {

std::atomic<bool> g_quit(false);
void onSignal(int) { g_quit = true; }

// ---- settings -------------------------------------------------------------------------------------

struct Key {
    const char* name;
    const char* value;  // default
    const char* help;
};
const Key kKeys[] = {
    {"callsign", "", "your callsign (required to transmit)"},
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
    {"status_seconds", "10", "a status line every this many seconds (0: none)"},
};

typedef std::map<std::string, std::string> Settings;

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

void usage() {
    std::printf(
        "speedx - the SpeedX modem on a transceiver's sound card\n\n"
        "  speedx devices                 list sound devices\n"
        "  speedx run [--key value ...]   on air: the link and a KISS TNC (Ctrl-C stops)\n"
        "  speedx decode FILE.wav         every SpeedX burst in a 48 kHz recording\n"
        "  speedx config [--key value]    print the settings in use (as INI)\n\n"
        "  --config PATH   settings file (default ~/.config/speedx/speedx.ini, or $SPEEDX_CONFIG)\n"
        "  --save          write the settings (file + command line) back to it\n"
        "  --for SECONDS   run: stop after this long (default: until Ctrl-C)\n\nSettings:\n");
    for (std::size_t i = 0; i < sizeof kKeys / sizeof kKeys[0]; ++i)
        std::printf("  --%-15s %s (default \"%s\")\n", kKeys[i].name, kKeys[i].help, kKeys[i].value);
}

// ---- commands -------------------------------------------------------------------------------------

int devices() {
    const std::vector<audio::DeviceInfo> d = audio::listDevices();
    std::printf("%-40s %-6s %-6s %s\n", "device", "in", "out", "id");
    for (std::size_t i = 0; i < d.size(); ++i)
        std::printf("%-40s %-6d %-6d %s%s%s\n", d[i].name.c_str(), d[i].inputChannels, d[i].outputChannels, d[i].id.c_str(),
                    d[i].defaultInput ? "  (default input)" : "", d[i].defaultOutput ? "  (default output)" : "");
    return 0;
}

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

int decode(const std::string& path) {
    audio::Recording rec;
    std::string error;
    if (!audio::readAudioFile(path, rec, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    if (rec.rate != 48000) {
        std::fprintf(stderr, "%s: %d Hz; SpeedX needs 48000 Hz\n", path.c_str(), rec.rate);
        return 1;
    }
    const std::vector<float> x = rec.channel(0);
    sxlive::StreamReceiver rx;
    unsigned n = 0;
    for (std::size_t at = 0; at < x.size() + 48000 * 30; at += 480) {
        if (at < x.size()) rx.push(&x[at], std::min<std::size_t>(480, x.size() - at));
        else rx.pushDeaf(480);
        const std::vector<sxlink::Rx> r = rx.poll();
        for (std::size_t i = 0; i < r.size(); ++i, ++n) std::printf("%s\n", describe(r[i]).c_str());
        if (at >= x.size() && rx.pending() == 0) break;
    }
    std::printf("%u burst(s) in %.1f s of audio\n", n, x.size() / 48000.0);
    return 0;
}

int run(const Settings& s, double forSeconds) {
    std::string error;
    const std::string call = get(s, "callsign");
    if (call.empty()) {
        std::fprintf(stderr, "no callsign: set one (--callsign N0CALL, or callsign = in %s); nothing is sent without it\n", configPath(s).c_str());
        return 2;
    }
    radio::LinkSpec ls;
    ls.input = get(s, "input");
    ls.output = get(s, "output");
    ls.ptt = get(s, "ptt");
    ls.drive = static_cast<float>(num(s, "drive"));
    ls.txDelay = num(s, "tx_delay");
    ls.txTail = num(s, "tx_tail");
    ls.maxTxSeconds = num(s, "max_tx_seconds");
    std::unique_ptr<radio::Link> link = radio::makeLink(ls, error);
    if (!link) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    sxlive::Config c;
    c.link.callsign = call;
    c.link.persistence = static_cast<int>(num(s, "persistence"));
    c.link.slotTime = num(s, "slot_time");
    c.link.ackGap = num(s, "ack_gap");
    c.link.maxBurst = num(s, "max_burst");
    c.receiver.floor = yes(s, "floor");
    if (!c.receiver.floor) c.link.startRung = 5;  // (without the floor levels: start at the first OFDM one)
    sxlive::Station station(std::move(link), c);
    station.setLog([](const std::string& line) { std::printf("%s\n", line.c_str()); std::fflush(stdout); });
    // the KISS TNC: its engine calls run under the station's lock (station.with)
    std::unique_ptr<sxlink::KissTnc> tnc;
    station.with([&](sxlink::Engine& e) { tnc.reset(new sxlink::KissTnc(e)); });
    const int port = static_cast<int>(num(s, "kiss_port"));
    if (port > 0) {
        if (!tnc->listenTcp(port, error, get(s, "kiss_bind"))) {
            std::fprintf(stderr, "%s\n", error.c_str());
            return 1;
        }
        std::printf("KISS over TCP on %s:%d\n", get(s, "kiss_bind").c_str(), tnc->tcpPort());
    }
    std::string ptyLink;
    if (yes(s, "kiss_pty")) {
        std::string slave;
        if (!tnc->openPty(slave, error)) {
            std::fprintf(stderr, "%s\n", error.c_str());
            return 1;
        }
        ptyLink = get(s, "kiss_link");
        if (!ptyLink.empty()) {
            ::unlink(ptyLink.c_str());
            if (::symlink(slave.c_str(), ptyLink.c_str()) != 0) ptyLink.clear();
        }
        std::printf("KISS pseudo-terminal %s%s%s\n", slave.c_str(), ptyLink.empty() ? "" : " -> ", ptyLink.c_str());
    }
    if (!station.start(error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    std::printf("speedx %s on %s (ptt = %s); Ctrl-C stops\n", call.c_str(), station.link().name().c_str(), get(s, "ptt").c_str());
    std::fflush(stdout);
    ::signal(SIGINT, onSignal);
    ::signal(SIGTERM, onSignal);
    const double every = num(s, "status_seconds");
    double nextStatus = every;
    const auto began = std::chrono::steady_clock::now();
    while (!g_quit) {
        if (forSeconds > 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count() >= forSeconds) break;
        station.with([&](sxlink::Engine&) { tnc->poll(0); });
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const double t = station.now();
        if (every > 0 && t >= nextStatus) {
            nextStatus = t + every;
            station.with([&](sxlink::Engine& e) {
                const sxlink::Stats st = e.stats();
                std::printf("%8.1f s  KISS clients %zu  bursts %u  ACKs %u/%u  timeouts %u  datagrams in %u out %u", t, tnc->clients(), st.bursts, st.acksHeard,
                            st.acksSent, st.timeouts, st.datagramsIn, st.datagramsSent);
                const std::vector<sxlink::PeerInfo> peers = e.peers();
                for (std::size_t i = 0; i < peers.size(); ++i) {
                    const std::string who = e.callsignOf(peers[i].hash);
                    std::printf("  | %s %s, %s", who.empty() ? "?" : who.c_str(), sxlink::ladder()[static_cast<std::size_t>(peers[i].rung)].name,
                                std::isnan(peers[i].snrDb) ? "SNR ?" : (std::to_string(static_cast<int>(std::lround(peers[i].snrDb))) + " dB").c_str());
                }
                std::printf("\n");
                std::fflush(stdout);
            });
        }
    }
    std::printf("stopping\n");
    station.stop();
    station.with([&](sxlink::Engine&) { tnc.reset(); });
    if (!ptyLink.empty()) ::unlink(ptyLink.c_str());
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help" || std::string(argv[1]) == "help") {
        usage();
        return argc < 2 ? 2 : 0;
    }
    const std::string cmd = argv[1];
    Settings line;
    bool save = false;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--save") {
            save = true;
            continue;
        }
        if (a.compare(0, 2, "--") == 0 && i + 1 < argc) {
            const std::string k = a.substr(2);
            if (k != "config" && k != "for" && !known(k)) {
                std::fprintf(stderr, "unknown setting --%s (speedx help)\n", k.c_str());
                return 2;
            }
            line[k] = argv[++i];
            continue;
        }
        if (cmd == "decode" && line.find("file") == line.end()) {
            line["file"] = a;
            continue;
        }
        std::fprintf(stderr, "unexpected \"%s\" (speedx help)\n", a.c_str());
        return 2;
    }
    if (cmd == "devices") return devices();
    if (cmd == "decode") {
        if (line.find("file") == line.end()) {
            std::fprintf(stderr, "speedx decode FILE.wav\n");
            return 2;
        }
        return decode(line["file"]);
    }
    Settings s;
    std::string error;
    const std::string path = configPath(line);
    if (!readIni(path, s, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 2;
    }
    for (Settings::const_iterator i = line.begin(); i != line.end(); ++i)
        if (i->first != "config" && i->first != "for") s[i->first] = i->second;
    if (save) {
        if (!writeIni(path, s, error)) {
            std::fprintf(stderr, "%s\n", error.c_str());
            return 1;
        }
        std::printf("settings written to %s\n", path.c_str());
    }
    if (cmd == "config") {
        for (std::size_t i = 0; i < sizeof kKeys / sizeof kKeys[0]; ++i) std::printf("%s = %s\n", kKeys[i].name, get(s, kKeys[i].name).c_str());
        return 0;
    }
    if (cmd == "run") return run(s, line.count("for") ? std::atof(line["for"].c_str()) : 0);
    std::fprintf(stderr, "unknown command \"%s\" (speedx help)\n", cmd.c_str());
    return 2;
}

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
//    speedx tui [--key value ...]   the same in a terminal interface (Graphicx):
//                                   stations, bursts heard and sent, the
//                                   received spectrum, settings to edit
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
#include "Settings.h"
#include "Tui.h"

namespace {

using namespace app;

std::atomic<bool> g_quit(false);
void onSignal(int) { g_quit = true; }

void usage() {
    std::printf(
        "speedx - the SpeedX modem on a transceiver's sound card\n\n"
        "  speedx devices                 list sound devices\n"
        "  speedx run [--key value ...]   on air: the link and a KISS TNC (Ctrl-C stops)\n"
        "  speedx tui [--key value ...]   the same, in a terminal interface (stations, bursts, settings)\n"
        "  speedx decode FILE.wav         every SpeedX burst in a 48 kHz recording\n"
        "  speedx config [--key value]    print the settings in use (as INI)\n\n"
        "  --config PATH   settings file (default ~/.config/speedx/speedx.ini, or $SPEEDX_CONFIG)\n"
        "  --save          write the settings (file + command line) back to it\n"
        "  --for SECONDS   run: stop after this long (default: until Ctrl-C)\n\nSettings:\n");
    std::size_t n = 0;
    const Key* k = keys(n);
    for (std::size_t i = 0; i < n; ++i) std::printf("  --%-15s %s (default \"%s\")\n", k[i].name, k[i].help, k[i].value);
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
    std::unique_ptr<sxlive::Station> held = openStation(s, error);
    if (!held) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    sxlive::Station& station = *held;
    station.setLog([](const std::string& line) { std::printf("%s\n", line.c_str()); std::fflush(stdout); });
    std::string info, ptyLink;
    std::unique_ptr<sxlink::KissTnc> tnc = openTnc(station, s, info, ptyLink, error);
    if (!tnc) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    if (!info.empty()) std::printf("%s\n", info.c_str());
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
        std::size_t n = 0;
        const Key* k = keys(n);
        for (std::size_t i = 0; i < n; ++i) std::printf("%s = %s\n", k[i].name, get(s, k[i].name).c_str());
        return 0;
    }
    if (cmd == "run") return run(s, line.count("for") ? std::atof(line["for"].c_str()) : 0);
    if (cmd == "tui") return runTui(s, path);
    std::fprintf(stderr, "unknown command \"%s\" (speedx help)\n", cmd.c_str());
    return 2;
}

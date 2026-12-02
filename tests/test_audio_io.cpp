// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_audio_io.cpp
//  Layer:  Tests (sound input, PTT)
//
//  What this file does
//  -------------------
//  Self-checking test of src/audio/AudioInput and src/radio/Ptt that needs
//  no hardware: the null input round trip (ring and callback), ring overrun
//  counting, the CAT bytes each protocol writes (read back from the master
//  side of a pseudo-terminal), the PTT watchdog unkeying by itself, the
//  destructor unkeying, RTS/DTR keying on a port without modem lines being
//  refused.  If the system has a sound input, it is opened for 0.5 s (no
//  input: reported, not a failure).  Nothing is transmitted and no real
//  radio or serial port is touched.
//  Prints PASS/FAIL per check, returns nonzero if anything failed.
// ============================================================================
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include "audio/AudioInput.h"
#include "audio/AudioOutput.h"
#include "radio/Ptt.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string hex(const std::vector<unsigned char>& b) {
    std::string s;
    char buf[4];
    for (std::size_t i = 0; i < b.size(); ++i) {
        std::snprintf(buf, sizeof buf, "%02x", b[i]);
        s += buf;
    }
    return s;
}

// A pseudo-terminal: the CatPtt opens the slave path, the test reads what
// it wrote from the master.
struct Pty {
    int master;
    std::string slave;
    Pty() : master(-1) {
        master = posix_openpt(O_RDWR | O_NOCTTY);
        if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) return;
        const char* n = ptsname(master);
        if (n) slave = n;
    }
    ~Pty() {
        if (master >= 0) close(master);
    }
    bool ok() const { return master >= 0 && !slave.empty(); }
    // Everything available within `ms` milliseconds of quiet.
    std::vector<unsigned char> drain(int ms = 200) {
        std::vector<unsigned char> out;
        for (;;) {
            pollfd p;
            p.fd = master;
            p.events = POLLIN;
            p.revents = 0;
            if (poll(&p, 1, ms) <= 0 || !(p.revents & POLLIN)) break;
            unsigned char buf[256];
            ssize_t n = read(master, buf, sizeof buf);
            if (n <= 0) break;
            out.insert(out.end(), buf, buf + n);
        }
        return out;
    }
};

std::vector<unsigned char> bytes(const char* s) { return std::vector<unsigned char>(s, s + std::string(s).size()); }

}  // namespace

int main() {
    // ---- null input: ring round trip
    {
        std::unique_ptr<audio::NullInput> in = audio::AudioInput::createNull(1.0);
        std::string err;
        check(!in->feed(0, 0), "feed before start is refused");
        check(in->start(1000, 2, err) && in->running() && in->rate() == 1000 && in->channels() == 2,
              "null input starts (1000 Hz stereo)", err);
        std::vector<float> src(200);
        for (std::size_t i = 0; i < src.size(); ++i) src[i] = static_cast<float>(i) * 0.001f;
        in->feed(&src[0], 60);
        in->feed(&src[120], 40);
        check(in->available() == 100, "100 frames waiting", std::to_string(in->available()));
        std::vector<float> got(400, -1.0f);
        std::size_t n = in->read(&got[0], 70);
        std::size_t m = in->read(&got[140], 70);
        bool same = n == 70 && m == 30;
        for (std::size_t i = 0; i < 200 && same; ++i) same = got[i] == src[i];
        check(same, "frames come back in order, interleaved", std::to_string(n) + "+" + std::to_string(m));
        check(in->overruns() == 0 && in->droppedFrames() == 0, "no overrun yet");
        check(in->read(&got[0], 10) == 0, "an empty ring reads 0 frames");
        in->stop();
        check(!in->running() && !in->feed(&src[0], 1), "stopped input ignores feed");
    }
    // ---- ring overrun counting
    {
        std::unique_ptr<audio::NullInput> in = audio::AudioInput::createNull(0.1);  // 100 frames at 1000 Hz
        std::string err;
        in->start(1000, 1, err);
        std::vector<float> src(250);
        for (std::size_t i = 0; i < src.size(); ++i) src[i] = static_cast<float>(i);
        in->feed(&src[0], 80);
        in->feed(&src[80], 50);  // 30 too many: the oldest 30 go
        check(in->overruns() == 1 && in->droppedFrames() == 30 && in->available() == 100,
              "an overflow drops the oldest and counts one overrun",
              std::to_string(in->overruns()) + " " + std::to_string(in->droppedFrames()));
        std::vector<float> got(100);
        in->read(&got[0], 100);
        check(got[0] == 30.0f && got[99] == 129.0f, "the newest 100 frames are kept");
        in->feed(&src[0], 250);  // more than the whole ring at once
        check(in->overruns() == 2 && in->droppedFrames() == 180 && in->available() == 100,
              "a block bigger than the ring keeps its newest part",
              std::to_string(in->overruns()) + " " + std::to_string(in->droppedFrames()));
        in->flush();
        check(in->available() == 0 && in->overruns() == 2, "flush empties the ring, counters stay");
        audio::SampleRing ring(4, 3);
        float f[9] = {1, 2, 3, 4, 5, 6, 7, 8, 9}, o[12] = {0};
        ring.push(f, 3);
        ring.push(f, 3);
        check(ring.size() == 4 && ring.overruns() == 1 && ring.dropped() == 2 && ring.pop(o, 4) == 4 && o[0] == 7 &&
                  o[3] == 1 && o[11] == 9,
              "SampleRing with 3 channels wraps and drops whole frames");
    }
    // ---- null input: callback mode
    {
        std::unique_ptr<audio::NullInput> in = audio::AudioInput::createNull();
        std::size_t frames = 0;
        int chans = 0;
        float first = 0;
        std::string err;
        in->start(8000, 1, err, [&](const float* s, std::size_t n, int c) {
            frames += n;
            chans = c;
            first = s[0];
        });
        float block[32];
        for (int i = 0; i < 32; ++i) block[i] = 0.5f;
        in->feed(block, 32);
        in->feed(block, 16);
        check(frames == 48 && chans == 1 && first == 0.5f && in->available() == 0,
              "with a callback every block goes to it, not to the ring");
    }
    // ---- device listing (whatever the machine has; must not crash)
    {
        std::vector<audio::DeviceInfo> devs = audio::AudioInput::devices();
        int ins = 0, outs = 0;
        for (std::size_t i = 0; i < devs.size(); ++i) {
            ins += devs[i].inputChannels > 0;
            outs += devs[i].outputChannels > 0;
            std::printf("      device %-40s id=%s in=%d out=%d%s%s\n", devs[i].name.c_str(), devs[i].id.c_str(),
                        devs[i].inputChannels, devs[i].outputChannels, devs[i].defaultInput ? " [default in]" : "",
                        devs[i].defaultOutput ? " [default out]" : "");
        }
        check(audio::AudioOutput::devices().size() == devs.size(), "device list (" + std::to_string(ins) + " inputs, " +
                                                                       std::to_string(outs) + " outputs)");
        audio::DeviceInfo d;
        std::string err;
        check(!audio::findDevice("no such sound card xyzzy", true, d, err) && !err.empty(), "an unknown device name is refused",
              err);
        // ---- the default input for 0.5 s, only when there is one
        if (ins > 0) {
            std::unique_ptr<audio::AudioInput> in = audio::AudioInput::create();
            bool started = in->start(48000, 1, err);
            if (started) {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                std::size_t got = in->available();
                in->stop();
                check(!in->running(), "default input opened and closed (" + in->name() + ")",
                      std::to_string(got) + " frames in 0.5 s");
            } else {
                std::printf("SKIP  default input did not open -- %s\n", err.c_str());
            }
        } else {
            std::printf("SKIP  no sound input on this machine\n");
        }
    }
    // ---- PTT: NullPtt and the watchdog
    {
        radio::NullPtt vox(0.2);
        std::atomic<bool> tripped(false);
        vox.setWatchdogHandler([&]() { tripped = true; });
        check(vox.name() == "none" && !vox.keyed(), "NullPtt starts unkeyed");
        check(vox.key(true) && vox.keyed(), "NullPtt keys");
        check(vox.key(false) && !vox.keyed() && vox.watchdogTrips() == 0, "NullPtt unkeys, no watchdog trip");
        vox.key(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(450));
        check(!vox.keyed() && vox.watchdogTrips() == 1 && tripped, "the watchdog unkeys after maxKeySeconds (0.2 s)");
        vox.setMaxKeySeconds(-1);
        vox.setMaxKeySeconds(0);
        check(vox.maxKeySeconds() == 0.2, "the watchdog cannot be switched off");
        check(radio::NullPtt().maxKeySeconds() == 120.0, "default watchdog limit is 120 s");
    }
    // ---- PTT: CAT bytes on a pseudo-terminal
    {
        struct Case {
            radio::CatPtt::Protocol proto;
            const char* label;
            std::vector<unsigned char> on, off;
        };
        const unsigned char icomOn[] = {0xFE, 0xFE, 0xA4, 0xE0, 0x1C, 0x00, 0x01, 0xFD};
        const unsigned char icomOff[] = {0xFE, 0xFE, 0xA4, 0xE0, 0x1C, 0x00, 0x00, 0xFD};
        Case cases[3] = {
            {radio::CatPtt::kIcomCiv, "Icom CI-V (0xA4)", std::vector<unsigned char>(icomOn, icomOn + 8),
             std::vector<unsigned char>(icomOff, icomOff + 8)},
            {radio::CatPtt::kYaesu, "Yaesu", bytes("TX1;"), bytes("TX0;")},
            {radio::CatPtt::kKenwood, "Kenwood", bytes("TX;"), bytes("RX;")},
        };
        for (int k = 0; k < 3; ++k) {
            Pty pty;
            if (!pty.ok()) {
                check(false, "pseudo-terminal for the CAT test");
                break;
            }
            radio::CatPtt::Config cfg;
            cfg.protocol = cases[k].proto;
            cfg.civAddress = 0xA4;
            cfg.serial.baud = 19200;
            std::string err;
            std::unique_ptr<radio::CatPtt> ptt = radio::CatPtt::open(pty.slave, cfg, err);
            check(ptt.get() != 0, std::string(cases[k].label) + ": opens " + pty.slave, err);
            if (!ptt) continue;
            std::vector<unsigned char> atOpen = pty.drain(100);
            check(atOpen.empty(), std::string(cases[k].label) + ": nothing sent at open", hex(atOpen));
            check(ptt->key(true) && ptt->keyed(), std::string(cases[k].label) + ": key", ptt->lastError());
            std::vector<unsigned char> on = pty.drain();
            check(on == cases[k].on, std::string(cases[k].label) + ": TX bytes", hex(on));
            check(ptt->key(false) && !ptt->keyed(), std::string(cases[k].label) + ": unkey", ptt->lastError());
            std::vector<unsigned char> off = pty.drain();
            check(off == cases[k].off, std::string(cases[k].label) + ": RX bytes", hex(off));
            check(radio::CatPtt::command(cfg, true) == cases[k].on, std::string(cases[k].label) + ": command()");
        }
        // The watchdog and the destructor, on the wire.
        Pty pty;
        radio::CatPtt::Config cfg;
        cfg.protocol = radio::CatPtt::kKenwood;
        std::string err;
        std::unique_ptr<radio::CatPtt> ptt = radio::CatPtt::open(pty.slave, cfg, err, 0.2);
        if (ptt) {
            ptt->key(true);
            std::this_thread::sleep_for(std::chrono::milliseconds(450));
            std::vector<unsigned char> wire = pty.drain();
            check(!ptt->keyed() && ptt->watchdogTrips() == 1 && wire == bytes("TX;RX;"),
                  "CAT watchdog sends RX; by itself after 0.2 s", hex(wire));
            ptt->setMaxKeySeconds(60);
            ptt->key(true);
            pty.drain();
            // (read while it is destroyed: a pty drops unread output when
            // the slave side closes)
            std::vector<unsigned char> atClose;
            std::thread reader([&]() { atClose = pty.drain(300); });
            ptt.reset();  // destroyed while keyed
            reader.join();
            wire = atClose;
            check(wire == bytes("RX;"), "the destructor unkeys a keyed radio", hex(wire));
        } else {
            check(false, "CatPtt for the watchdog test", err);
        }
        radio::CatPtt::Config bad;
        bad.serial.baud = 12345;
        check(!radio::CatPtt::open(pty.slave, bad, err) && !err.empty(), "an unsupported baud rate is refused", err);
        check(!radio::CatPtt::open("/dev/no-such-port", cfg, err) && !err.empty(), "a missing port is refused", err);
    }
    // ---- PTT: RTS/DTR on a pseudo-terminal (no modem lines on macOS)
    {
        Pty pty;
        std::string err;
        std::unique_ptr<radio::SerialPtt> ptt = radio::SerialPtt::open(pty.slave, radio::SerialPtt::kRts, err);
        if (!ptt) {
            check(!err.empty(), "RTS PTT on a port without modem lines is refused at open", err);
        } else {
            // (some systems emulate the lines on a pty: then keying must work)
            check(ptt->key(true) && ptt->keyed() && ptt->key(false) && !ptt->keyed(), "RTS PTT keys and unkeys (" +
                                                                                           ptt->name() + ")",
                  ptt->lastError());
        }
        check(!radio::SerialPtt::open(pty.slave, 0, err) && !err.empty(), "SerialPtt needs RTS, DTR or both", err);
        std::vector<std::string> ports = radio::serialPorts();
        std::string list;
        for (std::size_t i = 0; i < ports.size(); ++i) list += (i ? " " : "") + ports[i];
        check(true, "serialPorts() lists " + std::to_string(ports.size()), list);
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

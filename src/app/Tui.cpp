// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/app/Tui.cpp
//  Layer:  Program (speedx, the terminal interface)
//
//  What this file does
//  -------------------
//  Tui.h.  The station's callbacks run on its threads: they only put things
//  in an inbox, which the 20 fps tick empties into the widgets.
// ============================================================================
#include "Tui.h"

#include <cmath>
#include <complex>
#include <cstdio>
#include <deque>
#include <mutex>

#include <unistd.h>

#include <graphicx/charts.h>
#include <graphicx/tui.h>

#include "link/Ladder.h"
#include "speedx/Fft.h"

namespace app {

using namespace gfx::ui;

namespace {

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

struct SentBurst {
    sxlink::Tx tx;
    double start;
};
struct Datagram {
    unsigned from;
    std::vector<std::uint8_t> data;
    bool broadcast;
};

// What the station's threads hand to the interface.
struct Inbox {
    std::mutex mutex;
    std::deque<sxlink::Rx> heard;
    std::deque<SentBurst> sent;
    std::deque<Datagram> datagrams;
    std::deque<std::string> log;
    std::vector<float> audio;  // the newest received audio (2 s at most)
};

// An AX.25 UI frame from `from` to CQ carrying text (PID F0).
std::vector<std::uint8_t> uiFrame(const std::string& from, const std::string& text) {
    std::vector<std::uint8_t> f;
    auto addr = [&f](std::string call, bool last) {
        int ssid = 0;
        const std::size_t dash = call.find('-');
        if (dash != std::string::npos) ssid = std::atoi(call.c_str() + dash + 1), call = call.substr(0, dash);
        for (int i = 0; i < 6; ++i) f.push_back(static_cast<std::uint8_t>((i < static_cast<int>(call.size()) ? std::toupper(call[static_cast<std::size_t>(i)]) : ' ') << 1));
        f.push_back(static_cast<std::uint8_t>(0x60 | ((ssid & 15) << 1) | (last ? 1 : 0)));
    };
    addr("CQ", false);
    addr(from, true);
    f.push_back(0x03);
    f.push_back(0xF0);
    f.insert(f.end(), text.begin(), text.end());
    return f;
}

// A datagram for the log: an AX.25 frame's addresses and printable text, else its size.
std::string describeDatagram(const Datagram& d, const std::string& who) {
    std::string s = (d.broadcast ? "broadcast from " : "datagram from ") + who + ", " + std::to_string(d.data.size()) + " bytes";
    std::string to, from;
    int ts = 0, fs = 0;
    if (sxlink::ax25Destination(d.data, to, ts) && sxlink::ax25Source(d.data, from, fs)) {
        s += ": AX.25 " + from + (fs ? "-" + std::to_string(fs) : "") + " > " + to + (ts ? "-" + std::to_string(ts) : "") + (sxlink::ax25IsUi(d.data) ? " UI" : "");
        std::size_t at = 14;
        while (at < d.data.size() && !(d.data[at - 1] & 1)) at += 7;  // (past the digipeaters)
        at += sxlink::ax25IsUi(d.data) ? 2 : 1;
        std::string text;
        for (std::size_t i = at; i < d.data.size() && text.size() < 60; ++i) text += d.data[i] >= 32 && d.data[i] < 127 ? static_cast<char>(d.data[i]) : '.';
        if (!text.empty()) s += " \"" + text + "\"";
    }
    return s;
}

}  // namespace

int runTui(Settings& settings, const std::string& path, bool trueColor) {
    App app(gfx::theme("amber"));
    app.setColorMode(trueColor ? gfx::ColorMode::TrueColor : gfx::ColorMode::Palette256);
    Inbox inbox;
    std::unique_ptr<sxlive::Station> station;
    std::unique_ptr<sxlink::KissTnc> tnc;
    std::string startError, kissInfo, ptyLink;

    // ---- widgets
    Toolbar toolbar;
    Label title, state;
    title.setAttrs(Bold);
    LevelMeter level;
    level.setChannels({"RX"}).setRange(-90, 0).setZones(-12, -3);
    Waterfall waterfall;
    waterfall.low = -100;
    waterfall.high = -30;
    Panel wfBox("Received signal: audio 0-6 kHz, SDR 0 to half the rate  (the profile's band marked)"), tlBox("Heard and sent, last 2 minutes"), logBox("Log");
    Table stations;
    stations.title = "Stations";
    stations.addColumn("Station", 10);
    stations.addColumn("Session", 10);
    stations.addColumn("Rate", 15);
    stations.addColumn("SNR", 8, gfx::Align::Right);
    stations.addColumn("Margin", 8, gfx::Align::Right);
    stations.addColumn("Queued", 9, gfx::Align::Right);
    stations.addColumn("In flight", 10, gfx::Align::Right);
    Timeline timeline;
    timeline.lanes = {"heard", "sent"};
    timeline.setUnits("s");
    TextView log;
    log.setMarkup(false);
    log.setBorder(Border::None);
    log.setMaxLines(3000);
    StatusBar status;

    // ---- the settings page (a copy, applied by Apply)
    std::size_t nKeys = 0;
    const Key* kk = keys(nKeys);
    (void)kk;
    std::string fCall = get(settings, "callsign"), fIn = get(settings, "input"), fOut = get(settings, "output"), fPtt = get(settings, "ptt"),
                fBind = get(settings, "kiss_bind"), fLink = get(settings, "kiss_link");
    double fDrive = num(settings, "drive"), fTxDelay = num(settings, "tx_delay"), fTxTail = num(settings, "tx_tail"), fMaxTx = num(settings, "max_tx_seconds"),
           fSlot = num(settings, "slot_time"), fAckGap = num(settings, "ack_gap"), fBurst = num(settings, "max_burst");
    int fPort = static_cast<int>(num(settings, "kiss_port")), fP = static_cast<int>(num(settings, "persistence"));
    bool fPty = yes(settings, "kiss_pty"), fFloor = yes(settings, "floor");
    std::string fAuth = get(settings, "auth_key");
    double fIdle = num(settings, "idle_timeout"), fJitter = num(settings, "call_jitter");
    const std::string profNow = get(settings, "profile");
    static const char* const kProfiles[] = {"hf2750", "hf2300", "hf500", "hf-robust", "fm-voice", "fm-data", "sdr-25", "sdr-50", "sdr-100"};
    int fProfile = 0;
    for (int i = 0; i < 9; ++i)
        if (profNow == kProfiles[i]) fProfile = i;
    int fRadio = get(settings, "radio") == "hackrf" ? 1 : 0;
    double fFreqMHz = num(settings, "frequency") / 1e6, fRxGain = num(settings, "rx_gain"), fPpm = num(settings, "ppm");
    std::string fSerial = get(settings, "hackrf_serial");
    bool fTxAllowed = yes(settings, "tx_allowed"), fTxAmp = yes(settings, "tx_amp");
    int fTxGain = static_cast<int>(num(settings, "tx_gain"));
    bool showSettings = false;
    Form form;

    // (re)starts the station and its TNC from `settings`
    auto stop = [&]() {
        if (station) {
            station->stop();
            station->with([&](sxlink::Engine&) { tnc.reset(); });
        }
        station.reset();
        if (!ptyLink.empty()) ::unlink(ptyLink.c_str());
        ptyLink.clear();
    };
    auto restart = [&]() {
        stop();
        std::string error;
        if (get(settings, "callsign").empty()) {
            startError = "no callsign (Settings)";
            return;
        }
        station = openStation(settings, error);
        if (!station) {
            startError = error;
            return;
        }
        station->setHeard([&inbox](const sxlink::Rx& r) {
            std::lock_guard<std::mutex> lock(inbox.mutex);
            inbox.heard.push_back(r);
        });
        station->setSent([&inbox](const sxlink::Tx& t, double start) {
            std::lock_guard<std::mutex> lock(inbox.mutex);
            SentBurst s = {t, start};
            inbox.sent.push_back(s);
        });
        station->setLog([&inbox](const std::string& line) {
            std::lock_guard<std::mutex> lock(inbox.mutex);
            inbox.log.push_back(line);
        });
        station->setTap([&inbox](const float* x, std::size_t n) {
            std::lock_guard<std::mutex> lock(inbox.mutex);
            inbox.audio.insert(inbox.audio.end(), x, x + n);
            if (inbox.audio.size() > 600000) inbox.audio.erase(inbox.audio.begin(), inbox.audio.end() - 600000);  // (2 s at 252 kS/s)
        });
        tnc = openTnc(*station, settings, kissInfo, ptyLink, error);
        if (!tnc) {
            startError = error;
            station.reset();
            return;
        }
        station->with([&](sxlink::Engine&) {
            tnc->setTap([&inbox](unsigned from, const std::vector<std::uint8_t>& d, bool b) {
                std::lock_guard<std::mutex> lock(inbox.mutex);
                Datagram g = {from, d, b};
                inbox.datagrams.push_back(g);
            });
        });
        if (!station->start(error)) {
            startError = error;
            station->with([&](sxlink::Engine&) { tnc.reset(); });
            station.reset();
            return;
        }
        startError.clear();
    };

    auto apply = [&]() {
        Settings n = settings;
        n["callsign"] = fCall;
        n["profile"] = kProfiles[fProfile];
        n["radio"] = fRadio ? "hackrf" : "sound";
        n["frequency"] = fmt("%.0f", fFreqMHz * 1e6);
        n["hackrf_serial"] = fSerial;
        n["tx_allowed"] = fTxAllowed ? "yes" : "no";
        n["tx_gain"] = std::to_string(fTxGain);
        n["tx_amp"] = fTxAmp ? "yes" : "no";
        n["rx_gain"] = fmt("%g", fRxGain);
        n["ppm"] = fmt("%g", fPpm);
        n["input"] = fIn;
        n["output"] = fOut;
        n["ptt"] = fPtt;
        n["drive"] = fmt("%g", fDrive);
        n["tx_delay"] = fmt("%g", fTxDelay);
        n["tx_tail"] = fmt("%g", fTxTail);
        n["max_tx_seconds"] = fmt("%g", fMaxTx);
        n["kiss_port"] = std::to_string(fPort);
        n["kiss_bind"] = fBind;
        n["kiss_pty"] = fPty ? "yes" : "no";
        n["kiss_link"] = fLink;
        n["persistence"] = std::to_string(fP);
        n["slot_time"] = fmt("%g", fSlot);
        n["ack_gap"] = fmt("%g", fAckGap);
        n["max_burst"] = fmt("%g", fBurst);
        n["floor"] = fFloor ? "yes" : "no";
        n["auth_key"] = fAuth;
        n["idle_timeout"] = fmt("%g", fIdle);
        n["call_jitter"] = fmt("%g", fJitter);
        settings = n;
        std::string e;
        if (!writeIni(path, settings, e)) app.notify(e, 5, Tone::Bad);
        restart();
        app.notify(startError.empty() ? "settings saved, station restarted" : "saved, but: " + startError, 5, startError.empty() ? Tone::Good : Tone::Bad);
    };

    form.section("Station")
        .text("Callsign", &fCall, "required to transmit")
        .choice("Radio path", {"HF (SSB): hf2750", "HF, narrower filters: hf2300", "HF, 500 Hz: hf500", "HF, robust (NVIS, disturbed): hf-robust",
                               "FM microphone and speaker: fm-voice", "FM 9600 data port: fm-data", "SDR 25 kHz: sdr-25",
                               "SDR 50 kHz: sdr-50", "SDR 100 kHz: sdr-100"}, &fProfile)
        .choice("Radio", {"sound card (a transceiver)", "HackRF One"}, &fRadio)
        .section("Path to the air")
        .text("Audio in", &fIn, "default (speedx devices)")
        .text("Audio out", &fOut, "default")
        .text("PTT", &fPtt, "vox, rts:/dev/..., civ:/dev/...:94")
        .slider("Drive", 0.0, 1.0, &fDrive, 0.05)
        .number("TX delay (s)", &fTxDelay, 0, 2, 0.01, 2)
        .number("TX tail (s)", &fTxTail, 0, 1, 0.01, 2)
        .number("TX watchdog (s)", &fMaxTx, 5, 600, 5, 0)
        .section("HackRF")
        .number("Frequency (MHz)", &fFreqMHz, 1, 6000, 0.001, 6)
        .text("Serial (its end)", &fSerial, "empty: the first board")
        .check("Transmit allowed (band filter, licence)", &fTxAllowed)
        .number("TX gain (dB)", &fTxGain, 0, 47)
        .check("TX amplifier (+14 dB)", &fTxAmp)
        .number("RX gain (dB, -1 auto)", &fRxGain, -1, 116, 2, 0)
        .number("Frequency error (ppm)", &fPpm, -100, 100, 0.1, 1)
        .section("KISS TNC")
        .number("TCP port (0: none)", &fPort, 0, 65535)
        .text("Listen on", &fBind, "127.0.0.1")
        .check("Pseudo-terminal", &fPty)
        .text("Its link", &fLink, "/tmp/speedx-kiss")
        .section("Channel")
        .number("Persistence (0-255)", &fP, 0, 255)
        .number("Slot time (s)", &fSlot, 0.01, 1, 0.01, 2)
        .number("ACK gap (s)", &fAckGap, 0.1, 3, 0.05, 2)
        .number("Burst (s)", &fBurst, 1, 30, 0.5, 1)
        .check("Floor levels (below 0 dB)", &fFloor)
        .section("Sessions")
        .text("Shared key (signed, not encrypted)", &fAuth, "empty: off")
        .number("Idle timeout (s, 0: never)", &fIdle, 0, 86400, 60, 0)
        .number("First CALL delay, up to (s)", &fJitter, 0, 30, 0.5, 1)
        .separator()
        .button("Apply and save", apply);

    // ---- commands
    Actions& acts = app.actions();
    acts.add("text", "Text...", [&]() {
            app.ask("Send a text to everyone (an AX.25 UI frame to CQ)", "Text:", std::string(), [&](const std::string& t) {
                if (t.empty()) return;
                if (!station) {
                    app.notify("the station is not running: " + startError, 5, Tone::Bad);
                    return;
                }
                std::string e;
                bool ok = false;
                station->with([&](sxlink::Engine& eng) { ok = eng.broadcast(uiFrame(get(settings, "callsign"), t), e); });
                app.notify(ok ? "queued: sent when the channel is clear" : e, 4, ok ? Tone::Good : Tone::Bad);
            });
        }).key('t');
    acts.add("bye", "Close...", [&]() {
            app.ask("Close a station's session", "Callsign:", std::string(), [&](const std::string& c) {
                if (c.empty() || !station) return;
                station->with([&](sxlink::Engine& eng) { eng.disconnect(c); });
                app.notify("closing the session with " + c, 4, Tone::Good);
            });
        }).key('c');
    acts.add("settings", "Settings", [&]() { showSettings = !showSettings; }).key('s').checked([&]() { return showSettings; });
    acts.add("quit", "Quit", [&]() { app.quit(); }).key('q');
    toolbar.action("text").action("bye").action("settings").action("quit");

    Layout mainPage = column()
                          .add(row().gap(1).add(framed(wfBox, waterfall), flex(2)).add(stations, flex(3)), flex(2))
                          .add(framed(tlBox, timeline), fit())
                          .add(framed(logBox, log), flex(3));
    Panel setBox("Settings  (Apply and save restarts the station)");
    app.setLayout(column()
                      .add(toolbar, fit())
                      .add(row().padding(0, 1, 0, 1).gap(2).add(column().add(title, fixed(1)).add(state, fixed(1)), flex()).add(level, percent(30)),
                           fixed(2))
                      .add(stack().add(mainPage).add(framed(setBox, form)).page([&]() { return showSettings ? 1 : 0; }), flex())
                      .add(status, fixed(1)));
    app.clearFocus();
    app.autoFocus = false;

    restart();
    if (!startError.empty()) app.notify("not started: " + startError + "  (s: Settings)", 10, Tone::Bad);
    else if (!kissInfo.empty()) log.appendLine(kissInfo);

    // the waterfall: 1024-point frames of the received audio, 0-6 kHz (128 columns; an SDR profile: 0 to half its rate)
    speedx::Fft fft(1024);
    std::vector<std::complex<double> > buf(1024);
    std::vector<float> row(128), audio;
    int frame = 0;
    static const char* kinds[] = {"data", "ACK", "bcast", "ctrl"};

    app.run(20, [&]() {
        std::deque<sxlink::Rx> heard;
        std::deque<SentBurst> sent;
        std::deque<Datagram> dgrams;
        std::deque<std::string> lines;
        {
            std::lock_guard<std::mutex> lock(inbox.mutex);
            heard.swap(inbox.heard);
            sent.swap(inbox.sent);
            dgrams.swap(inbox.datagrams);
            lines.swap(inbox.log);
            if (inbox.audio.size() >= 1024) audio.assign(inbox.audio.end() - 1024, inbox.audio.end());
        }
        const double now = station ? station->now() : 0;
        for (std::size_t i = 0; i < heard.size(); ++i) {
            const sxlink::Rx& r = heard[i];
            log.appendLine("heard  " + describe(r));
            const double len = sxlink::Phy::lengthOf(r.burst, r.floor);
            Timeline::Span sp(r.end - len, r.end, 0, kinds[r.burst.header.flags & 3]);
            sp.color = (r.burst.header.flags & 3) == sxlink::kData ? app.theme().good : app.theme().dim;
            sp.useColor = true;
            timeline.spans.push_back(sp);
        }
        for (std::size_t i = 0; i < sent.size(); ++i) {
            Timeline::Span sp(sent[i].start, sent[i].start + sent[i].tx.duration, 1, kinds[sent[i].tx.kind & 3]);
            sp.color = app.theme().warn;
            sp.useColor = true;
            timeline.spans.push_back(sp);
        }
        for (std::size_t i = 0; i < lines.size(); ++i) log.appendLine(lines[i]);
        if (station)
            for (std::size_t i = 0; i < dgrams.size(); ++i) {
                std::string who;
                station->with([&](sxlink::Engine& e) { who = e.callsignOf(dgrams[i].from); });
                if (who.empty()) who = fmt("%03X", dgrams[i].from);
                log.appendLine(describeDatagram(dgrams[i], who));
            }
        while (!timeline.spans.empty() && timeline.spans.front().end < now - 120) timeline.spans.erase(timeline.spans.begin());
        timeline.setRange(std::max(0.0, now - 120), std::max(120.0, now)).setCursor(now);

        if (++frame % 2 == 0 && audio.size() == 1024) {  // 10 rows a second
            double pw = 0;
            for (int i = 0; i < 1024; ++i) {
                const double x = audio[static_cast<std::size_t>(i)];
                pw += x * x;
                buf[static_cast<std::size_t>(i)] = std::complex<double>(x * (0.5 - 0.5 * std::cos(2 * 3.14159265358979 * i / 1023)), 0);
            }
            fft.transform(buf);
            {  // 128 columns over 0..span: 0-6 kHz of audio, or an SDR profile's whole real form (0 to half its rate)
                const speedx::Profile* sp = speedx::profileNamed(get(settings, "profile"));
                const double rate = sp ? sp->rate : 48000, span = sp && sp->iq ? rate / 2 : 6000;
                const int per = std::max(1, static_cast<int>(span / rate * 1024 / 128 + 0.5));
                for (int k = 0; k < 128; ++k) {
                    double m = 0;
                    for (int j = 0; j < per && k * per + j < 512; ++j) m = std::max(m, std::norm(buf[static_cast<std::size_t>(k * per + j)]));
                    row[static_cast<std::size_t>(k)] = static_cast<float>(10 * std::log10(m / 1024.0 + 1e-12));
                }
            }
            waterfall.addRow(row);
            const double db = 10 * std::log10(pw / 1024 + 1e-12);
            level.set(0, db, fmt("%.0f dBFS", db));
        }
        waterfall.markers.clear();
        const speedx::Profile* pr = speedx::profileNamed(get(settings, "profile"));
        if (!pr) pr = &speedx::hf2750();
        const double span = pr->iq ? pr->rate / 2.0 : 6000;
        Plot::Marker lo = {pr->lowHz() / span, app.theme().dim, ""}, hi = {pr->highHz() / span, app.theme().dim, ""};
        waterfall.markers.push_back(lo);
        waterfall.markers.push_back(hi);

        const gfx::Theme& th = app.theme();
        title.setText("SpeedX  " + (get(settings, "callsign").empty() ? std::string("(no callsign)") : get(settings, "callsign")) +
                      (kissInfo.empty() ? std::string() : "   " + kissInfo));
        status.clear();
        if (!station) {
            state.setText("not running: " + startError);
            status.addLeft("STOPPED", th.accentText, th.bad);
            status.addRight("t text  c close  s settings  q quit");
            return;
        }
        state.setText(station->link().name());
        // the stations, the counters, the KISS side (under the station's lock)
        std::vector<std::vector<std::string> > rowsNow;
        sxlink::Stats st;
        std::size_t clients = 0;
        station->with([&](sxlink::Engine& e) {
            tnc->poll(0);
            clients = tnc->clients();
            st = e.stats();
            const std::vector<sxlink::PeerInfo> peers = e.peers();
            for (std::size_t i = 0; i < peers.size(); ++i) {
                const std::string who = e.callsignOf(peers[i].hash);
                std::vector<std::string> r;
                r.push_back(who.empty() ? fmt("%03X", peers[i].hash) : who);
                r.push_back(e.connected(who.empty() ? std::string("?") : who) ? "connected" : "-");
                r.push_back(sxlink::ladder()[static_cast<std::size_t>(peers[i].rung)].name);
                r.push_back(std::isnan(peers[i].snrDb) ? "?" : fmt("%.1f dB", peers[i].snrDb));
                r.push_back(fmt("%.1f dB", peers[i].marginDb));
                r.push_back(std::to_string(peers[i].queuedBytes) + " B");
                r.push_back(std::to_string(peers[i].slotsInFlight));
                rowsNow.push_back(r);
            }
        });
        stations.rows = rowsNow;
        if (station->transmitting()) status.addLeft("TX", th.accentText, th.bad);
        else if (station->busy()) status.addLeft("BUSY", th.accentText, th.warn);
        else status.addLeft("RX", th.accentText, th.good);
        status.addLeft(fmt("bursts %.0f", st.bursts) + fmt("  ACKs %.0f", st.acksHeard) + fmt("/%.0f", st.acksSent) + fmt("  timeouts %.0f", st.timeouts) +
                       fmt("  datagrams in %.0f", st.datagramsIn) + fmt(" out %.0f", st.datagramsSent) + fmt("  KISS clients %.0f", static_cast<double>(clients)) +
                       (station->pending() ? fmt("  awaiting %.0f", static_cast<double>(station->pending())) : std::string()));
        status.addRight("t text  c close  s settings  q quit");
    });
    stop();
    return 0;
}

}  // namespace app

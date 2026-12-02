// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_kiss.cpp
//  Layer:  Tests (SpeedX as a KISS TNC)
//
//  What this file does
//  -------------------
//  Self-checking test of src/link/Kiss.h:
//    - KISS framing: escapes, frames split across reads, several in one,
//      noise before the first FEND;
//    - AX.25: destination and source, UI or not;
//    - two TNCs (two link engines on a perfect channel), each with a real
//      TCP client: connected-mode frames go reliably to the station named,
//      UI frames to everyone, in order and unchanged; KISS P sets the
//      engine's persistence; a client leaving is noticed;
//    - the pseudo-terminal: a KISS frame written to its slave goes out, one
//      heard comes back on it.
// ============================================================================
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "link/Engine.h"
#include "link/Kiss.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::vector<std::uint8_t> addr(const std::string& call, int ssid, bool last) {
    std::vector<std::uint8_t> a;
    for (int i = 0; i < 6; ++i) a.push_back(static_cast<std::uint8_t>((i < static_cast<int>(call.size()) ? call[static_cast<std::size_t>(i)] : ' ') << 1));
    a.push_back(static_cast<std::uint8_t>(0x60 | (ssid << 1) | (last ? 1 : 0)));
    return a;
}

std::vector<std::uint8_t> ax25(const std::string& to, int toSsid, const std::string& from, std::uint8_t control, const std::string& info) {
    std::vector<std::uint8_t> f = addr(to, toSsid, false), s = addr(from, 0, true);
    f.insert(f.end(), s.begin(), s.end());
    f.push_back(control);
    if (control == 0x03 || (control & 1) == 0) f.push_back(0xF0);
    f.insert(f.end(), info.begin(), info.end());
    return f;
}

int connectTo(int port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a;
    std::memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<std::uint16_t>(port));
    ::inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) < 0) {
        ::close(fd);
        return -1;
    }
    ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) | O_NONBLOCK);
    return fd;
}

// Two engines on a perfect channel (every burst arrives whole at its end), their TNCs polled.
struct Pair {
    sxlink::Engine a, b;
    sxlink::KissTnc ta, tb;
    double now;
    double txEnd[2];
    std::vector<std::pair<double, std::pair<int, sxlink::Tx> > > air;
    static sxlink::Engine::Config cfg(const char* call) {
        sxlink::Engine::Config c;
        c.callsign = call;
        return c;
    }
    Pair() : a(cfg("N0CALL")), b(cfg("N1CALL")), ta(a), tb(b), now(0) { txEnd[0] = txEnd[1] = -1; }
    void step() {
        for (std::size_t k = 0; k < air.size();) {
            if (air[k].first > now) {
                ++k;
                continue;
            }
            const sxlink::Tx& tx = air[k].second.second;
            sxlink::Rx rx;
            rx.floor = tx.floor;
            rx.end = air[k].first;
            rx.burst.headerOk = true;
            rx.burst.header = tx.header;
            rx.burst.header.codewords = tx.isShort ? 0 : static_cast<int>(tx.codewords.size());
            rx.burst.codewords = tx.codewords;
            for (std::size_t i = 0; i < rx.burst.codewords.size(); ++i) rx.burst.codewords[i].ok = true;
            rx.burst.shortOk = tx.isShort;
            rx.burst.shortData = tx.shortData;
            rx.burst.snrDb = 20;
            (air[k].second.first ? a : b).heard(rx, now);
            air.erase(air.begin() + static_cast<long>(k));
        }
        sxlink::Engine* e[2] = {&a, &b};
        for (int i = 0; i < 2; ++i) {
            e[i]->carrier(false, now);
            sxlink::Tx tx;
            if (now >= txEnd[i] && e[i]->poll(now, tx)) {
                txEnd[i] = now + tx.duration;
                air.push_back(std::make_pair(txEnd[i], std::make_pair(i, tx)));
            }
        }
        ta.poll(0);
        tb.poll(0);
        now += 0.01;
    }
};

std::vector<sxlink::kiss::Frame> readFrames(int fd, sxlink::kiss::Decoder& d) {
    std::vector<sxlink::kiss::Frame> out;
    std::uint8_t buf[4096];
    while (true) {
        const ssize_t n = ::read(fd, buf, sizeof buf);
        if (n <= 0) break;
        const std::vector<sxlink::kiss::Frame> f = d.feed(buf, static_cast<std::size_t>(n));
        out.insert(out.end(), f.begin(), f.end());
    }
    return out;
}

}  // namespace

int main() {
    using namespace sxlink;
    // ---- framing
    {
        std::vector<std::uint8_t> data;
        for (int i = 0; i < 300; ++i) data.push_back(static_cast<std::uint8_t>(i % 7 == 0 ? kiss::FEND : i % 11 == 0 ? kiss::FESC : i));
        const std::vector<std::uint8_t> e1 = kiss::encode(0, kiss::kData, data), e2 = kiss::encode(1, kiss::kPersistence, std::vector<std::uint8_t>(1, 63));
        std::vector<std::uint8_t> stream(5, 0x41);  // (noise first)
        stream.insert(stream.end(), e1.begin(), e1.end());
        stream.insert(stream.end(), e2.begin(), e2.end());
        kiss::Decoder d;
        std::vector<kiss::Frame> got;
        for (std::size_t at = 0; at < stream.size(); at += 13) {
            const std::vector<kiss::Frame> f = d.feed(&stream[at], std::min<std::size_t>(13, stream.size() - at));
            got.insert(got.end(), f.begin(), f.end());
        }
        check(got.size() == 2 && got[0].port == 0 && got[0].command == 0 && got[0].data == data && got[1].port == 1 && got[1].command == 2 &&
                  got[1].data == std::vector<std::uint8_t>(1, 63),
              "KISS: escapes, split reads, two frames, noise before the first FEND");
        bool clean = true;
        for (std::size_t i = 1; i + 1 < e1.size(); ++i) clean = clean && e1[i] != kiss::FEND;
        check(clean, "KISS: no FEND inside an encoded frame");
    }
    // ---- AX.25
    {
        const std::vector<std::uint8_t> ui = ax25("APRS", 0, "N0CALL", 0x03, "hello"), sabm = ax25("N1CALL", 3, "N0CALL", 0x3F, "");
        std::string c;
        int ssid = -1;
        check(ax25IsUi(ui) && !ax25IsUi(sabm) && ax25Destination(sabm, c, ssid) && c == "N1CALL" && ssid == 3 && ax25Source(ui, c, ssid) && c == "N0CALL",
              "AX.25: UI or not, destination N1CALL-3, source N0CALL");
    }
    // ---- two TNCs over TCP
    {
        Pair p;
        std::string err;
        const bool la = p.ta.listenTcp(0, err), lb = p.tb.listenTcp(0, err);
        const int ca = connectTo(p.ta.tcpPort()), cb = connectTo(p.tb.tcpPort());
        for (int i = 0; i < 20; ++i) p.step();
        check(la && lb && ca >= 0 && cb >= 0 && p.ta.clients() == 1 && p.tb.clients() == 1, "two TNCs listening, a TCP client on each",
              "ports " + std::to_string(p.ta.tcpPort()) + ", " + std::to_string(p.tb.tcpPort()));
        std::vector<std::vector<std::uint8_t> > sent;
        sent.push_back(ax25("N1CALL", 2, "N0CALL", 0x3F, ""));                                   // SABM to N1CALL-2
        for (int i = 0; i < 6; ++i) sent.push_back(ax25("N1CALL", 2, "N0CALL", static_cast<std::uint8_t>(i << 1), std::string(200 + i, 'a' + i)));  // I frames
        sent.push_back(ax25("APRS", 0, "N0CALL", 0x03, "!4903.50N/07201.75W-SpeedX"));          // a UI frame
        for (std::size_t i = 0; i < sent.size(); ++i) {
            const std::vector<std::uint8_t> k = kiss::encode(0, kiss::kData, sent[i]);
            if (::write(ca, &k[0], k.size()) != static_cast<ssize_t>(k.size())) break;
        }
        const std::vector<std::uint8_t> pk = kiss::encode(0, kiss::kPersistence, std::vector<std::uint8_t>(1, 31));
        if (::write(ca, &pk[0], pk.size()) != static_cast<ssize_t>(pk.size())) return 1;
        kiss::Decoder d;
        std::vector<kiss::Frame> got;
        for (int i = 0; i < 6000 && got.size() < sent.size(); ++i) {
            p.step();
            const std::vector<kiss::Frame> f = readFrames(cb, d);
            got.insert(got.end(), f.begin(), f.end());
        }
        std::vector<std::vector<std::uint8_t> > data;
        for (std::size_t i = 0; i < got.size(); ++i) data.push_back(got[i].data);
        // the UI frame goes as a broadcast, possibly before the connected ones finish: compare as sets in each kind
        std::vector<std::vector<std::uint8_t> > conn(sent.begin(), sent.end() - 1), connGot, uiGot;
        for (std::size_t i = 0; i < data.size(); ++i) (ax25IsUi(data[i]) ? uiGot : connGot).push_back(data[i]);
        check(connGot == conn && uiGot.size() == 1 && uiGot[0] == sent.back(),
              "a SABM and six I frames reach the other TNC's client in order and unchanged; the UI frame as a broadcast",
              std::to_string(got.size()) + " frames in " + std::to_string(static_cast<int>(p.now)) + " s, " + std::to_string(p.a.stats().bursts) + " bursts");
        check(p.a.config().persistence == 31 && p.ta.framesIn() == sent.size() && p.tb.framesOut() == sent.size(), "KISS P set the engine's persistence; frame counts",
              "P " + std::to_string(p.a.config().persistence));
        ::close(ca);
        for (int i = 0; i < 20; ++i) p.step();
        check(p.ta.clients() == 0 && p.tb.clients() == 1, "a client that leaves is let go");
        ::close(cb);
    }
    // ---- the pseudo-terminal
    {
        Pair p;
        std::string slaveA, slaveB, err;
        const bool oa = p.ta.openPty(slaveA, err), ob = p.tb.openPty(slaveB, err);
        const int fa = oa ? ::open(slaveA.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK) : -1, fb = ob ? ::open(slaveB.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK) : -1;
        const std::vector<std::uint8_t> f = ax25("N1CALL", 0, "N0CALL", 0x3F, "");
        const std::vector<std::uint8_t> k = kiss::encode(0, kiss::kData, f);
        bool wrote = fa >= 0 && ::write(fa, &k[0], k.size()) == static_cast<ssize_t>(k.size());
        kiss::Decoder d;
        std::vector<kiss::Frame> got;
        for (int i = 0; i < 3000 && got.empty() && fb >= 0; ++i) {
            p.step();
            got = readFrames(fb, d);
        }
        check(wrote && got.size() == 1 && got[0].data == f, "pseudo-terminals: a frame written on one TNC's terminal comes out of the other's", slaveA + " -> " + slaveB);
        if (fa >= 0) ::close(fa);
        if (fb >= 0) ::close(fb);
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_ax25.cpp
//  Layer:  Tests (AX.25 from AX25Toolkit over SpeedX)
//
//  What this file does
//  -------------------
//  AX25Toolkit's own AX.25 (external/AX25Toolkit/lib/ax25lib: Kiss, Router,
//  Connection), unchanged, over SpeedX: three stations, each a link engine
//  with its KISS TNC (src/link/Kiss.h) on TCP, and an AX25Toolkit Router
//  connected to that TNC as any KISS program would be.  The air: the model
//  of tests/test_link.cpp without losses (collisions and half duplex
//  kept); the stations' clock runs 5x faster than the wall clock (AX.25's
//  timers are the wall clock's, so the link looks 5x faster to it).
//    - N0CALL-1 holds two connected sessions at once, to N1CALL-2 and to
//      N2CALL-2; 1.5 kB goes each way on each, whole and in order;
//    - a UI frame (APRS) reaches both other stations;
//    - every session disconnects cleanly.
// ============================================================================
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ax25lib.hpp"
#include "link/Engine.h"
#include "link/Kiss.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
    std::fflush(stdout);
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
    return fd;
}

struct Station {
    std::unique_ptr<sxlink::Engine> engine;
    std::unique_ptr<sxlink::KissTnc> tnc;
    ax25::Kiss kiss;
    std::unique_ptr<ax25::Router> router;
    double txEnd;
};

struct Burst {
    int from;
    sxlink::Tx tx;
    double start, end;
};

std::string payload(int seed, std::size_t n) {
    std::string s;
    for (std::size_t i = 0; i < n; ++i) s += static_cast<char>('A' + (seed * 7 + static_cast<int>(i) * 13) % 26);
    return s;
}

}  // namespace

int main() {
    const char* calls[3] = {"N0CALL", "N1CALL", "N2CALL"};
    std::vector<std::unique_ptr<Station> > st;
    std::string err;
    for (int i = 0; i < 3; ++i) {
        std::unique_ptr<Station> s(new Station());
        sxlink::Engine::Config c;
        c.callsign = calls[i];
        c.seed = 40 + static_cast<unsigned>(i);
        s->engine.reset(new sxlink::Engine(c));
        s->tnc.reset(new sxlink::KissTnc(*s->engine));
        if (!s->tnc->listenTcp(0, err)) {
            std::printf("FAIL  listen: %s\n", err.c_str());
            return 1;
        }
        const int fd = connectTo(s->tnc->tcpPort());
        s->kiss.open_fd(fd);
        ax25::Config ac;
        ac.mycall = ax25::Addr::make(std::string(calls[i]) + (i ? "-2" : "-1"));
        ac.txdelay = 5;  // (50 ms: SpeedX times its own bursts)
        ac.baud = 1200;
        s->router.reset(new ax25::Router(s->kiss, ac));
        s->txEnd = -1;
        st.push_back(std::move(s));
    }
    // N1CALL-2 and N2CALL-2 accept sessions and keep what arrives; each sends 1.5 kB back
    std::string gotAtB[3], gotAtA[3];
    std::vector<ax25::Connection*> accepted;
    std::string ui[3];
    for (int i = 1; i < 3; ++i) {
        st[static_cast<std::size_t>(i)]->router->listen([i, &gotAtB, &accepted](ax25::Connection* c) {
            accepted.push_back(c);
            c->on_data = [i, &gotAtB](const std::uint8_t* d, std::size_t n) { gotAtB[i].append(reinterpret_cast<const char*>(d), n); };
            c->on_connect = [c, i]() { c->send(payload(10 + i, 1500)); };  // (a session accepted is up only after its UA)
        });
    }
    for (int i = 0; i < 3; ++i)
        st[static_cast<std::size_t>(i)]->router->on_ui = [i, &ui](const ax25::Frame& f) { ui[i].assign(f.info.begin(), f.info.end()); };
    // N0CALL-1: two sessions at once
    ax25::Connection* to[3] = {0, 0, 0};
    bool up[3] = {false, false, false};
    for (int i = 1; i < 3; ++i) {
        to[i] = st[0]->router->connect(ax25::Addr::make(std::string(calls[i]) + "-2"));
        to[i]->on_connect = [i, &up, &to]() {
            up[i] = true;
            to[i]->send(payload(i, 1500));
        };
        to[i]->on_data = [i, &gotAtA](const std::uint8_t* d, std::size_t n) { gotAtA[i].append(reinterpret_cast<const char*>(d), n); };
    }
    st[0]->router->send_aprs("!4903.50N/07201.75W-SpeedX test");

    std::vector<Burst> air;
    double now = 0;
    bool disconnecting = false;
    const auto wall0 = std::chrono::steady_clock::now();
    while (now < 1200) {
        for (int i = 0; i < 3; ++i) {
            st[static_cast<std::size_t>(i)]->router->poll();
            st[static_cast<std::size_t>(i)]->tnc->poll(0);
        }
        // bursts that end now: heard by every other station that was silent through them and saw no other burst
        for (std::size_t k = 0; k < air.size();) {
            if (air[k].end > now) {
                ++k;
                continue;
            }
            const Burst b = air[k];
            air.erase(air.begin() + static_cast<long>(k));
            for (int r = 0; r < 3; ++r) {
                if (r == b.from) continue;
                bool lost = false;
                for (std::size_t j = 0; j < air.size(); ++j) lost = lost || (air[j].start < b.end && air[j].end > b.start);
                if (lost) continue;
                sxlink::Rx rx;
                rx.floor = b.tx.floor;
                rx.end = b.end;
                rx.burst.headerOk = true;
                rx.burst.header = b.tx.header;
                rx.burst.header.codewords = b.tx.isShort ? 0 : static_cast<int>(b.tx.codewords.size());
                rx.burst.codewords = b.tx.codewords;
                for (std::size_t c = 0; c < rx.burst.codewords.size(); ++c) rx.burst.codewords[c].ok = true;
                rx.burst.shortOk = b.tx.isShort;
                rx.burst.shortData = b.tx.shortData;
                rx.burst.snrDb = 18;
                st[static_cast<std::size_t>(r)]->engine->heard(rx, now);
            }
        }
        for (int i = 0; i < 3; ++i) {
            Station& s = *st[static_cast<std::size_t>(i)];
            bool busy = false;
            for (std::size_t k = 0; k < air.size(); ++k) busy = busy || (air[k].from != i && now >= air[k].start + 0.05);
            s.engine->carrier(busy, now);
            sxlink::Tx tx;
            if (now >= s.txEnd && s.engine->poll(now, tx)) {
                Burst b = {i, tx, now, now + tx.duration};
                air.push_back(b);
                s.txEnd = b.end;
            }
        }
        const bool done = gotAtB[1].size() >= 1500 && gotAtB[2].size() >= 1500 && gotAtA[1].size() >= 1500 && gotAtA[2].size() >= 1500;
        if (done && !disconnecting) {
            disconnecting = true;
            to[1]->disconnect();
            to[2]->disconnect();
        }
        if (disconnecting && to[1]->state() == ax25::Connection::State::DISCONNECTED && to[2]->state() == ax25::Connection::State::DISCONNECTED && !ui[1].empty() &&
            !ui[2].empty())
            break;
        now += 0.01;
        std::this_thread::sleep_for(std::chrono::microseconds(2000));  // (5x the wall clock)
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
    char det[160];
    std::snprintf(det, sizeof det, "%.0f s on the air (%.0f s of wall clock), %u + %u + %u bursts", now, wall, st[0]->engine->stats().bursts,
                  st[1]->engine->stats().bursts, st[2]->engine->stats().bursts);
    check(up[1] && up[2] && accepted.size() == 2, "N0CALL-1 connects to N1CALL-2 and N2CALL-2 at once (AX25Toolkit sessions over SpeedX)", det);
    check(gotAtB[1] == payload(1, 1500) && gotAtB[2] == payload(2, 1500), "1.5 kB on each session from N0CALL-1, whole and in order",
          std::to_string(gotAtB[1].size()) + " and " + std::to_string(gotAtB[2].size()) + " bytes");
    check(gotAtA[1] == payload(11, 1500) && gotAtA[2] == payload(12, 1500), "1.5 kB back on each session, whole and in order",
          std::to_string(gotAtA[1].size()) + " and " + std::to_string(gotAtA[2].size()) + " bytes");
    check(ui[1] == "!4903.50N/07201.75W-SpeedX test" && ui[2] == ui[1], "the APRS UI frame reaches both other stations (a SpeedX broadcast)");
    check(to[1]->state() == ax25::Connection::State::DISCONNECTED && to[2]->state() == ax25::Connection::State::DISCONNECTED, "both sessions disconnect cleanly");
    delete to[1];
    delete to[2];
    for (std::size_t i = 0; i < accepted.size(); ++i) delete accepted[i];
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

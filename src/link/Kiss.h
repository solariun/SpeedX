// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Kiss.h
//  Layer:  Link (SpeedX as a KISS TNC)
//
//  What this file does
//  -------------------
//  SpeedX as a KISS TNC (docs/PROTOCOL.md §5.1), so every AX.25 program
//  (AX25Toolkit, Linux kissattach, Direwolf clients, APRS software) uses it
//  unchanged:
//    - the KISS framing (FEND / FESC, port and command nibbles) and a
//      decoder that takes bytes as they come;
//    - KissTnc: KISS clients over TCP (any number) and over a
//      pseudo-terminal (its slave path, for programs that want a serial
//      port); data frames carry AX.25 frames: UI frames (APRS, beacons,
//      IDs) go out as SpeedX broadcasts, every other frame (connected
//      mode: SABM, I, RR, DISC ...) reliably to the station its AX.25
//      destination names (its base callsign: one modem serves every SSID
//      of a station); what the engine delivers goes to every client.
//      Commands P and SLOTTIME set the engine's channel access; TXDELAY,
//      TXTAIL, FULLDUPLEX and SETHARDWARE are accepted and ignored (SpeedX
//      times its own bursts).
//  Everything runs in poll(), on the caller's thread (no threads here).
// ============================================================================
#ifndef SPEEDX_LINK_KISS_H
#define SPEEDX_LINK_KISS_H

#include <cstdint>
#include <string>
#include <vector>

#include "Engine.h"

namespace sxlink {

namespace kiss {

const std::uint8_t FEND = 0xC0, FESC = 0xDB, TFEND = 0xDC, TFESC = 0xDD;
enum Command { kData = 0, kTxDelay = 1, kPersistence = 2, kSlotTime = 3, kTxTail = 4, kFullDuplex = 5, kSetHardware = 6, kReturn = 15 };

struct Frame {
    Frame() : port(0), command(0) {}
    int port, command;
    std::vector<std::uint8_t> data;
};

std::vector<std::uint8_t> encode(int port, int command, const std::vector<std::uint8_t>& data);

class Decoder {
public:
    Decoder() : in_(false), esc_(false) {}
    std::vector<Frame> feed(const std::uint8_t* p, std::size_t n);

private:
    std::vector<std::uint8_t> buf_;
    bool in_, esc_;
};

}  // namespace kiss

// AX.25: the destination's base callsign and SSID (false if the frame is too short); a UI frame?
bool ax25Destination(const std::vector<std::uint8_t>& frame, std::string& callsign, int& ssid);
bool ax25Source(const std::vector<std::uint8_t>& frame, std::string& callsign, int& ssid);
bool ax25IsUi(const std::vector<std::uint8_t>& frame);

class KissTnc {
public:
    explicit KissTnc(Engine& engine);
    ~KissTnc();

    // Listen for KISS clients on a TCP port (0: any free one; tcpPort() tells), on bindAddress.
    bool listenTcp(int port, std::string& error, const std::string& bindAddress = "127.0.0.1");
    int tcpPort() const { return tcpPort_; }
    // A pseudo-terminal for one KISS client; slavePath gets the path it opens.
    bool openPty(std::string& slavePath, std::string& error);

    // Accept, read and write, waiting at most timeoutMs for something to happen.
    void poll(int timeoutMs);
    std::size_t clients() const;
    // Called with every datagram delivered to the clients too (a display).
    void setTap(Engine::Deliver tap) { tap_ = tap; }
    unsigned framesIn() const { return framesIn_; }
    unsigned framesOut() const { return framesOut_; }
    unsigned refused() const { return refused_; }
    void close();

private:
    KissTnc(const KissTnc&);
    KissTnc& operator=(const KissTnc&);
    struct Client {
        int fd;
        bool pty;
        kiss::Decoder decoder;
        std::vector<std::uint8_t> out;
    };
    void onFrame(const kiss::Frame& f);
    void toClients(const std::vector<std::uint8_t>& ax25);
    void flush(Client& c);

    Engine& engine_;
    int listenFd_, tcpPort_, ptySlave_;
    std::vector<Client> clients_;
    unsigned framesIn_, framesOut_, refused_;
    Engine::Deliver tap_;
};

}  // namespace sxlink

#endif

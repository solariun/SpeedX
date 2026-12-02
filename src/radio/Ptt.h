// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/Ptt.h
//  Layer:  Radio control (push-to-talk)
//
//  What this file does
//  -------------------
//  Declares radio::Ptt, the switch that puts the transceiver into transmit,
//  and its implementations:
//    NullPtt    nothing to switch (VOX, or a SignaLink-style interface that
//               keys on audio); keyed() still follows key().
//    SerialPtt  the RTS and/or DTR line of a serial port (a USB-serial
//               interface cable, the rig's own USB "CAT" port with RTS/DTR
//               PTT), via termios and TIOCMBIS / TIOCMBIC.
//    CatPtt     a CAT command over the serial port: Icom CI-V
//               (FE FE <rig> <ctl> 1C 00 01|00 FD), Yaesu new CAT (TX1; /
//               TX0;), Kenwood (TX; / RX;).
//  and serialPorts(), the serial devices a user can pick from.
//
//  Safety contract
//  ---------------
//  - Every Ptt has a watchdog: a key(true) that is not followed by
//    key(false) within maxKeySeconds() (default 120 s) is ended by the
//    watchdog, which unkeys the radio, counts a trip and calls the trip
//    handler.  The limit is always > 0; it cannot be switched off.
//  - The destructor always unkeys (and stops the watchdog).
//  - Opening a SerialPtt or a CatPtt leaves the radio unkeyed: RTS and DTR
//    are dropped right after the port is opened (for CAT, unless told not
//    to touch them), and nothing is sent until key() is called.
//  - key() returns false (and keyed() stays/turns false) when the line or
//    command could not be written; lastError() tells why.  key(false)
//    after a failure still tries to unkey.
//  - key(), keyed() and the rest may be called from any thread.
//
//  How it fits in
//  --------------
//  Ptt.cpp holds the base (watchdog) and the three implementations; the
//  serial port code is POSIX (termios), for macOS (/dev/cu.*) and Linux
//  (/dev/ttyUSB*, /dev/ttyACM*, /dev/ttyS*).  The modem keys before it
//  starts the transmit audio and unkeys after the audio has drained.
// ============================================================================
#ifndef SPEEDX_RADIO_PTT_H
#define SPEEDX_RADIO_PTT_H

#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace radio {

const double kDefaultMaxKeySeconds = 120.0;

class Ptt {
public:
    virtual ~Ptt();

    // Keys (true) or unkeys (false) the transmitter.  true on success.
    // Keying an already keyed Ptt re-sends the command and restarts the
    // watchdog's count.
    bool key(bool on);
    bool keyed() const;
    // What it is ("none", "RTS /dev/cu.usbserial-1", "Icom CI-V 0x94 /dev/...").
    virtual std::string name() const = 0;

    // The watchdog limit, seconds (> 0; others are ignored).  Applies from
    // the next key(true).
    void setMaxKeySeconds(double seconds);
    double maxKeySeconds() const;
    // How many times the watchdog had to unkey.
    unsigned watchdogTrips() const;
    // Called (on the watchdog's thread, after the radio is unkeyed) when the
    // watchdog trips: e.g. to abort the transmission.  Must not call key().
    void setWatchdogHandler(const std::function<void()>& handler);
    // Why the last key() failed ("" after a success).
    std::string lastError() const;

protected:
    explicit Ptt(double maxKeySeconds = kDefaultMaxKeySeconds);
    // Implementations: drive the radio.  Called with the Ptt's mutex held,
    // from key() or from the watchdog thread.  true on success.
    virtual bool setLine(bool on, std::string& error) = 0;
    // Implementations must call this first thing in their destructor: it
    // stops the watchdog and unkeys while setLine() still works.
    void shutdown();

private:
    Ptt(const Ptt&);
    Ptt& operator=(const Ptt&);
    void watchdog();

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::thread thread_;
    std::function<void()> handler_;
    std::chrono::steady_clock::time_point deadline_;
    std::string error_;
    double maxKeySeconds_;
    unsigned trips_;
    bool keyed_, quit_, down_;
};

// VOX / no PTT line.
class NullPtt : public Ptt {
public:
    explicit NullPtt(double maxKeySeconds = kDefaultMaxKeySeconds);
    ~NullPtt();
    std::string name() const;

protected:
    bool setLine(bool on, std::string& error);
};

// Serial line settings shared by SerialPtt and CatPtt.
struct SerialSettings {
    int baud;       // 1200 .. 115200 (CAT); ignored by RTS/DTR keying
    int stopBits;   // 1 or 2 (some Yaesu rigs want 2)
    SerialSettings() : baud(9600), stopBits(1) {}
};

// PTT on RTS and/or DTR.
class SerialPtt : public Ptt {
public:
    enum Lines { kRts = 1, kDtr = 2, kRtsAndDtr = 3 };
    // Opens the port and drops both lines.  invert: the interface keys on
    // a low line (the line is held high while receiving).  Null + error on
    // failure (a port without modem-control lines fails here, before any
    // keying).
    static std::unique_ptr<SerialPtt> open(const std::string& port, int lines, std::string& error,
                                           bool invert = false, double maxKeySeconds = kDefaultMaxKeySeconds);
    ~SerialPtt();
    std::string name() const;

protected:
    bool setLine(bool on, std::string& error);

private:
    SerialPtt(int fd, const std::string& port, int lines, bool invert, double maxKeySeconds);
    int fd_;
    std::string port_;
    int lines_;
    bool invert_;
};

// PTT by CAT command.
class CatPtt : public Ptt {
public:
    enum Protocol { kIcomCiv, kYaesu, kKenwood };
    struct Config {
        Protocol protocol;
        SerialSettings serial;
        unsigned char civAddress;     // the rig's CI-V address (IC-7300: 0x94, IC-705: 0xA4, IC-9700: 0xA2)
        unsigned char civController;  // ours (0xE0 by convention)
        bool dropRtsDtr;              // drop RTS and DTR after opening (default: yes)
        Config() : protocol(kIcomCiv), civAddress(0x94), civController(0xE0), dropRtsDtr(true) {}
    };
    // Opens the port (raw, 8 data bits, no parity, the baud and stop bits
    // of config.serial).  Sends nothing.  Null + error on failure.
    static std::unique_ptr<CatPtt> open(const std::string& port, const Config& config, std::string& error,
                                        double maxKeySeconds = kDefaultMaxKeySeconds);
    // The exact bytes sent to key (on) or unkey the radio.
    static std::vector<unsigned char> command(const Config& config, bool on);
    ~CatPtt();
    std::string name() const;

protected:
    bool setLine(bool on, std::string& error);

private:
    CatPtt(int fd, const std::string& port, const Config& config, double maxKeySeconds);
    int fd_;
    std::string port_;
    Config config_;
};

// The serial ports present, sorted: macOS /dev/cu.* ; Linux /dev/ttyUSB*,
// /dev/ttyACM*, and the /dev/ttyS* that have hardware behind them.
std::vector<std::string> serialPorts();

}  // namespace radio

#endif

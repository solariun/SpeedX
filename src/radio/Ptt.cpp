// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/Ptt.cpp
//  Layer:  Radio control (push-to-talk)
//
//  What this file does
//  -------------------
//  radio::Ptt's watchdog, and NullPtt, SerialPtt (RTS/DTR), CatPtt (Icom
//  CI-V, Yaesu, Kenwood), serialPorts().  The serial code is POSIX: open
//  with O_NOCTTY | O_NONBLOCK, termios raw 8N1/8N2 with no flow control,
//  modem lines with TIOCMBIS / TIOCMBIC.  No call may block for long: CAT
//  writes give up after ~0.5 s (tcdrain is not used: on a stalled port it
//  never returns).
//
//  Contributing
//  ------------
//  Everything a Ptt shares between threads is behind mutex_; setLine() is
//  only ever called with it held, so a key() and the watchdog never write
//  to the port at the same time.  The watchdog thread starts at the first
//  key(true) and sleeps until the deadline or a change.  A failed unkey is
//  retried by the watchdog every second until it works: a radio stuck in
//  transmit is the one failure this code must never accept quietly.
//  Never send anything at open: the radio must stay as it was until key().
// ============================================================================
#include "Ptt.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace radio {

// ---------------------------------------------------------------- Ptt

Ptt::Ptt(double maxKeySeconds)
    : maxKeySeconds_(maxKeySeconds > 0 ? maxKeySeconds : kDefaultMaxKeySeconds), trips_(0), keyed_(false),
      quit_(false), down_(false) {}

Ptt::~Ptt() {
    // (implementations already unkeyed in shutdown(); setLine() is gone here)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        quit_ = true;
    }
    wake_.notify_all();
    if (thread_.joinable()) thread_.join();
}

void Ptt::shutdown() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        quit_ = true;
        if (keyed_) {
            std::string err;
            if (setLine(false, err)) keyed_ = false;
            else error_ = err;
        }
        keyed_ = false;
    }
    wake_.notify_all();
    if (thread_.joinable()) thread_.join();
}

bool Ptt::key(bool on) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (quit_) return false;
    std::string err;
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    if (on) {
        if (!setLine(true, err)) {
            std::string ignored;
            setLine(false, ignored);  // (best effort: a half-set line must not stay)
            keyed_ = false;
            down_ = false;
            error_ = err.empty() ? std::string("cannot key") : err;
            return false;
        }
        keyed_ = true;
        down_ = false;
        error_.clear();
        deadline_ = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                              std::chrono::duration<double>(maxKeySeconds_));
        if (!thread_.joinable()) thread_ = std::thread(&Ptt::watchdog, this);
    } else {
        if (!setLine(false, err)) {
            error_ = err.empty() ? std::string("cannot unkey") : err;
            if (keyed_) {  // the watchdog retries from now on, every second
                down_ = true;
                deadline_ = now + std::chrono::seconds(1);
                lock.unlock();
                wake_.notify_all();
            }
            return false;
        }
        keyed_ = false;
        down_ = false;
        error_.clear();
    }
    lock.unlock();
    wake_.notify_all();
    return true;
}

void Ptt::watchdog() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!quit_) {
        if (!keyed_) {
            wake_.wait(lock);
            continue;
        }
        if (std::chrono::steady_clock::now() < deadline_) {
            wake_.wait_until(lock, deadline_);
            continue;  // (re-check: the deadline or the state may have changed)
        }
        const bool firstTry = !down_;
        if (firstTry) ++trips_;
        down_ = true;
        std::string err;
        if (setLine(false, err)) {
            keyed_ = false;
            down_ = false;
        } else {
            error_ = err.empty() ? std::string("watchdog cannot unkey") : err;
            deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        }
        if (firstTry && handler_) {
            std::function<void()> h = handler_;
            lock.unlock();
            h();
            lock.lock();
        }
    }
}

bool Ptt::keyed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return keyed_;
}

void Ptt::setMaxKeySeconds(double seconds) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (seconds > 0) maxKeySeconds_ = seconds;
}

double Ptt::maxKeySeconds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return maxKeySeconds_;
}

unsigned Ptt::watchdogTrips() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return trips_;
}

void Ptt::setWatchdogHandler(const std::function<void()>& handler) {
    std::lock_guard<std::mutex> lock(mutex_);
    handler_ = handler;
}

std::string Ptt::lastError() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return error_;
}

// ---------------------------------------------------------------- NullPtt

NullPtt::NullPtt(double maxKeySeconds) : Ptt(maxKeySeconds) {}
NullPtt::~NullPtt() { shutdown(); }
std::string NullPtt::name() const { return "none"; }
bool NullPtt::setLine(bool, std::string&) { return true; }

// ---------------------------------------------------------------- serial port

namespace {

bool baudConstant(int baud, speed_t& out) {
    switch (baud) {
        case 1200: out = B1200; return true;
        case 2400: out = B2400; return true;
        case 4800: out = B4800; return true;
        case 9600: out = B9600; return true;
        case 19200: out = B19200; return true;
        case 38400: out = B38400; return true;
        case 57600: out = B57600; return true;
        case 115200: out = B115200; return true;
        default: return false;
    }
}

// Opens a serial port raw (8 data bits, no parity, no flow control),
// non-blocking.  -1 + error on failure.
int openPort(const std::string& port, const SerialSettings& s, std::string& error) {
    speed_t speed = B9600;
    if (!baudConstant(s.baud, speed)) {
        error = "unsupported baud rate " + std::to_string(s.baud) + " (1200..115200)";
        return -1;
    }
    if (s.stopBits != 1 && s.stopBits != 2) {
        error = "stop bits must be 1 or 2";
        return -1;
    }
    int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        error = port + ": " + std::strerror(errno);
        return -1;
    }
    termios t;
    if (!isatty(fd) || tcgetattr(fd, &t) != 0) {
        error = port + ": not a serial port";
        ::close(fd);
        return -1;
    }
    cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD | HUPCL;  // (HUPCL: the lines drop when closed)
    t.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | CSTOPB | PARENB | CSIZE);
    t.c_cflag |= CS8;
    if (s.stopBits == 2) t.c_cflag |= CSTOPB;
    t.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY);
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    cfsetispeed(&t, speed);
    cfsetospeed(&t, speed);
    if (tcsetattr(fd, TCSANOW, &t) != 0) {
        error = port + ": cannot set up the line: " + std::strerror(errno);
        ::close(fd);
        return -1;
    }
    return fd;  // (left non-blocking: writes wait with a time limit, see writeAll)
}

bool modemBits(int fd, int bits, bool set, std::string& error) {
    if (ioctl(fd, set ? TIOCMBIS : TIOCMBIC, &bits) != 0) {
        error = std::string(set ? "cannot raise " : "cannot drop ") + ((bits & TIOCM_RTS) ? "RTS" : "") +
                ((bits & TIOCM_RTS) && (bits & TIOCM_DTR) ? "/" : "") + ((bits & TIOCM_DTR) ? "DTR" : "") + ": " +
                std::strerror(errno);
        return false;
    }
    return true;
}

// Writes the command, waiting at most ~0.5 s for room (a stalled USB bridge
// or a reader that never reads must not hang key(), which holds the Ptt's
// lock), then waits up to ~0.2 s for it to leave the output queue (so the
// radio has it before the audio starts).
bool writeAll(int fd, const std::vector<unsigned char>& bytes, std::string& error) {
    std::size_t done = 0;
    int waits = 0;
    while (done < bytes.size()) {
        ssize_t w = ::write(fd, &bytes[done], bytes.size() - done);
        if (w > 0) {
            done += static_cast<std::size_t>(w);
        } else if (w < 0 && errno == EINTR) {
            continue;
        } else if (w < 0 && errno == EAGAIN && ++waits <= 5) {
            pollfd p;
            p.fd = fd;
            p.events = POLLOUT;
            p.revents = 0;
            ::poll(&p, 1, 100);
        } else {
            error = std::string("CAT write failed: ") + (w < 0 ? std::strerror(errno) : "nothing written");
            return false;
        }
    }
    for (int i = 0; i < 100; ++i) {  // (not tcdrain: it can block for ever)
        int queued = 0;
        if (ioctl(fd, TIOCOUTQ, &queued) != 0 || queued <= 0) break;
        usleep(2000);
    }
    return true;
}

}  // namespace

// ---------------------------------------------------------------- SerialPtt

SerialPtt::SerialPtt(int fd, const std::string& port, int lines, bool invert, double maxKeySeconds)
    : Ptt(maxKeySeconds), fd_(fd), port_(port), lines_(lines), invert_(invert) {}

SerialPtt::~SerialPtt() {
    shutdown();
    if (fd_ >= 0) ::close(fd_);
}

std::unique_ptr<SerialPtt> SerialPtt::open(const std::string& port, int lines, std::string& error, bool invert,
                                           double maxKeySeconds) {
    if (lines < kRts || lines > kRtsAndDtr) {
        error = "lines must be RTS, DTR or both";
        return std::unique_ptr<SerialPtt>();
    }
    int fd = openPort(port, SerialSettings(), error);
    if (fd < 0) return std::unique_ptr<SerialPtt>();
    int bits = ((lines & kRts) ? TIOCM_RTS : 0) | ((lines & kDtr) ? TIOCM_DTR : 0);
    // Receive state first: both lines inactive.
    if (!modemBits(fd, bits, invert, error)) {
        error = port + ": " + error + " (the port has no modem-control lines?)";
        ::close(fd);
        return std::unique_ptr<SerialPtt>();
    }
    return std::unique_ptr<SerialPtt>(new SerialPtt(fd, port, lines, invert, maxKeySeconds));
}

std::string SerialPtt::name() const {
    const char* l = lines_ == kRts ? "RTS" : lines_ == kDtr ? "DTR" : "RTS+DTR";
    return std::string(l) + (invert_ ? " (inverted) " : " ") + port_;
}

bool SerialPtt::setLine(bool on, std::string& error) {
    int bits = ((lines_ & kRts) ? TIOCM_RTS : 0) | ((lines_ & kDtr) ? TIOCM_DTR : 0);
    return modemBits(fd_, bits, on != invert_, error);
}

// ---------------------------------------------------------------- CatPtt

CatPtt::CatPtt(int fd, const std::string& port, const Config& config, double maxKeySeconds)
    : Ptt(maxKeySeconds), fd_(fd), port_(port), config_(config) {}

CatPtt::~CatPtt() {
    shutdown();
    if (fd_ >= 0) ::close(fd_);
}

std::unique_ptr<CatPtt> CatPtt::open(const std::string& port, const Config& config, std::string& error,
                                     double maxKeySeconds) {
    if (config.protocol != kIcomCiv && config.protocol != kYaesu && config.protocol != kKenwood) {
        error = "unknown CAT protocol";
        return std::unique_ptr<CatPtt>();
    }
    int fd = openPort(port, config.serial, error);
    if (fd < 0) return std::unique_ptr<CatPtt>();
    if (config.dropRtsDtr) {
        // Some interfaces key on RTS or DTR: keep them low.  (A port with no
        // modem lines - a pseudo-terminal, some USB bridges - is fine for CAT.)
        std::string ignored;
        modemBits(fd, TIOCM_RTS | TIOCM_DTR, false, ignored);
    }
    tcflush(fd, TCIOFLUSH);
    return std::unique_ptr<CatPtt>(new CatPtt(fd, port, config, maxKeySeconds));
}

std::vector<unsigned char> CatPtt::command(const Config& c, bool on) {
    std::vector<unsigned char> b;
    switch (c.protocol) {
        case kIcomCiv: {
            const unsigned char m[] = {0xFE, 0xFE, c.civAddress, c.civController, 0x1C, 0x00,
                                       static_cast<unsigned char>(on ? 0x01 : 0x00), 0xFD};
            b.assign(m, m + sizeof m);
            break;
        }
        case kYaesu: {
            const char* s = on ? "TX1;" : "TX0;";
            b.assign(s, s + 4);
            break;
        }
        case kKenwood: {
            const char* s = on ? "TX;" : "RX;";
            b.assign(s, s + 3);
            break;
        }
    }
    return b;
}

std::string CatPtt::name() const {
    char text[48];
    switch (config_.protocol) {
        case kIcomCiv: std::snprintf(text, sizeof text, "Icom CI-V 0x%02X", config_.civAddress); break;
        case kYaesu: std::snprintf(text, sizeof text, "Yaesu CAT"); break;
        default: std::snprintf(text, sizeof text, "Kenwood CAT"); break;
    }
    return std::string(text) + " " + port_ + " " + std::to_string(config_.serial.baud);
}

bool CatPtt::setLine(bool on, std::string& error) {
    tcflush(fd_, TCIFLUSH);  // (replies and the CI-V echo: not read)
    return writeAll(fd_, command(config_, on), error);
}

// ---------------------------------------------------------------- serialPorts

std::vector<std::string> serialPorts() {
    std::vector<std::string> out;
    DIR* d = opendir("/dev");
    if (!d) return out;
    while (dirent* e = readdir(d)) {
        const std::string n = e->d_name;
#ifdef __APPLE__
        if (n.compare(0, 3, "cu.") == 0) out.push_back("/dev/" + n);
#else
        if (n.compare(0, 6, "ttyUSB") == 0 || n.compare(0, 6, "ttyACM") == 0) {
            out.push_back("/dev/" + n);
        } else if (n.compare(0, 4, "ttyS") == 0 || n.compare(0, 6, "ttyAMA") == 0) {
            // Only ports with a UART behind them (serial core "type" != 0).
            std::FILE* f = std::fopen(("/sys/class/tty/" + n + "/type").c_str(), "r");
            int type = n.compare(0, 6, "ttyAMA") == 0 ? 1 : 0;
            if (f) {
                if (std::fscanf(f, "%d", &type) != 1) type = 0;
                std::fclose(f);
            }
            if (type != 0) out.push_back("/dev/" + n);
        }
#endif
    }
    closedir(d);
    std::sort(out.begin(), out.end());
    return out;
}

}  // namespace radio

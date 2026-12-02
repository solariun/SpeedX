// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Kiss.cpp
//  Layer:  Link (SpeedX as a KISS TNC)
//
//  What this file does
//  -------------------
//  Kiss.h: KISS framing, AX.25 address reading, and the TNC's sockets
//  (POSIX: non-blocking TCP, posix_openpt, poll).
// ============================================================================
#include "Kiss.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>

namespace sxlink {

namespace kiss {

std::vector<std::uint8_t> encode(int port, int command, const std::vector<std::uint8_t>& data) {
    std::vector<std::uint8_t> o;
    o.reserve(data.size() + 8);
    o.push_back(FEND);
    o.push_back(static_cast<std::uint8_t>(((port & 15) << 4) | (command & 15)));
    for (std::size_t i = 0; i < data.size(); ++i) {
        if (data[i] == FEND) o.push_back(FESC), o.push_back(TFEND);
        else if (data[i] == FESC) o.push_back(FESC), o.push_back(TFESC);
        else o.push_back(data[i]);
    }
    o.push_back(FEND);
    return o;
}

std::vector<Frame> Decoder::feed(const std::uint8_t* p, std::size_t n) {
    std::vector<Frame> out;
    for (std::size_t i = 0; i < n; ++i) {
        const std::uint8_t b = p[i];
        if (b == FEND) {
            if (in_ && !buf_.empty()) {
                Frame f;
                f.port = buf_[0] >> 4;
                f.command = buf_[0] & 15;
                f.data.assign(buf_.begin() + 1, buf_.end());
                out.push_back(f);
            }
            buf_.clear();
            in_ = true;
            esc_ = false;
            continue;
        }
        if (!in_) continue;
        if (esc_) {
            buf_.push_back(b == TFEND ? FEND : b == TFESC ? FESC : b);
            esc_ = false;
        } else if (b == FESC) {
            esc_ = true;
        } else {
            buf_.push_back(b);
        }
        if (buf_.size() > 70000) buf_.clear(), in_ = false;  // (garbage)
    }
    return out;
}

}  // namespace kiss

namespace {

bool address(const std::vector<std::uint8_t>& f, std::size_t at, std::string& callsign, int& ssid) {
    if (f.size() < at + 7) return false;
    callsign.clear();
    for (int i = 0; i < 6; ++i) {
        const char c = static_cast<char>(f[at + static_cast<std::size_t>(i)] >> 1);
        if (c != ' ') callsign += c;
    }
    ssid = (f[at + 6] >> 1) & 15;
    return !callsign.empty();
}

}  // namespace

bool ax25Destination(const std::vector<std::uint8_t>& f, std::string& callsign, int& ssid) { return address(f, 0, callsign, ssid); }
bool ax25Source(const std::vector<std::uint8_t>& f, std::string& callsign, int& ssid) { return address(f, 7, callsign, ssid); }

bool ax25IsUi(const std::vector<std::uint8_t>& f) {
    // the address field ends at the first byte with bit 0 set (in its 7th byte), then the control byte
    std::size_t at = 0;
    while (at + 7 <= f.size()) {
        const bool last = (f[at + 6] & 1) != 0;
        at += 7;
        if (last) break;
    }
    return at < f.size() && (f[at] & 0xEF) == 0x03;
}

KissTnc::KissTnc(Engine& e) : engine_(e), listenFd_(-1), tcpPort_(0), ptySlave_(-1), framesIn_(0), framesOut_(0), refused_(0) {
    engine_.setDeliver([this](unsigned from, const std::vector<std::uint8_t>& d, bool b) {
        toClients(d);
        if (tap_) tap_(from, d, b);
    });
}

KissTnc::~KissTnc() {
    close();
    engine_.setDeliver(Engine::Deliver());
}

void KissTnc::close() {
    for (std::size_t i = 0; i < clients_.size(); ++i) ::close(clients_[i].fd);
    clients_.clear();
    if (listenFd_ >= 0) ::close(listenFd_);
    listenFd_ = -1;
    if (ptySlave_ >= 0) ::close(ptySlave_);
    ptySlave_ = -1;
}

std::size_t KissTnc::clients() const {
    std::size_t n = 0;
    for (std::size_t i = 0; i < clients_.size(); ++i) n += !clients_[i].pty;
    return n;
}

bool KissTnc::listenTcp(int port, std::string& error, const std::string& bindAddress) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        error = std::string("socket: ") + std::strerror(errno);
        return false;
    }
    int one = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in a;
    std::memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<std::uint16_t>(port));
    if (::inet_pton(AF_INET, bindAddress.c_str(), &a.sin_addr) != 1) {
        ::close(fd);
        error = "not an IPv4 address: " + bindAddress;
        return false;
    }
    if (::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) < 0 || ::listen(fd, 8) < 0) {
        error = "TCP port " + std::to_string(port) + ": " + std::strerror(errno);
        ::close(fd);
        return false;
    }
    socklen_t len = sizeof a;
    ::getsockname(fd, reinterpret_cast<sockaddr*>(&a), &len);
    tcpPort_ = ntohs(a.sin_port);
    ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) | O_NONBLOCK);
    listenFd_ = fd;
    return true;
}

bool KissTnc::openPty(std::string& slavePath, std::string& error) {
    const int m = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (m < 0 || ::grantpt(m) < 0 || ::unlockpt(m) < 0) {
        error = std::string("pseudo-terminal: ") + std::strerror(errno);
        if (m >= 0) ::close(m);
        return false;
    }
    const char* name = ::ptsname(m);
    if (!name) {
        ::close(m);
        error = "pseudo-terminal: no slave name";
        return false;
    }
    slavePath = name;
    // keep the slave open ourselves (raw), so the master never sees a hang-up while no program has it
    ptySlave_ = ::open(name, O_RDWR | O_NOCTTY);
    if (ptySlave_ >= 0) {
        termios t;
        if (::tcgetattr(ptySlave_, &t) == 0) {
            ::cfmakeraw(&t);
            ::tcsetattr(ptySlave_, TCSANOW, &t);
        }
    }
    ::fcntl(m, F_SETFL, ::fcntl(m, F_GETFL) | O_NONBLOCK);
    Client c;
    c.fd = m;
    c.pty = true;
    clients_.push_back(c);
    return true;
}

void KissTnc::onFrame(const kiss::Frame& f) {
    if (f.port != 0) return;
    switch (f.command) {
        case kiss::kData: {
            ++framesIn_;
            std::string call, err;
            int ssid = 0;
            bool ok;
            if (ax25IsUi(f.data) || !ax25Destination(f.data, call, ssid)) ok = engine_.broadcast(f.data, err);
            else ok = engine_.send(call, f.data, err);
            if (!ok) ++refused_;
            break;
        }
        case kiss::kPersistence:
            if (!f.data.empty()) engine_.setChannelAccess(f.data[0], engine_.config().slotTime);
            break;
        case kiss::kSlotTime:
            if (!f.data.empty()) engine_.setChannelAccess(engine_.config().persistence, f.data[0] / 100.0);
            break;
        default:
            break;
    }
}

void KissTnc::toClients(const std::vector<std::uint8_t>& ax25) {
    const std::vector<std::uint8_t> k = kiss::encode(0, kiss::kData, ax25);
    for (std::size_t i = 0; i < clients_.size(); ++i) clients_[i].out.insert(clients_[i].out.end(), k.begin(), k.end());
    ++framesOut_;
}

void KissTnc::flush(Client& c) {
    while (!c.out.empty()) {
        const ssize_t n = ::write(c.fd, &c.out[0], c.out.size());
        if (n <= 0) break;
        c.out.erase(c.out.begin(), c.out.begin() + n);
    }
    if (c.pty && c.out.size() > 1 << 20) c.out.clear();  // (nobody reading the terminal)
}

void KissTnc::poll(int timeoutMs) {
    std::vector<pollfd> fds;
    if (listenFd_ >= 0) {
        pollfd p = {listenFd_, POLLIN, 0};
        fds.push_back(p);
    }
    for (std::size_t i = 0; i < clients_.size(); ++i) {
        pollfd p = {clients_[i].fd, static_cast<short>(POLLIN | (clients_[i].out.empty() ? 0 : POLLOUT)), 0};
        fds.push_back(p);
    }
    if (fds.empty()) return;
    if (::poll(&fds[0], static_cast<nfds_t>(fds.size()), timeoutMs) <= 0) return;
    std::size_t at = 0;
    if (listenFd_ >= 0) {
        if (fds[0].revents & POLLIN) {
            while (true) {
                const int c = ::accept(listenFd_, 0, 0);
                if (c < 0) break;
                ::fcntl(c, F_SETFL, ::fcntl(c, F_GETFL) | O_NONBLOCK);
                int one = 1;
                ::setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
                Client cl;
                cl.fd = c;
                cl.pty = false;
                clients_.push_back(cl);
            }
        }
        at = 1;
    }
    std::vector<std::size_t> gone;
    for (std::size_t i = 0; i + at < fds.size() && i < clients_.size(); ++i) {
        const short ev = fds[i + at].revents;
        Client& c = clients_[i];
        if (ev & POLLIN) {
            std::uint8_t buf[4096];
            const ssize_t n = ::read(c.fd, buf, sizeof buf);
            if (n > 0) {
                const std::vector<kiss::Frame> fr = c.decoder.feed(buf, static_cast<std::size_t>(n));
                for (std::size_t k = 0; k < fr.size(); ++k) onFrame(fr[k]);
            } else if (n == 0 && !c.pty) {
                gone.push_back(i);
                continue;
            }
        }
        if ((ev & (POLLHUP | POLLERR)) && !c.pty) {
            gone.push_back(i);
            continue;
        }
    }
    for (std::size_t i = 0; i < clients_.size(); ++i) flush(clients_[i]);
    for (std::size_t k = gone.size(); k-- > 0;) {
        ::close(clients_[gone[k]].fd);
        clients_.erase(clients_.begin() + static_cast<long>(gone[k]));
    }
}

}  // namespace sxlink

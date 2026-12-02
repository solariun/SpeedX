// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/audio/AudioInputLinux.cpp
//  Layer:  Sound input (Linux)
//
//  What this file does
//  -------------------
//  audio::AudioInput on Linux, with no library at all (a fully static binary
//  still captures), the capture twin of AudioLinux.cpp:
//
//  1. ALSA kernel interface: opens /dev/snd/pcmC<card>D<dev>c and sets it up
//     with the ioctls alsa-lib uses: HW_PARAMS (S16_LE, the channels asked -
//     or the other of 1/2 if the device refuses, converted back -, the rate
//     asked, else 48000, else 44100), SW_PARAMS, PREPARE, START, then
//     READI_FRAMES from a thread (non-blocking + poll, so stop() never waits
//     on a stalled device).  An overrun (-EPIPE: the device filled up)
//     is counted and the stream re-prepared.
//  2. When the device is busy (PipeWire / PulseAudio own it) or missing:
//     reads raw S16_LE from the first of pw-cat --record, parec, arecord
//     found in PATH (a child process; the binary stays static).
//  device: "" (auto: ALSA hw:0,0, then the pipe), "hw:C,D" (only that ALSA
//  device), "pipe:<command>" (only that command, through /bin/sh -c; it must
//  write raw S16_LE interleaved samples at the rate and channels asked to
//  its standard output), or a name as listed by audio::listDevices().
//
//  Also audio::listDevices() for Linux: every /dev/snd/pcmC*D*{p,c} node,
//  named from /proc/asound, channels from a HW_REFINE query when the device
//  is free (2 when it is busy).  hw:0,0's nodes are the defaults.
//
//  Contributing
//  ------------
//  The struct layouts come from <sound/asound.h> (the kernel's header);
//  never redefine them.  The child is started with fork + exec, never popen,
//  with the same rules as AudioLinux.cpp: automatic choices run an absolute
//  path from PATH with fixed arguments; only the user's pipe:CMD uses the
//  shell; the child gets /dev/null as stdin/stderr, the pipe as stdout and
//  no other descriptor; stop() closes the pipe, then waits a moment and
//  terminates the child.
// ============================================================================
#ifdef __linux__

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sound/asound.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <thread>
#include <vector>

#include "AudioInput.h"

namespace audio {

namespace {

const int kPeriodFrames = 1024;
const int kPeriods = 4;

// ---- hw_params helpers (masks and intervals, as alsa-lib fills them)
snd_mask* paramMask(snd_pcm_hw_params* p, int n) { return &p->masks[n - SNDRV_PCM_HW_PARAM_FIRST_MASK]; }
snd_interval* paramInterval(snd_pcm_hw_params* p, int n) {
    return &p->intervals[n - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];
}

void paramInit(snd_pcm_hw_params* p) {
    std::memset(p, 0, sizeof(*p));
    for (int n = SNDRV_PCM_HW_PARAM_FIRST_MASK; n <= SNDRV_PCM_HW_PARAM_LAST_MASK; ++n) {
        snd_mask* m = paramMask(p, n);
        m->bits[0] = ~0u;
        m->bits[1] = ~0u;
    }
    for (int n = SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; n <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL; ++n) {
        snd_interval* i = paramInterval(p, n);
        i->min = 0;
        i->max = ~0u;
    }
    p->rmask = ~0u;
    p->cmask = 0;
    p->info = ~0u;
}

void paramSetMask(snd_pcm_hw_params* p, int n, unsigned bit) {
    snd_mask* m = paramMask(p, n);
    std::memset(m->bits, 0, sizeof(m->bits));
    m->bits[bit >> 5] |= 1u << (bit & 31);
}

void paramSetInt(snd_pcm_hw_params* p, int n, unsigned value) {
    snd_interval* i = paramInterval(p, n);
    i->min = value;
    i->max = value;
    i->integer = 1;
}

void paramSetMin(snd_pcm_hw_params* p, int n, unsigned value) { paramInterval(p, n)->min = value; }
unsigned paramGetInt(snd_pcm_hw_params* p, int n) { return paramInterval(p, n)->max; }

// "C" or "C,D", each 0..31.
bool parseAlsa(const char* s, int& card, int& dev) {
    char* end = 0;
    errno = 0;
    long c = std::strtol(s, &end, 10);
    if (end == s || errno || c < 0 || c > 31) return false;
    long d = 0;
    if (*end == ',') {
        const char* t = end + 1;
        errno = 0;
        d = std::strtol(t, &end, 10);
        if (end == t || errno || d < 0 || d > 31) return false;
    }
    if (*end) return false;
    card = static_cast<int>(c);
    dev = static_cast<int>(d);
    return true;
}

// The first line of a /proc file starting with key, value trimmed.
std::string procValue(const std::string& path, const std::string& key) {
    std::FILE* f = std::fopen(path.c_str(), "re");
    if (!f) return std::string();
    char line[256];
    std::string r;
    while (std::fgets(line, sizeof line, f)) {
        std::string s(line);
        if (s.compare(0, key.size(), key) != 0) continue;
        s = s.substr(key.size());
        size_t a = s.find_first_not_of(" \t:"), b = s.find_last_not_of(" \t\r\n");
        if (a != std::string::npos && b != std::string::npos && b >= a) r = s.substr(a, b - a + 1);
        break;
    }
    std::fclose(f);
    return r;
}

// Highest channel count the node accepts (0 when it cannot be asked).
int queryChannels(const char* path) {
    int fd = ::open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) fd = ::open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return 0;
    snd_pcm_hw_params hw;
    paramInit(&hw);
    int n = 0;
    if (ioctl(fd, SNDRV_PCM_IOCTL_HW_REFINE, &hw) == 0) {
        unsigned c = paramGetInt(&hw, SNDRV_PCM_HW_PARAM_CHANNELS);
        n = c >= 1 && c <= 64 ? static_cast<int>(c) : 0;
    }
    ::close(fd);
    return n;
}

// The full path of program in PATH ("" if none); absolute directories only.
std::string inPath(const std::string& program) {
    const char* path = std::getenv("PATH");
    std::string p = path && *path ? path : "/usr/bin:/bin";
    size_t start = 0;
    while (start <= p.size()) {
        size_t end = p.find(':', start);
        std::string dir = p.substr(start, end == std::string::npos ? std::string::npos : end - start);
        if (!dir.empty() && dir[0] == '/') {
            std::string full = dir + "/" + program;
            if (access(full.c_str(), X_OK) == 0) return full;
        }
        if (end == std::string::npos) break;
        start = end + 1;
    }
    return std::string();
}

// Waits up to 1 s for the child to quit, then terminates it.
void reap(pid_t pid) {
    for (int i = 0; i < 50; ++i) {
        pid_t r = ::waitpid(pid, 0, WNOHANG);
        if (r == pid || (r < 0 && errno != EINTR)) return;
        usleep(20000);
    }
    ::kill(pid, SIGTERM);
    for (int i = 0; i < 25; ++i) {
        if (::waitpid(pid, 0, WNOHANG) == pid) return;
        usleep(20000);
    }
    ::kill(pid, SIGKILL);
    ::waitpid(pid, 0, 0);
}

class LinuxInput : public AudioInput {
public:
    LinuxInput(const std::string& device, double ringSeconds)
        : device_(device), fd_(-1), pipeFd_(-1), child_(-1), rate_(48000), channels_(1), devChannels_(1),
          periodFrames_(kPeriodFrames), running_(false) {
        ringSeconds_ = ringSeconds;
    }
    ~LinuxInput() { stop(); }

    bool start(int rate, int channels, std::string& error, const Callback& callback) {
        stop();
        if (channels < 1 || channels > 8) {
            error = "channels must be 1..8";
            return false;
        }
        if (rate <= 0) rate = 48000;
        channels_ = channels;
        std::string dev = device_;
        // A name from listDevices(): turn it into its hw:C,D id.
        if (!dev.empty() && dev.compare(0, 3, "hw:") != 0 && dev.compare(0, 5, "pipe:") != 0) {
            DeviceInfo info;
            if (!findDevice(dev, true, info, error)) return false;
            dev = info.id;
        }
        std::string alsaError, pipeError;
        bool tryAlsa = dev.empty() || dev.compare(0, 3, "hw:") == 0;
        bool tryPipe = dev.empty() || dev.compare(0, 5, "pipe:") == 0;
        bool ok = false;
        if (tryAlsa) {
            int card = 0, d = 0;
            if (!dev.empty() && !parseAlsa(dev.c_str() + 3, card, d)) {
                error = "bad ALSA device \"" + dev + "\" (use hw:CARD,DEVICE, e.g. hw:1,0)";
                return false;
            }
            ok = openAlsa(card, d, rate, alsaError);
        }
        if (!ok && tryPipe) ok = openPipe(dev.empty() ? std::string() : dev.substr(5), rate, pipeError);
        if (!ok) {
            error = tryAlsa ? alsaError : std::string();
            if (!pipeError.empty()) error += (error.empty() ? "" : "; ") + pipeError;
            return false;
        }
        prepare(rate_, channels_, callback);
        running_ = true;
        thread_ = std::thread(&LinuxInput::loop, this);
        return true;
    }

    void stop() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
        if (fd_ >= 0) {
            ioctl(fd_, SNDRV_PCM_IOCTL_DROP);
            ::close(fd_);
            fd_ = -1;
        }
        if (pipeFd_ >= 0) {
            ::close(pipeFd_);  // the recorder gets EPIPE / SIGPIPE and quits
            pipeFd_ = -1;
        }
        if (child_ > 0) {
            reap(child_);
            child_ = -1;
        }
    }

    bool running() const { return running_; }
    int rate() const { return rate_; }
    int channels() const { return channels_; }
    std::string name() const { return name_; }

private:
    bool openAlsa(int card, int dev, int rate, std::string& error) {
        char path[64];
        std::snprintf(path, sizeof(path), "/dev/snd/pcmC%dD%dc", card, dev);
        fd_ = ::open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) {
            error = std::string(path) + ": " + std::strerror(errno);
            return false;
        }
        const int rates[3] = {rate, 48000, 44100};
        const int chans[2] = {channels_, channels_ == 1 ? 2 : 1};
        bool ok = false;
        for (int c = 0; c < 2 && !ok; ++c) {
            for (int k = 0; k < 3 && !ok; ++k) {
                if (k > 0 && rates[k] == rates[0]) continue;
                snd_pcm_hw_params hw;
                paramInit(&hw);
                paramSetMask(&hw, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
                paramSetMask(&hw, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
                paramSetMask(&hw, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
                paramSetMin(&hw, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, kPeriodFrames / 4);
                paramSetInt(&hw, SNDRV_PCM_HW_PARAM_SAMPLE_BITS, 16);
                paramSetInt(&hw, SNDRV_PCM_HW_PARAM_FRAME_BITS, 16u * static_cast<unsigned>(chans[c]));
                paramSetInt(&hw, SNDRV_PCM_HW_PARAM_CHANNELS, static_cast<unsigned>(chans[c]));
                paramSetMin(&hw, SNDRV_PCM_HW_PARAM_PERIODS, 2);
                paramSetInt(&hw, SNDRV_PCM_HW_PARAM_RATE, static_cast<unsigned>(rates[k]));
                if (ioctl(fd_, SNDRV_PCM_IOCTL_HW_PARAMS, &hw) == 0) {
                    ok = true;
                    rate_ = rates[k];
                    devChannels_ = chans[c];
                    unsigned pf = paramGetInt(&hw, SNDRV_PCM_HW_PARAM_PERIOD_SIZE);
                    unsigned pn = paramGetInt(&hw, SNDRV_PCM_HW_PARAM_PERIODS);
                    periodFrames_ = pf >= 64 && pf <= 65536 ? static_cast<int>(pf) : kPeriodFrames;
                    periods_ = pn >= 2 && pn <= 1024 ? static_cast<int>(pn) : kPeriods;
                }
            }
        }
        if (!ok) {
            error = std::string(path) + ": no usable format (S16_LE, 1 or 2 channels, 48/44.1 kHz): " + std::strerror(errno);
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        snd_pcm_sw_params sw;
        std::memset(&sw, 0, sizeof(sw));
        snd_pcm_uframes_t buffer = static_cast<snd_pcm_uframes_t>(periodFrames_) * static_cast<snd_pcm_uframes_t>(periods_);
        sw.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
        sw.period_step = 1;
        sw.avail_min = static_cast<snd_pcm_uframes_t>(periodFrames_);
        sw.start_threshold = 1;
        sw.stop_threshold = buffer;  // full: overrun (-EPIPE)
        sw.xfer_align = 1;
        snd_pcm_uframes_t boundary = buffer;
        const snd_pcm_uframes_t limit = static_cast<snd_pcm_uframes_t>(std::numeric_limits<long>::max()) - buffer;
        while (boundary * 2 <= limit) boundary *= 2;
        sw.boundary = boundary;
        if (ioctl(fd_, SNDRV_PCM_IOCTL_SW_PARAMS, &sw) != 0 || ioctl(fd_, SNDRV_PCM_IOCTL_PREPARE) != 0 ||
            ioctl(fd_, SNDRV_PCM_IOCTL_START) != 0) {
            error = std::string(path) + ": setup failed: " + std::strerror(errno);
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        std::string label = procValue("/proc/asound/card" + std::to_string(card) + "/id", "");
        char text[160];
        std::snprintf(text, sizeof(text), "ALSA hw:%d,%d%s%s %d Hz", card, dev, label.empty() ? "" : " ", label.c_str(), rate_);
        name_ = text;
        return true;
    }

    // Starts argv[0] (an absolute path) with a pipe as its stdout; the read
    // end in pipeFd_ (non-blocking, close-on-exec).  After fork, only
    // async-signal-safe calls.
    bool spawn(const std::vector<std::string>& args, std::string& error) {
        std::vector<char*> argv;
        for (size_t i = 0; i < args.size(); ++i) argv.push_back(const_cast<char*>(args[i].c_str()));
        argv.push_back(0);
        int fds[2];
        if (::pipe(fds) != 0) {
            error = std::string("cannot make a pipe: ") + std::strerror(errno);
            return false;
        }
        int devNull = ::open("/dev/null", O_RDWR | O_CLOEXEC);
        struct rlimit rl;
        int maxFd = getrlimit(RLIMIT_NOFILE, &rl) == 0 && rl.rlim_cur != RLIM_INFINITY && rl.rlim_cur < 1048576
                        ? static_cast<int>(rl.rlim_cur)
                        : 1048576;
        pid_t pid = ::fork();
        if (pid < 0) {
            error = std::string("cannot start a recorder: ") + std::strerror(errno);
            ::close(fds[0]);
            ::close(fds[1]);
            if (devNull >= 0) ::close(devNull);
            return false;
        }
        if (pid == 0) {
            ::dup2(fds[1], 1);
            if (devNull >= 0) {
                ::dup2(devNull, 0);
                ::dup2(devNull, 2);
            }
            for (int fd = 3; fd < maxFd; ++fd) ::close(fd);
            struct sigaction sa;
            std::memset(&sa, 0, sizeof sa);
            sa.sa_handler = SIG_DFL;
            ::sigaction(SIGPIPE, &sa, 0);
            ::execv(argv[0], &argv[0]);
            ::_exit(127);
        }
        ::close(fds[1]);
        if (devNull >= 0) ::close(devNull);
        ::fcntl(fds[0], F_SETFD, FD_CLOEXEC);
        ::fcntl(fds[0], F_SETFL, ::fcntl(fds[0], F_GETFL, 0) | O_NONBLOCK);
        pipeFd_ = fds[0];
        child_ = pid;
        return true;
    }

    bool openPipe(const std::string& command, int rate, std::string& error) {
        const std::string r = std::to_string(rate), c = std::to_string(channels_);
        std::vector<std::string> args;
        std::string prog;
        if (!command.empty()) {
            args.push_back("/bin/sh");
            args.push_back("-c");
            args.push_back(command);
        } else if (!(prog = inPath("pw-cat")).empty()) {
            const char* a[] = {"--record", "--format", "s16", "--rate", r.c_str(), "--channels", c.c_str(), "-"};
            args.push_back(prog);
            for (size_t i = 0; i < sizeof a / sizeof a[0]; ++i) args.push_back(a[i]);
        } else if (!(prog = inPath("parec")).empty()) {
            args.push_back(prog);
            args.push_back("--format=s16le");
            args.push_back("--rate=" + r);
            args.push_back("--channels=" + c);
            args.push_back("--latency-msec=40");
        } else if (!(prog = inPath("arecord")).empty()) {
            const char* a[] = {"-q", "-t", "raw", "-f", "S16_LE", "-c", c.c_str(), "-r", r.c_str(), "-"};
            args.push_back(prog);
            for (size_t i = 0; i < sizeof a / sizeof a[0]; ++i) args.push_back(a[i]);
        } else {
            error = "no capture device free and none of pw-cat, parec, arecord found (use pipe:<cmd>)";
            return false;
        }
        if (!spawn(args, error)) return false;
        rate_ = rate;
        devChannels_ = channels_;
        periodFrames_ = kPeriodFrames;
        std::string shown = command.empty() ? args[0].substr(args[0].rfind('/') + 1) : command.substr(0, command.find(' '));
        name_ = "pipe: " + shown;
        return true;
    }

    // S16 device frames -> float frames of channels_ (left kept when the
    // device has more channels than asked, copied when it has fewer).
    void convert(const short* in, size_t frames, std::vector<float>& out) {
        out.resize(frames * static_cast<size_t>(channels_));
        const size_t dc = static_cast<size_t>(devChannels_), oc = static_cast<size_t>(channels_);
        for (size_t i = 0; i < frames; ++i)
            for (size_t c = 0; c < oc; ++c) out[i * oc + c] = in[i * dc + std::min(c, dc - 1)] * (1.0f / 32768.0f);
    }

    void loop() {
        const size_t frameBytes = 2u * static_cast<size_t>(devChannels_);
        std::vector<short> s(static_cast<size_t>(periodFrames_) * static_cast<size_t>(devChannels_));
        std::vector<float> f;
        size_t partial = 0;  // (pipe: bytes of an incomplete frame kept at the front of s)
        while (running_) {
            pollfd pf;
            pf.fd = fd_ >= 0 ? fd_ : pipeFd_;
            pf.events = POLLIN;
            pf.revents = 0;
            int pr = ::poll(&pf, 1, 100);
            if (pr < 0 && errno != EINTR) {
                usleep(20000);
                continue;
            }
            if (fd_ >= 0) {
                snd_xferi x;
                x.result = 0;
                x.buf = &s[0];
                x.frames = static_cast<snd_pcm_uframes_t>(periodFrames_);
                if (ioctl(fd_, SNDRV_PCM_IOCTL_READI_FRAMES, &x) == 0) {
                    if (x.result > 0) {
                        convert(&s[0], static_cast<size_t>(x.result), f);
                        deliver(&f[0], static_cast<size_t>(x.result));
                    }
                } else if (errno == EPIPE) {  // overrun: the device filled up
                    countDeviceOverrun();
                    ioctl(fd_, SNDRV_PCM_IOCTL_PREPARE);
                    ioctl(fd_, SNDRV_PCM_IOCTL_START);
                } else if (errno == ESTRPIPE) {  // suspended
                    ioctl(fd_, SNDRV_PCM_IOCTL_PREPARE);
                    ioctl(fd_, SNDRV_PCM_IOCTL_START);
                    usleep(20000);
                } else if (errno != EAGAIN && errno != EINTR) {
                    usleep(20000);
                }
            } else if (pipeFd_ >= 0) {
                if (pr <= 0) continue;
                char* base = reinterpret_cast<char*>(&s[0]);
                ssize_t n = ::read(pipeFd_, base + partial, s.size() * sizeof(short) - partial);
                if (n > 0) {
                    size_t have = partial + static_cast<size_t>(n), frames = have / frameBytes;
                    if (frames) {
                        convert(&s[0], frames, f);
                        deliver(&f[0], frames);
                    }
                    partial = have - frames * frameBytes;
                    if (partial) std::memmove(base, base + frames * frameBytes, partial);
                } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
                    usleep(20000);  // the recorder quit: nothing more comes
                }
            }
        }
    }

    std::string device_, name_;
    int fd_;
    int pipeFd_;   // the recorder's stdout (pipe fallback)
    pid_t child_;  // the recorder
    int rate_, channels_, devChannels_, periodFrames_;
    int periods_ = kPeriods;
    std::atomic<bool> running_;
    std::thread thread_;
};

}  // namespace

std::vector<DeviceInfo> listDevices() {
    std::map<std::pair<int, int>, DeviceInfo> found;
    DIR* d = opendir("/dev/snd");
    if (!d) return std::vector<DeviceInfo>();
    while (dirent* e = readdir(d)) {
        int card = 0, dev = 0;
        char dir = 0;
        if (std::sscanf(e->d_name, "pcmC%dD%d%c", &card, &dev, &dir) != 3 || (dir != 'p' && dir != 'c')) continue;
        if (card < 0 || card > 255 || dev < 0 || dev > 255) continue;
        DeviceInfo& info = found[std::make_pair(card, dev)];
        if (info.id.empty()) {
            info.id = "hw:" + std::to_string(card) + "," + std::to_string(dev);
            const std::string base = "/proc/asound/card" + std::to_string(card);
            std::string cardName = procValue(base + "/id", "");
            std::string pcm = procValue(base + "/pcm" + std::to_string(dev) + dir + "/info", "name");
            info.name = cardName.empty() ? info.id : cardName;
            if (!pcm.empty()) info.name += ": " + pcm;
        }
        const std::string path = std::string("/dev/snd/") + e->d_name;
        int ch = queryChannels(path.c_str());
        (dir == 'c' ? info.inputChannels : info.outputChannels) = ch > 0 ? ch : 2;
    }
    closedir(d);
    std::vector<DeviceInfo> out;
    bool haveIn = false, haveOut = false;
    for (std::map<std::pair<int, int>, DeviceInfo>::iterator i = found.begin(); i != found.end(); ++i) {
        DeviceInfo info = i->second;
        // hw:0,0 is what create("") opens first: call the first ones default.
        if (info.inputChannels > 0 && !haveIn) info.defaultInput = haveIn = true;
        if (info.outputChannels > 0 && !haveOut) info.defaultOutput = haveOut = true;
        out.push_back(info);
    }
    return out;
}

std::unique_ptr<AudioInput> AudioInput::create(const std::string& device, double ringSeconds) {
    return std::unique_ptr<AudioInput>(new LinuxInput(device, ringSeconds));
}

}  // namespace audio

#endif

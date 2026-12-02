// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_hackrf_tx.cpp
//  Layer:  Tests (HackRF transmit, radio::HackRfLink DSP)
//
//  What this file does
//  -------------------
//  Hardware-free, self-checking tests of the transmit side:
//    * ssbFromAudio -> audioFromSsb with a 1500 Hz tone and a two-tone
//      signal: the wanted (upper) sideband kept, the other >= 40 dB down,
//      the waveform back unchanged;
//    * Upconverter: a baseband tone lands at offset + f in an FFT of the
//      int8 stream, the interpolation images and the mirror stay low;
//      int8 peak level and saturation (never wrapping);
//    * Downconverter and the whole chain audio -> int8 -> audio;
//    * hackrf::HackRf on a fake usb::Device (no hardware): TX refused until
//      setTxAllowed(true), TX gain 0 / amplifier off by default, the
//      watchdog, the end of data, the RX <-> TX switching sequence, and
//      radio::HackRfLink transmitting a burst that the fake captures.
//  If a real HackRF is plugged in, it is opened and its board id, firmware
//  and serial printed - and nothing else: this test never transmits.
//  Prints PASS/FAIL per check, "N checks, M failed", nonzero on failure.
// ============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hackrf/HackRf.h"
#include "radio/HackRfAirLink.h"
#include "radio/HackRfRadio.h"
#include "speedx/Ofdm.h"
#include "usb/UsbDevice.h"

namespace {

const double kPi = 3.14159265358979323846;
int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

std::string fmt(const char* f, double a, double b = 0) {
    char buf[160];
    std::snprintf(buf, sizeof buf, f, a, b);
    return buf;
}

double db(double ratio) { return 10 * std::log10(ratio + 1e-300); }

// 4-term Blackman-Harris window (sidelobes ~ -92 dB).
double bh(std::size_t i, std::size_t n) {
    const double x = 2 * kPi * static_cast<double>(i) / static_cast<double>(n - 1);
    return 0.35875 - 0.48829 * std::cos(x) + 0.14128 * std::cos(2 * x) - 0.01168 * std::cos(3 * x);
}

// Windowed power of complex samples z[from, from+n) at frequency f.
double tonePower(const std::vector<radio::Cf>& z, std::size_t from, std::size_t n, double f, double rate) {
    std::complex<double> acc(0, 0);
    double wsum = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const double w = bh(i, n);
        const double ph = -2 * kPi * f * static_cast<double>(i) / rate;
        acc += w * std::complex<double>(z[from + i].real(), z[from + i].imag()) *
               std::complex<double>(std::cos(ph), std::sin(ph));
        wsum += w;
    }
    return std::norm(acc / wsum);
}

double audioTonePower(const std::vector<float>& a, std::size_t from, std::size_t n, double f, double rate) {
    std::vector<radio::Cf> z(a.size());
    for (std::size_t i = 0; i < a.size(); ++i) z[i] = radio::Cf(a[i], 0);
    return tonePower(z, from, n, f, rate) * 4;  // a cosine of amplitude A: |A/2|^2 at +f
}

// In-place radix-2 FFT.
void fft(std::vector<std::complex<double> >& a) {
    const std::size_t n = a.size();
    for (std::size_t i = 1, j = 0; i < n; ++i) {
        std::size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (std::size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2 * kPi / static_cast<double>(len);
        const std::complex<double> wl(std::cos(ang), std::sin(ang));
        for (std::size_t i = 0; i < n; i += len) {
            std::complex<double> w(1, 0);
            for (std::size_t k = 0; k < len / 2; ++k) {
                const std::complex<double> u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

// Power spectrum (window Blackman-Harris) of int8 I,Q starting at pair `from`.
std::vector<double> spectrum(const std::vector<std::int8_t>& iq, std::size_t from, std::size_t n) {
    std::vector<std::complex<double> > a(n);
    for (std::size_t i = 0; i < n; ++i)
        a[i] = bh(i, n) * std::complex<double>(iq[2 * (from + i)], iq[2 * (from + i) + 1]);
    fft(a);
    std::vector<double> p(n);
    for (std::size_t i = 0; i < n; ++i) p[i] = std::norm(a[i]);
    return p;
}

// Signed frequency of FFT bin k.
double binFreq(std::size_t k, std::size_t n, double rate) {
    const double kk = k < n / 2 ? static_cast<double>(k) : static_cast<double>(k) - static_cast<double>(n);
    return kk * rate / static_cast<double>(n);
}

// Strongest bin power within +-span bins of frequency f.
double peakNear(const std::vector<double>& p, double f, double rate, int span) {
    const long n = static_cast<long>(p.size());
    long c = static_cast<long>(std::floor(f / rate * n + 0.5));
    double best = 0;
    for (long k = c - span; k <= c + span; ++k) best = std::max(best, p[static_cast<std::size_t>(((k % n) + n) % n)]);
    return best;
}

std::vector<float> tones(const double* f, const double* amp, int count, std::size_t n, double rate) {
    std::vector<float> a(n, 0.0f);
    for (std::size_t i = 0; i < n; ++i)
        for (int t = 0; t < count; ++t)
            a[i] += static_cast<float>(amp[t] * std::cos(2 * kPi * f[t] * static_cast<double>(i) / rate));
    return a;
}

// ---------------------------------------------------------------------------
//  FakeDevice: a usb::Device that answers like a HackRF One and records.
// ---------------------------------------------------------------------------
class FakeDevice : public usb::Device {
public:
    struct Request {
        std::uint8_t type, request;
        std::uint16_t value, index;
        std::vector<std::uint8_t> data;
    };

    FakeDevice() : running_(false), active_(false), startedOut_(0), startedIn_(0), stops_(0) {}
    ~FakeDevice() { stopStream(); }

    int control(std::uint8_t requestType, std::uint8_t request, std::uint16_t value, std::uint16_t index,
                std::uint8_t* data, std::uint16_t length, unsigned) {
        std::lock_guard<std::mutex> lock(mutex_);
        Request r;
        r.type = requestType;
        r.request = request;
        r.value = value;
        r.index = index;
        if (!(requestType & 0x80) && data) r.data.assign(data, data + length);
        log_.push_back(r);
        events_.push_back("ctl " + std::to_string(request) + " " + std::to_string(value) + " " + std::to_string(index));
        if (requestType & 0x80) {
            switch (request) {
                case 14: data[0] = 2; return 1;  // board id: HackRF One
                case 15: {
                    const char* v = "fake-1.0";
                    std::size_t n = std::min<std::size_t>(std::strlen(v), length);
                    std::memcpy(data, v, n);
                    return static_cast<int>(n);
                }
                case 18:
                    for (int i = 0; i < 24 && i < length; ++i) data[i] = static_cast<std::uint8_t>(i);
                    return 24;
                case 19:
                case 20:
                case 21: data[0] = 1; return 1;
                default: return 0;
            }
        }
        return length;
    }
    int bulkRead(std::uint8_t, std::uint8_t*, std::size_t, unsigned) { return -1; }

    bool startStream(std::uint8_t, std::size_t size, int, usb::BulkCallback callback) {
        stopStream();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            events_.push_back("startIn");
            ++startedIn_;
        }
        running_ = true;
        active_ = true;
        thread_ = std::thread([this, size, callback]() {
            std::vector<std::uint8_t> buf(size, 0);
            while (running_.load()) {
                callback(&buf[0], buf.size());
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });
        return true;
    }

    bool startOutStream(std::uint8_t endpoint, std::size_t size, int, usb::BulkFillCallback fill) {
        stopStream();
        std::vector<std::uint8_t> first(size);
        std::size_t n = fill(&first[0], size);
        if (n == 0) return false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            events_.push_back("startOut " + std::to_string(endpoint));
            ++startedOut_;
            sent_.clear();
            sent_.insert(sent_.end(), first.begin(), first.begin() + static_cast<std::ptrdiff_t>(std::min(n, size)));
        }
        running_ = true;
        active_ = true;
        thread_ = std::thread([this, size, fill]() {
            std::vector<std::uint8_t> buf(size);
            while (running_.load()) {
                std::size_t k = fill(&buf[0], size);
                if (k == 0) break;  // drained
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (sent_.size() < (16u << 20)) sent_.insert(sent_.end(), buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(k));
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            active_ = false;
        });
        return true;
    }

    void stopStream() {
        running_ = false;
        if (thread_.joinable()) {
            thread_.join();
            std::lock_guard<std::mutex> lock(mutex_);
            events_.push_back("stop");
            ++stops_;
        }
        active_ = false;
    }
    bool streamActive() const { return active_.load(); }
    std::string lastError() const { return "fake error"; }

    // ---- inspection
    std::vector<Request> log() {
        std::lock_guard<std::mutex> lock(mutex_);
        return log_;
    }
    std::vector<std::string> events() {
        std::lock_guard<std::mutex> lock(mutex_);
        return events_;
    }
    void clearEvents() {
        std::lock_guard<std::mutex> lock(mutex_);
        events_.clear();
        log_.clear();
    }
    std::vector<std::uint8_t> sent() {
        std::lock_guard<std::mutex> lock(mutex_);
        return sent_;
    }
    int startedOut() {
        std::lock_guard<std::mutex> lock(mutex_);
        return startedOut_;
    }

private:
    std::mutex mutex_;
    std::vector<Request> log_;
    std::vector<std::string> events_;
    std::vector<std::uint8_t> sent_;
    std::thread thread_;
    std::atomic<bool> running_, active_;
    int startedOut_, startedIn_, stops_;
};

// Index of the first event equal to `e` at or after `from` (-1 if none).
int findEvent(const std::vector<std::string>& ev, const std::string& e, int from = 0) {
    for (std::size_t i = static_cast<std::size_t>(from); i < ev.size(); ++i)
        if (ev[i] == e) return static_cast<int>(i);
    return -1;
}

// The last value sent with vendor request `request` (-1 if never).
int lastValue(const std::vector<FakeDevice::Request>& log, int request, bool index = false) {
    int v = -1;
    for (std::size_t i = 0; i < log.size(); ++i)
        if (log[i].request == request) v = index ? log[i].index : log[i].value;
    return v;
}

bool waitUntil(const std::function<bool()>& cond, double seconds) {
    const std::chrono::steady_clock::time_point end =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<long>(seconds * 1000));
    while (std::chrono::steady_clock::now() < end) {
        if (cond()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return cond();
}

FakeDevice* openFake(hackrf::HackRf& rf) {
    FakeDevice* fake = new FakeDevice;
    usb::DeviceInfo info;
    info.vendorId = 0x1d50;
    info.productId = 0x6089;
    rf.open(std::unique_ptr<usb::Device>(fake), info);
    return fake;
}

// ---------------------------------------------------------------------------
//  Tests
// ---------------------------------------------------------------------------
const double kFs = 48000;

void testSsbTone() {
    std::printf("\n-- ssbFromAudio / audioFromSsb, 1500 Hz tone\n");
    const double f[] = {1500}, a[] = {0.5};
    const std::vector<float> audio = tones(f, a, 1, 48000, kFs);
    const std::vector<radio::Cf> bb = radio::ssbFromAudio(audio);
    check(bb.size() == audio.size(), "ssbFromAudio keeps the length");
    double magMin = 1e9, magMax = 0;
    for (std::size_t i = 8000; i < 40000; ++i) {
        magMin = std::min(magMin, static_cast<double>(std::abs(bb[i])));
        magMax = std::max(magMax, static_cast<double>(std::abs(bb[i])));
    }
    check(magMin > 0.495 && magMax < 0.505, "the tone is a constant-magnitude phasor of the audio amplitude",
          fmt("|z| %.4f..%.4f, want 0.5", magMin, magMax));
    const double up = tonePower(bb, 8000, 32768, 1500, kFs), lo = tonePower(bb, 8000, 32768, -1500, kFs);
    check(db(up / lo) >= 40, "opposite sideband (-1500 Hz) suppressed >= 40 dB", fmt("%.1f dB", db(up / lo)));
    check(std::fabs(db(up / 0.25)) < 0.1, "the wanted sideband at +1500 Hz keeps its level", fmt("%.3f dB", db(up / 0.25)));

    const std::vector<float> back = radio::audioFromSsb(bb);
    check(back.size() == audio.size(), "audioFromSsb keeps the length");
    double err = 0;
    for (std::size_t i = 8000; i < 40000; ++i) err = std::max(err, static_cast<double>(std::fabs(back[i] - audio[i])));
    check(err < 0.005, "round trip gives the tone back sample for sample (delay compensated)", fmt("max error %.5f", err));
    const double p = audioTonePower(back, 8000, 32768, 1500, kFs);
    check(std::fabs(db(p / 0.25)) < 0.1, "round trip level", fmt("%.3f dB", db(p / 0.25)));
}

void testSsbTwoTone() {
    std::printf("\n-- ssbFromAudio / audioFromSsb, two tones 700 + 2300 Hz\n");
    const double f[] = {700, 2300}, a[] = {0.3, 0.3};
    const std::vector<float> audio = tones(f, a, 2, 48000, kFs);
    const std::vector<radio::Cf> bb = radio::ssbFromAudio(audio);
    for (int t = 0; t < 2; ++t) {
        const double up = tonePower(bb, 8000, 32768, f[t], kFs), lo = tonePower(bb, 8000, 32768, -f[t], kFs);
        check(std::fabs(db(up / 0.09)) < 0.1, fmt("upper sideband tone at +%.0f Hz kept", f[t]), fmt("%.3f dB", db(up / 0.09)));
        check(db(up / lo) >= 40, fmt("its lower-sideband image at -%.0f Hz suppressed >= 40 dB", f[t]),
              fmt("%.1f dB", db(up / lo)));
    }
    const std::vector<float> back = radio::audioFromSsb(bb);
    double err = 0;
    for (std::size_t i = 8000; i < 40000; ++i) err = std::max(err, static_cast<double>(std::fabs(back[i] - audio[i])));
    check(err < 0.005, "two-tone round trip gives the waveform back", fmt("max error %.5f", err));
    for (int t = 0; t < 2; ++t) {
        const double p = audioTonePower(back, 8000, 32768, f[t], kFs);
        check(std::fabs(db(p / 0.09)) < 0.1, fmt("round trip tone %.0f Hz level", f[t]), fmt("%.3f dB", db(p / 0.09)));
    }

    // The demodulator's own rejection: an LSB tone gives (almost) no audio.
    std::vector<radio::Cf> usb(48000), lsb(48000);
    for (std::size_t i = 0; i < usb.size(); ++i) {
        const double ph = 2 * kPi * 1500 * static_cast<double>(i) / kFs;
        usb[i] = radio::Cf(static_cast<float>(0.5 * std::cos(ph)), static_cast<float>(0.5 * std::sin(ph)));
        lsb[i] = std::conj(usb[i]);
    }
    const std::vector<float> au = radio::audioFromSsb(usb), al = radio::audioFromSsb(lsb);
    double pu = 0, pl = 0;
    for (std::size_t i = 8000; i < 40000; ++i) {
        pu += au[i] * au[i];
        pl += al[i] * al[i];
    }
    check(db(pu / pl) >= 40, "audioFromSsb: an LSB (-1500 Hz) signal is >= 40 dB below the same USB one",
          fmt("%.1f dB", db(pu / pl)));
}

void testUpconverter() {
    std::printf("\n-- Upconverter: tone position in the int8 stream\n");
    const unsigned factor = 42;
    const double hw = kFs * factor, offset = 252000, f0 = 1000;
    radio::Upconverter up(kFs, factor, offset, 0.5f);
    std::vector<radio::Cf> bb(2000);
    for (std::size_t i = 0; i < bb.size(); ++i) {
        const double ph = 2 * kPi * f0 * static_cast<double>(i) / kFs;
        bb[i] = radio::Cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    std::vector<std::int8_t> iq;
    up.process(&bb[0], bb.size(), iq);
    check(iq.size() == bb.size() * factor * 2, "2 x factor bytes per baseband sample");
    const std::size_t n = 65536;
    const std::vector<double> p = spectrum(iq, 4096, n);
    std::size_t peak = 0;
    for (std::size_t k = 1; k < n; ++k)
        if (p[k] > p[peak]) peak = k;
    const double fpk = binFreq(peak, n, hw);
    check(std::fabs(fpk - (offset + f0)) <= 2 * hw / n, "the tone sits at offset + f (253 kHz)",
          fmt("peak at %.0f Hz, want %.0f", fpk, offset + f0));
    const double s = p[peak];
    // Worst other component (outside the main lobe), anywhere in the band.
    double worst = 0, worstF = 0;
    for (std::size_t k = 0; k < n; ++k) {
        const long d = static_cast<long>(k) - static_cast<long>(peak);
        if (d >= -8 && d <= 8) continue;
        if (p[k] > worst) {
            worst = p[k];
            worstF = binFreq(k, n, hw);
        }
    }
    check(db(s / worst) >= 45, "every other component >= 45 dB below the tone",
          fmt("worst %.1f dBc at %.0f Hz", -db(s / worst), worstF));
    double image = 0;
    for (int k = -5; k <= 5; ++k)
        if (k != 0) image = std::max(image, peakNear(p, offset + f0 + k * kFs, hw, 4));
    check(db(s / image) >= 60, "interpolation images (offset + f + k x 48 kHz) >= 60 dB down",
          fmt("%.1f dB", db(s / image)));
    const double dc = peakNear(p, 0, hw, 4), mirror = peakNear(p, -(offset + f0), hw, 4);
    check(db(s / dc) >= 60 && db(s / mirror) >= 60, "nothing at DC or at the mirror frequency in our stream",
          fmt("DC %.1f dB, mirror %.1f dB down", db(s / dc), db(s / mirror)));
    int peakI = 0;
    for (std::size_t i = 2 * 4096; i < iq.size(); ++i) peakI = std::max(peakI, std::abs(static_cast<int>(iq[i])));
    check(peakI >= 62 && peakI <= 64 && up.clipped() == 0, "level 0.5: a unit tone peaks at 0.5 x 127",
          fmt("peak %.0f, clipped %.0f", peakI, static_cast<double>(up.clipped())));
}

void testInt8() {
    std::printf("\n-- int8 conversion: peak level and saturation\n");
    std::vector<radio::Cf> z;
    for (int i = 0; i < 1000; ++i) {
        const double ph = 2 * kPi * i / 37.0;
        z.push_back(radio::Cf(static_cast<float>(3 * std::cos(ph)), static_cast<float>(3 * std::sin(ph))));
    }
    std::vector<std::int8_t> out(2 * z.size());
    std::uint64_t clipped = 0;
    radio::Upconverter::toInt8(&z[0], z.size(), 0.5f, &out[0], clipped);
    bool noWrap = true, inRange = true;
    int peak = 0;
    for (std::size_t i = 0; i < z.size(); ++i) {
        const float v[2] = {z[i].real(), z[i].imag()};
        for (int k = 0; k < 2; ++k) {
            const int o = out[2 * i + k];
            peak = std::max(peak, std::abs(o));
            if (o == -128) inRange = false;
            if ((v[k] > 0.2f && o < 0) || (v[k] < -0.2f && o > 0)) noWrap = false;
        }
    }
    check(clipped > 0 && peak == 127, "an over-range input saturates at +-127 and is counted",
          fmt("clipped %.0f, peak %.0f", static_cast<double>(clipped), peak));
    check(noWrap && inRange, "saturation never wraps the sign and never uses -128");
    clipped = 0;
    std::vector<radio::Cf> small(1, radio::Cf(1.0f, -1.0f));
    radio::Upconverter::toInt8(&small[0], 1, 0.5f, &out[0], clipped);
    check(out[0] == 64 && out[1] == -64 && clipped == 0, "level 0.5: +-1.0 -> +-64 (rounded 63.5)",
          fmt("%.0f, %.0f", out[0], out[1]));
    radio::Cf nan(std::numeric_limits<float>::quiet_NaN(), 0.0f);
    radio::Upconverter::toInt8(&nan, 1, 0.5f, &out[0], clipped);
    check(out[0] == 127 && clipped == 1, "NaN saturates instead of producing garbage");
}

void testDownconverterAndChain() {
    std::printf("\n-- Downconverter and the whole chain audio -> int8 -> audio\n");
    const unsigned factor = 42;
    const double offset = 252000;
    // audio -> SSB -> up -> int8 -> down -> SSB demod -> audio
    const double f[] = {1500}, a[] = {0.5};
    const std::vector<float> audio = tones(f, a, 1, 24000, kFs);
    const std::vector<radio::Cf> bb = radio::ssbFromAudio(audio);
    radio::Upconverter up(kFs, factor, offset, 0.8f);
    std::vector<std::int8_t> iq;
    up.process(&bb[0], bb.size(), iq);
    radio::Downconverter down(kFs, factor, offset);
    std::vector<radio::Cf> rx;
    down.process(&iq[0], iq.size(), rx);
    check(rx.size() == bb.size(), "the downconverter gives one sample per factor input pairs");
    const double up1 = tonePower(rx, 4000, 16384, 1500, kFs), lo1 = tonePower(rx, 4000, 16384, -1500, kFs);
    const double expect = 0.25 * (0.8 * 127 / 128) * (0.8 * 127 / 128);
    check(std::fabs(db(up1 / expect)) < 0.2, "received baseband tone at +1500 Hz, level as sent x level",
          fmt("%.2f dB", db(up1 / expect)));
    check(db(up1 / lo1) >= 40, "received baseband: nothing at -1500 Hz", fmt("%.1f dB", db(up1 / lo1)));
    const std::vector<float> back = radio::audioFromSsb(rx);
    const double p = audioTonePower(back, 4000, 16384, 1500, kFs);
    check(std::fabs(db(p / expect)) < 0.2, "the chain gives the 1500 Hz audio tone back", fmt("%.2f dB", db(p / expect)));

    check(radio::HackRfLink::hardwareRate(48000) == 2016000, "hardware rate for 48 kHz is 2.016 MS/s");
    check(radio::HackRfLink::hardwareRate(12000) == 2004000, "hardware rate for 12 kHz is 2.004 MS/s");
    check(radio::HackRfLink::hardwareRate(44100.5) == 0 && radio::HackRfLink::hardwareRate(0) == 0,
          "non-integer or zero rates are refused");
}

void testDriverSafety() {
    std::printf("\n-- hackrf::HackRf transmit safety (fake USB device, no hardware)\n");
    hackrf::HackRf rf;
    FakeDevice* fake = openFake(rf);
    check(rf.isOpen() && rf.boardName() == "HackRF One", "the fake opens as a HackRF One");
    check(rf.txVgaGain() == 0 && !rf.txAmp() && !rf.txAllowed() && rf.maxTxSeconds() == 0,
          "defaults: TX gain 0 dB, TX amplifier off, TX not allowed, no watchdog");
    std::vector<FakeDevice::Request> log = fake->log();
    check(lastValue(log, 21, true) == 0, "open sets the board's TX VGA to 0 dB");
    check(lastValue(log, 17) == 0, "open switches the amplifier off");

    check(!rf.setTxVgaGain(48) && !rf.setTxVgaGain(-1) && rf.txVgaGain() == 0, "TX gain outside 0-47 dB refused");
    check(rf.setTxVgaGain(20) && lastValue(fake->log(), 21, true) == 20 && rf.txVgaGain() == 20,
          "TX gain 20 dB sent with SET_TXVGA_GAIN (21)");
    rf.setTxVgaGain(0);

    rf.setSampleRate(2016000);
    rf.setCenterFrequency(14000000);
    fake->clearEvents();
    hackrf::TxCallback forever = [](std::int8_t* iq, std::size_t bytes) {
        std::memset(iq, 10, bytes);
        return bytes;
    };
    const bool started = rf.startTx(forever);
    check(!started && rf.error().find("not allowed") != std::string::npos, "startTx refused until setTxAllowed(true)",
          rf.error());
    bool keyed = false;
    log = fake->log();
    for (std::size_t i = 0; i < log.size(); ++i)
        if (log[i].request == 1 && log[i].value == 2) keyed = true;
    check(!keyed && fake->startedOut() == 0 && !rf.isTransmitting(),
          "a refused startTx sends no TRANSMIT mode and starts no OUT stream");

    hackrf::HackRf untuned;
    openFake(untuned);
    untuned.setTxAllowed(true);
    check(!untuned.startTx(forever), "startTx refused before the sample rate and frequency are set", untuned.error());
}

void testDriverWatchdogAndEnd() {
    std::printf("\n-- hackrf::HackRf watchdog, end of data, RX <-> TX (fake USB device)\n");
    hackrf::HackRf rf;
    FakeDevice* fake = openFake(rf);
    rf.setSampleRate(2016000);
    rf.setCenterFrequency(14000000);
    rf.setAmp(true);  // receive amplifier on: must not carry into transmit
    rf.setTxAllowed(true);
    check(rf.setMaxTxSeconds(0.3), "watchdog set to 0.3 s");
    fake->clearEvents();
    hackrf::TxCallback forever = [](std::int8_t* iq, std::size_t bytes) {
        std::memset(iq, 10, bytes);
        return bytes;
    };
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    check(rf.startTx(forever) && rf.isTransmitting(), "startTx works once allowed", rf.error());
    std::vector<std::string> ev = fake->events();
    const int off = findEvent(ev, "ctl 1 0 0"), tx = findEvent(ev, "ctl 1 2 0", off < 0 ? 0 : off);
    const int out = findEvent(ev, "startOut 2", tx < 0 ? 0 : tx);
    check(off >= 0 && tx > off && out > tx, "sequence: mode OFF, mode TRANSMIT (2), then the OUT stream on 0x02");
    std::vector<FakeDevice::Request> log = fake->log();
    check(lastValue(log, 17) == 0, "transmit uses the TX amplifier setting (off), not the RX one (on)");
    check(lastValue(log, 23) == 0, "antenna port power off while transmitting");
    const bool ended = waitUntil([&rf]() { return !rf.isTransmitting(); }, 2.0);
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    check(ended && took >= 0.25 && took < 1.0 && rf.txStopReason() == "watchdog",
          "the watchdog ends an endless transmission after ~0.3 s",
          fmt("%.3f s, reason ", took) + rf.txStopReason());
    ev = fake->events();
    check(!ev.empty() && findEvent(ev, "ctl 1 0 0", findEvent(ev, "stop")) > 0,
          "after the watchdog: stream stopped, then mode OFF");
    check(lastValue(fake->log(), 17) == 1, "the receive amplifier setting is restored after transmit");
    rf.stopTx();  // (harmless now)

    // End of data: 1000 bytes, then silence and off by itself.
    rf.setMaxTxSeconds(0);
    std::vector<std::int8_t> data(1000);
    for (std::size_t i = 0; i < data.size(); ++i) data[i] = static_cast<std::int8_t>((i % 100) + 1);
    bool given = false;
    check(rf.startTx([&data, &given](std::int8_t* iq, std::size_t bytes) -> std::size_t {
              if (given) return 0;
              given = true;
              std::memcpy(iq, &data[0], std::min(bytes, data.size()));
              return std::min(bytes, data.size());
          }),
          "startTx with a finite source", rf.error());
    const bool done = waitUntil([&rf]() { return !rf.isTransmitting(); }, 2.0);
    check(done && rf.txStopReason() == "end of data", "a transmission ends by itself at the end of the data",
          rf.txStopReason());
    const std::vector<std::uint8_t> sent = fake->sent();
    bool same = sent.size() >= 1000 + 65536, silent = true;
    for (std::size_t i = 0; same && i < 1000; ++i) same = static_cast<std::int8_t>(sent[i]) == data[i];
    for (std::size_t i = 1000; i < sent.size(); ++i) silent = silent && sent[i] == 0;
    check(same && silent && sent.size() % 512 == 0, "the data, then silence (>= 64 KiB tail), whole 512-byte blocks",
          fmt("%.0f bytes sent", static_cast<double>(sent.size())));

    // RX -> TX -> RX.
    fake->clearEvents();
    check(rf.start([](const std::int8_t*, std::size_t) {}) && rf.isReceiving(), "receive starts");
    check(rf.startTx(forever) && !rf.isReceiving() && rf.isTransmitting(), "startTx while receiving switches to TX");
    ev = fake->events();
    const int stopRx = findEvent(ev, "stop", findEvent(ev, "startIn"));
    const int offRx = findEvent(ev, "ctl 1 0 0", stopRx < 0 ? 0 : stopRx);
    const int txOn = findEvent(ev, "ctl 1 2 0", offRx < 0 ? 0 : offRx);
    check(stopRx >= 0 && offRx > stopRx && txOn > offRx, "RX -> TX: stream stopped, mode OFF, then TRANSMIT");
    fake->clearEvents();
    check(rf.start([](const std::int8_t*, std::size_t) {}) && rf.isReceiving() && !rf.isTransmitting(),
          "start() while transmitting switches to RX");
    check(rf.txStopReason() == "stopped", "the transmission was stopped", rf.txStopReason());
    ev = fake->events();
    const int stopTx = findEvent(ev, "stop");
    const int offTx = findEvent(ev, "ctl 1 0 0", stopTx < 0 ? 0 : stopTx);
    const int rxOn = findEvent(ev, "ctl 1 1 0", offTx < 0 ? 0 : offTx);
    check(stopTx >= 0 && offTx > stopTx && rxOn > offTx, "TX -> RX: stream stopped, mode OFF, then RECEIVE");
    rf.stop();

    check(rf.startTx(forever) && rf.isTransmitting(), "transmitting again");
    rf.setTxAllowed(false);
    check(!rf.isTransmitting() && lastValue(fake->log(), 1) == 0, "setTxAllowed(false) stops at once, mode OFF");
    check(!rf.startTx(forever), "and refuses the next startTx");
    rf.close();
    check(!rf.txAllowed() && rf.txVgaGain() == 0, "close() resets the interlock and the TX gain");
}

void testLink() {
    std::printf("\n-- radio::HackRfLink on the fake device\n");
    hackrf::HackRf rf;
    FakeDevice* fake = openFake(rf);
    radio::HackRfLink link(rf);
    const double f[] = {1500}, a[] = {0.5};
    const std::vector<radio::Cf> bb = radio::ssbFromAudio(tones(f, a, 1, 9600, kFs));
    check(!link.transmit(14105000, 48000, bb) && fake->startedOut() == 0, "the link refuses while TX is not allowed",
          link.error());
    rf.setTxAllowed(true);
    link.setTxLevel(0.8f);
    check(link.transmit(14105000, 48000, bb), "the link transmits a burst once allowed", link.error());
    const bool done = waitUntil([&link]() { return !link.transmitting(); }, 5.0);
    check(done && rf.txStopReason() == "end of data", "the burst ends the transmission by itself", rf.txStopReason());
    check(rf.sampleRate() == 2016000, "hardware rate 2.016 MS/s for 48 kHz baseband");
    check(rf.centerFrequency() == 14105000 - 252000, "the HackRF is tuned offset below the wanted frequency",
          fmt("%.0f Hz", static_cast<double>(rf.centerFrequency())));
    const std::vector<FakeDevice::Request> log = fake->log();
    std::uint64_t setFreq = 0;
    for (std::size_t i = 0; i < log.size(); ++i)
        if (log[i].request == 16 && log[i].data.size() == 8) {
            const std::uint8_t* d = &log[i].data[0];
            const std::uint32_t mhz = d[0] | (d[1] << 8) | (d[2] << 16) | (static_cast<std::uint32_t>(d[3]) << 24);
            const std::uint32_t hz = d[4] | (d[5] << 8) | (d[6] << 16) | (static_cast<std::uint32_t>(d[7]) << 24);
            setFreq = static_cast<std::uint64_t>(mhz) * 1000000u + hz;
        }
    check(setFreq == 13853000, "SET_FREQ payload: 13 MHz + 853000 Hz", fmt("%.0f", static_cast<double>(setFreq)));
    // What the fake captured, received again: the 1500 Hz tone at the dial.
    std::vector<std::uint8_t> sent = fake->sent();
    const std::size_t pairs = bb.size() * 42;
    check(sent.size() >= 2 * pairs, "the whole burst reached the USB layer",
          fmt("%.0f of %.0f bytes", static_cast<double>(sent.size()), 2.0 * pairs));
    radio::Downconverter down(kFs, 42, 252000);
    std::vector<radio::Cf> rx;
    down.process(reinterpret_cast<const std::int8_t*>(&sent[0]), std::min(sent.size(), 2 * pairs), rx);
    const double p = tonePower(rx, 2000, 4096, 1500, kFs), q = tonePower(rx, 2000, 4096, -1500, kFs);
    const double expect = 0.25 * (0.8 * 127 / 128) * (0.8 * 127 / 128);
    check(std::fabs(db(p / expect)) < 0.3 && db(p / q) >= 40, "captured stream decodes to the 1500 Hz tone (USB)",
          fmt("level %.2f dB, LSB %.1f dB down", db(p / expect), db(p / q)));
    check(link.txClipped() == 0, "no samples saturated at level 0.8");
}

// SpeedX's SDR profiles: the air link in IQ mode on the fake board.  A real-form
// sdr-25 burst goes out as IQ; what the fake captured, brought down and turned back
// into the real form, decodes whole; while transmitting the receiver is given as
// many samples of silence as were sent (on the transmitting thread).
void testAirLinkIq() {
    std::printf("\n-- radio::HackRfAirLink, IQ mode (SpeedX sdr-25) on the fake device\n");
    std::unique_ptr<hackrf::HackRf> rf(new hackrf::HackRf());
    FakeDevice* fake = openFake(*rf);
    const speedx::Profile& p = speedx::sdr25();
    radio::HackRfAirLink::Config c;
    c.dialHz = 432100000;
    c.txAllowed = true;
    c.iqRate = p.rate;
    c.iqTransitionHz = 1.6 * p.lowHz();
    radio::HackRfAirLink link(std::move(rf), c);
    check(link.rate() == 96000, "the link's rate is the profile's (96 kS/s)");
    std::mutex m;
    std::thread::id txThread;
    std::size_t silence = 0;
    std::string error;
    check(link.startReceive([&](const float*, std::size_t n) {
              std::lock_guard<std::mutex> lock(m);
              if (std::this_thread::get_id() == txThread) silence += n;
          }, error), "receiving starts", error);
    speedx::Header h;
    h.level = 9;
    h.source = 0x2A5;
    std::vector<speedx::Codeword> cws(3);
    for (std::size_t k = 0; k < cws.size(); ++k) {
        cws[k].sequence = static_cast<std::uint16_t>(k);
        cws[k].data.assign(static_cast<std::size_t>(speedx::codewordCapacity(*speedx::levelByNumber(9))), static_cast<std::uint8_t>(17 * k + 3));
    }
    speedx::Audio a;
    speedx::Modulator(p).burst(h, cws, a, error);
    std::vector<float> air(9600, 0.0f);
    air.insert(air.end(), a.begin(), a.end());
    air.insert(air.end(), 9600, 0.0f);
    {
        std::lock_guard<std::mutex> lock(m);
        txThread = std::this_thread::get_id();
    }
    const bool sent = link.transmit(air, error);
    {
        std::lock_guard<std::mutex> lock(m);
        txThread = std::thread::id();
    }
    check(sent, "the burst is transmitted", error);
    check(silence == air.size(), "the receiver was given as much silence as was sent",
          fmt("%.0f of %.0f samples", static_cast<double>(silence), static_cast<double>(air.size())));
    const std::vector<std::uint8_t> bytes = fake->sent();
    radio::Downconverter down(p.rate, 21, 252000);
    std::vector<radio::Cf> z;
    down.process(reinterpret_cast<const std::int8_t*>(&bytes[0]), std::min(bytes.size(), air.size() * 42), z);
    const std::vector<float> back = radio::realFromIq(z, p.rate, 1.6 * p.lowHz());
    const std::vector<speedx::Burst> got = speedx::Demodulator(p).receive(back);
    bool whole = got.size() == 1 && got[0].codewords.size() == cws.size();
    for (std::size_t k = 0; whole && k < cws.size(); ++k) whole = got[0].codewords[k].ok && got[0].codewords[k].data == cws[k].data;
    check(whole, "captured at 2.016 MS/s, brought down and decoded: every codeword whole",
          fmt("%.0f burst(s)", static_cast<double>(got.size())));
    link.stopReceive();
}

// A real HackRF, if any: open, identify, close.  Never transmits.
void hardwareIdentify() {
    std::printf("\n-- hardware (identify only; this test never transmits)\n");
    std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
    if (boards.empty()) {
        std::printf("INFO  no HackRF found: hardware identification skipped\n");
        return;
    }
    hackrf::HackRf rf;
    if (!rf.open(boards[0])) {
        std::printf("INFO  a HackRF is present but could not be opened (%s): skipped\n", rf.error().c_str());
        return;
    }
    std::printf("INFO  %s, firmware %s, serial %s\n", rf.boardName().c_str(), rf.firmwareVersion().c_str(),
                rf.serialNumber().c_str());
    check(!rf.boardName().empty() && !rf.txAllowed() && !rf.isTransmitting(),
          "real HackRF opened and identified, TX not allowed, not transmitting");
    rf.close();
}

}  // namespace

int main() {
    testSsbTone();
    testSsbTwoTone();
    testUpconverter();
    testInt8();
    testDownconverterAndChain();
    testDriverSafety();
    testDriverWatchdogAndEnd();
    testLink();
    testAirLinkIq();
    hardwareIdentify();
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

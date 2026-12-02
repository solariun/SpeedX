// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/HackRfRadio.h
//  Layer:  Radio (a modem's view of an SDR: complex baseband in and out)
//
//  What this file does
//  -------------------
//  Turns a hackrf::HackRf into a link a modem can use without knowing SDR
//  details: give it complex baseband at the modem's rate and an RF
//  frequency and it transmits it; ask for complex baseband at a rate
//  around a frequency and it receives it.
//
//      hackrf::HackRf rf;  rf.open(hackrf::HackRf::find()[0]);
//      rf.setTxVgaGain(10);
//      rf.setTxAllowed(true);                         // the caller's decision
//      radio::HackRfLink link(rf);
//      std::vector<radio::Cf> bb = radio::ssbFromAudio(audio48k);   // USB
//      link.transmit(14105000, 48000, bb);            // dial 14.105 MHz
//      while (link.transmitting()) ...;
//
//      link.startRx(14105000, 48000, [](const radio::Cf* z, std::size_t n) {
//          std::vector<float> a = radio::audioFromSsb(...);  // or the streaming class
//      });
//
//  The pieces, each usable on its own:
//    Upconverter     complex baseband at rate R -> interpolated by an integer
//                    factor L (polyphase Kaiser low-pass) -> shifted by an
//                    offset (numeric oscillator) -> signed 8-bit I,Q at L*R
//                    with a peak level, saturating (never wrapping).
//    Downconverter   signed 8-bit I,Q at L*R -> shifted by -offset ->
//                    low-pass + decimation by L -> complex baseband at R.
//    SsbModulator    real audio (USB, a VARA signal around 1500 Hz) ->
//                    complex baseband with the dial at 0 Hz: audio at f Hz
//                    becomes +f Hz, the lower sideband is suppressed.
//    SsbDemodulator  the reverse: complex baseband -> USB audio (the
//                    negative frequencies, LSB, are suppressed).
//    ssbFromAudio() / audioFromSsb()  whole buffers, delay-compensated.
//    HackRfLink      the above wired to a HackRf for TX and RX.
//
//  Why an offset: the HackRF's LO leaks and its DC offset sit exactly at
//  its centre frequency.  HackRfLink tunes the board `offset` away from the
//  wanted frequency (rf - offset) and moves the signal by +offset in
//  software, so the leak lands outside the signal (and outside the
//  receive passband).  The I/Q-imbalance image of the signal appears at
//  rf - 2*offset, also away from it.
//
//  How it fits in
//  --------------
//  Uses src/hackrf (the driver) only.  The DSP classes are pure (no
//  hardware) and unit-tested by tests/test_hackrf_tx.cpp.
//
//  Safety
//  ------
//  HackRfLink never enables transmit: the caller must call
//  HackRf::setTxAllowed(true), set the TX gain (0 dB at open) and, if
//  wanted, HackRf::setMaxTxSeconds().  A HackRF on the air needs a band
//  filter (its harmonics are strong) and an amateur licence.
//
//  Contributing
//  ------------
//  Strict C++11, no allocation in the per-sample paths beyond appending to
//  the caller's vectors.  Every public call returns false + error() on
//  failure and never throws.
// ============================================================================
#ifndef SPEEDX_RADIO_HACKRFRADIO_H
#define SPEEDX_RADIO_HACKRFRADIO_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace hackrf {
class HackRf;
}

namespace radio {

typedef std::complex<float> Cf;

// A numeric oscillator: e^(j 2 pi f n / rate), n = 0, 1, 2, ...
// (a rotating phasor, renormalised so it never drifts in amplitude).
class Nco {
public:
    Nco(double frequencyHz = 0, double rate = 1);
    void set(double frequencyHz, double rate);
    // The current value, then advances one sample.
    std::complex<double> next();
    void reset();

private:
    std::complex<double> step_, phasor_;
    unsigned count_;
};

// Complex baseband at `inRate` -> int8 I,Q at inRate * factor, moved up by
// offsetHz.  The interpolation filter passes |f| < 0.42 inRate flat and
// suppresses the images (|f| > 0.58 inRate) by about 80 dB, so the
// baseband content must stay within +-0.42 inRate.  Output level: a
// baseband sample of magnitude 1.0 has I and Q of at most level * 127;
// beyond +-127 they saturate (counted by clipped()).  The 8-bit output
// itself limits spurs to about -60 dBc for a single tone at level 0.5
// (quantization; measured in tests/test_hackrf_tx.cpp).
class Upconverter {
public:
    // factor 1..1000, level 0..1.
    Upconverter(double inRate, unsigned factor, double offsetHz, float level = 0.5f);
    // Appends 2 * factor * n bytes (factor I,Q pairs per input sample).
    void process(const Cf* in, std::size_t n, std::vector<std::int8_t>& out);
    // Appends the filter's tail (the last input's response), then resets.
    void flush(std::vector<std::int8_t>& out);
    void reset();
    void setLevel(float level);
    float level() const { return level_; }
    unsigned factor() const { return factor_; }
    double outRate() const { return inRate_ * factor_; }
    // I or Q values saturated at +-127 since construction.
    std::uint64_t clipped() const { return clipped_; }
    // The conversion alone: out[2i], out[2i+1] = I, Q of in[i] * level * 127,
    // rounded half away from zero, saturated to +-127; adds the saturated values to `clipped`.
    static void toInt8(const Cf* in, std::size_t n, float level, std::int8_t* out, std::uint64_t& clipped);

private:
    double inRate_;
    unsigned factor_, taps_;           // taps_ per phase
    std::vector<float> phases_;        // factor_ x taps_, each reversed
    std::vector<Cf> history_;          // 2 x taps_ (mirrored ring)
    std::size_t pos_;
    Nco nco_;
    float level_;
    std::uint64_t clipped_;
    std::vector<Cf> scratch_;
};

// int8 I,Q at outRate * factor -> complex baseband at outRate, the
// component at +offsetHz moved to 0 Hz.  Same filter as Upconverter (the
// passband +-0.42 outRate, alias rejection about 80 dB).  Input scaled so
// that +-128 is 1.0.
class Downconverter {
public:
    Downconverter(double outRate, unsigned factor, double offsetHz);
    // `bytes` of I,Q (an odd last byte is ignored); appends the outputs.
    void process(const std::int8_t* iq, std::size_t bytes, std::vector<Cf>& out);
    void reset();
    unsigned factor() const { return factor_; }

private:
    unsigned factor_, length_;
    std::vector<float> taps_;          // length_, reversed
    std::vector<Cf> history_;          // 2 x length_ (mirrored ring)
    std::size_t pos_;
    unsigned phase_;
    Nco nco_;
};

// The SSB filter: a complex band-pass centred on +centerHz (the sideband
// kept), flat over centerHz +-1300 Hz (200-2800 Hz for 1500), stopping
// from +-1700 Hz around it, about 75 dB down: everything at negative
// frequencies (the other sideband) is at least 1700 + centerHz - 1300 Hz
// from the passband.  Linear phase: a delay of delay() samples.
struct SsbParams {
    double sampleRate;   // Hz, of both the audio and the baseband
    double centerHz;     // the middle of the passband (VARA: 1500)
    double halfPassHz;   // flat to centerHz +- this
    double halfStopHz;   // suppressed from centerHz +- this
    SsbParams() : sampleRate(48000), centerHz(1500), halfPassHz(1300), halfStopHz(1700) {}
};

// USB audio -> complex baseband (dial frequency at 0 Hz).  A cosine of
// amplitude A at f Hz becomes A e^(j 2 pi f t): the same peak magnitude.
class SsbModulator {
public:
    explicit SsbModulator(const SsbParams& params = SsbParams());
    // Appends n outputs (delayed by delay()).
    void process(const float* audio, std::size_t n, std::vector<Cf>& out);
    void reset();
    std::size_t delay() const { return (taps_.size() - 1) / 2; }

private:
    std::vector<Cf> taps_;             // reversed
    std::vector<float> history_;       // mirrored ring
    std::size_t pos_;
};

// Complex baseband (dial at 0 Hz) -> USB audio: the band-pass above, then
// the real part.  A e^(j 2 pi f t) in the passband becomes A cos(2 pi f t).
class SsbDemodulator {
public:
    explicit SsbDemodulator(const SsbParams& params = SsbParams());
    void process(const Cf* in, std::size_t n, std::vector<float>& out);
    void reset();
    std::size_t delay() const { return (taps_.size() - 1) / 2; }

private:
    std::vector<Cf> taps_;             // reversed
    std::vector<Cf> history_;          // mirrored ring
    std::size_t pos_;
};

// Real form <-> complex baseband for SpeedX's SDR profiles, whose band lies
// wholly above 0 Hz: a complex FIR passing 0 < f < rate/2 (a half-band
// low-pass moved up by rate/4, Kaiser window, about 70 dB down from
// -rate/2 to 0), its transitions `transitionHz` wide around 0 and rate/2.
//   z = 2 * filter(x) turns the real form x (the IQ's real part) into the
//   IQ; Re(filter(z)) turns received IQ into the real form without
//   folding the negative frequencies' noise into the band.
// Linear phase: a delay of delay() samples.
class AnalyticFilter {
public:
    AnalyticFilter(double rate, double transitionHz);
    void process(const Cf* in, std::size_t n, std::vector<Cf>& out);
    void processReal(const float* in, std::size_t n, std::vector<Cf>& out);
    void reset();
    std::size_t delay() const { return (taps_.size() - 1) / 2; }
    std::size_t length() const { return taps_.size(); }

private:
    std::vector<Cf> taps_;     // reversed
    std::vector<Cf> history_;  // mirrored ring
    std::size_t pos_;
};

// Whole buffers, delay-compensated: the real form at `rate` -> the IQ (peak
// as the input's), and IQ -> the real form.
std::vector<Cf> iqFromReal(const std::vector<float>& x, double rate, double transitionHz);
std::vector<float> realFromIq(const std::vector<Cf>& z, double rate, double transitionHz);

// Whole buffers, delay-compensated: the output has the input's length and
// timing.  48 kHz USB audio with a VARA signal centred on 1500 Hz <->
// complex baseband at 48 kHz for the dial frequency.
std::vector<Cf> ssbFromAudio(const std::vector<float>& audio, const SsbParams& params = SsbParams());
std::vector<float> audioFromSsb(const std::vector<Cf>& baseband, const SsbParams& params = SsbParams());

// ---------------------------------------------------------------------------
//  HackRfLink: complex baseband <-> a HackRF.
// ---------------------------------------------------------------------------
class HackRfLink {
public:
    // Produces up to `max` baseband samples into `out` and returns how many;
    // 0 = the end (the filter tail and silence follow, then the board turns
    // off).  Called on the USB thread; must not call HackRf or HackRfLink.
    typedef std::function<std::size_t(Cf* out, std::size_t max)> TxSource;
    // Receives n baseband samples (on the USB thread).
    typedef std::function<void(const Cf* in, std::size_t n)> RxSink;

    // The link drives `rf` (opened by the caller; it must outlive the link).
    explicit HackRfLink(hackrf::HackRf& rf);
    ~HackRfLink();  // stops TX and RX

    // The software offset between the HackRF's centre and the signal, Hz;
    // 0 = automatic (an eighth of the hardware rate, ~252 kHz at 48 kHz).
    // |offset| + rate/2 must stay below 0.4 x the hardware rate.
    void setOffset(double hz) { offset_ = hz; }
    double offset() const { return offset_; }
    // The TX peak level (see Upconverter), 0..1, default 0.5.
    void setTxLevel(float level);
    float txLevel() const { return txLevel_; }

    // The HackRF rate used for a baseband rate: the smallest integer
    // multiple of it of at least 2 MS/s (48 kHz -> 2.016 MS/s); 0 when the
    // rate is not a positive whole number of Hz or the multiple exceeds 20 MS/s.
    static std::uint32_t hardwareRate(double rate);

    // Transmits baseband at `rate` from `source` centred on rfHz (the
    // baseband's 0 Hz lands on rfHz).  Needs HackRf::setTxAllowed(true).
    bool startTx(double rfHz, double rate, TxSource source);
    // The same from a buffer (copied); the transmission ends after it.
    bool transmit(double rfHz, double rate, const std::vector<Cf>& burst);
    bool transmitting() const;
    void stopTx();
    // I or Q values saturated in the current / last transmission.
    std::uint64_t txClipped() const;

    // Receives baseband at `rate` around rfHz into `sink`.
    bool startRx(double rfHz, double rate, RxSink sink);
    void stopRx();

    const std::string& error() const { return error_; }

private:
    HackRfLink(const HackRfLink&);
    HackRfLink& operator=(const HackRfLink&);
    // Tunes the board for rfHz at `rate`; sets factor/offset used.
    bool tune(double rfHz, double rate, std::uint32_t& hw, unsigned& factor, double& offset);

    struct TxState;
    struct RxState;
    hackrf::HackRf& rf_;
    double offset_;
    float txLevel_;
    std::shared_ptr<TxState> tx_;
    std::shared_ptr<RxState> rx_;
    std::string error_;
};

}  // namespace radio

#endif

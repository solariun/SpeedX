// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/sim/Channel.h
//  Layer:  Simulator (the radio channel, for testing modems)
//
//  What this file does
//  -------------------
//  sim::Channel puts audio (a modem's 48 kHz USB audio) through what a radio
//  path does to it, so every mode can be measured before it goes on air:
//    - multipath fading after Watterson (ITU-R F.1487): independent paths,
//      each a complex Rayleigh gain with a Gaussian Doppler spectrum of the
//      given spread (two-sigma width, as the Recommendation defines it), a
//      delay, a power and a Doppler shift;
//    - additive white noise at an SNR stated in a bandwidth (default 2500 Hz:
//      the signal's power over the noise's power in 2.5 kHz);
//    - a frequency offset (mistuning), a sample-clock error (ppm), an SSB
//      filter, clipping to a peak-to-average ratio, FM pre/de-emphasis.
//  The ITU-R F.1487 table (itu1487()) gives the standard test channels:
//  mid-latitude quiet / moderate / disturbed / NVIS, low and high latitude.
//
//  How it fits in
//  --------------
//  No dependence on the rest of the modem: plain std::vector<float> in and
//  out.  apply() works on a whole buffer (frames of seconds); the fading is
//  a function of time, so two buffers in a row continue it (the state is
//  kept).  Deterministic for a given seed.
// ============================================================================
#ifndef SPEEDX_SIM_CHANNEL_H
#define SPEEDX_SIM_CHANNEL_H

#include <complex>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace sim {

typedef std::complex<double> Cd;

// One propagation path.
struct Path {
    Path() : delayMs(0), powerDb(0), spreadHz(0), shiftHz(0) {}
    Path(double delay, double power, double spread, double shift = 0) : delayMs(delay), powerDb(power), spreadHz(spread), shiftHz(shift) {}
    double delayMs;   // relative to the first path
    double powerDb;   // relative power (the paths are normalised to a total of 1)
    double spreadHz;  // Doppler spread, two-sigma width of the Gaussian spectrum (0: a fixed gain of 1)
    double shiftHz;   // Doppler shift
};

struct Profile {
    std::string name;
    std::vector<Path> paths;  // empty: no fading (a plain AWGN channel)
};

// ITU-R F.1487 Annex 3: two equal paths, the delay between them and the
// Doppler spread of each.  Names: "mid-quiet", "mid-moderate",
// "mid-disturbed", "mid-nvis", "low-quiet", "low-moderate",
// "low-disturbed", "high-quiet", "high-moderate", "high-disturbed".
const std::vector<Profile>& itu1487();
// A profile by name ("awgn" = no fading); false when unknown.
bool profileByName(const std::string& name, Profile& out);

// Fading gain samples: complex Gaussian (Rayleigh magnitude), mean power 1,
// Gaussian Doppler spectrum with two-sigma width `spreadHz`, at `rate` Hz.
// A stream: next() continues where the last call stopped.
class Fading {
public:
    Fading(double spreadHz, double rate, std::uint32_t seed);
    // n gains at `rate`.
    void next(std::size_t n, std::vector<Cd>& out);

private:
    void refill();
    double spread_, rate_, coarseRate_;
    std::mt19937 rng_;
    std::vector<Cd> coarse_;   // the process at coarseRate_, a block at a time
    std::size_t coarseAt_;
    double phase_;             // position between coarse samples, 0..1
    Cd prev_, cur_;
    std::vector<double> filter_;  // Gaussian Doppler filter (time domain, at coarseRate_)
    std::vector<Cd> history_;     // white input waiting to be filtered
};

struct ChannelConfig {
    ChannelConfig()
        : snrDb(1e9), snrBandwidthHz(2500), offsetHz(0), clockPpm(0), ssbLowHz(0), ssbHighHz(0), clipPapr(0), fmEmphasis(0), fmPath(0), rate(48000),
          seed(1) {}
    Profile profile;        // no paths: no fading
    double snrDb;           // >= 1e8: no noise
    double snrBandwidthHz;  // the bandwidth the SNR is stated in
    double offsetHz;        // frequency offset added to the signal
    double clockPpm;        // sample-clock error (positive: the receiver's clock fast)
    double ssbLowHz, ssbHighHz;  // an SSB filter's passband (0, 0: none)
    double clipPapr;        // clip to this peak-to-average ratio, dB (0: none)
    int fmEmphasis;         // 0 none; 1 the receiver de-emphasises without pre-emphasis (750 us)
    // An FM link instead of the HF one (fading, offset and the SSB filter then do not apply):
    //   1 microphone and speaker: the sender pre-emphasises (750 us), limits the deviation (clipPapr,
    //     default 6 dB) and filters to 3 kHz; the receiver's noise rises with frequency (FM's
    //     discriminator), it de-emphasises and filters to 300-3000 Hz;
    //   2 the 9600 data port: flat audio to 6 kHz, a milder limiter (default 9 dB), the same noise.
    // snrDb is then the SNR in the path's own audio band, at the receiver's output.
    int fmPath;
    double rate;            // samples per second
    std::uint32_t seed;
};

class Channel {
public:
    explicit Channel(const ChannelConfig& config);
    const ChannelConfig& config() const { return config_; }

    // Real audio in, real audio out (the same length; a clock error changes
    // it).  The signal's power for the SNR is measured from its first to its
    // last non-zero sample, so silence around a frame does not count.
    std::vector<float> apply(const std::vector<float>& audio);
    // Complex baseband (an SDR's IQ at `rate`): the paths, the offset, complex noise at snrDb in
    // snrBandwidthHz (set it to the signal's bandwidth); no SSB filter, no FM.
    std::vector<std::complex<float> > applyIQ(const std::vector<std::complex<float> >& iq);

    // The noise standard deviation apply() used last (per real sample).
    double lastNoiseSigma() const { return lastSigma_; }

private:
    std::vector<float> applyFm(const std::vector<float>& audio);
    ChannelConfig config_;
    std::vector<Fading> fading_;
    std::vector<double> gains_;   // per path, amplitude
    std::mt19937 rng_;
    double time_;                 // samples processed (for the offset's phase)
    double lastSigma_;
};

// ---- helpers (also used by the tests and the curve tools) --------------------
// The analytic signal of real audio (negative frequencies removed) and back.
std::vector<Cd> analytic(const std::vector<float>& x);
std::vector<float> realPart(const std::vector<Cd>& z);
// Power of x in [lowHz, highHz] (mean square of the band-passed signal).
double bandPower(const std::vector<float>& x, double rate, double lowHz, double highHz);
// Mean square from the first to the last non-zero sample.
double activePower(const std::vector<float>& x);

}  // namespace sim

#endif

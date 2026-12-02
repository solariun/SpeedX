# libspeedx-sim — the radio channel, simulated

Puts a modem's audio (48 kHz, real) through what a radio path does to it, so every mode
can be measured before it goes on air. No dependence on the rest of the modem; plain
`std::vector<float>` in and out; deterministic for a seed.

| Effect | How |
|---|---|
| Multipath fading | Watterson (ITU-R F.1487): independent paths, each a complex Rayleigh gain with a Gaussian Doppler spectrum (two-sigma width = the spread), a delay, a power and a Doppler shift |
| The standard channels | `itu1487()`: mid-latitude quiet / moderate / disturbed / NVIS, low and high latitude (two equal paths, their delay and spread); `profileByName("mid-moderate")`, `"awgn"` |
| Noise | white, at an SNR stated in a bandwidth (default 2.5 kHz), against the signal's power from its first to its last non-zero sample |
| Radio effects | frequency offset, sample-clock error (ppm), SSB receive filter, transmitter clipping to a peak-to-average ratio, FM de-emphasis without pre-emphasis |
| FM radios | `fmPath = 1`: the microphone and speaker (750 µs pre-emphasis, the radio's limiter at `clipPapr`, 3 kHz filter, FM's noise rising with frequency, de-emphasis, 300-3000 Hz); `fmPath = 2`: the 9600 data port (flat to 6 kHz, limiter). The SNR is the SNR in the band at the receiver's output |
| Complex baseband | `applyIQ(iq)`: the same fading, offset and complex noise on IQ samples at `rate`, the SNR stated in `snrBandwidthHz` (for the SDR profiles) |

```cpp
#include "sim/Channel.h"

sim::ChannelConfig c;
sim::profileByName("mid-disturbed", c.profile);   // 2 ms, 1 Hz
c.snrDb = 12;                                       // in 2.5 kHz
c.offsetHz = 3;
c.ssbLowHz = 300;
c.ssbHighHz = 2900;
c.seed = 42;
sim::Channel channel(c);
std::vector<float> heard = channel.apply(sent);     // 48 kHz audio
```

`sim::Fading` gives the fading process on its own (complex gains at any rate).

`tests/test_sim.cpp` measures the simulator against what it is asked for: Doppler
spreads of 1, 10 and 30 Hz measured at 0.995, 9.87 and 29.6 Hz, mean power 1 and Rayleigh
statistics, every profile's path delay by chirp correlation, the SNR (9.96 dB for 10),
offset and clock as tone shifts, the SSB filter (45–49 dB outside), clipping.

`tools/speedx-curve.cpp` measures SpeedX level by level through it (docs/RESULTS.md).

# libspeedx — the physical layer

SpeedX's physical layer (design and specification: [docs/PROTOCOL.md](../../docs/PROTOCOL.md);
measurements: [docs/RESULTS.md](../../docs/RESULTS.md)): codewords in, audio (or, for
the SDR profiles, complex baseband) out, and back. Strict C++11, no dependencies (its own FFT). MIT.

| Part | Files | What |
|---|---|---|
| LDPC code | `Ldpc.h/.cpp`, `LdpcTables.cpp` | rate-compatible QC-LDPC, 8/9 down to 1/4, K = 1024 (z 64) or 4096 (z 256); encoder; sum-product / min-sum decoder (posteriors on request) |
| Code design | `LdpcDesign.h/.cpp` | PEXIT thresholds, protograph search, lifting (used by `tools/ldpc-design` to make `LdpcTables.cpp`) |
| OFDM levels | `Ofdm.h/.cpp` | bursts at levels 2-14 (BPSK 1/4 … 256QAM 7/8), 0 dB and up, on a `Profile`: `hf2750()` (SSB audio, the default), `fmVoice()` and `fmData()` (an FM radio's audio), `sdr25()`, `sdr50()`, `sdr100()` (complex baseband: `burstIQ`, `receiveIQ`); `profileNamed("fm-data")`. Clip-and-filter keeps the peak-to-average ratio low (8.5-12 dB by modulation) |
| Floor levels | `Floor.h/.cpp` | bursts for signals below the noise, F0-F4 (BPSK 1/48 … QPSK 1/4), -15 to 0 dB |
| IR-HARQ | `Harq.h/.cpp` | `SoftCodeword`: a failed codeword's soft values kept by mother-codeword position; increments (`Codeword::offset`, header flag `kIncrement`) added and decoded |
| FFT | `Fft.h/.cpp` | complex FFT of any length (radix-2, Bluestein) |
| Shared | `Common.h/.cpp` | sequences from SpeedX's seeds, CRC-16/32, the header code and Viterbi, pilots, delay-domain denoising, codeword packing (internal: `speedx::detail`) |

A codeword carries up to `codewordCapacity(level)` bytes (OFDM) or
`floorCodewordCapacity(level)` (floor) with its own sequence number and CRC-32, so each
one can be acknowledged and sent again alone.

```cpp
#include "speedx/Floor.h"
#include "speedx/Ofdm.h"

speedx::Header h;
h.level = 7;                                    // 16QAM 1/2
h.source = speedx::stationHash("N0CALL");
h.destination = speedx::stationHash("N1CALL");
std::vector<speedx::Codeword> cws(2);
cws[0].sequence = 0; cws[0].data = first;       // bytes
cws[1].sequence = 1; cws[1].data = second;
speedx::Audio air;
std::string error;
speedx::Modulator().burst(h, cws, air, error);  // OFDM burst, 48 kHz

h.level = 1;                                    // floor level F1 (BPSK 1/24): one codeword
speedx::FloorModulator().burst(h, std::vector<speedx::Codeword>(1, cws[0]), air, error);

// receive: every burst in a stretch of audio, each kind by its own demodulator
std::vector<speedx::Burst> a = speedx::Demodulator().receive(heard);
std::vector<speedx::Burst> b = speedx::FloorDemodulator().receive(heard);
for (const speedx::Burst& x : b)
    if (x.headerOk)
        for (const speedx::Codeword& c : x.codewords)
            if (c.ok) use(x.header.source, c.sequence, c.data);
```

Other profiles: `speedx::Modulator m(speedx::fmData())` and `speedx::Demodulator d(speedx::fmData())`;
for an SDR profile, `m.burstIQ(h, cws, iq, error)` and `d.receiveIQ(iq)` (the band sits
above DC: `profile.lowHz()` to `highHz()`).

Level numbers belong to the burst kind: OFDM bursts use 2-14, floor bursts F0-F4
(0-4). Tests: `tests/test_ldpc.cpp`, `tests/test_ofdm.cpp`, `tests/test_floor.cpp`.
Measurements: `tools/ldpc-curve`, `tools/speedx-curve PROFILE "LEVEL|F0..F4,..." "SNR,..." BURSTS`.

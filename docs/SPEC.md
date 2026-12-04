# SpeedX — the bit-exact specification

**Version 0.2 (2026-12-02), the protocol as built.** Licence: CC BY 4.0 — anyone may
implement SpeedX, open or closed. The design and its reasons are in
[PROTOCOL.md](PROTOCOL.md); the measurements in [RESULTS.md](RESULTS.md). This document
says exactly what goes on air, so that a second implementation, written from it alone,
talks to this one.

It was written from the code (`src/speedx`, `src/link`), which is the ground truth; where
PROTOCOL.md says otherwise, §11 lists it. Its long tables (Appendix A), the LDPC base
matrices (Appendix B) and the test vectors (Appendix C) are printed by
`bin/speedx-vectors` from the library itself. `tests/test_spec.cpp` is a second
transmitter written from this document alone (nothing shared with `src/speedx` but the
FFT and the base-matrix table): its bursts equal the library's, sample for sample, on
every profile, for data, increments, short bursts, IQ, floor data and floor short bursts.

**Normative** means a transmitter must do it, or a receiver must accept it, to
interoperate. **Reference** marks what this implementation does where another may differ
(clip-and-filter, receivers' algorithms, timing parameters a station may set).

---

## 1. Conventions

| Item | Rule |
|---|---|
| Bits | 0 or 1. A field of n bits is written most significant bit first. Bytes are sent most significant bit first: bit b of a byte string is bit (7 − b mod 8) of byte ⌊b / 8⌋. |
| Integers in bytes | big-endian (most significant byte first) unless said otherwise. |
| Hex | 0x prefix; bit strings in hex are 4 bits a digit, the first bit the top bit of the first digit. |
| Arithmetic | 32-bit unsigned arithmetic wraps modulo 2^32; `^` XOR, `<<` `>>` logical shifts, `&` AND, `mod` non-negative remainder. |
| Floating point | IEEE 754 double. |
| Symbols | s counts the symbols after the preamble(s): s = 0 is the first header symbol (OFDM) or the first symbol after the floor preamble. Carriers are counted c = 0 … C − 1 from the lowest. |
| Cells | the (s, c) pairs that are not pilots, in order: symbol by symbol, carrier 0 upwards within a symbol. |
| BPSK | bit 0 → +1, bit 1 → −1 (on the real axis). |

## 2. Primitives

### 2.1 xorshift32 and the bit sequences

```
xorshift(s):  s ^= s << 13;  s ^= s >> 17;  s ^= s << 5;  return s      (s: 32 bits, updated)

bitSequence(seed, n):  s = seed;  for i in 0 .. n−1:  s = xorshift(s);  bit[i] = (s >> 11) & 1
```

Seeds (SpeedX's own, chosen by us):

| Seed | Use |
|---|---|
| 0x5C4A86 | OFDM data scrambling |
| 0x5C4A86 ^ 0xA5A5 = 0x5CEF23 | OFDM filler (the bits past the codewords in the last data symbol) |
| 0x5EAD86 | OFDM header scrambling |
| 0x5A0C86 | OFDM short-burst scrambling |
| 0x5BEE86 | pilot values (§2.6) |
| 0xF1005D | the floor symbol and the floor preamble signs (§7.2) |
| 0x5F1C4A | floor data scrambling |
| 0x5F1C4A ^ 0xA5A5 = 0x5FB9EF | floor filler |
| 0x5F1EAD | floor header scrambling |
| 0x5F150C | floor short-burst scrambling |

The first 64 bits of each are in Appendix C.

### 2.2 CRC-16

CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, not reflected, no final
XOR. Per byte d: `c ^= d << 8`, then 8 times `c = c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1`
(16 bits). CRC-16 of ASCII `123456789` = 0x29B1. It is appended most significant bit first.

### 2.3 CRC-32

The usual CRC-32 (IEEE 802.3, as zlib): reflected polynomial 0xEDB88320, initial value
0xFFFFFFFF, final XOR 0xFFFFFFFF. Per byte d: `c ^= d`, then 8 times
`c = c & 1 ? (c >> 1) ^ 0xEDB88320 : c >> 1`; the result is `~c`. CRC-32 of ASCII
`123456789` = 0xCBF43926. In a codeword it is stored big-endian (§5.4).

### 2.4 The convolutional code

Rate 1/2, constraint length K = 7, generators 133 and 171 (octal), terminated with 6
zero bits. For input bits u[0 … n−1] (u[t] = 0 for t < 0 and t ≥ n), for t = 0 … n + 5
the output is the pair

```
c0[t] = u[t] ^ u[t−2] ^ u[t−3] ^ u[t−5] ^ u[t−6]     (133)
c1[t] = u[t] ^ u[t−1] ^ u[t−2] ^ u[t−3] ^ u[t−6]     (171)
```

sent c0[0], c1[0], c0[1], c1[1], …: 2(n + 6) bits. (As a register: a 7-bit register
shifted right, the new bit entering at bit 6; c0 = parity(reg & 0133), c1 = parity(reg & 0171).)
The 56-bit header gives 124 bits; a short burst's 112 bits give 236; a floor short
burst's 152 give 316. Receivers decode it with a soft Viterbi decoder (reference), the
tail forcing the state to 0.

### 2.5 The interleaver's step

For L bits: `interleaveStep(L)` = 1 if L < 3; otherwise a = ⌊L × 0.6180339887⌋ | 1 (the
product in double), then a += 1 while gcd(a, L) ≠ 1; the step is a mod L, or 1 if that
is 0. Input bit i goes to position (i × step) mod L. Examples in Appendix C.

### 2.6 Pilots

Carrier c of symbol s, in a profile with C carriers, is a pilot when

```
c == 0  or  c == C − 1  or  c mod 8 == 2 × (s mod 4)
```

(both edges, and every 8th carrier staggered by 2 each symbol: the pattern repeats every
4 symbols). Its value, ±1 on the real axis:

```
x = 0x5BEE86 ^ ((s + 7) × 2654435761 + c × 40503 + 1)      (32-bit, wrapping)
xorshift(x);  xorshift(x)
pilotValue(s, c) = (x >> 7) & 1 ? −1 : +1
```

Pilots are the same in every profile and level (OFDM header, data and short-burst
symbols, floor header and data symbols); P1, P2 and the floor preamble have none.

### 2.7 Station hash

A 12-bit address from a callsign: FNV-1a over its bytes, upper-cased (a–z → A–Z, nothing
else changed), folded:

```
h = 2166136261
for each byte b of the callsign:  h ^= toupper(b);  h ×= 16777619      (32-bit)
v = (h ^ (h >> 12) ^ (h >> 24)) & 0xFFF
stationHash = v == 0xFFF ? 0xFFE : v
```

0xFFF is "everyone". A station's address is the hash of its callsign as configured; the
KISS TNC (§10) addresses AX.25 stations by their base callsign (no SSID), so a station
should be configured with its base callsign. Examples in Appendix C.

## 3. Profiles and the OFDM grid

### 3.1 Profiles

A profile fixes the sample rate, the FFT size N (spacing = rate / N), the first FFT bin
b0 and the number of carriers C (carrier c sits at (b0 + c) × rate / N Hz), the cyclic
prefixes, and the symbol counts of the header and the short burst:

| Profile | Rate | Form | N | Spacing | b0 | C | Carriers (centres) | CP normal / short | Header symbols H | Short-burst symbols S |
|---|---|---|---|---|---|---|---|---|---|---|
| `hf2750` | 48 000 | real audio | 960 | 50 Hz | 4 | 54 | 200 … 2850 Hz | 240 / 120 | 6 | 11 |
| `hf2300` | 48 000 | real audio | 960 | 50 Hz | 7 | 46 | 350 … 2600 Hz | 240 / 120 | 6 | 11 |
| `hf500` | 48 000 | real audio | 960 | 50 Hz | 25 | 10 | 1250 … 1700 Hz | 240 / 120 | 36 | 66 |
| `hf-robust` | 48 000 | real audio | 1920 | 25 Hz | 12 | 96 | 300 … 2675 Hz | 384 / 384 | 6 | 11 |
| `fm-voice` | 48 000 | real audio | 640 | 75 Hz | 6 | 34 | 450 … 2925 Hz | 48 / 48 | 6 | 11 |
| `fm-data` | 48 000 | real audio | 480 | 100 Hz | 3 | 55 | 300 … 5700 Hz | 48 / 48 | 6 | 11 |
| `sdr-25` | 96 000 | complex | 240 | 400 Hz | 5 | 62 | +2000 … +26 400 Hz | 48 / 48 | 6 | 11 |
| `sdr-50` | 144 000 | complex | 288 | 500 Hz | 6 | 100 | +3000 … +52 500 Hz | 72 / 72 | 6 | 11 |
| `sdr-100` | 252 000 | complex | 252 | 1000 Hz | 5 | 100 | +5000 … +104 000 Hz | 126 / 126 | 6 | 11 |

The band a profile occupies is b0 × rate / N to (b0 + C) × rate / N (e.g. HF-2750
200–2900 Hz). Durations, data cells per symbol and pilot positions: Appendix A. The
floor levels (§7) exist on HF-2750 only. Nothing in a burst names its profile: both
stations must use the same one.

### 3.2 A symbol

A symbol is C complex carrier values X[0 … C−1]. Its time samples, n = 0 … N − 1:

```
u[n] = Σ_{c=0}^{C−1} X[c] · exp(+j 2π (b0 + c) n / N)
```

(only positive-frequency bins are used; every other bin is 0). It is sent with a cyclic
prefix of cp samples in front: u[N − cp], …, u[N − 1], u[0], …, u[N − 1].

* **Real-audio profiles**: the sample sent is Re u[n]. On HF it goes into an SSB
  transmitter on upper sideband: audio frequency f is radio frequency dial + f. On FM it
  is the transmitter's audio (microphone or data port).
* **Complex profiles (SDR)**: the sample sent is u[n] itself, complex baseband at the
  profile's rate, centred on the radio frequency f_c: the RF signal is
  Re{u(t) · e^{j2π f_c t}}, so carrier c is at f_c + (b0 + c) × rate / N. All carriers
  lie above 0 Hz (an SDR's LO leak and DC offset sit at 0).
  **The real form** (reference, an interface convenience): x[n] = Re u[n] at the same
  rate. Because the band lies wholly in (0, rate / 2), the IQ is recovered as
  u = 2 · A(x), A a filter passing 0 < f < rate / 2 only (this implementation: a complex
  linear-phase FIR, `AnalyticFilter` in `src/radio/HackRfRadio.h`, transition
  1.6 × the profile's lowest frequency). What goes on air is the IQ.

The whole burst is scaled by one factor at the end so that its peak is the transmitter's
chosen amplitude (reference: peak |Re| = 0.5 for audio, peak |u| = 0.5 for IQ). The
receiver is insensitive to scale.

### 3.3 Cells and constellations

A symbol's cells (non-pilot carriers) carry `bps` bits each, taken in order:

| bps | Constellation | Mapping |
|---|---|---|
| 1 | BPSK | bit 0 → +1, bit 1 → −1 |
| 2, 4, 6, 8 | QPSK, 16QAM, 64QAM, 256QAM | m = bps / 2 bits per axis: the first m bits (MSB first) give I, the next m give Q. Per axis, the m bits read as a number g are the Gray code of the amplitude index i (g = i ^ (i >> 1), so i = g ^ (g >> 1) ^ (g >> 2) ^ …); the amplitude is (2i − (M − 1)) × k, M = 2^m, k = √(3 / (2 (M² − 1))) (unit average power) |

So per axis with M = 4: bits 00 → −3k, 01 → −k, 11 → +k, 10 → +3k. Note that QPSK here
maps bit 0 to −1/√2 (the opposite sign to BPSK); the floor levels' QPSK (§7.4) maps bit 0
to +1/√2.

## 4. The header

56 bits: 40 bits of fields then their CRC-16.

| Bits | Field | Values |
|---|---|---|
| 2 | version | 0 (a receiver drops anything else) |
| 4 | level | OFDM: 2 … 14 (a short burst: 2). Floor: the floor level 0 … 4 |
| 6 | codewords | 1 … 63; 0 = a short burst |
| 4 | flags | bits 0–1 the kind: 0 data, 1 ACK, 2 broadcast, 3 control; bit 2 (value 4) `kIncrement`; bit 3 (value 8) `kMore` (§9) |
| 12 | source | station hash of the sender |
| 12 | destination | station hash of the receiver, 0xFFF everyone |
| 16 | CRC-16 | over the 40 bits as 5 bytes (bit 0 = top bit of byte 0) |

Coded with the convolutional code (§2.4): 124 bits h[0 … 123]. An OFDM receiver accepts
a header when its CRC holds, version is 0, the level is 2 … 14, and codewords ≥ 1 or the
level is 2. Example: Appendix C.

## 5. The LDPC code

One quasi-cyclic, rate-compatible code (our own design, `tools/ldpc-design.cpp`), at two
lifting sizes z = 64 (K = 1024 information bits) and z = 256 (K = 4096).

### 5.1 The base matrix

50 rows × 66 columns; each entry is −1 (no edge) or a shift h in 0 … z − 1 (the matrix
differs per z: Appendix B).

| Columns | | Rows | |
|---|---|---|---|
| 0 … 15 | information (0 and 1 never sent) | 0 … 3 | the core (rate 8/9 alone) |
| 16 … 19 | core parity p0 … p3 | 4 … 49 | extension rows |
| 20 … 65 | extension parity: column 20 + j belongs to row 4 + j (degree 1, shift 0) | | |

Lifted, each entry h ≥ 0 is a z × z circulant: **check k (0 … z − 1) of row r involves
bit (k + h) mod z of column c**. A codeword is 66 z bits x (column c: x[cz … cz + z − 1])
satisfying every check: the XOR of the bits each check involves is 0.

The core parity entries are the same at both sizes: row 0: p0 at shift 1, p1 at 0;
row 1: p0, p1, p2 at 0; row 2: p2, p3 at 0; row 3: p0 at shift 1, p3 at 0. Extension rows
use only columns 0 … 19 and their own column.

### 5.2 Encoding

Columns 0 … 15 are the K information bits i (column c bit k = i[cz + k]). Then, for
k = 0 … z − 1:

```
s_r[k] = XOR over the information columns c of row r (r = 0 … 3) of x_c[(k + h_rc) mod z]
p0[k]  = s0[k] ^ s1[k] ^ s2[k] ^ s3[k]
p1[k]  = s0[k] ^ p0[(k + 1) mod z]
p2[k]  = s1[k] ^ p0[k] ^ p1[k]
p3[k]  = s2[k] ^ p2[k]
x_{20+j}[k] = XOR over row 4 + j's entries in columns 0 … 19 of x_c[(k + h) mod z]     (j = 0 … 45)
```

**The mother codeword** m is columns 2 … 65 in order, each bit 0 … z − 1: 64 z bits
(4096 at z = 64, 16384 at z = 256), the rate-1/4 code. Columns 0 and 1 are punctured.

### 5.3 Rates and what is sent

A rate num/den sends n = txBits(num, den) bits:

```
txBits(num, den) = min(64 z, max(18 z, ⌈16 z × den / num⌉))
```

(18 z: the core's columns 2 … 19, rate 8/9). Values: Appendix A. A sending of a codeword
starting at offset o (0 the first time) is the n bits

```
m[(o + j) mod 64 z],   j = 0 … n − 1
```

— the mother codeword read as a circle. **Incremental redundancy** (§9.7): a codeword
that failed is sent again from o = the bits sent so far, so it brings new parity; past
the end the bits come round again. A receiver adds the soft values of every sending at
their positions and decodes with the core rows plus every extension row whose parity
column has at least one bit received (reference decoder: layered belief propagation,
sum-product, up to 100 iterations).

Thresholds of the protograph (BI-AWGN, Eb/N0, informative): 3.22 dB at 8/9, 1.14 dB at
2/3, 0.27 dB at 1/2, −0.65 dB at 1/4 (`src/speedx/LdpcTables.cpp` lists every rate).

### 5.4 Codeword packing

A codeword's K information bits are K / 8 bytes:

| Bytes | Content |
|---|---|
| 0 | sequence, 0 … 255 |
| 1–2 | data length, big-endian |
| 3 … 3 + len − 1 | the data |
| … | zeros |
| last 4 | CRC-32 (§2.3) of every byte before them, big-endian |

Information bit b is bit (7 − b mod 8) of byte ⌊b / 8⌋. A codeword's capacity is
K / 8 − 7 bytes: 121 at z = 64, 505 at z = 256. A receiver takes a codeword when its
CRC-32 holds and its length is at most the capacity.

## 6. OFDM bursts

### 6.1 Structure

```
P1 | P2 | header: H symbols | data: D symbols
```

P1, P2 and the header symbols use the normal prefix; data symbols use the level's
prefix (short on levels 12–14). Duration in samples:

```
(2 + H) × (cpN + N) + D × (cp + N)
```

### 6.2 P1 and P2

**P1** (detection and frequency offset by Schmidl-Cox): only the carriers on even
absolute bins (b0 + c even), so the symbol's two halves repeat. With f = b0 mod 2 (the
first such carrier) and L = ⌊(C − f + 1) / 2⌋, for c = f, f + 2, …, < C and m = (c − f) / 2:

```
X[c] = √2 · exp(−jπ m (m + 1) / L);   every other carrier 0
```

**P2** (timing, the first channel estimate): every carrier,

```
X[c] = exp(−jπ c² / C)
```

### 6.3 Header symbols

Symbols s = 0 … H − 1: pilots at their pilot positions (§2.6); the k-th header cell
(counted over the header symbols' cells, k = 0, 1, …) is BPSK of

```
h[k mod 124] ^ r[k mod 1024],    r = bitSequence(0x5EAD86, 1024)
```

— the coded header repeated as often as the cells allow (HF-2750: 273 cells, 2.2
times; HF-500's 36 symbols: 252 cells).

### 6.4 Data symbols

For a burst of codewords w = 0 … W − 1 (1 ≤ W ≤ 63) at a level (bps, rate, z; §6.6):

1. **Coded bits**: each codeword packed (§5.4), encoded (§5.2), and its n = txBits bits
   from its offset (§5.3) taken; the codewords' bits concatenated in order:
   `coded` (W × n bits).
2. **Symbols**: D = the fewest data symbols (s = H, H + 1, …) whose cells hold
   ⌈len(coded) / bps⌉; L = (their cells) × bps.
3. **Interleaving and filler**: with a = interleaveStep(L) and
   f = bitSequence(0x5CEF23, L): for i = 0 … L − 1,
   `bits[(i × a) mod L] = i < len(coded) ? coded[i] : f[i]`.
4. **Scrambling**: `bits[i] ^= q[i]`, q = bitSequence(0x5C4A86, L).
5. **Mapping**: the cells of symbols s = H … H + D − 1, in order, take bps bits each
   (§3.3); pilots at their positions.

The header's codewords field is W. A receiver reverses this (soft values, the same
interleaver and scrambling) and decodes each codeword's n values; an increment burst's
codewords (flag `kIncrement`) are not decoded alone but their soft values added to what
the link kept (§9.7).

### 6.5 Clip-and-filter (reference, recommended)

To lower the peak-to-average ratio, every header and data symbol (not P1, P2) is, after
its cells are set and before it is sent, clipped and filtered twice:

```
repeat 2 times:
    u = the symbol's samples (§3.2, unscaled)
    A = sqrt( (1/N) Σ (Re u[n])² ) × 10^(PAPR / 20)
    y[n] = min(A, max(−A, Re u[n]))                  (real)
    Y[k] = Σ_n y[n] exp(−j 2π k n / N)
    X[c] = Y[b0 + c] × 2 / N      for every cell c; pilots unchanged
```

PAPR (of the real waveform; its envelope's is about 3 dB lower): 8.5 dB for the header
and BPSK/QPSK, 10 dB 16QAM, 11 dB 64QAM, 12 dB 256QAM. Complex profiles use the same
rule (on the real part). A receiver does not depend on it — the change to the cells is
a small distortion it sees as noise — so a transmitter may use another PAPR reduction or
none; to reproduce the sample vectors of Appendix C it must do exactly this.

### 6.6 Levels

| Level | Cells | Code rate | z | n (bits a codeword) | Capacity (bytes) | Prefix |
|---|---|---|---|---|---|---|
| 2 | BPSK | 1/4 | 64 | 4096 | 121 | normal |
| 3 | QPSK | 1/3 | 64 | 3072 | 121 | normal |
| 4 | QPSK | 1/2 | 64 | 2048 | 121 | normal |
| 5 | 16QAM | 1/3 | 64 | 3072 | 121 | normal |
| 6 | 16QAM | 2/5 | 64 | 2560 | 121 | normal |
| 7 | 16QAM | 1/2 | 256 | 8192 | 505 | normal |
| 8 | 16QAM | 2/3 | 256 | 6144 | 505 | normal |
| 9 | 16QAM | 3/4 | 256 | 5462 | 505 | normal |
| 10 | 64QAM | 2/3 | 256 | 6144 | 505 | normal |
| 11 | 64QAM | 3/4 | 256 | 5462 | 505 | normal |
| 12 | 64QAM | 5/6 | 256 | 4916 | 505 | short |
| 13 | 256QAM | 3/4 | 256 | 5462 | 505 | short |
| 14 | 256QAM | 7/8 | 256 | 4682 | 505 | short |

The same levels on every profile ("short" is the profile's short prefix, which on
HF-Robust, FM and SDR equals the normal one). Durations and net rates: Appendix A.

### 6.7 Short bursts

For ACKs and control messages: 12 bytes under a CRC-16, convolutionally coded.

* Header: level 2, codewords 0, the flags, source and destination given.
* Payload: the 12 bytes (96 bits, MSB first), then the CRC-16 of the 12 bytes: 112
  bits; coded (§2.4): 236 bits `c`.
* Data symbols: exactly S (11; HF-500 66), s = H … H + S − 1, BPSK (level 2's normal
  prefix); L = their cells; cell i carries `c[i mod 236] ^ q[i]`,
  q = bitSequence(0x5A0C86, L). No interleaver.

Duration (2 + H + S) × (cpN + N) samples: 0.475 s on HF-2750, 2.6 s on HF-500
(Appendix A). A receiver adds the soft values of the repetitions, decodes (Viterbi) and
keeps the 12 bytes when the CRC-16 holds.

## 7. Floor levels (HF-2750)

Bursts for signals far below the noise, on HF-2750's grid (N = 960, b0 = 4, C = 54,
cp = 240 on every symbol, 1200 samples = 25 ms a symbol), with a preamble of their own.

### 7.1 Levels

All use the LDPC code at z = 64, rate 1/4 (n = 4096, the whole mother codeword), each
coded bit sent `repeat` times:

| Level | Cells | Repeat | Effective rate | Preamble Np | One codeword a burst | Capacity (bytes) |
|---|---|---|---|---|---|---|
| F0 | BPSK | 12 | 1/48 | 40 | yes | 117 |
| F1 | BPSK | 6 | 1/24 | 32 | yes | 117 |
| F2 | BPSK | 4 | 1/16 | 24 | yes | 117 |
| F3 | BPSK | 1.5 | 1/6 | 16 | no (1 … 63) | 121 |
| F4 | QPSK | 1 | 1/4 | 16 | no (1 … 63) | 121 |

A codeword sends per = ⌈repeat × n⌉ bits: bit t (t = 0 … per − 1) of codeword w is
m_w[(o_w + (t mod n)) mod 4096] (o_w its offset): "fractions allowed" — F3 sends the
4096 bits and then the first 2048 again.

### 7.2 The floor symbol and the preamble

The floor symbol: s = 0xF1005D; for c = 0 … 53: q = (xorshift(s) >> 9) & 3,
F[c] = exp(j(π/4 + q π/2)) (QPSK on every carrier; q values in Appendix A).

Each level's signs ±1, Np of them; a short burst's preamble has signs of its own:

```
x = 0xF1005D ^ (0x9E3779B9 × (level + 1 + (short ? 16 : 0)))     (32-bit)
xorshift(x) four times (discarded)
for j = 0 … Np − 1:  sign[j] = (xorshift(x) >> 13) & 1 ? −1 : +1
```

Preamble symbol j (j = 0 … Np − 1) is X[c] = sign[j] × F[c]. The signs tell the level and
whether it is a short burst; the receiver correlates with F and adds the Np
correlations coherently with each pattern (Appendix A lists them).

### 7.3 Symbols and scaling

Every symbol after the preamble (s = 0, 1, …) has HF-2750's pilots and pilot values
(§2.6). Symbols are built as in §3.2 (the reference divides u by N: a scale only), the
real part sent, with no clip-and-filter; the whole burst is scaled to its peak.

### 7.4 Floor data bursts

**Header cells** (F3, F4 only): the header (§4; level = the floor level 3 or 4,
codewords = W) coded, 124 bits h, repeated over the header cells. Their number:

```
need  = 124 × max(4, ⌈repeat × den / num / bps⌉)          F3: 744, F4: 496
hs    = the fewest symbols from s = 0 whose cells hold `need`
Hc    = the cells of symbols 0 … hs − 1                    F3: 774 (17 symbols), F4: 500 (11)
```

(F0–F2: need = 0, hs = 0, Hc = 0.) The header cells are spread evenly over the first
codeword's span (a fade cannot take them all):

```
region = hs + (the fewest symbols from s = hs whose cells hold ⌈per / bps⌉)
Rc     = the cells of symbols 0 … region − 1
cell number ⌊(i + 0.5) × Rc / Hc⌋ (counted over the burst's cells from 0) is header cell i,  i = 0 … Hc − 1
```

Header cell i carries BPSK of `h[i mod 124] ^ r[i]`, r = bitSequence(0x5F1EAD, Hc).
Every other cell is a data cell.

**Data**: W codewords (1 on F0–F2):

1. The symbols: S = the fewest symbols from s = 0 whose cells hold
   Hc + ⌈W × per / bps⌉, and at least `region`; L = (their cells − Hc) × bps.
2. For i = 0 … L − 1: b = i < W × per ? (bit i mod per of codeword ⌊i / per⌋, §7.1)
   : f[i], f = bitSequence(0x5FB9EF, L); `bits[(i × a) mod L] = b`, a = interleaveStep(L).
3. `bits[i] ^= q[i]`, q = bitSequence(0x5F1C4A, L).
4. The data cells, in order, take the bits: BPSK (F0–F3), or QPSK on F4 —
   (b0 ? −1 : +1, b1 ? −1 : +1) / √2, bit 0 → +1/√2 on each axis.

Duration (Np + S) × 1200 samples (Appendix A: F4 one codeword 1.8 s, F0 28.0 s).

### 7.5 F3 and F4: the header

A receiver decodes the header from its cells (soft values of the repetitions added,
Viterbi, CRC-16) and accepts it when version = 0, level = the level its preamble told,
and codewords ≥ 1.

### 7.6 F0, F1, F2: the header inside the codeword

These levels have no header cells: a burst is one codeword whose data starts with 4
bytes holding the header's fields (the level comes from the preamble, codewords is 1):

| Byte | Bits |
|---|---|
| 0 | version (2, top) · flags (4) · 0 (2) |
| 1 | source bits 11–4 |
| 2 | source bits 3–0 (top) · destination bits 11–8 |
| 3 | destination bits 7–0 |

then up to 117 bytes of data; the codeword's length field counts the 4 bytes. A receiver
takes the burst only when the codeword's CRC-32 holds.

### 7.7 Floor short bursts

At any floor level, for ACKs and control messages below the OFDM short burst's reach:

* Bits: the header's first 40 bits (level = the floor level, codewords = 0, the flags,
  source, destination), the 12 bytes (96 bits): 136 bits = 17 bytes; then the CRC-16 of
  those 17 bytes: 152 bits; coded: 316 bits c.
* Cells: `need = 316 × max(4, ⌈2 × repeat × den / num / bps⌉)`; S = the fewest symbols
  from s = 0 whose cells hold it; L = their cells. Cell i carries BPSK (on every floor
  level, F4 included) of `c[i mod 316] ^ q[i]`, q = bitSequence(0x5F150C, L).
* The preamble with the level's short-burst signs.

Durations: F4 1.1 s, F3 2.5 s, F2 6.175 s, F1 9.15 s, F0 17.675 s. A receiver checks the
CRC-16, version 0, the level = the preamble's, codewords 0.

## 8. What a receiver checks (summary)

| Burst | Accepted when |
|---|---|
| OFDM, data / broadcast | header CRC-16, version 0, level 2 … 14, codewords ≥ 1; each codeword its CRC-32 and length ≤ capacity |
| OFDM short | header as above with codewords 0 and level 2; payload CRC-16 |
| Floor F3, F4 | header CRC-16, version 0, its level = the preamble's, codewords ≥ 1; each codeword as above |
| Floor F0–F2 | the codeword's CRC-32 (the header fields inside) |
| Floor short | CRC-16 over header bits and payload; version 0; level = the preamble's; codewords 0 |

How it finds bursts (Schmidl-Cox on P1 over ±half a spacing, P2 by correlation, the floor
preamble by coherent correlation over ±50 Hz) and estimates the channel is the
receiver's business; `src/speedx/Ofdm.cpp` and `Floor.cpp` are one way.

## 9. The link layer

Everything here rides on the bursts above. A station's link layer is `sxlink::Engine`
(`src/link/Engine.cpp`); defaults are this implementation's.

### 9.1 Burst kinds

| Kind (flags & 3) | Burst | Carries | Answered by |
|---|---|---|---|
| 0 data | OFDM or floor, codewords ≥ 1, to one station | slots (§9.3) | an ACK (or RESET without a session) |
| 1 ACK | short burst | §9.4 | — |
| 2 broadcast | OFDM or floor, codewords ≥ 1, destination 0xFFF | entries (§9.6) | — |
| 3 control | short burst | §9.5 | CALL → ACCEPT |

Flag bit 2 `kIncrement` (data): the burst begins with increments (§9.7). Flag bit 3
`kMore` (data): the sender has more for this station after this burst (datagrams queued,
or slots not in it). A station ignores bursts from its own hash, short bursts whose CRC
fails and bursts whose header fails.

### 9.2 Addresses and datagrams

Source and destination are station hashes (§2.7). A datagram to a station is 1 … 65535
bytes, reliable and in order, within a session (§9.8); a broadcast datagram 1 … 4000
bytes, once, to everyone.

### 9.3 The stream, slots and data codewords

Per pair of stations and direction, the datagrams form a byte stream, each as
[length, 2 bytes big-endian][bytes]. A datagram starts only where at least 3 bytes are
left in the current slot; otherwise the slot ends in zeros. The stream is cut into
**slots of 116 bytes**, numbered from 0 (32-bit at each end; the session's start
resets it). A slot's unused end is zeros (a zero length also ends a slot for the reader).

A data codeword carries 1 slot (z = 64 levels and the floor levels) or up to 4
(z = 256 levels), each as [slot number & 0xFF][116 bytes]: data 117, 234, 351 or 468
bytes. Its sequence byte is its first slot's number & 0xFF (so the same slots make the
same codeword, which increments need). The receiver places a slot with byte d at
expect + ((d − expect) & 0xFF) when that difference is below 128 (else it is an old one
again, ignored), keeps it, and delivers the stream in order from `expect`. A sender has
at most `window` (64) slots in flight: new slots only while
nextSlot − (the lowest slot not acknowledged) < 64.

### 9.4 ACK

A short burst (kind 1), destination the data's sender, 12 bytes:

| Byte | Content |
|---|---|
| 0 | the next slot expected (`expect`) & 0xFF |
| 1–8 | bitmap, 64 bits big-endian: bit 63 − i (byte 1 bit 7 first) = slot expect + 1 + i received |
| 9 | the SNR the data burst was heard at: clamp(⌊(dB + 20) × 4 + 0.5⌋, 0, 255) |
| 10 | hold, 0.1 s steps: clamp(⌈hold × 10⌉, 0, 255) — when the data burst had `kMore`: ackGap + the length of a burst like it (same level, same codeword count) + ackGap + its answer's length; else 0 |
| 11 | 0 |

The sender reads `expect` relative to its lowest unacknowledged slot (base):
expect = base + ((byte0 − base) & 0xFF), ignoring the ACK if that exceeds its next slot;
it frees every slot below expect and every slot the bitmap marks; the burst's other
slots are sent again first. The SNR becomes the peer's report (§9.9).

**How an answer is sent** (ACK, ACCEPT, RESET): ackGap after the burst answered ends;
after OFDM, as an OFDM short burst; after a floor burst, as a floor short burst at the
burst's level — or, when the SNR heard less 3 dB allows, at the fastest floor level faster
than the burst's whose ladder threshold (§9.9) is at most it, or as an OFDM short burst when it is 0 dB or
more. A newer answer to the same station replaces an older one not yet sent; one more
than 1 s late is dropped.

### 9.5 Control messages

Short bursts of kind 3, 12 bytes:

| Byte | Content |
|---|---|
| 0 | type: 1 CALL, 2 ACCEPT, 3 RESET, 4 BYE (others: ignored) |
| 1 | session id, 1 … 255 (RESET: 0) |
| 2–7 | the sender's callsign: 7 characters × 6 bits, the first in the top bits of byte 2, the last 6 bits 0 |
| 8 | ACCEPT: the SNR the CALL was heard at, as the ACK's byte 9; the other types carry 0 dB encoded the same way (0x50), unused |
| 9–11 | the tag of a signed session (§9.5.1), else 0 |

Callsign characters: 0 none (ends the callsign; shorter ones are padded with 0), 1–26
A–Z (a–z sent as upper case), 27–36 0–9, 37 '/', 38 '-'; any other character is sent as 0, which ends the callsign for the reader. A callsign is at most 7 characters (more are cut).
Example: Appendix C.

#### 9.5.1 Signed sessions (optional)

Stations sharing a key sign every control message:

```
input = bytes 0–8 of the message | source hash (2 bytes) | destination hash (2 bytes) | UTC minute (4 bytes)
tag   = the first 3 bytes of HMAC-SHA-256(key, input)          → bytes 9, 10, 11
```

All big-endian; the UTC minute is ⌊seconds since 1970-01-01 00:00 UTC / 60⌋ as 32 bits;
the key is its bytes (HMAC as RFC 2104: keys over 64 bytes hashed first). A receiver
with a key accepts a control message only when the tag matches for its minute m, m ± 1
or m ± 2, and ignores it otherwise. Signed, not encrypted (amateur rules). Data, ACK and
broadcast bursts are not signed. Example: Appendix C.

### 9.6 Broadcasts

Kind 2 to 0xFFF, at the broadcast rung (default ladder index 4: F4 on HF-2750). Each
codeword holds entries [length, 2 bytes: bits 0–14 the length, bit 15 "continues in the
next codeword"][bytes]; entries never cross codewords (an entry starts only where ≥ 3
bytes are left); a datagram ends in the burst it starts in (the burst grows past its
usual length for it, up to 63 codewords; one that cannot fit at the rung is dropped).
Codeword sequence = its index in the burst. Never answered. A receiver delivers each
whole datagram and should drop every piece of a datagram one of whose codewords failed
(the reference receiver, `Engine::onBroadcast`, delivers the tail of such a datagram as
if it were whole: §11).

### 9.7 Incremental redundancy

A data codeword's bits come from its mother codeword at its offset (§5.3). When an ACK
leaves slots of the last data burst missing, the codewords holding them (each with the
mother bits sent so far, `sent`) are **pending**. The next data burst to that station,
when it is at a rung of the same LDPC size (z) and not a one-codeword rung:

* carries `kIncrement` and starts with every pending codeword, in their order, each the
  same slots (so the same information bits) sent from offset = `sent` (then
  sent += the rung's n);
* may be up to `harqStep` (2) rungs faster than the data's rung, at the same z (shorter:
  a codeword that just missed needs only a little more); then nothing else follows;
* otherwise new codewords may follow (slots to send again first, then new slots) — but
  only if every pending codeword fitted.

The receiver keeps the soft values of every codeword of the last data burst that failed,
in order (the "kept" list, z per entry). In a burst with `kIncrement`, codeword i for
i < (the number kept) completes kept codeword i: its soft values are added to the kept
ones at positions (received so far + j) mod 64 z, and the sum decoded; the burst's later
codewords are new. What still fails, and every new codeword that failed, becomes the new
kept list (a codeword that decoded where it was heard, or a kept entry of another z,
holds its place). After a timeout, or when the rate moves to another z, the slots go
again as new codewords from offset 0.

### 9.8 Sessions

Data to a station goes only within a session; broadcasts need none. Per peer the state is
0 (none), 1 (calling) or 2 (connected), with a session id.

| Event | Action |
|---|---|
| send() to a station with no session | state 1, a random session id 1 … 255; CALL (after a random 0 … `callJitter` (1 s) wait for a session's first CALL) |
| CALL sent | a short burst at the peer's rung (§9.9): a floor short burst at that floor level, or an OFDM short burst if the rung is OFDM; awaits the ACCEPT until CALL end + ackGap + the CALL's length + ackGrace |
| CALL heard, we are calling it too and our hash is lower | ignored (our CALL stands) |
| CALL heard, otherwise | if not connected with this id: both directions start afresh (below) with the CALL's id; state 2, margin 3 dB; answer ACCEPT (same id, our callsign, the SNR heard) |
| ACCEPT heard, we called it with this id | state 2; the SNR in it is the peer's first report; margin 3 dB |
| CALL unanswered | margin + 2 dB (the next CALL goes one floor level lower), back off a random 0 … max(4 slot times, (the CALL's length + ackGap) × 2^min(retries, 2)); the 8th (`maxCalls`) unanswered: the queue for that station dropped, state 0 |
| data heard without a session (state ≠ 2) | answer RESET (session 0) instead of an ACK |
| RESET heard (state ≠ 0) | start afresh; state 1 with a new random id if anything is queued, else 0 |
| BYE heard (connected, same id) | start afresh; state 1 with a new id if anything is queued, else 0 |
| disconnect, or idle | BYE (connected), then state 0 and what was queued for it dropped; a session with nothing queued or in flight and nothing sent or heard for `idleTimeout` (live 600 s; 0 never) is closed with a BYE |

**Starting afresh**: slots numbered from 0 again both ways, what was received and kept
forgotten, pending answers to that station dropped, and every datagram not known
delivered (its last slot not acknowledged) queued again whole, ahead of the rest — a
datagram may come twice across a restart, never lost or reordered.

### 9.9 Rate

Per peer, the rung index is the fastest whose threshold + margin ≤ SNR (index 0 if
none), from the peer's ladder (Appendix A: HF-2750 F0–F4 then OFDM 3–14; HF-2300,
HF-500, HF-Robust, FM and SDR OFDM levels only), where SNR is:

* the last SNR the peer reported (an ACK's byte 9, an ACCEPT's byte 8), else
* the SNR this station heard the peer at, else
* the start rung's threshold + 3 dB (start rung: ladder index 4, F4 on HF-2750; the live
  program uses 0 on the other profiles).

The margin starts at 3 dB; after an ACK with no slot of the burst lost it falls 0.5 dB
(not under 1); with losses it rises 1.5 dB if a third or more of the burst's slots were
lost, else 0.75; a timeout adds 2 dB; at most 12 dB. Thresholds are SNR in 2.5 kHz at
which about 90 % of codewords arrive (measured; docs/RESULTS.md). A data burst has as
many codewords as fit in `maxBurst` (4 s) of air — `maxBurstAlone` (8 s) while no station
other than the peer has been heard for a minute — at least 1, at most 63 (1 on F0–F2).

### 9.10 Channel access and timing

| Rule | Reference value |
|---|---|
| ackGap: from a burst's end to its answer | 0.3 s (live program 0.5 s) |
| ackGrace: added to an answer's expected end before it counts as lost | 0.6 s (live 1.0 s) |
| slotTime, persistence P (KISS) | 0.1 s, 128 |
| A data burst heard (any destination) reserves the channel until | its end + ackGap + its answer's length (at its level) + 0.2 s |
| An ACK heard | its end + 0.2 s, + its hold (byte 10) when it is for another station |
| A CALL heard | its end + ackGap + its length + 0.2 s (its ACCEPT) |
| An ACCEPT for another station | its end + ackGap + maxBurst + ackGap + its length + 0.2 s (the caller's first data burst) |
| Any other burst | its end + 0.2 s |
| Answers (ACK, ACCEPT, RESET) | sent at their time whatever the channel |
| Contending | when the receiver senses no carrier and no reservation runs: wait ackGap + slotTime, then each slotTime transmit with probability p = min((P + 1) / 256, 1 / (1 + the stations heard in the last minute)) |
| The turn | a station that has just sent an ACK may send its own burst from ackGap to ackGap + slotTime after its end, without contending, if no carrier |
| A data burst's ACK missing | by burst end + ackGap + answer + ackGrace: margin + 2 dB, its slots to send again, back off a random whole number 0 … 4 × 2^min(retries, 5) of slot times; after `maxRetries` (20) timeouts in a row the peer's queue is dropped and its session ends |
| Order | round robin over the broadcast queue and the peers with something to send (a BYE, a CALL, or data) |

An answer is expected ackGap after the burst ends; stations with different ackGaps
interoperate while the answerer's gap is within the asker's ackGap + ackGrace.

### 9.11 Parameters (reference defaults)

| Parameter | Default | Live program (`speedx`) |
|---|---|---|
| slotTime / persistence | 0.1 s / 128 | settings `slot_time`, `persistence` |
| ackGap / ackGrace | 0.3 / 0.6 s | 0.5 / 1.0 s |
| maxBurst / maxBurstAlone | 4 / 8 s | `max_burst` |
| window | 64 slots | |
| maxRetries / maxCalls | 20 / 8 | |
| startRung / broadcastRung | 4 / 4 | 0 / 0 on profiles other than HF-2750 |
| harq / harqStep | on / 2 | |
| idleTimeout / callJitter | 0 / 1 s | 600 / 1 s |
| authKey | none | `auth_key` |
| ACK holds and ACCEPT reservations (hidden stations) | on | |

## 10. KISS mapping

SpeedX is a KISS TNC (TCP, any number of clients, and a pseudo-terminal): FEND 0xC0,
FESC 0xDB, TFEND 0xDC, TFESC 0xDD; the type byte's high nibble the port (only 0 is
used), low nibble the command.

| KISS from a client | SpeedX |
|---|---|
| data (0) frame, AX.25 UI (control byte & 0xEF == 0x03, after the address field ending at the first address byte with bit 0 set) | a broadcast of the whole AX.25 frame |
| data frame, any other AX.25 frame | a datagram of the whole frame, reliably, to stationHash(the AX.25 destination's base callsign: its 6 characters, each byte >> 1, spaces dropped; the SSID ignored) |
| data frame with no readable destination | a broadcast |
| P (2), SLOTTIME (3, in 10 ms) | the channel access's persistence and slot time |
| TXDELAY, TXTAIL, FULLDUPLEX, SETHARDWARE | accepted, ignored |

Every datagram and broadcast delivered goes to every client as a KISS data frame on
port 0. One modem serves every SSID of a station; AX.25 above sorts them out.

## 11. Notes: PROTOCOL.md against the code

The code is the ground truth. Where PROTOCOL.md (the design document) differs:

| PROTOCOL.md | As built (this document) |
|---|---|
| §3.2: the preamble is "two symbols of a Zadoff-Chu sequence" | P1 is a chirp on the even absolute bins only, P2 a chirp on every carrier (§6.2) |
| §3.2: header "1-2 symbols", "BPSK, rate 1/4"; fields include profile, session id, sequence numbers | 6 symbols (HF-500 36), BPSK, the K = 7 rate-1/2 code repeated over the cells (HF-2750: 124 coded bits in 273 cells, 56 bits in all, about rate 1/5); fields: version, level, codewords, flags, source, destination (§4). No profile field: both ends must use the same profile |
| §3.2: pilots "every 4th carrier, shifted every symbol (about 8 %)" | every 8th carrier, shifted by 2 each symbol (period 4), plus both edges: 8–9 of 54 carriers on HF-2750 (about 16 %) |
| §3.3: levels 2–11 (BPSK 1/4 … 256QAM 7/8) | levels 2–14 (§6.6); the table there is the original estimate |
| §3.4: PAPR about 5–6 dB (BPSK/QPSK), 8–9 dB (64/256QAM) | clip-and-filter at 8.5 / 10 / 11 / 12 dB on the real waveform (§6.5) |
| §4: "decoded with layered normalised min-sum"; deflate compression | the reference decoder uses layered sum-product (min-sum available); no compression is built |
| §5: the ACK carries "SNR per carrier group, the LDPC margin, the level it recommends"; rate "up after N clean frames"; ID frames every 10 minutes | the ACK carries one SNR, a 64-slot bitmap and a hold (§9.4); the rate is threshold + margin (§9.9); no ID frames are built (the callsigns are in CALL / ACCEPT only) |
| §5.1: "a host announces the length of its burst"; SSID in the header | no announcement: the reservation follows from the header (level, codewords); addresses are 12-bit hashes of the base callsign, no SSID |
| §5.2: the ACCEPT is sent "as the CALL came (the same floor level, or OFDM)" | the ACCEPT (and RESET) follow the same rule as ACKs: after a floor CALL heard well, a faster floor level or an OFDM short burst (§9.4) |
| §5.2: the mother codeword is "63-64 columns of z bits" | exactly 64 columns (66 less the 2 punctured) |
| §5.2: broadcasts "sent at F4 by default" | on HF-2750; on other profiles the default index 4 is OFDM level 6 in the engine, and the live program uses index 0 (level 2) |
| §5.2: "after maxRetries (20) in a row the peer's queue is dropped" | on the 21st timeout in a row (more than 20) |

Found in the code while writing this (left for the owner, not changed here):

* `Engine::onBroadcast`: after a failed codeword the next codeword's first entry, when it
  is the last piece of a datagram that began in the failed one, is delivered as a whole
  datagram (a truncated broadcast reaches the client). A receiver should drop it.

Code comments that differ: `src/link/Engine.h` says the margin "rises on losses (1 dB)"
(it rises 0.75 or 1.5 dB, §9.9); `src/speedx/Ofdm.h` names a "docs/SPEEDX.md" that is
now docs/PROTOCOL.md.

## 12. Checking an implementation

* `bin/speedx-vectors [tables | matrices | vectors]` prints Appendices A, B and C from the
  library.
* `tests/test_spec.cpp` (`make test`): a transmitter written from this document; its
  bursts must equal the library's (max difference under 1e-6 of a 0.5 peak; found
  1.5e-8, float rounding). It also pins Appendix C's vectors.
* For another implementation: match Appendix C's bit vectors exactly; match the burst
  samples within about 1e-5 (floating point and FFTs differ; the SHA-256 values check
  only against this implementation on a similar platform); then decode this
  implementation's bursts (`speedx decode` reads a WAV) and have it decode yours.

---

# Appendix A — generated tables

Printed by `bin/speedx-vectors tables`.

### Profiles (generated)

| Profile | Rate (S/s) | Form | N (FFT) | Spacing (Hz) | First bin | Carriers | Band (Hz) | CP normal | CP short | Symbol (ms, normal CP) | Header symbols | Short-burst data symbols | Short burst (s) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `hf2750` | 48000 | real audio | 960 | 50 | 4 | 54 | 200-2900 | 240 (5 ms) | 120 (2.5 ms) | 25 | 6 | 11 | 0.4750 |
| `hf2300` | 48000 | real audio | 960 | 50 | 7 | 46 | 350-2650 | 240 (5 ms) | 120 (2.5 ms) | 25 | 6 | 11 | 0.4750 |
| `hf500` | 48000 | real audio | 960 | 50 | 25 | 10 | 1250-1750 | 240 (5 ms) | 120 (2.5 ms) | 25 | 36 | 66 | 2.6000 |
| `hf-robust` | 48000 | real audio | 1920 | 25 | 12 | 96 | 300-2700 | 384 (8 ms) | 384 (8 ms) | 48 | 6 | 11 | 0.9120 |
| `fm-voice` | 48000 | real audio | 640 | 75 | 5 | 35 | 375-3000 | 48 (1 ms) | 48 (1 ms) | 14.3333 | 6 | 11 | 0.2723 |
| `fm-data` | 48000 | real audio | 480 | 100 | 3 | 55 | 300-5800 | 48 (1 ms) | 48 (1 ms) | 11 | 6 | 11 | 0.2090 |
| `sdr-25` | 96000 | complex (IQ) | 240 | 400 | 5 | 62 | 2000-26800 | 48 (0.5 ms) | 48 (0.5 ms) | 3 | 6 | 11 | 0.0570 |
| `sdr-50` | 144000 | complex (IQ) | 288 | 500 | 6 | 100 | 3000-53000 | 72 (0.5 ms) | 72 (0.5 ms) | 2.5 | 6 | 11 | 0.0475 |
| `sdr-100` | 252000 | complex (IQ) | 252 | 1000 | 5 | 100 | 5000-105000 | 126 (0.5 ms) | 126 (0.5 ms) | 1.5 | 6 | 11 | 0.0285 |

### Data cells per symbol (generated)

Symbol s counted from the first header symbol; the pattern repeats every 4 symbols.

| Profile | s mod 4 = 0 | 1 | 2 | 3 | Pilots, s mod 4 = 0 |
|---|---|---|---|---|---|
| `hf2750` | 46 | 45 | 45 | 46 | 0,8,16,24,32,40,48,53 |
| `hf2300` | 39 | 38 | 38 | 39 | 0,8,16,24,32,40,45 |
| `hf500` | 7 | 7 | 7 | 7 | 0,8,9 |
| `hf-robust` | 83 | 82 | 82 | 82 | 0,8,16,24,32,40,48,56,64,72,80,88,95 |
| `fm-voice` | 29 | 29 | 29 | 29 | 0,8,16,24,32,34 |
| `fm-data` | 47 | 46 | 46 | 47 | 0,8,16,24,32,40,48,54 |
| `sdr-25` | 53 | 52 | 52 | 53 | 0,8,16,24,32,40,48,56,61 |
| `sdr-50` | 86 | 85 | 86 | 86 | 0,8,16,24,32,40,48,56,64,72,80,88,96,99 |
| `sdr-100` | 86 | 85 | 86 | 86 | 0,8,16,24,32,40,48,56,64,72,80,88,96,99 |

### OFDM levels (generated)

| Level | Name | Bits a cell | Rate | z | K (info bits) | n (bits sent) | Capacity (bytes) | Prefix |
|---|---|---|---|---|---|---|---|---|
| 2 | BPSK 1/4 | 1 | 1/4 | 64 | 1024 | 4096 | 121 | normal |
| 3 | QPSK 1/3 | 2 | 1/3 | 64 | 1024 | 3072 | 121 | normal |
| 4 | QPSK 1/2 | 2 | 1/2 | 64 | 1024 | 2048 | 121 | normal |
| 5 | 16QAM 1/3 | 4 | 1/3 | 64 | 1024 | 3072 | 121 | normal |
| 6 | 16QAM 2/5 | 4 | 2/5 | 64 | 1024 | 2560 | 121 | normal |
| 7 | 16QAM 1/2 | 4 | 1/2 | 256 | 4096 | 8192 | 505 | normal |
| 8 | 16QAM 2/3 | 4 | 2/3 | 256 | 4096 | 6144 | 505 | normal |
| 9 | 16QAM 3/4 | 4 | 3/4 | 256 | 4096 | 5462 | 505 | normal |
| 10 | 64QAM 2/3 | 6 | 2/3 | 256 | 4096 | 6144 | 505 | normal |
| 11 | 64QAM 3/4 | 6 | 3/4 | 256 | 4096 | 5462 | 505 | normal |
| 12 | 64QAM 5/6 | 6 | 5/6 | 256 | 4096 | 4916 | 505 | short |
| 13 | 256QAM 3/4 | 8 | 3/4 | 256 | 4096 | 5462 | 505 | short |
| 14 | 256QAM 7/8 | 8 | 7/8 | 256 | 4096 | 4682 | 505 | short |

### Burst durations, HF-2750 (generated)

Seconds for 1, 4 and 16 codewords, and the net rate at 16.

| Level | 1 cw (s) | 4 cw (s) | 16 cw (s) | net bps at 16 |
|---|---|---|---|---|
| 2 | 2.4750 | 9.2250 | 36.2250 | 428 |
| 3 | 1.0500 | 3.6000 | 13.7250 | 1128 |
| 4 | 0.7750 | 2.4750 | 9.2250 | 1679 |
| 5 | 0.6250 | 1.9000 | 6.9750 | 2221 |
| 6 | 0.5750 | 1.6250 | 5.8500 | 2648 |
| 7 | 1.3500 | 4.7250 | 18.2250 | 3547 |
| 8 | 1.0500 | 3.6000 | 13.7250 | 4710 |
| 9 | 0.9750 | 3.2250 | 12.2250 | 5288 |
| 10 | 0.7750 | 2.4750 | 9.2250 | 7007 |
| 11 | 0.7250 | 2.2250 | 8.2250 | 7859 |
| 12 | 0.6275 | 1.8425 | 6.7025 | 9644 |
| 13 | 0.5375 | 1.5725 | 5.6225 | 11497 |
| 14 | 0.4925 | 1.3700 | 4.8350 | 13369 |

### Floor levels (generated)

| Level | Cells | Repeat | Bits a codeword sent (n x repeat) | Preamble Np | Window | One codeword a burst | Header cells (min) | Header region symbols | Capacity (bytes) | 1 cw (s) | Short burst cells | Short burst symbols | Short burst (s) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| F0 | BPSK | 12 | 49152 | 40 | 24 | yes | 0 (0 in 0 symbols) | 1081 | 117 | 28.025 | 30336 | 667 | 17.675 |
| F1 | BPSK | 6 | 24576 | 32 | 24 | yes | 0 (0 in 0 symbols) | 541 | 117 | 14.325 | 15168 | 334 | 9.150 |
| F2 | BPSK | 4 | 16384 | 24 | 16 | yes | 0 (0 in 0 symbols) | 361 | 117 | 9.625 | 10112 | 223 | 6.175 |
| F3 | BPSK | 1.5 | 6144 | 16 | 8 | no | 744 (774 in 17 symbols) | 153 | 121 | 4.225 | 3792 | 84 | 2.500 |
| F4 | QPSK | 1 | 4096 | 16 | 6 | no | 496 (500 in 11 symbols) | 56 | 121 | 1.800 | 1264 | 28 | 1.100 |

### Floor preamble signs (generated)

| Level | Np | Data burst signs | Short burst signs |
|---|---|---|---|
| F0 | 40 | `-+-+---++--+-+----++-++----++----+-+--++` | `++++++++-+-+++++--+----+---++---++--++-+` |
| F1 | 32 | `-++----++---++----+-+-+++---+-+-` | `--+++-+++-+-++--+++------+-++++-` |
| F2 | 24 | `--+--++++--+++--+-+++++-` | `-+-++-+-++------+--+++-+` |
| F3 | 16 | `-+++++-+-+--+-++` | `-+---+-+++-+++-+` |
| F4 | 16 | `++-------+++++++` | `-+-+++-++-++-+--` |

### The floor symbol (generated)

q for carriers 0..53 (the cell is e^{j(pi/4 + q pi/2)}):

```
2 3 3 1 0 0 1 0 2 2 1 3 3 0 0 2 3 3 2 2 3 3 1 3 3 1 1
2 2 0 3 1 0 2 2 0 2 3 2 2 3 0 0 3 1 1 3 3 0 1 0 3 0 3
```

### Ladders (generated)

Index, kind and level, threshold (dB in 2.5 kHz), slots a codeword.

* `hf2750`: 0 F0 -14 dB x1; 1 F1 -12 dB x1; 2 F2 -10 dB x1; 3 F3 -5 dB x1; 4 F4 -1.5 dB x1; 5 L3 1 dB x1; 6 L4 3 dB x1; 7 L5 5 dB x1; 8 L6 6 dB x1; 9 L7 8 dB x4; 10 L8 10 dB x4; 11 L9 12 dB x4; 12 L10 15 dB x4; 13 L11 18 dB x4; 14 L12 21 dB x4; 15 L13 25 dB x4; 16 L14 29 dB x4
* `hf2300`: 0 L2 -1.7 dB x1; 1 L3 0.3 dB x1; 2 L4 2.3 dB x1; 3 L5 4.3 dB x1; 4 L6 5.3 dB x1; 5 L7 7.3 dB x4; 6 L8 9.3 dB x4; 7 L9 11.3 dB x4; 8 L10 14.3 dB x4; 9 L11 17.3 dB x4; 10 L12 20.3 dB x4; 11 L13 24.3 dB x4; 12 L14 28.3 dB x4
* `hf500`: 0 L2 -3 dB x1; 1 L3 0 dB x1; 2 L4 0 dB x1; 3 L5 0 dB x1; 4 L6 5 dB x1; 5 L7 5 dB x4; 6 L8 5 dB x4; 7 L9 10 dB x4; 8 L10 10 dB x4; 9 L11 10 dB x4; 10 L12 15 dB x4; 11 L13 20 dB x4; 12 L14 20 dB x4
* `hf-robust`: 0 L2 1.5 dB x1; 1 L3 3.5 dB x1; 2 L4 5.5 dB x1; 3 L5 7.5 dB x1; 4 L6 8.5 dB x1; 5 L7 10.5 dB x4; 6 L8 12.5 dB x4; 7 L9 14.5 dB x4; 8 L10 17.5 dB x4; 9 L11 20.5 dB x4; 10 L12 23.5 dB x4; 11 L13 27.5 dB x4; 12 L14 31.5 dB x4
* `fm-voice`: 0 L2 0 dB x1; 1 L3 5 dB x1; 2 L4 5 dB x1; 3 L5 5 dB x1; 4 L6 10 dB x1; 5 L7 10 dB x4; 6 L8 10 dB x4; 7 L9 15 dB x4; 8 L10 20 dB x4; 9 L11 20 dB x4; 10 L12 25 dB x4
* `fm-data`: 0 L2 0 dB x1; 1 L3 0 dB x1; 2 L4 5 dB x1; 3 L5 5 dB x1; 4 L6 5 dB x1; 5 L7 10 dB x4; 6 L8 10 dB x4; 7 L9 10 dB x4; 8 L10 15 dB x4; 9 L11 15 dB x4; 10 L12 20 dB x4; 11 L13 20 dB x4; 12 L14 25 dB x4
* `sdr-25 / sdr-50 / sdr-100`: 0 L2 0 dB x1; 1 L3 5 dB x1; 2 L4 5 dB x1; 3 L5 5 dB x1; 4 L6 5 dB x1; 5 L7 10 dB x4; 6 L8 10 dB x4; 7 L9 15 dB x4; 8 L10 15 dB x4; 9 L11 20 dB x4; 10 L12 20 dB x4; 11 L13 25 dB x4; 12 L14 25 dB x4

### txBits (generated)

| Rate | z = 64 | z = 256 |
|---|---|---|
| 8/9 | 1152 | 4608 |
| 7/8 | 1171 | 4682 |
| 5/6 | 1229 | 4916 |
| 3/4 | 1366 | 5462 |
| 2/3 | 1536 | 6144 |
| 1/2 | 2048 | 8192 |
| 1/3 | 3072 | 12288 |
| 1/4 | 4096 | 16384 |

# Appendix B — the LDPC base matrices

Printed by `bin/speedx-vectors matrices` (the same as `src/speedx/LdpcTables.cpp`). Columns 0-15 information, 16-19 core parity, 20-65 extension parity; rows 0-3 the core.

### Base matrix, z = 64 (generated)

One line a row r (0..49): `column:shift` for every entry that is not -1.

```
 0: 0:38 1:21 2:40 6:32 7:60 8:45 11:56 13:23 14:26 15:59 16:1 17:0
 1: 0:16 2:24 3:57 4:16 5:17 6:56 8:48 9:57 10:16 13:41 14:37 15:29 16:0 17:0 18:0
 2: 0:5 1:15 3:28 5:47 7:2 11:36 12:0 14:48 18:0 19:0
 3: 0:24 1:8 3:38 4:8 6:21 7:57 9:31 10:22 12:36 13:11 14:62 15:34 16:1 19:0
 4: 0:41 1:56 4:60 5:23 15:26 20:0
 5: 0:18 1:27 3:24 11:52 16:54 21:0
 6: 0:7 1:39 5:0 7:12 9:24 15:33 22:0
 7: 0:38 1:15 4:9 8:11 9:62 15:37 23:0
 8: 0:35 1:37 7:53 11:34 12:18 19:31 24:0
 9: 0:18 1:25 9:29 10:28 12:26 25:0
10: 0:57 1:47 6:23 8:29 26:0
11: 0:63 1:29 4:15 5:55 8:40 10:5 27:0
12: 0:8 1:16 2:43 5:61 10:23 15:6 28:0
13: 0:51 1:29 2:39 13:51 29:0
14: 1:17 2:63 4:14 13:25 15:22 30:0
15: 0:61 1:32 12:16 16:47 31:0
16: 0:10 1:59 5:15 12:3 14:18 32:0
17: 0:52 1:38 11:1 16:32 33:0
18: 0:33 1:46 4:41 6:6 13:8 34:0
19: 1:7 12:38 14:52 15:46 35:0
20: 1:27 2:24 10:44 16:50 36:0
21: 0:1 1:60 2:34 17:48 37:0
22: 1:45 5:31 7:51 38:0
23: 0:53 1:35 6:32 10:23 16:20 39:0
24: 0:6 1:50 18:8 40:0
25: 0:6 1:0 2:52 9:54 16:25 41:0
26: 0:49 3:21 10:26 42:0
27: 0:0 3:9 12:36 43:0
28: 0:22 3:16 10:1 14:0 44:0
29: 0:20 2:20 17:37 45:0
30: 0:58 7:0 14:31 46:0
31: 1:10 12:53 14:30 18:21 47:0
32: 1:26 3:6 10:63 12:26 48:0
33: 2:31 8:47 14:42 49:0
34: 1:0 16:38 17:47 50:0
35: 0:2 3:44 15:30 17:9 51:0
36: 1:56 8:32 9:51 52:0
37: 0:53 6:1 12:13 16:3 53:0
38: 1:14 2:62 18:40 54:0
39: 1:42 8:26 9:10 12:62 55:0
40: 1:4 8:18 12:61 17:46 56:0
41: 0:0 3:8 7:9 57:0
42: 0:15 12:16 14:10 17:54 58:0
43: 1:3 3:8 7:12 8:34 59:0
44: 9:34 18:42 60:0
45: 1:58 5:27 7:30 61:0
46: 0:41 1:46 19:22 62:0
47: 1:52 12:54 17:8 18:62 63:0
48: 7:37 16:10 18:4 64:0
49: 0:50 13:34 16:7 65:0
```

### Base matrix, z = 256 (generated)

One line a row r (0..49): `column:shift` for every entry that is not -1.

```
 0: 0:179 1:41 2:43 6:244 7:130 8:72 11:144 13:217 14:248 15:80 16:1 17:0
 1: 0:195 2:5 3:132 4:130 5:69 6:144 8:212 9:53 10:38 13:175 14:112 15:183 16:0 17:0 18:0
 2: 0:111 1:7 3:245 5:233 7:183 11:161 12:135 14:65 18:0 19:0
 3: 0:207 1:83 3:9 4:203 6:150 7:114 9:246 10:252 12:103 13:36 14:181 15:129 16:1 19:0
 4: 0:144 1:113 4:17 5:26 15:245 20:0
 5: 0:252 1:17 3:26 11:49 16:131 21:0
 6: 0:195 1:172 5:6 7:149 9:60 15:195 22:0
 7: 0:170 1:72 4:229 8:53 9:97 15:59 23:0
 8: 0:30 1:227 7:148 11:64 12:83 19:185 24:0
 9: 0:141 1:104 9:38 10:138 12:249 25:0
10: 0:235 1:26 6:69 8:160 26:0
11: 0:246 1:25 4:27 5:88 8:51 10:52 27:0
12: 0:182 1:104 2:191 5:67 10:29 15:149 28:0
13: 0:253 1:55 2:65 13:166 29:0
14: 1:247 2:14 4:63 13:35 15:6 30:0
15: 0:176 1:230 12:101 16:7 31:0
16: 0:252 1:77 5:201 12:99 14:146 32:0
17: 0:35 1:129 11:252 16:231 33:0
18: 0:192 1:187 4:118 6:103 13:56 34:0
19: 1:209 12:172 14:74 15:38 35:0
20: 1:183 2:167 10:240 16:123 36:0
21: 0:181 1:2 2:217 17:41 37:0
22: 1:238 5:144 7:18 38:0
23: 0:142 1:3 6:205 10:181 16:89 39:0
24: 0:235 1:145 18:75 40:0
25: 0:248 1:29 2:241 9:67 16:173 41:0
26: 0:215 3:32 10:197 42:0
27: 0:219 3:76 12:120 43:0
28: 0:104 3:152 10:74 14:43 44:0
29: 0:104 2:193 17:131 45:0
30: 0:153 7:197 14:213 46:0
31: 1:58 12:230 14:181 18:101 47:0
32: 1:113 3:123 10:182 12:151 48:0
33: 2:32 8:136 14:9 49:0
34: 1:225 16:162 17:80 50:0
35: 0:59 3:92 15:170 17:188 51:0
36: 1:179 8:240 9:208 52:0
37: 0:179 6:104 12:91 16:47 53:0
38: 1:195 2:124 18:54 54:0
39: 1:214 8:215 9:182 12:127 55:0
40: 1:153 8:6 12:161 17:106 56:0
41: 0:206 3:191 7:136 57:0
42: 0:127 12:190 14:45 17:13 58:0
43: 1:15 3:241 7:76 8:95 59:0
44: 9:8 18:97 60:0
45: 1:131 5:31 7:22 61:0
46: 0:7 1:80 19:60 62:0
47: 1:198 12:43 17:118 18:189 63:0
48: 7:129 16:197 18:17 64:0
49: 0:126 13:78 16:219 65:0
```

# Appendix C — test vectors

Printed by `bin/speedx-vectors vectors`; the bit vectors are pinned by `tests/test_spec.cpp`.

### CRCs

* CRC-16 of ASCII `123456789`: 0x29B1
* CRC-32 of ASCII `123456789`: 0xCBF43926

### Station hashes

| Callsign | stationHash |
|---|---|
| `N0CALL` | 0xA39 |
| `n0call` | 0xA39 |
| `W1AW` | 0x4F9 |
| `PY2XYZ` | 0xBC5 |
| `DL1ABC` | 0x3DB |
| `VK2RG` | 0xE19 |
| `N0CALL-7` | 0xB9D |
| `A` | 0x6B7 |

### Sequences

The first 64 bits of bitSequence(seed), as hex (first bit = top bit of the first digit).

| Seed | Use | First 64 bits |
|---|---|---|
| 0x5C4A86 | OFDM data scrambling | D496BDFB2ED5CE05 |
| 0x5CEF23 | OFDM filler | A4BBC49E8B218C92 |
| 0x5EAD86 | OFDM header scrambling | CF79FE77BD5CA66B |
| 0x5A0C86 | OFDM short burst scrambling | 277BDC99627917CA |
| 0x5F1C4A | floor data scrambling | D8EDEC69F4FAEF84 |
| 0x5FB9EF | floor filler | A8C0950C510EAD13 |
| 0x5F1EAD | floor header scrambling | 60398DF99BB0E2AB |
| 0x5F150C | floor short scrambling | B5E964F45A6B6F02 |

Pilot values pilotValue(s, c), c = 0..15, for s = 0..3 (+ is +1):

```
s=0 --+-+--+-++++---
s=1 +---+-+++--+-++-
s=2 -+++----++-+-+-+
s=3 +---+++--+-++---
```

interleaveStep(L): 236 -> 145, 1000 -> 619, 1024 -> 633, 2048 -> 1265, 4096 -> 2531, 11232 -> 6941, 16384 -> 10125

### A header

version 0, level 7, codewords 3, flags 0x8 (data, kMore), source 0xA39 (N0CALL), destination 0x4F9 (W1AW).

* 56 bits (40 + CRC-16): `1C38A394F97982`
* coded, 124 bits: `039459518ED092179DB51929FF91F2C`
* the first 248 header cells' bits (coded XOR scrambling, 0 = +1): `CCEDA726338C347CF9D929326ED40EBD5139D868EAB87321BE3243EC4A3617`

### An OFDM short burst's payload

12 bytes `11 22 33 44 55 66 77 88 99 AA BB CC`; CRC-16 0xCC30.

* 112 bits: `112233445566778899AABBCCCC30`
* coded, 236 bits: `037FC14F3C40C98CFF833DB3C0BCEA83F08C32BCCFB33A7F0F0FE98E700`
* the first 256 data cells' bits (coded, repeated, XOR 0x5A0C86's sequence): `24041DD65E39DE4674951BE070EBE7B98D77277042A59539938705D6D7D96E7B`

### A codeword (z = 64)

sequence 5, data the 100 bytes 00 01 02 ... 63 (hex).

* the 128 information bytes: first 16 `05 00 64 00 01 02 03 04 05 06 07 08 09 0A 0B 0C`, last 4 (CRC-32) `6F 7D 17 3B`
* the mother codeword in transmit order (4096 bits): first 128 bits `0D0E0F101112131415161718191A1B1C`; bits 896..1023 (the start of the core parity) `8DE5EEA699F710319605A8B72E0FA6FB`; SHA-256 of its 512 bytes (first bit = top bit) `a0086ccd82f6b427b186a3424fdbd27bfc8ad3c24edc0086bffc8c65de8ea6e5`
* the same data at z = 256 (512 information bytes; 16384 mother bits): CRC-32 bytes `44 09 AF D8`, SHA-256 of the mother codeword `334cd36472a9f083b06e23da37953008f42244b973840d902ca9fb33ebb26ca9`

### An ACK

next expected slot 300, slots 302 and 305 received beyond it, SNR 12.3 dB, hold 2.47 s: `2C 90 00 00 00 00 00 00 00 81 19 00`

### A control message and its tag

ACCEPT, session 0x2A, callsign PY2XYZ, SNR -3.5 dB: `02 2A 41 97 58 65 A0 00 42 00 00 00`

Signed with key ASCII `secret`, source 0xBC5 (PY2XYZ), destination 0xA39 (N0CALL), UTC minute 29000000:

* HMAC input (17 bytes): `02 2A 41 97 58 65 A0 00 42 0B C5 0A 39 01 BA 81 40`
* HMAC-SHA-256: `76 DD 7F 9E B4 81 9E 79 5C E1 2C E3 8F 00 A8 4D D0 7E 22 0C 48 45 40 BD 63 09 4C 86 70 A5 D6 98`
* the message as sent: `02 2A 41 97 58 65 A0 00 42 76 DD 7F`

CALL, session 7, callsign N0CALL, unsigned: `01 07 39 B0 C1 30 C0 00 50 00 00 00`

### Whole bursts

SHA-256 of the samples as float32 little-endian (real audio; IQ: re, im interleaved), peak amplitude 0.5, and the first samples. Floating point differs by platform and FFT: compare samples within about 1e-5, the hash only against this implementation.

| Burst | Samples | First 6 samples | SHA-256 |
|---|---|---|---|
| hf2750 level 4, 2 codewords (the codeword above, then sequence 6 with 100 x 0xA5) | 64800 | 0.267200 0.259639 0.240879 0.212011 0.174738 0.131221 | `200e9ecd0b9f6f8e77bc161ec1d204984b056bbff9bb08955fcfe0b6cda2b399` |
| the same, the second codeword from offset 2048 | 64800 | 0.268337 0.260744 0.241904 0.212913 0.175482 0.131780 | `33d98869c1795926c1b42401266f8c28530a81577891db5a99b5eaa58f46dc87` |
| hf2750 level 12 (short prefix), 1 codeword (the codeword above) | 30120 | 0.212134 0.206131 0.191237 0.168319 0.138728 0.104179 | `af89d494f4b0e68f8b1abcde9ab351d8285cfcdf6bb1a1834de0ea50e5e866b4` |
| hf2750 short burst, the ACK above, source W1AW, destination N0CALL | 22800 | 0.276631 0.268803 0.249381 0.219494 0.180906 0.135853 | `52c4d2a3eebc0232a99e52a43cab68970ae38236a2aabc5d04a8b0762d0f51a3` |
| hf500 short burst, the same | 124800 | -0.055107 -0.007271 0.040934 0.087606 0.130884 0.169025 | `21d32eb874188d7e4fd7c9b8e76ce9e3c5f5f0682e409aaaa10ac598648fb5bf` |
| fm-data level 12, 1 codeword | 13728 | -0.095111 0.036695 0.147291 0.191965 0.150016 0.034900 | `6c82ece3f2f2313870891726ca8b5dab4c062f7e142e7b2f7eb745dce6ad6296` |
| sdr-25 level 12, 1 codeword, IQ (burstIQ) | 13824 | 0.202761 -0.082862 0.144627 0.144071 -0.088503 0.171778 | `f74a1e729463120f914f2e828c6f2c3e75b8a9aadcfc8216be8031df7c7ec805` |
| floor F4, 1 codeword (the codeword above) | 86400 | 0.159848 0.156553 0.146138 0.131539 0.115782 0.101605 | `ab0f736d27efddb1a11cb2c612d2df55d524c8e8a31d60c4dc3e878ebd37ffd0` |
| floor F2, 1 codeword (header fields inside) | 462000 | -0.149695 -0.146610 -0.136856 -0.123185 -0.108428 -0.095151 | `329b2289a0c32d08ce38a70f6db28a3c90dae20c8ee82796063639527f8da4b0` |
| floor F3 short burst, the ACK above | 120000 | -0.167491 -0.164039 -0.153126 -0.137829 -0.121318 -0.106463 | `3ed92a3acebe9d2969a4cbab030c2336e1e0ce3909d29658deb25756cc0d3aca` |

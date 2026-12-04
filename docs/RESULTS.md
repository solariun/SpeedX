# SpeedX — measurements

Everything here is measured with the channel simulator (`src/sim`, checked by
`tests/test_sim.cpp`) and the tools named; nothing is estimated.

## Comparison numbers: VARA HF — 2026-12-01

Numbers only, for reference: VARA HF measured through this same simulator with an
independent re-implementation of its published behaviour, kept outside this repository
(no part of it is in SpeedX). Frames of random bytes, through the channel (SNR in
2.5 kHz, receive filter 300–2900 Hz, offset ±5 Hz at random); 16 frames a point. Figures: **net bits per
second while sending** (the level's payload over the frame's air time, times the share
decoded; no ACKs or turnarounds), and in brackets the share decoded when not all were.
The top levels on the noise-only channel were measured again with a 100–2950 Hz filter
(the 2750 Hz levels use carriers from 140 Hz; a 300 Hz filter cuts them).

Reading it: the **best** row is what an ideal choice of level would give at each SNR.
VARA HF's published top rate is 8,489 bps (2750 Hz level 17); the re-implementation loses 6–44 %
of the 32QAM frames even at 25–30 dB, so above about 20 dB these numbers understate
the real VARA program — SpeedX is measured against the published figure there.

### Noise only (AWGN)

| Level | -5 dB | 0 dB | 5 dB | 10 dB | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---|---|---|---|---|---|---|---|
| 500:2 | 36 | 36 | 36 | 36 | 36 | 36 | 36 | 36 |
| 2300:4 | 169 | 169 | 169 | 169 | 169 | 169 | 169 | 169 |
| 2300:8 | 0 | 718 | 718 | 718 | 718 | 718 | 718 | 718 |
| 2300:12 | 0 | 0 | 0 | 3213 | 3213 | 3213 | 3213 | 3213 |
| 2300:14 | 0 | 0 | 0 | 301 (6 %) | 4522 (94 %) | 4823 | 4823 | 4823 |
| 2300:16 | 0 | 0 | 0 | 0 | 0 | 6163 (88 %) | 6163 (88 %) | 6603 (94 %) |
| 2750:11 | 0 | 0 | 1661 (69 %) | 2416 | 2416 | 2416 | 2416 | 2416 |
| 2750:15 | 0 | 0 | 0 | 0 | 5447 (94 %) | 5810 | 5810 | 5810 |
| 2750:17 | 0 | 0 | 0 | 0 | 0 | 4772 (56 %) | 5302 (62 %) | 6362 (75 %) |
| **best** | 169 (2300:4) | 718 (2300:8) | 1661 (2750:11) | 3213 (2300:12) | 5447 (2750:15) | 6163 (2300:16) | 6163 (2300:16) | 6603 (2300:16) |

### ITU-R F.1487 mid-latitude moderate (1 ms, 0.5 Hz)

| Level | -5 dB | 0 dB | 5 dB | 10 dB | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---|---|---|---|---|---|---|---|
| 500:2 | 36 | 36 | 36 | 36 | 36 | 36 | 36 | 36 |
| 2300:4 | 53 (31 %) | 169 | 169 | 169 | 169 | 169 | 169 | 169 |
| 2300:8 | 0 | 180 (25 %) | 673 (94 %) | 718 | 718 | 718 | 718 | 718 |
| 2300:12 | 0 | 0 | 0 | 803 (25 %) | 3213 | 3213 | 3213 | 3213 |
| 2300:14 | 0 | 0 | 0 | 0 | 904 (19 %) | 3316 (69 %) | 4823 | 4823 |
| 2300:16 | 0 | 0 | 0 | 0 | 0 | 1321 (19 %) | 2641 (38 %) | 3962 (56 %) |
| 2750:11 | 0 | 0 | 151 (6 %) | 1963 (81 %) | 2416 | 2416 | 2416 | 2416 |
| 2750:15 | 0 | 0 | 0 | 0 | 726 (12 %) | 2179 (38 %) | 4720 (81 %) | 4720 (81 %) |
| 2750:17 | 0 | 0 | 0 | 0 | 0 | 0 | 3711 (44 %) | 3711 (44 %) |
| **best** | 53 (2300:4) | 180 (2300:8) | 673 (2300:8) | 1963 (2750:11) | 3213 (2300:12) | 3316 (2300:14) | 4823 (2300:14) | 4823 (2300:14) |

## SpeedX's code (X2) — 2026-12-01

Our LDPC family (src/speedx, docs/PROTOCOL.md §4) against a turbo code of VARA's
structure (for reference: measured outside this repository, 1,000 frames / 50 errors,
8 iterations of max-log BCJR), both at 4,096 information bits, BPSK over AWGN, Eb/N0 in
dB at which no more than the stated share of frames is lost (0.25 dB steps;
`tools/ldpc-curve`, 3,000 frames / 60 errors a point). Threshold: the protograph's, by
EXIT analysis.

| Rate | Threshold | 10 % lost: LDPC / turbo | 1 %: LDPC / turbo | 0.2 %: LDPC / turbo |
|---|---|---|---|---|
| 1/4 | −0.65 | 0.00 / — | 0.25 / — | 0.75 / — |
| 1/3 | −0.37 | 0.25 / 0.50 | 0.50 / 0.75 | 1.00 / 1.00 |
| 1/2 | 0.28 | 0.75 / 1.25 | 1.00 / 1.25 | 1.50 / 1.50 |
| 2/3 | 1.13 | 1.75 / 2.00 | 2.25 / 2.25 | 2.50 / 2.25 |
| 3/4 | 1.51 | 2.25 / — | 2.75 / — | 3.00 / — |
| 4/5 | 2.13 | 2.50 / 3.00 | 3.00 / 3.25 | 3.50 / 4.00 |
| 5/6 | 2.13 | 3.00 / 3.25 | 3.00 / 3.75 | 3.50 / 4.25 |
| 8/9 | 3.22 | 3.75 / — | 3.75 / — | 4.00 / — |

The LDPC code ties or beats the turbo code everywhere except 2/3 at 0.2 % (0.25 dB
behind); at the losses a modem with incremental redundancy works at (about 10 %) it is
0.25-0.5 dB ahead at every rate, and it adds rates 1/4, 3/4 and 8/9 and resends that
are only extra parity. Gap to the threshold at 1 %: 0.5-0.9 dB for 1/4, 1/3, 1/2, 4/5,
5/6, 8/9; 1.1 and 1.25 dB for 2/3 and 3/4. **SpeedX uses the LDPC code at every level.**

How it got there (each step measured): min-sum decoding left the low rates short
(rate 1/4 decoded 6 of 20 frames 1.5 dB above threshold), fixed by exact sum-product
with up to 100 iterations; an error floor of wrong codewords (9 in 3,000 frames at rate
1/2, 2 dB) came from information columns on only 2-3 rows, not from short cycles
(lifting against 6-cycles changed nothing): each information column now reaches 4 rows
by rate 1/2, and of five families designed with different seeds the best (seed 11) was
kept - no failure in 3,000 frames at rate 1/2, 2 dB.

## SpeedX HF-2750 against VARA HF (X3) — 2026-12-01

`tools/speedx-curve`: bursts of about 3 s of random bytes through the same channels as
the comparison numbers (receive filter 100-2950 Hz, offset +-5 Hz), 8 bursts a point; net
bits per second while sending (data delivered / air time), the best level at each
SNR. VARA: the baseline above (our implementation).

### Noise only (AWGN)

| SNR (2.5 kHz) | VARA HF best | SpeedX best | SpeedX / VARA |
|---|---|---|---|
| -5 dB | 169 (2300:4) | 0 (level 9) | 0.00x |
| 0 dB | 718 (2300:8) | 391 (level 2) | 0.54x |
| 5 dB | 1661 (2750:11) | 2020 (level 5) | 1.22x |
| 10 dB | 3213 (2300:12) | 4040 (level 8) | 1.26x |
| 15 dB | 5447 (2750:15) | 6678 (level 10) | 1.23x |
| 20 dB | 6163 (2300:16) | 9249 (level 12) | 1.50x |
| 25 dB | 6163 (2300:16) | 13022 (level 14) | 2.11x |
| 30 dB | 6603 (2300:16) | 13022 (level 14) | 1.97x |

### ITU-R F.1487 mid-latitude moderate

| SNR (2.5 kHz) | VARA HF best | SpeedX best | SpeedX / VARA |
|---|---|---|---|
| -5 dB | 53 (2300:4) | 0 (level 9) | 0.00x |
| 0 dB | 180 (2300:8) | 196 (level 2) | 1.09x |
| 5 dB | 673 (2300:8) | 572 (level 3) | 0.85x |
| 10 dB | 1963 (2750:11) | 1829 (level 5) | 0.93x |
| 15 dB | 3213 (2300:12) | 3061 (level 7) | 0.95x |
| 20 dB | 3316 (2300:14) | 5189 (level 11) | 1.56x |
| 25 dB | 4823 (2300:14) | 6111 (level 12) | 1.27x |
| 30 dB | 4823 (2300:14) | 7257 (level 13) | 1.50x |

**Re-measured with 32 bursts a point (2026-12-02), 5-15 dB, the rate counting lost
codewords as resent (what selective repeat delivers):**

| SNR | before | with decision-directed estimation | VARA HF | SpeedX / VARA |
|---|---|---|---|---|
| 5 dB | 770 (level 3, 73 %) | 770 (level 3, 73 %) | 673 | 1.14x |
| 10 dB | 1,543 (level 5, 72 %) | 1,705 (level 5, 80 %) | 1,963 | 0.87x |
| 15 dB | 2,551 (level 7, 78 %) | 2,551 (level 7, 78 %) | 3,213 | 0.79x |

The 8-burst figures above were lucky at 10 and 15 dB (0.93x, 0.95x): with 32 bursts
SpeedX is 0.79-0.87x VARA there. Decision-directed estimation (the OFDM receiver: when
codewords fail and others decode, the decoded ones re-encoded and the filler become
known cells, the channel is estimated again from them and the failed ones decoded
again) gains 10 % at 10 dB and never loses; under this fading a burst's few codewords
mostly fail together, leaving little to learn from. Open: shorter bursts or more,
smaller codewords under fading, and a closer look at where the codewords are lost.

**Where SpeedX stands:** ahead on a clean channel from 5 dB up (1.2-2.1x) and under
fading from 20 dB up (1.3-1.6x); level with VARA at 0 dB under fading; behind at 5-15
dB under fading (0.85-0.95x, within the spread of 8 bursts a point) and at 0 dB and
below on a clean channel, where VARA's tone-shift levels still work. Next: the robust
floor level (tone-shift, our seeds) and the channel estimate under fading.

How the receiver got there (each found by tracing which stage lost each burst): the
FFT window's phase correction had the wrong sign (hidden while the window started
only 16 samples early); timing on P2's strongest path let an earlier echo's next
symbol in (the window now starts half a cyclic prefix early); out-of-band noise and
rounding dust in silence misled the detector (band-limited analytic signal, an energy
gate, P2's normalised correlation >= 0.45); smoothing the channel across carriers
biased it under fading (replaced by delay-domain denoising with a noise-set
threshold); levels too far apart (QPSK 1/3, QPSK 2/3 and 16QAM 2/3 added: 13 levels).

## SpeedX floor levels against VARA HF (X3b) — 2026-12-02

`tools/speedx-curve PROFILE "F0,...,F4" SNRS 12 SEED`: floor bursts (src/speedx/Floor.h)
of as many codewords as fit in 6 s (at least one; F0-F2 always carry one), through the
same simulator as the comparison numbers (receive filter 100-2950 Hz, offset +-5 Hz); 12
bursts a point (48 codewords for F4). VARA HF's comparison numbers below -5 dB measured
the same way (16 frames a point, same filter). Net rate while sending.

| Floor level | Cells | Code | One burst | Net rate |
|---|---|---|---|---|
| F0 | BPSK | 1/4 LDPC, each bit 12 times (1/48) | 28.0 s, 1 codeword | 33 bps |
| F1 | BPSK | 1/4, 6 times (1/24) | 14.3 s, 1 codeword | 65 bps |
| F2 | BPSK | 1/4, 4 times (1/16) | 9.6 s, 1 codeword | 97 bps |
| F3 | BPSK | 1/4, 1.5 times (1/6) | 4.2 s a codeword | 229-255 bps |
| F4 | QPSK | 1/4 | 5.2 s, 4 codewords | 745 bps |

### Noise only (AWGN)

| SNR (2.5 kHz) | VARA HF best | SpeedX best | SpeedX / VARA |
|---|---|---|---|
| -17.5 dB | 0 | 0 | — |
| -15 dB | 0 | 25 (F0, 75 %) | ahead |
| -12.5 dB | 18 (500:2, 50 %) | 60 (F1, 92 %) | 3.3x |
| -10 dB | 36 (500:2) | 97 (F2) | 2.7x |
| -7.5 dB | 84 (2300:4, 50 %) | 115 (F3, 50 %) | 1.37x |
| -5 dB | 169 (2300:4) | 229 (F3) | 1.36x |
| -2.5 dB | 169 (2300:4) | 636 (F4, 85 %) | 3.8x |
| 0 dB | 718 (2300:8) | 745 (F4) | 1.04x |

### ITU-R F.1487 mid-latitude moderate

| SNR (2.5 kHz) | VARA HF best | SpeedX best | SpeedX / VARA |
|---|---|---|---|
| -17.5 dB | 0 | 0 | — |
| -15 dB | 0 | 0 | — |
| -12.5 dB | 5 (500:2, 12 %) | 19 (F0, 58 %) | 3.8x |
| -10 dB | 27 (500:2, 75 %) | 73 (F2, 75 %) | 2.7x |
| -7.5 dB | 36 (500:2) | 89 (F2, 92 %) | 2.5x |
| -5 dB | 84 (2300:4, 50 %) | 210 (F3, 92 %) | 2.5x |
| -2.5 dB | 148 (2300:4, 88 %) | 229 (F3) | 1.55x |
| 0 dB | 180 (2300:8, 25 %) | 543 (F4, 73 %) | 3.0x |
| 5 dB | 673 (2300:8) | 745 (F4) | 1.11x (the OFDM levels gave 572) |

**Where SpeedX stands now** (with the X3 OFDM table above): ahead of VARA HF at every
SNR measured on a clean channel from -15 dB up, and under fading from -12.5 to 5 dB and
from 20 dB up. Still open: 10 and 15 dB under fading (0.93x and 0.95x, 8 bursts a point
— within the spread) and -15 dB under fading (neither delivers). Caveat: floor bursts
last 4-28 s, VARA's floor frames are shorter; a lost burst costs more time (the link
layer, X4, decides when to use which).

How the floor got there (each step measured):
1. **Coherent BPSK, not MFSK.** At -5 dB the BICM capacity of non-coherent 16-FSK in
   three groups is about 300 bps on a clean channel; coherent BPSK on the 54 OFDM
   carriers has about 570 — if the channel can be estimated, which the rest is about.
2. **A long preamble found by coherent combining.** One known symbol sent 16-40 times
   with a ±1 sign pattern (which tells the level), correlated through one large FFT at
   nine offsets 12.5 Hz apart, the correlations a symbol apart added coherently over
   eleven residual offsets 1.25 Hz apart: every burst found at -12.5 dB under fading,
   none in 10 s of noise.
3. **The header spread over the burst.** In the first second of the burst it was lost
   in fades (F1 at -10 dB under fading: 3 headers of 6); spread evenly over the first
   codeword's span: 5 of 6.
4. **Decision-directed channel estimation.** After a first LDPC pass, every cell
   becomes a (soft) pilot from the decoder's posterior, the channel is estimated again
   over all carriers, and the codewords decoded again (twice at most): F3 at -7.5 dB
   from 0 % to 67 %.
5. **No header on the deepest levels.** At -12.5 dB under fading the header's
   convolutional code failed with 13-28 of its 124 coded bits wrong while the LDPC
   code (about 4 dB stronger) would have held; F0-F2 now carry one codeword whose
   first 4 bytes are the header's fields, so only the LDPC code has to hold (and the
   bursts are 10 % shorter).
6. **Tried, did not help:** pilots boosted 1.5-2.5x, shorter or longer channel windows,
   five decision-directed passes instead of two.

## Closing the fading gap: HF-2750 against VARA HF everywhere (X3c) — 2026-12-04

Until now SpeedX was behind VARA HF at 10 and 15 dB under mid-latitude moderate fading
(0.87x and 0.79x, 32 bursts a point). Three changes, each measured, and every point of
the comparison measured again: `tools/speedx-curve`, the channels and filter of X3,
**96 bursts a point** (3 seeds x 32), net bits per second while sending.

1. **The common phase against a tracked reference.** Each data symbol's common phase was
   measured from its pilots against P2's channel, the start of the burst. Under 0.5 Hz
   fading the channel no longer looks like P2 within a second, the estimate turns to
   noise and jitters symbol to symbol, and the per-carrier interpolation of the pilots
   cannot follow it. Now each pilot carrier's reference is the mean of its last two
   corrected pilots. Level 7 at 10 dB: 44 % to 62 % of codewords; at 15 dB 84 % to 98 %.
   (No correction at all: 55 % and 81 %.) Whole bursts were being lost: the header was
   found every time, both codewords failed together.
2. **Levels 5 and 6: 16QAM at a low rate instead of QPSK at a high one.** Equal-rate pairs
   measured under fading (96 bursts) and on noise: above 2 bits a cell the order makes no
   difference (16QAM 2/3 = 64QAM 4/9, 16QAM 3/4 = 64QAM 1/2, 64QAM 2/3 = 256QAM 1/2);
   below it the lower rate wins under fading: 16QAM 1/3 93 % against QPSK 2/3 85 % at 10
   dB, 16QAM 3/8 84 % against QPSK 3/4 74 %, the same on noise. Level 5 is now 16QAM 1/3
   (the same 1.33 bits a cell as QPSK 2/3), level 6 **16QAM 2/5** (1.6 bits a cell, filling
   the gap between 1.33 and 2.0 where 10 dB under fading falls): 10 dB fading 1,817 ->
   2,290 bps. Cost: on noise at 5 dB the best is level 5's 2,131 instead of QPSK 3/4's
   2,269 (-6 %). (16QAM 1/4 for level 4: no better under fading, worse on noise: kept QPSK.)
3. **Decision-directed estimation when every codeword fails.** A failed codeword's bits
   whose LDPC posterior is beyond +-4 count as known cells too, so the second channel
   estimate runs even when nothing decoded. About +1 %: what is still lost is lost in
   fades too deep for the level, not in the estimate.

### Noise only (AWGN), every level

| Level | -5 dB | 0 dB | 5 dB | 10 dB | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---|---|---|---|---|---|---|---|
| 2 BPSK 1/4 | 0 | 379 (97 %) | 391 | 391 | 391 | 391 | 391 | 391 |
| 3 QPSK 1/3 | 0 | 642 (61 %) | 1,056 | 1,056 | 1,056 | 1,056 | 1,056 | 1,056 |
| 4 QPSK 1/2 | 0 | 0 | 1,597 | 1,600 | 1,600 | 1,600 | 1,600 | 1,600 |
| 5 16QAM 1/3 | 0 | 0 | 2,131 | 2,134 | 2,134 | 2,134 | 2,134 | 2,134 |
| 6 16QAM 2/5 | 0 | 0 | 1,280 (50 %) | 2,560 | 2,560 | 2,560 | 2,560 | 2,560 |
| 7 16QAM 1/2 | 0 | 0 | 0 | 3,265 | 3,265 | 3,265 | 3,265 | 3,265 |
| 8 16QAM 2/3 | 0 | 0 | 0 | 4,376 (99 %) | 4,407 | 4,407 | 4,407 | 4,407 |
| 9 16QAM 3/4 | 0 | 0 | 0 | 153 (3 %) | 4,897 | 4,897 | 4,897 | 4,897 |
| 10 64QAM 2/3 | 0 | 0 | 0 | 0 | 6,622 (99 %) | 6,678 | 6,678 | 6,678 |
| 11 64QAM 3/4 | 0 | 0 | 0 | 0 | 62 (1 %) | 7,413 | 7,413 | 7,413 |
| 12 64QAM 5/6 | 0 | 0 | 0 | 0 | 0 | 9,249 | 9,249 | 9,249 |
| 13 256QAM 3/4 | 0 | 0 | 0 | 0 | 0 | 346 (3 %) | 11,059 | 11,059 |
| 14 256QAM 7/8 | 0 | 0 | 0 | 0 | 0 | 0 | 13,008 | 13,022 |

### ITU-R F.1487 mid-latitude moderate, every level

| Level | -5 dB | 0 dB | 5 dB | 10 dB | 15 dB | 20 dB | 25 dB | 30 dB |
|---|---|---|---|---|---|---|---|---|
| 2 BPSK 1/4 | 12 (3 %) | 175 (45 %) | 358 (92 %) | 379 (97 %) | 391 | 387 (99 %) | 391 | 391 |
| 3 QPSK 1/3 | 0 | 121 (12 %) | 961 (91 %) | 1,023 (97 %) | 1,056 | 1,056 | 1,056 | 1,056 |
| 4 QPSK 1/2 | 0 | 20 (1 %) | 817 (51 %) | 1,563 (98 %) | 1,600 | 1,600 | 1,600 | 1,600 |
| 5 16QAM 1/3 | 0 | 0 | 543 (25 %) | 2,115 (99 %) | 2,134 | 2,134 | 2,134 | 2,134 |
| 6 16QAM 2/5 | 0 | 0 | 447 (17 %) | 2,290 (90 %) | 2,560 | 2,560 | 2,560 | 2,560 |
| 7 16QAM 1/2 | 0 | 0 | 17 (1 %) | 1,819 (56 %) | 3,265 | 3,231 (99 %) | 3,265 | 3,265 |
| 8 16QAM 2/3 | 0 | 0 | 0 | 597 (14 %) | 3,765 (85 %) | 4,407 | 4,407 | 4,407 |
| 9 16QAM 3/4 | 0 | 0 | 0 | 272 (6 %) | 3,095 (63 %) | 4,744 (97 %) | 4,897 | 4,897 |
| 10 64QAM 2/3 | 0 | 0 | 0 | 0 | 751 (11 %) | 5,467 (82 %) | 6,608 (99 %) | 6,678 |
| 11 64QAM 3/4 | 0 | 0 | 0 | 0 | 77 (1 %) | 3,336 (45 %) | 7,274 (98 %) | 7,413 |
| 12 64QAM 5/6 | 0 | 0 | 0 | 0 | 0 | 1,707 (19 %) | 7,611 (82 %) | 9,167 (99 %) |
| 13 256QAM 3/4 | 0 | 0 | 0 | 0 | 0 | 58 (1 %) | 4,161 (38 %) | 10,397 (94 %) |
| 14 256QAM 7/8 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 2,713 (21 %) |

### Against VARA HF, the best of SpeedX's levels (OFDM or floor, X3b) at each SNR

| SNR | Noise: VARA HF | Noise: SpeedX | x | Fading: VARA HF | Fading: SpeedX | x |
|---|---|---|---|---|---|---|
| -12.5 dB | 18 | 60 (F1) | 3.3 | 5 | 19 (F0) | 3.8 |
| -10 dB | 36 | 97 (F2) | 2.7 | 27 | 73 (F2) | 2.7 |
| -7.5 dB | 84 | 115 (F3) | 1.37 | 36 | 89 (F2) | 2.5 |
| -5 dB | 169 | 229 (F3) | 1.36 | 84 | 210 (F3) | 2.5 |
| -2.5 dB | 169 | 636 (F4) | 3.8 | 148 | 229 (F3) | 1.55 |
| 0 dB | 718 | 745 (F4) | 1.04 | 180 | 543 (F4) | 3.0 |
| 5 dB | 1,661 | 2,131 (5) | 1.28 | 673 | 961 (3) | 1.43 |
| 10 dB | 3,213 | 4,376 (8) | 1.36 | 1,963 | 2,290 (6) | **1.17** (was 0.87) |
| 15 dB | 5,447 | 6,622 (10) | 1.22 | 3,213 | 3,765 (8) | **1.17** (was 0.79) |
| 20 dB | 6,163 | 9,249 (12) | 1.50 | 3,316 | 5,467 (10) | 1.65 |
| 25 dB | 6,163 (8,489 published) | 13,008 (14) | 2.11 (1.53) | 4,823 | 7,611 (12) | 1.58 |
| 30 dB | 6,603 (8,489 published) | 13,022 (14) | 1.97 (1.53) | 4,823 | 10,397 (13) | 2.16 |

**SpeedX HF-2750 is now ahead of VARA HF at every SNR measured, on noise and under
fading**, from -12.5 to 30 dB; the smallest margin is 1.04x (0 dB on noise, F4 against
VARA's 2300:8). Neither delivers at -15 dB under fading. Under fading the higher levels
gained too (25 dB 6,111 -> 7,611; 30 dB 7,257 -> 10,397). The floor rows are X3b's (the
floor receiver is unchanged). Caveats as before: VARA's figures are our re-implementation
through the same simulator (its 32QAM top levels lose frames this simulator's VARA should
not; the published 8,489 bps is shown beside them), and a rate while sending is not a
throughput: ACKs, turnarounds and resends come on top for both (the link, X4).

## SpeedX link layer (X4) — 2026-12-02

`tests/test_link.cpp` (a model of the air: stations in 10 ms steps, half duplex, carrier
sense 50 ms after a burst starts, overlapping bursts lost, each codeword arriving with
a probability from its rung's measured threshold), `tests/test_link_audio.cpp` (real
SpeedX audio through the simulator), `tests/test_kiss.cpp`, `tests/test_ax25.cpp`
(AX25Toolkit's AX.25 over SpeedX). Net throughput of a transfer = bytes delivered /
time from the first burst to the last ACK.

| Case | Result |
|---|---|
| 40 kB at 15 dB, two stations | 90 s, 3605 bps = 71 % of the rung's net rate (16QAM 3/4, 5082 bps); 10 bursts, no timeouts |
| 40 kB at 6 dB | 240 s, 1343 bps = 55 % of QPSK 3/4's 2435 bps; 15 slots sent again |
| 15 kB each way at once, 12 dB | 80 s, no collisions (the turn passes after each ACK) — 293 s before that rule |
| four stations, each 8 kB to the next at once | 132 s, 20 collisions, 10 timeouts, all delivered — 281 s before the turn rule |
| 600 bytes at -9 dB | 272 s over F1 (the start rung walked down by timeouts) |
| 60 kB at 30 dB | from F4 up to 256QAM 3/4 in a few bursts; 71 s |
| real audio, 12 dB | 6 kB + 2 kB back in 31 s, 8 bursts, nothing resent |
| real audio, 3 dB, moderate fading | 2 kB in 29 s |
| real audio, -7 dB | 400 bytes in 82 s over the floor levels |
| AX25Toolkit over SpeedX, three stations | two sessions at once from one station, 1.5 kB each way on each, an APRS UI frame to both, clean disconnects: 50 s on the air |

Where the time goes at 15 dB: a 4-8 s burst, 0.3 s gap, 0.48 s ACK, then the next burst;
z = 256 codewords carry 4 x 117 of their 505 bytes (93 %). Fixed on the way: a datagram
whose length fell on a slot's last 2 bytes was started twice (now a datagram needs 3
bytes); a broadcast datagram cut across bursts; the start rung ignored timeouts; and the
OFDM receiver spent 0.4-2 s per second of noise (each candidate shifted the whole
stretch in frequency, and a failed one was tried again a sample later): now 0.03 s.

## Incremental redundancy (IR-HARQ) in the physical layer — 2026-12-02

`tests/test_harq.cpp`: bursts at an SNR well under the level's threshold; the codewords
that fail are sent once more, either as an increment (the next n bits of the rate-1/4
mother codeword, `Codeword::offset`, header flag `kIncrement`) added to the kept soft
values (`SoftCodeword`), or as the same bits again (added to the first copy).

| Level, SNR | First sending | One increment | Same bits again |
|---|---|---|---|
| OFDM 64QAM 3/4 (threshold about 18 dB), 13 dB | 0 of 18 decoded | 18 of 18 | 12 of 18 |
| floor F4 QPSK 1/4 (about −1.5 dB), −4.5 dB | 0 of 12 | 12 of 12 | 10 of 12 |

(F4 is already at the mother code's rate 1/4: its increment comes round to the same
bits, so it gains like a repeat.) The link engine does not use it yet (spec.md P1).

## Incremental redundancy in the link (X4) — 2026-12-02

`tools/link-curve PROFILE SNR 8000 "31,32,33"`: 8 kB one way in 250-byte datagrams
between two link engines over real SpeedX audio and the simulator, three seeds a point,
the mean time to deliver everything. Modes: IR-HARQ off (missing slots go again as new
codewords); on, increments at the data's rung; on, increments up to 2 rungs faster
(the default, `harqStep` 2). Every one of the 72 transfers arrived whole and in order.

| Channel, SNR | off | increments at the same rung | increments 2 rungs faster |
|---|---|---|---|
| noise only, 4 dB | 66 s | 77 s (−18 %) | 65 s (+2 %) |
| noise only, 10 dB | 34 s | 34 s | 34 s (no losses) |
| mid-latitude moderate, 0 dB | 218 s | 218 s | 206 s (+5 %) |
| mid-latitude moderate, 6 dB | 135 s | 141 s (−4 %) | 110 s (+19 %) |
| mid-latitude moderate, 9 dB | 91 s | 109 s (−20 %) | 78 s (+14 %) |
| mid-latitude moderate, 14 dB | 44 s | 46 s (−6 %) | 43 s (+2 %) |
| mid-latitude moderate, 20 dB | 32 s | 32 s | 29 s (+11 %) |
| mid-latitude disturbed, 10 dB | 108 s | 94 s (+13 %) | 71 s (+35 %) |

(+: faster than off.) Increments at the same rung cost as much air as sending the slots
again, so they gain only where a plain resend would fail too, and they keep new data
waiting; sent faster they are shorter, and of the 332 sent faster, 307 completed their
codeword (the others went again). Faster increments are the default.

## Sessions: the connect handshake (X4) — 2026-12-02

`tests/test_link.cpp` on the model of the air (stations in 10 ms steps, half duplex,
collisions, each codeword and short burst arriving with a probability from its measured
threshold).

| Case | Result |
|---|---|
| both stations call at once, 15 dB | one session (1 CALL heard and accepted), callsigns learned both ways, data both ways in 7 s |
| the receiver restarts after 40 of 120 datagrams, 12 dB | RESET, a new session; all 120 delivered in order (none twice in this run); 79 s |
| the sender restarts and sends 3 kB more, 12 dB | a new session, no stall at old slot numbers, everything in order; 37 s |
| BYE | the session closed on both sides |
| −9 dB | the CALL walks down from F4 (3 CALLs) to F2; 600 bytes delivered over the floor in 208 s |
| nobody answers | given up after 8 CALLs: 134 s (553 s before sessions, when data retries ran to 20) |
| 15 kB each way at once, 12 dB | 98 s (80 s before sessions: the two first CALLs, sent at the same instant, collide) |
| four stations, each 8 kB to the next at once | 81 s, no collisions, no timeouts (132 s before) |

Over real SpeedX audio (`tests/test_link_audio.cpp`) every transfer still arrives whole:
12 dB 8 kB both ways in 36 s, 3 dB with fading 2 kB in 49 s, −7 dB 400 bytes in 77 s;
with incremental redundancy 8 kB at 9 dB under fading in 80 s (44 of 44 increments
completed their codeword).

## Live: streaming receiver and stations (X6) — 2026-12-02

`tests/test_live.cpp`: two station cores (`src/live`) in simulated time, each hearing a
continuous stream in 10 ms blocks — noise always on (its level set by the SNR in 2.5 kHz
against an OFDM burst's power) plus the other station's bursts through the simulator,
half duplex. So bursts are found as they begin, decoded once at their end, and answered
within the live ACK gap (0.5 s).

| Case | Result |
|---|---|
| streaming receiver: OFDM data, OFDM ACK, floor data (3 codewords and 1), floor ACK, 1 s of noise between | 5 of 5 heard, each once; end times exact; each reported at most 0.16 s after its end |
| 12 dB, 3 kB and 1 kB both ways | 15 s, 6 bursts, no timeouts (36 s and 3 timeouts before the carrier-sense fixes below) |
| 3 dB, mid-latitude moderate fading, 1.5 kB | 57 s, 12 bursts, 1 timeout |
| −7 dB, 300 bytes over the floor levels | 55 s, 8 bursts, no timeouts |

Carrier-sense fixes (2026-12-02, later): the energy is measured in SpeedX's band
(250-2800 Hz, two Butterworth sections each side; busy at 4 dB over its floor) — over the
whole 0-24 kHz a signal 12 dB over the noise in 2.5 kHz added only 2-3 dB, so the second
station did not hear the first's CALL and the two collided; and detections that would
start while the station was deaf (its own transmission) are ignored — the edge of the
silence looked like a preamble and kept the channel busy for seconds after each ACK.

CPU: the streaming receiver on noise takes 24 % of one core with the floor levels on
(8 % without). Found on the way: the carrier sense's noise floor started near zero and
learned the silence of a station's own transmissions, so a station could think the
channel busy for half a minute; a floor preamble could be taken for a longer one of
another level (now each level's peak is placed by its gain, the levels compared by how
well the preamble fits: coherence, at least 0.35), and a look that saw only part of a
long preamble could take it for a shorter one and hide the right one (pending bursts now
told apart by level and kind); the floor preamble search summed every comb again (now
running sums, and only preambles ending in the newest audio).

## Profiles: FM and SDR (X5) — 2026-12-02

`tools/speedx-curve` with the profile as its first argument; 8 bursts a point; the best
level delivering 90 % or more at each SNR (net bits per second while sending). Every
OFDM burst now goes through **clip-and-filter** (its real peak-to-average ratio held to
8.5 dB for BPSK/QPSK, 10 for 16QAM, 11 for 64QAM, 12 for 256QAM; pilots restored; two
passes): HF-2750's top levels are unchanged by it (level 14: 13,022 bps at 25 dB; level
12: 9,249 at 20 dB).

### FM radios (`fm-voice`, `fm-data`)

The simulator's FM paths (src/sim `fmPath`): the microphone path pre-emphasises (750 µs),
limits at the radio's headroom, filters to 3 kHz, adds FM's noise (rising with
frequency), de-emphasises and keeps 300-3000 Hz; the data port is flat to 6 kHz with a
9 dB limiter. The SNR is the SNR in the band at the receiver's output.

| SNR | FM-Voice, 6 dB limiter | FM-Voice, 9 dB limiter | FM-Data |
|---|---|---|---|
| 0 dB | 409 (L2) | 409 (L2) | 2,538 (L3) |
| 5 dB | 2,219 (L5) | 2,219 (L5) | 5,691 (L6) |
| 10 dB | 4,404 (L8) | 4,596 (L8) | 10,931 (L9) |
| 15 dB | 5,196 (L9) | 5,196 (L9) | 17,033 (L11) |
| 20 dB | 7,793 (L11) | 8,628 (L12) | 20,263 (L12) |
| 25 dB | 8,628 (L12) | 10,391 (L13) | 28,351 (L14) |
| 30 dB and up | 8,628 (L12) | 12,138 (L14) | 28,351 (L14) |

Against VARA FM's published top rates: FM-Data 28,351 against wide 25,210 (1.12×);
FM-Voice 8,628 behind a 6 dB limiter (0.68× of narrow's 12,750), 12,138 behind a 9 dB
one (0.95×). 256QAM does not survive a hard 6 dB limiter, so FM-Voice's ladder stops at
level 12 (64QAM 5/6); a radio with more headroom would allow 13-14.

### FM against VARA FM, re-measured — 2026-12-04

FM-Voice now uses more of the voice path's band: **34 carriers 450-3000 Hz** (was 32,
450-2850 Hz), the same 75 Hz spacing and 1 ms prefix on every level. Tried and dropped:
- carriers below 450 Hz (from 375 Hz: 13,380 bps on long bursts behind a 9 dB limiter,
  but level 12's short bursts failed behind a 6 dB one; from 300 Hz level 14 failed). The
  radio limits after its pre-emphasis, so the clipping lands evenly on the pre-emphasised
  signal and the receiver's de-emphasis lifts it most where the signal was cut most: the
  lowest carriers have the worst signal to distortion;
- a 0.5 or 0.75 ms short prefix on levels 12-14 (+1-4 %, but a few % of bursts lost at
  25-30 dB to the tail of the emphasis and audio filters).

Same paths as above, 32 bursts a point (2 seeds x 16), the best level delivering 90 % or
more, with levels 5-6 now 16QAM 1/3 and 2/5:

| SNR | FM-Voice, 6 dB limiter | FM-Voice, 9 dB limiter | FM-Data (9 dB) |
|---|---|---|---|
| 0 dB | 394 (L2) | 394 (L2) | 2,508 (L3) |
| 5 dB | 2,364 (L5) | 2,364 (L5) | 6,197 (L6) |
| 10 dB | 4,837 (L8) | 4,888 (L8) | 11,772 (L9) |
| 15 dB | 5,527 (L9) | 7,286 (L10) | 17,764 (L11) |
| 20 dB | 8,290 (L11) | 9,263 (L12) | 23,154 (L13) |
| 25 dB | 9,263 (L12) | 11,053 (L13) | 28,310 (L14) |
| 30 dB | 9,263 (L12) | **12,929 (L14)** | **28,351 (L14)** |

Against VARA FM's published top rates (no VARA FM model runs in this simulator, so only
the tops compare): **FM-Data 28,351 against wide 25,210 (1.12x); FM-Voice 12,929 against
narrow 12,750 (1.01x) with the radio's limiter 9 dB above the average** (was 12,138,
0.95x). Behind a hard 6 dB limiter FM-Voice tops at 9,263 (0.73x; was 8,628): the
limiter's clipping leaves about 20 dB of signal to distortion, below what 256QAM needs,
whatever the transmitter does (it clips after the radio's pre-emphasis). On FM the
headroom is the operator's drive setting, and 3 dB less drive costs 3 dB of SNR that a
fully quieted FM link (30 dB and up) does not miss: set the audio level so the radio's
limiter has about 9 dB of headroom (its ALC / deviation limiter just not acting).
The FM ladders (src/link/Ladder.cpp) take the thresholds measured here (FM-Voice: the
6 dB column, so it stops at level 12; FM-Data: its own).

Tried for the 6 dB limiter, did not help: the carriers' power tilted by |pre-emphasis|^-a
(the same mean power), 12 bursts a point. Towards the low carriers it only hurts (level
12 at 30 dB: a = 0.5 94 %, 0.75 59 %, 1 21 %; flat 100 %); towards the high ones as well
(a = -0.25 100 %, -0.5 95 %); level 13 decodes with none. Flat stays.

### Other HF profiles (`hf2300`, `hf500`, `hf-robust`)

Each through an SSB receive filter fitting it (HF-2300 300-2700 Hz, HF-500 1200-1800 Hz,
HF-Robust 100-2950 Hz), the SNR in 2.5 kHz as for HF-2750, offset ±5 Hz; 12 bursts a
point (HF-500: 6). The best level delivering 90 % or more, net bits per second.

| SNR | HF-2300 noise | HF-2300 mid-moderate | HF-500 noise | HF-500 mid-moderate |
|---|---|---|---|---|
| 0 dB | 337 | 0 | 285 | 0 |
| 5 dB | 1,908 | 309 | 626 | 0 |
| 10 dB | 3,788 | 1,235 | 956 | 62 |
| 15 dB | 5,152 | 2,020 | 1,121 | 209 |
| 20 dB | 7,870 | 1,815 | 1,423 | 0 |
| 25 dB | 10,975 | 3,788 | 1,423 | 150 |
| 30 dB | 10,975 | 3,577 | 1,423 | 150 |

HF-2300 tops at 10,975 bps (84 % of HF-2750's 13,022, in 85 % of its band). HF-500 is
made for a quiet 500 Hz slot on noise; on a fading path its 10 carriers and long bursts
(a codeword spans 4-15 s) leave it weak — HF-Robust or HF-2750 there.

HF-Robust against HF-2750 where HF-2750's 5 ms prefix is short or the fading fast:

| SNR | HF-Robust mid-disturbed (2 ms, 1 Hz) | HF-2750 mid-disturbed | HF-Robust NVIS (7 ms, 1 Hz) | HF-2750 NVIS |
|---|---|---|---|---|
| 5 dB | 319 | 359 | 319 | 0 |
| 10 dB | 931 | 1,056 | 905 | 0 |
| 15 dB | 1,681 | 1,573 | 853 | 359 |
| 20 dB | 2,902 | 968 | 1,275 | 0 |
| 25 dB | 1,836 | 391 | 1,333 | 0 |
| 30 dB | 2,660 | 1,982 | 1,275 | 0 |

On NVIS (7 ms of delay spread) HF-2750 hardly works and HF-Robust carries 0.3-1.3 kbps;
on disturbed mid-latitude paths HF-Robust is ahead from 15 dB. Under fading 12 bursts a
point still leave a few hundred bps of spread (the dips at 20-25 dB). On the
high-latitude disturbed channel (30 Hz Doppler) no profile delivers 90 % at any SNR.
`tests/test_hf_profiles.cpp`: every level of each at 30 dB, short bursts at 5 dB, two
engines over real audio.

### SDR, complex baseband (`sdr-25`, `sdr-50`, `sdr-100`)

IQ through `sim::Channel::applyIQ` on noise only (no fading: line of sight on 2 m /
70 cm), offset ±50 Hz, bursts of about 0.5 s, the SNR in the profile's band (24.8 / 50 /
100 kHz).

| SNR | SDR-25 | SDR-50 | SDR-100 |
|---|---|---|---|
| 0 dB | 3,911 (L2) | 19,566 (L3) | 34,363 (L3) |
| 5 dB | 21,267 (L6) | 46,222 (L6) | 77,706 (L6) |
| 10 dB | 43,441 (L8) | 85,957 (L8) | 145,448 (L8) |
| 15 dB | 64,273 (L10) | 129,280 (L10) | 218,681 (L10) |
| 20 dB | 81,616 (L12) | 161,600 (L12) | 274,995 (L12) |
| 25 dB and up | 114,263 (L14) | 226,240 (L14) | 384,762 (L14) |

The thresholds (lowest 5 dB step at 90 %) are the same for the three: L2 0, L3-L6 5,
L7-L8 10, L9-L10 15, L11-L12 20, L13-L14 25 dB — the SDR ladder (src/link/Ladder.cpp).
`tests/test_sdr.cpp`: every level of each profile at 35 dB, 120 Hz off; short bursts at
0 dB; the IQ channel's SNR (10.00 dB asked 10). Not yet: a radio link for IQ (HackRF), so
the live program refuses the SDR profiles.

# SpeedX — an open high-speed data protocol for amateur radio

**Design and specification, version 0.2 (2026-12-02).** Approved design (2026-12-01);
§3.2a, §5.2 and the measurements describe what is built; §3.2-§3.4, §4 and §5-§5.1 are the
original design, and where they differ from what was built (the preambles, the header,
the pilot density, the levels, PAPR, ACK contents, SSIDs) SPEC.md §11 lists how.

**The bit-exact specification is [SPEC.md](SPEC.md)**: everything a second implementation
needs, from the code (where the two differ, SPEC.md and the code win; SPEC.md §11 lists
where). This document keeps the design and its reasons.

SpeedX is an independent protocol: fully documented, free to implement, built for the
highest throughput a voice channel allows, and for SDR's wider channels. It takes no
tables, seeds or code from any other modem. Code: MIT (this repository). This
specification: CC BY 4.0, so anyone may write another implementation, open or closed.

Figures marked **[P]** are published or measured by others; **[E]** are our estimates,
to be replaced by our own simulator measurements before any claim is made.

---

## 1. What to beat (research, 2026-12-01)

| Modem | Bandwidth | Top net rate | Low end | Waveform / FEC |
|---|---|---|---|---|
| VARA HF (closed) | 2750 Hz | **8,489 bps** [P] | 18 bps | OFDM; FEC not public |
| Mercury v2 (open, GPL-3) | 2750 Hz | 3,897 bps at 11.7 dB [P] | 31 bps at −14 dB [P] | OFDM + MFSK, LDPC 16200, HARQ, RS carousel |
| codec2 datac (FreeDATA) | 1700 Hz | 980 bps at 5 dB [P] | 64 bps at −4 dB [P] | OFDM QPSK, LDPC |
| PACTOR-4 (closed) | 2400 Hz | ~5.5 kbps raw [P] | chirp | serial tone 1800 Bd |
| MIL-STD-188-110C App. D | 3 kHz | 16 kbps (256QAM) [P] | 75 bps | serial tone 2400 Bd, convolutional |
| VARA FM (closed) | FM narrow / wide | 12,750 / 25,210 bps [P] | ~550 bps | not public |

**Rules that shape it (US):** HF data: no symbol-rate limit since 8 Jan 2024, **2.8 kHz
bandwidth limit** [P] (FCC R&O, 13 Nov 2023). VHF/UHF limits still in Part 97.307(f)
(19.6 kbaud / 20 kHz on 6 m and 2 m; 56 kbaud / 100 kHz on 1.25 m and 70 cm) until a
final order says otherwise — the protocol carries per-country **profiles** that cap
bandwidth and symbol rate. No encryption on amateur bands; the station's callsign is in
every header and sent in clear ID frames (Part 97.119).

**HF channel** (ITU-R F.1487): mid-latitude delay 0.5–2 ms, Doppler 0.1–1 Hz; NVIS 7 ms;
high latitude up to 7 ms and 30 Hz [P]. SpeedX is tested against these in a simulator.

## 2. Principles

1. **OFDM with a cyclic prefix** (as every open modem chose): one-tap equalisation, per-
   carrier notching, clean soft decisions for LDPC. PAPR handled per level (2.6).
2. **Coherent everywhere it pays**: scattered pilots, absolute QAM up to 256QAM.
3. **One code family, rate-compatible**: our own quasi-cyclic LDPC (protograph, designed
   in the repository with our own tools — no patent pool), rates 1/4 to 8/9 by
   puncturing / extension, so **incremental redundancy (IR-HARQ)**: a lost codeword is
   repaired by sending only more parity, never the whole frame again.
4. **Adaptive by measurement**: the receiver reports SNR per carrier group and its LDPC
   margin; the sender picks the next level; hysteresis from delivery (as Mercury).
5. **Short turnarounds**: ACKs are short robust bursts; the link keeps the channel.
6. **Same protocol on every path**: sound card (any transceiver) or HackRF; only the
   profile (bandwidth, spacing, CP) changes.

## 3. Physical layer

### 3.1 Profiles

| Profile | Use | Band (audio) | Spacing | Carriers | CP | Symbol | Notes |
|---|---|---|---|---|---|---|---|
| **HF-2750** | HF, good / normal | 200–2900 Hz | 50 Hz | 54 | 5 ms (2.5 ms "short" on good paths) | 25 ms | the main mode |
| **HF-2300** | HF, narrower filters | 350–2650 Hz | 50 Hz | 46 | 5 ms | 25 ms | built (X5, `hf2300`) [M] |
| **HF-500** | crowded bands | 1250–1750 Hz | 50 Hz | 10 | 5 ms | 25 ms | built (X5, `hf500`): a 36-symbol header and 66-symbol short bursts (the same repetition on 10 carriers) [M] |
| **HF-Robust** | NVIS, disturbed, high latitude | 300–2700 Hz | 25 Hz | 96 | 8 ms (no short prefix) | 48 ms | built (X5, `hf-robust`): 7 ms delay tolerant [M] |
| **Floor** | weakest signals | 200–2850 Hz | 50 Hz | 54, BPSK/QPSK with repetition | 5 ms | 25 ms | built (X3b, `src/speedx/Floor.h`): levels F0–F4, 33–745 bps, down to −15 dB [M, docs/RESULTS.md] |
| **FM-Voice** | FM radios, mic/speaker | 450–2850 Hz | 75 Hz | 32 | 1 ms | 14.3 ms | built (X5, `fm-voice`): pre/de-emphasis learned by the channel estimate; OFDM levels 2–12 [M] |
| **FM-Data** | 9600 data port | 300–5800 Hz | 100 Hz | 55 | 1 ms | 11 ms | built (X5, `fm-data`): levels 2–14 [M] |
| **SDR-25** | HackRF direct, 2 m / 70 cm where allowed | complex baseband 96 kS/s, +2.0…+26.8 kHz | 400 Hz | 62 | 0.5 ms | 3 ms | built (X5, `sdr-25`): IQ, not audio [M] |
| **SDR-50** | as SDR-25 | 144 kS/s, +3…+53 kHz | 500 Hz | 100 | 0.5 ms | 2.5 ms | built (X5, `sdr-50`) [M] |
| **SDR-100** | as SDR-25 | 252 kS/s, +5…+105 kHz | 1000 Hz | 100 | 0.5 ms | 1.5 ms | built (X5, `sdr-100`) [M] |

### 3.2 Frame

```
 ┌──────────┬────────────┬───────────────────────────────────────────┐
 │ preamble │  header    │  payload: K codewords, each with its CRC   │
 │ 2 symbols│ 1-2 symbols│  (data cells + scattered pilots)           │
 └──────────┴────────────┴───────────────────────────────────────────┘
```

* **Preamble**: two symbols of a Zadoff-Chu sequence (timing, frequency to ±50 Hz,
  coarse SNR, profile detection).
* **Header** (BPSK, rate 1/4, CRC-16): protocol version, profile, level, session id,
  sequence numbers, codeword count, callsign hash of the sender, flags.
* **Payload**: codewords of the level's LDPC size, each with a CRC-32; a frame lasts
  2–8 s (the level and link decide).
* **Pilots**: scattered diamond, every 4th carrier, shifted every symbol (about 8 %),
  plus the two edge carriers — samples about 4 ms of delay and 5 Hz of Doppler [E].

### 3.2a Floor bursts (built 2026-12-02)

For signals the OFDM preamble cannot find, a burst of its own on the same grid:

```
 ┌──────────────────────────┬───────────────────────────────────────────────┐
 │ preamble: one known      │ header cells spread over the first codeword's  │
 │ symbol x Np, +-1 signs   │ span (F3, F4) or none (F0-F2: one codeword,    │
 │ (the signs tell the      │ header fields in its first 4 bytes); data      │
 │ level), Np = 16-40       │ cells BPSK/QPSK, each coded bit repeated;      │
 │                          │ the OFDM levels' scattered pilots              │
 └──────────────────────────┴───────────────────────────────────────────────┘
```

Seeds (ours): floor symbol and signs 0xF1005D, data scrambling 0x5F1C4A, header
scrambling 0x5F1EAD. LDPC z = 64 (121 bytes a codeword, 117 on F0-F2). Receiver:
coherent preamble search (±50 Hz), channel from preamble and pilots averaged in time
and denoised in the delay domain, then decision-directed from the LDPC posteriors.

| Level | Cells | Rate | Preamble | Net rate | AWGN, 90 %+ [M] |
|---|---|---|---|---|---|
| F0 | BPSK | 1/48 | 40 | 33 bps | −12.5 dB (75 % at −15) |
| F1 | BPSK | 1/24 | 32 | 65 bps | −12.5 dB |
| F2 | BPSK | 1/16 | 24 | 97 bps | −10 dB |
| F3 | BPSK | 1/6 | 16 | 229–255 bps | −5 dB |
| F4 | QPSK | 1/4 | 16 | 745 bps | 0 dB (85 % at −2.5) |

### 3.3 Levels (HF-2750, normal CP)

| Level | Modulation | Code rate | Net rate [E] | SNR in 2.5 kHz, AWGN [E] |
|---|---|---|---|---|
| F0–F4 | Floor (its own bursts, below) | 1/48 … 1/4 | 33–745 bps [M] | −15 … −2.5 dB [M] |
| 2 | BPSK | 1/4 | ~400 bps | −2 dB |
| 3 | QPSK | 1/2 | ~1.6 kbps | 3 dB |
| 4 | QPSK | 3/4 | ~2.4 kbps | 6 dB |
| 5 | 16QAM | 1/2 | ~3.2 kbps | 8 dB |
| 6 | 16QAM | 3/4 | ~4.7 kbps | 11 dB |
| 7 | 64QAM | 2/3 | ~6.3 kbps | 15 dB |
| 8 | 64QAM | 3/4 | ~7.4 kbps | 17 dB |
| 9 | 64QAM | 5/6 (short CP) | ~9.8 kbps | 20 dB |
| 10 | 256QAM | 3/4 (short CP) | ~11.5 kbps | 25 dB |
| 11 | 256QAM | 7/8 (short CP) | ~13.4 kbps | 28 dB, needs a very linear transmitter |

Add 3–6 dB for fading. Goal: **above VARA HF's 8.5 kbps from level 9 up**, and more
throughput than VARA at equal SNR in the lower levels thanks to IR-HARQ (to be proven
in the simulator, §6).

### 3.4 PAPR

Clip-and-filter per level: about 5–6 dB on BPSK/QPSK (more average power from the same
transmitter), about 8–9 dB on 64/256QAM keeping the error vector under −28 to −33 dB
[E]. The transmitter's drive and the profile's ALC advice are part of the settings.

## 4. Coding

* **LDPC**: our own quasi-cyclic protograph family (a base matrix lifted by circulants),
  information blocks of 1024 and 4096 bits (short for control and slow levels, long for
  fast), rates 1/4–8/9 from one mother code by puncturing and extension, decoded with
  layered normalised min-sum (fixed point possible). Designed and verified in the
  repository (density evolution + simulation tools), so its performance is documented
  and nobody's patent pool is involved. (DVB-S2 is under a licensing pool, 5G NR LDPC is
  under FRAND patents — avoided.)
* **IR-HARQ**: redundancy versions of each codeword; a NACKed codeword gets more parity
  bits, combined with what was received (soft combining).
* **CRC-32** per codeword, CRC-16 on the header.
* **Interleaving**: across carriers and symbols within a frame (fading diversity).
* **Compression**: deflate (our own, already in the code base) when it helps.

## 5. Link layer

* **Connect**: CALL → ACCEPT handshake in the Floor or BPSK level, both callsigns in
  clear, session id agreed; optional authentication (HMAC with a shared key — signed,
  not encrypted).
* **Data**: the sender streams frames; the receiver answers each with an **ACK burst**
  (0.3–0.6 s, robust): a bitmap of the codewords received, the SNR per carrier group,
  the LDPC margin, and the level it recommends. Selective repeat with IR-HARQ.
* **Turnaround**: 100–200 ms allowed for PTT switch-over; the link measures and adapts.
* **Rate**: the sender follows the recommendation with hysteresis (up after N clean
  frames, down at once on losses).
* **Broadcast / beacon / CQ** frames (unconnected), and **ID frames** every 10 minutes
  and at the end of a contact.
* **Datagrams**: the link carries framed datagrams — the next phase puts **AX.25 and
  IP** on them (TCP/IP server and client, peer to peer, the IRC server).

### 5.1 Many stations on one channel (added 2026-12-01, Gustavo)

"multi peer so we can have multiple connections over ax25, make sure the speedy is also
able to handle multiple hosts in the same channel like kiss AFSK"; then: "use the
AX25ToolKit on my GH, it is ready for that, but I was meaning the multiple hosts on the
transport layer of the speedy layer, to avoid collision and so on like AFSK, but feel free
to modernize the AX25ToolKit". So: **SpeedX's own transport layer** shares the channel
among many hosts and avoids collisions; AX.25 and its many
connected sessions come from AX25Toolkit (github.com/solariun/AX25Toolkit), modernised
where useful, running on top. The transport layer:

* **Collision avoidance, beyond AFSK's CSMA**: carrier and preamble sense, slot time and
  p-persistence as KISS TNCs do, plus a short reservation for long transfers (a host
  announces the length of its burst in its first frame; the others hold off for it,
  like RTS/CTS, without an extra exchange), and ACK slots no backoff may take.
* **Fair sharing**: each host's backoff grows with the channel's load (heard frames and
  lost ones), so many hosts converge instead of colliding repeatedly.

* **Addressed frames**: every header carries the source and destination (callsign hash
  and SSID; the full callsigns in the payload where AX.25 needs them) and a broadcast
  address. A station decodes every frame it hears and keeps those addressed to it.
* **Channel access**: listen before talk (the receiver's carrier and preamble
  detection), KISS-style slot time and p-persistence, a random backoff after a lost
  frame; ACKs go after a short fixed gap that others' backoff never uses.
* **Per-frame rate**: the preamble and header are robust and the same for everyone; the
  header names the payload's level, chosen per destination (from what that station last
  reported), so near stations go fast while broadcasts and unknown stations go robust.
* **Two ways to run, frame by frame**: shared mode (CSMA, short frames, per-frame ACK)
  and point-to-point mode (two stations, long bursts, IR-HARQ and the ACK bursts of §5),
  entered when a connection is the only traffic heard.
* **KISS interface**: SpeedX as a TNC (KISS over TCP and over a serial port), so every
  AX.25 program uses it unchanged; AX.25 frames ride in SpeedX frames.
* **Many sessions**: AX25Toolkit above keeps any number of connected AX.25 sessions at
  once (several stations, or several SSIDs), each with its own window and timers, over
  one SpeedX channel; its KISS side plugs into the SpeedX transport directly.

### 5.2 The link protocol as built (X4, 2026-12-02)

Code: `src/link` (libspeedx-link; README there). Everything below is what a second
implementation needs to talk to this one.

**Burst kinds.** The PHY header's 4 flag bits: bits 0-1 the kind — 0 data (answered by
an ACK), 1 ACK, 2 broadcast, 3 control (a short burst: CALL, ACCEPT, RESET, BYE) —
bit 2 `kIncrement` (below), bit 3 `kMore` (data: the sender has more for this station
after this burst — datagrams queued, or slots not in it). Source and destination are the
12-bit station hashes (`stationHash`, of the base callsign: every SSID of a station
shares one modem); 0xFFF is everyone.

**Short bursts** (ACKs, any 12-byte control message): OFDM — P1, P2, the header
(level 2, 0 codewords) and 11 symbols carrying 12 bytes + CRC-16, convolutionally
coded (K = 7, rate 1/2, 236 bits) and repeated over the data cells, scrambled with
0x5A0C86; 0.475 s, holds to about -1 dB. Floor — the level's preamble with its own
sign pattern (seed offset 16), then the header's 40 bits, the 12 bytes and one CRC-16
over both, coded (316 bits) and repeated twice as often as the level's header would
be, scrambled with 0x5F150C; 1.1 s (F4) to 17.7 s (F0).

**The stream and its slots.** Per pair of stations and direction, datagrams (1-65535
bytes) are written as [length, 2 bytes big-endian][bytes]; a datagram starts only where
3 or more bytes are left in a slot, otherwise the slot ends in zeros (a zero length also
ends a slot). The stream is cut into 116-byte slots numbered from 0. A data codeword
carries 1 slot (z = 64 levels and the floor) or up to 4 (z = 256 levels), each as
[slot number & 0xFF][116 bytes]; the receiver places a slot at the number within 128
ahead of the next one it expects, ignores older ones, and delivers in order.

**ACK** (12 bytes): [0] the next slot expected & 0xFF; [1-8] a bitmap, bit 7 of byte 1
first: slot expect + 1 + i received; [9] the SNR it heard the data burst at, (dB + 20) x 4;
[10] the hold, 0.1 s steps (0-25.5 s): when the data burst had `kMore`, ackGap + that
burst's length again + ackGap + its answer's length, else 0; [11] 0. Sent `ackGap`
(0.3 s) after the data burst ends, as an OFDM short burst after OFDM data; after floor
data, as a floor short burst of the fastest floor level whose threshold is at most the
SNR heard less 3 dB (not slower than the data's level), or as an OFDM short burst when
that SNR less 3 dB is 0 dB or more (shorter answers on good paths; the sender hears every
kind). The sender
frees every slot below `expect` and every slot the bitmap marks; the rest of the burst's
slots go again first. A sender keeps at most 64 slots in flight.

**Incremental redundancy.** Every level sends a codeword's first n bits of its rate-1/4
mother codeword (64 columns of z bits, read as a circle); a data codeword's
sequence byte is its first slot's number & 0xFF, so the same slots make the same
codeword. When an ACK reports codewords of the last data burst missing, the next data
burst to that station carries header flag bit 2 (`kIncrement`) and starts with all of
them, in the same order, each from where its bits stopped (`Codeword::offset` = the bits
sent so far); new codewords may follow when there is room and the burst stays at the
data's rung. Increments may go up to `harqStep` (2) rungs faster at the same LDPC size
(fewer bits: a codeword that just missed needs little more), and then no new codewords
follow. The receiver keeps the soft values of every codeword of the last data burst
that failed, in order; the first k codewords of an increment burst (k = how many it
kept) are added to them and decoded, the rest are new; what still fails is kept for the
next. After a timeout, or a change of LDPC size, the slots go again as new codewords.

**Broadcasts**: a codeword holds entries [length 2 bytes, bit 15: continues in the next
codeword][bytes]; entries never cross codewords; a datagram ends in the burst it starts
in (the burst grows past its usual length for it, up to 63 codewords). Sent at F4 by
default on HF-2750 (the engine's `broadcastRung`; other profiles: OFDM level 6 in the
engine, level 2 in the live program), never answered. A receiver that loses a codeword
drops the first entry of the next one (it may be the tail of a datagram whose start
was lost: entries do not say they continue one).

**Rate**: per peer, the fastest rung of the ladder (F0-F4, OFDM 3-14) whose measured
threshold plus a margin is at most the SNR the peer last reported; the margin starts at
3 dB, falls 0.5 dB after a clean ACK, rises 0.75-1.5 dB with losses and 2 dB with a
timeout, within 1-12 dB. Before any report: the SNR we hear the peer at, or F4 as if 3 dB
above its threshold (so timeouts walk it down to the floor).

**Channel access**: a station transmits only when its receiver senses no carrier and no
reservation is running: a data burst heard reserves the channel until its ACK is over
(burst end + ackGap + the answer's length + 0.2 s), any other burst for 0.2 s after it.
**Hidden stations**: an ACK heard that is not for this station reserves the channel
for its hold too (0.2 s + hold after it), and an ACCEPT for others until ackGap +
`maxBurst` + ackGap + its own length after it — the caller's first data burst. So a
station that hears only the receiver keeps off the sender's next burst (measured:
`test_link`, two stations hidden from each other sending to a third, five runs: 29
collisions and 864 s with the holds, 48 and 1193 s without).
Then a gap of ackGap + one slot time (ACKs always go first), then p-persistence every
slot time with p = min((P + 1) / 256, 1 / the stations heard in the last minute,
itself included). A data burst without its ACK by burst end + ackGap + answer +
`ackGrace` (0.6 s) backs off 0..(4 x 2^retries) slots (retries capped at 5 for the
range); on the 21st in a row (more than `maxRetries`, 20) the peer's queue is dropped. A station that
has just sent an ACK may start its own data `ackGap` after it without contending (the
other station is still in its gap and hears it begin). Bursts are at most 4 s of data,
8 s while no third station has been heard for a minute.

**Sessions.** Data goes to a station only within a session; broadcasts need none.
Sending to a station without one opens it: a **CALL** (control, short burst) carrying a
session id (1-255, random) and the caller's callsign; the callee answers **ACCEPT**
`ackGap` after it, by the ACK's rule (the CALL's floor level, or faster when it was heard
well, or OFDM), with the same
session id, its own callsign and the SNR it heard the CALL at — the first data burst's
rate comes from it. A CALL is sent at the floor level the rate would choose for that
station (F4 when nothing is known; OFDM if the rung is OFDM); each unanswered CALL adds
2 dB to the margin, so the next goes one floor level lower, and backs off a random
0..2^retries (at most 4) times the CALL's length plus ackGap; after `maxCalls` (8) the
queue for that station is dropped. A session's first CALL waits a random 0..`callJitter`
(1 s) first (two stations starting together). A CALL heard reserves the channel until its ACCEPT
is over. A CALL with a session id other than the current one starts both directions
afresh: slots numbered from 0, what was kept of the other side's codewords forgotten,
and every datagram not yet known delivered (its last slot not acknowledged) queued again
whole, ahead of the rest — a datagram may therefore arrive twice across a restart, never
be lost or reordered. A CALL with the current session id (its ACCEPT was lost) is just
answered again. A station that receives data without a session answers **RESET**
instead of an ACK; the sender then starts afresh with a new CALL — so a station that
restarted recovers. Two stations calling each other at once: the one with the lower
station hash ignores the other's CALL and keeps its own. **BYE** closes a session (what
was queued for it is dropped); the other station forgets the session, and calls again
if it still has data. A session with nothing queued or in flight and nothing sent or
heard for `idleTimeout` (live: 600 s; 0 = never) is closed with a BYE.

**Signed sessions** (optional, `authKey`): stations sharing a key sign every control
message: bytes 9-11 = the first 3 bytes of HMAC-SHA-256(key, bytes 0-8 | source hash
(2 bytes) | destination hash (2 bytes) | UTC minute (4 bytes, seconds since 1970 / 60)),
all big-endian; the receiver accepts a tag for its minute ±2 and ignores unsigned or
wrongly signed control messages. Signed, not encrypted (amateur rules): only a key
holder opens, resets or closes a session; data bursts are not signed (they need a
session, which needs a signed CALL / ACCEPT).

**Control messages** (12 bytes): [0] type: 1 CALL, 2 ACCEPT, 3 RESET, 4 BYE;
[1] session id (RESET: 0); [2-7] the sender's callsign, 7 characters of 6 bits from the
top bit of byte 2 (0 none, 1-26 A-Z, 27-36 0-9, 37 '/', 38 '-'; the 48th bits 0);
[8] ACCEPT: the SNR the CALL was heard at, (dB + 20) x 4; [9-11] the tag of a signed
session, else 0.

**KISS TNC**: KISS over TCP (any number of clients) and over a pseudo-terminal; data
frames carry AX.25: UI frames go as broadcasts, others reliably to the station their
AX.25 destination names (base callsign). P and SLOTTIME set the channel access.

### 5.3 Live (X6, 2026-12-02)

A station hears a continuous stream. The streaming receiver (`src/live`) looks at the
newest audio every 0.1 s for an OFDM preamble and header, and every 0.5 s for floor
preambles (searched only where they end in the new audio); each tells its burst's kind,
level and length (a floor data burst of several codewords tells its length once its first
codeword's span, which holds the header, has arrived). When a burst's end has arrived,
its span alone is decoded — so each burst is decoded once, within about 0.2 s of its
end. Carrier sense: a burst under way, or the 20 ms power in SpeedX's band (250-2800 Hz) more
than 4 dB over a noise floor that follows the quietest level (measured in the band, a
signal 12 dB over the noise in 2.5 kHz shows as such, not as the 2-3 dB it adds to the
whole 0-24 kHz). Detections that would start while the station was deaf (its own
transmission) are ignored: they are the edge of the silence. The station's clock is the received audio's; while
it transmits, it hears silence and the clock goes on. Live ACK gap 0.5 s, grace 1 s.

## 6. Proving it

* **Channel simulator** in the repository: AWGN; Watterson fading with the F.1487
  profiles; frequency offset; clock drift; SSB filters; FM pre/de-emphasis; clipping.
* **Curves** per level: frame error rate and net throughput against SNR, for each
  profile and channel; published in the repository (`docs/RESULTS.md`).
* **Against other modems**: their published figures (§1), and comparison numbers
  measured through the same simulator with an independent re-implementation kept
  outside this repository (docs/RESULTS.md); SpeedX is claimed faster only where the
  curves show it.
* **On air**: two stations (Gustavo), audio cable first, then radios; HackRF wide modes
  into a dummy load.

## 7. Implementation plan (every part a library)

| Step | What | Status |
|---|---|---|
| X1 | Channel simulator (`libspeedx-sim`) | done: the F.1487 profiles reproduce their delay and Doppler |
| X2 | LDPC family: design tools, encoder, decoder | done: within about 1 dB of the code's thresholds |
| X3 | HF-2750 OFDM levels 2–14 and floor levels F0–F4 | done, measured (docs/RESULTS.md) |
| X4 | Link layer: ACK bursts, selective repeat, rate, shared channel, KISS TNC, AX25Toolkit on top, IR-HARQ, sessions (CALL / ACCEPT / RESET / BYE) (§5.2) | done |
| X5 | Profiles: HF-2300, HF-500, Robust, FM-Voice, FM-Data, SDR | done: every profile built and measured (docs/RESULTS.md), each with its ladder; clip-and-filter on every OFDM burst |
| X6 | A SpeedX program (sound card and SDR, live, TUI and headless) and a streaming receiver | done for the sound card, headless and TUI (`speedx run`, `speedx tui`, `libspeedx-live`), every profile; the HackRF One directly (SSB for hf2750, IQ for sdr-25/50/100) |
| X7 | This document becomes the full bit-exact specification | done: [SPEC.md](SPEC.md), with generated tables and test vectors (`bin/speedx-vectors`) and a second transmitter written from it (`tests/test_spec.cpp`) |

## 8. Decisions (approved by Gustavo)

1. **Name and licences**: "SpeedX", its own repository; code MIT, specification CC BY 4.0
   (2026-12-02: "I want speedx to be a self contained repo … I want it fully free").
2. **LDPC**: our own QC-LDPC family (no patent pools), not DVB-S2 / 5G NR.
3. **HF-2750 first**, then the other profiles.
4. **Targets**: above 8.5 kbps on good HF paths, ahead of the best-known modems at every
   SNR measured, down to about −15 dB at the bottom — published as measured curves.

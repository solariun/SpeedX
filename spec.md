# SpeedX — specification (spec-driven development)

What this repository is, what was decided, what is proven and what is open. Updated
with every change.

### Changelog

| Date | Change |
|---|---|
| 2026-12-02 | **Floor decoding about 6x faster** (P2 updated): a receiver that knows where a floor burst begins searches for its preamble only there (`FloorDemodulator::receive(x, startSeconds)`, `Phy::hear(..., floorStart)`; the streaming receiver passes it): an F0 burst (28 s) decodes in 0.42 s instead of 2.5 s, F2 in 0.25 s instead of 1.15 s, the same bursts decoded (TUIRadio fell behind on busy channels: its P43). |
| 2026-12-02 | **X5: HF-2300, HF-500, HF-Robust** (E16): profiles `hf2300` (46 carriers, 350-2650 Hz), `hf500` (10 carriers, 1250-1750 Hz, 36-symbol header, 66-symbol short bursts) and `hf-robust` (96 carriers 25 Hz apart, 300-2700 Hz, 8 ms prefix), OFDM ladders; `Profile::shortSymbols`; narrow profiles keep a burst only when its header's CRC holds (a 10-carrier P2 is passed by chance), and a burst found again replaces one whose header failed; `speedx-curve` takes `hf2300`, `hf500`, `hf-robust[:CHANNEL]`; the profiles in `speedx` and its TUI; `test_hf_profiles` 12. |
| 2026-12-02 | **Link: signed sessions, idle timeout, hidden stations, shorter answers** (E15; P1, P3, P4 updated): optional `authKey` — CALL / ACCEPT / RESET / BYE carry a 24-bit HMAC-SHA-256 tag over the message, both hashes and the UTC minute (±2), unsigned ones ignored (`Auth.h`, our own SHA-256); `idleTimeout` closes quiet sessions with a BYE; a session's first CALL waits a random 0..`callJitter`, and an unanswered CALL backs off up to 4 CALLs' length (not slot times: floor CALLs last seconds); data bursts carry `kMore`, ACKs a hold (byte 10) and ACCEPTs an implied one, honoured by stations they are not for (hidden stations); floor bursts heard well are answered at a faster floor level or as an OFDM short burst. Settings `auth_key`, `idle_timeout`, `call_jitter` (TUI too). |
| 2026-12-02 | **X6: the HackRF link** (E14; R6, P2 updated): `src/usb`, `src/hackrf` (the HackRF One driver, receive and transmit, our own USB layer) and `HackRfRadio` / `HackRfAirLink` brought in from VARA-Modem and made MIT (libhackrf's protocol credited under its real licence, BSD-3-Clause: `licenses/`); the air link gains an IQ mode (`iqRate`: the real form of complex baseband, `AnalyticFilter`, `iqFromReal`, `realFromIq`) and gives the receiver silence while sending; `radio::Link::rate()`; the streaming receiver, core and station run at the profile's rate (`analyticOf` takes a rate); settings `radio`, `frequency`, `hackrf_serial`, `tx_allowed`, `tx_gain`, `tx_amp`, `rx_gain`, `ppm`, in the TUI too; the TUI's spectrum spans an SDR profile; `speedx devices` lists HackRFs; `speedx decode --profile` (I/Q WAV for sdr-*). Tests: `test_hackrf_tx` 76 (IQ mode on the fake board), `test_sdr` 12 (no SNR lost by the real form; two live sdr-25 stations over simulated IQ). |
| 2026-12-02 | **X5: FM and SDR profiles** (E12, E13; R6 updated): profiles `fm-voice` (75 Hz, 32 carriers, 450-2850 Hz), `fm-data` (100 Hz, 55 carriers, 300-5800 Hz), `sdr-25`, `sdr-50`, `sdr-100` (complex baseband at 96 / 144 / 252 kS/s: `burstIQ`, `receiveIQ`); clip-and-filter on every OFDM burst (real PAPR 8.5-12 dB by modulation); P1 on even absolute bins; ladders per profile (FM-Voice 2-12, FM-Data 2-14, SDR 2-14); the simulator's FM paths (`fmPath`) and `applyIQ`; `speedx-curve` takes fm-voice, fm-data, sdr-*; `profile` setting in `speedx` (hf2750, fm-voice, fm-data; SDR refused until an IQ link); `test_fm` 7, `test_sdr` 10. Measured: FM-Data 28,351 bps, FM-Voice 8,628 (6 dB limiter) / 12,138 (9 dB), SDR-25/50/100 114 / 226 / 385 kbps at 25 dB. |
| 2026-12-02 | **X6: the TUI and carrier-sense fixes** (E11 updated, P2 narrowed): `speedx tui` (Graphicx, a submodule; `make check-no-render`): spectrum and level, stations table, timeline of bursts heard and sent, log with datagrams, settings form (Apply saves and restarts), text to everyone, close a session; `src/app/Settings` (settings, station and TNC shared by run and tui); `KissTnc::setTap`; Station hooks (heard, sent, audio tap, busy, pending). Fixed (Gustavo: "and fix"): the energy carrier sense now measures SpeedX's band only, so the second station hears the first's CALL and waits (no first-CALL collision); detections at the edge of a station's own transmission (deaf) are ignored. Live 12 dB, 3 kB + 1 kB both ways: 15 s, no timeouts (was 36 s, 3 timeouts). |
| 2026-12-02 | **X6, SpeedX live** (E11, P2 narrowed): the `speedx` program (devices, run, decode, config; INI settings; KISS over TCP and a pseudo-terminal; `--for`); `src/live` (StreamReceiver: bursts found as they begin, decoded once at their end, carrier sense; Station: core on the received audio's clock and the threaded station on a sound card); `src/audio` and `src/radio` brought in (sound in and out, device lists, WAV/FLAC, PTT by serial line, Icom, Yaesu, Kenwood or VOX, the sound-card link; while transmitting it now delivers silence so the clock goes on); `FloorDemodulator::detect` (preambles only, in the newest audio; running sums; levels compared by coherence); `test_live` 4, `test_audio_io` 50. |
| 2026-12-02 | **Sessions: the connect handshake** (D9, E9, P1 closed): control messages (header kind 3, 12-byte short bursts: CALL, ACCEPT, RESET, BYE with a session id and the sender's callsign); data only within a session, which `send()` opens by itself; the CALL walks down the floor levels when unanswered, the ACCEPT reports the SNR heard (the first rate); a new session starts both directions afresh, re-queuing whole the datagrams not known delivered; data without a session is answered RESET (a restarted station recovers); both calling at once: the lower hash keeps its CALL; BYE closes. API `connected`, `callsignOf`, `disconnect`; `test_link` 18. |
| 2026-12-02 | **IR-HARQ in the link engine** (E8, P1 closed): codewords an ACK reports missing go next as increments (`kIncrement`), in order, first in the burst, by default up to 2 rungs faster at the same LDPC size; new codewords follow when the increments stay at the data's rung; the receiver keeps failed codewords' soft values (`SoftCodeword::keep`, `decode`). A codeword's sequence byte is its first slot's number. `tools/link-curve`; `test_link` 12, `test_link_audio` 5. Measured over real audio: never slower, up to 35 % faster (docs/RESULTS.md). |
| 2026-12-02 | **Its own repository** (Gustavo: "I want speedx to be a self contained repo … I do not want to be linked to VARA, our speedx is something else and I want it fully free"): SpeedX moved out of VARA-Modem with its history summarised here; MIT licence, specification CC BY 4.0; its own FFT (`src/speedx/Fft`, `test_fft`) replaces the one it borrowed; libraries renamed libspeedx, libspeedx-link, libspeedx-sim; VARA appears only as comparison numbers (docs/RESULTS.md). Also new: **IR-HARQ in the physical layer** (`Harq.h`: `Codeword::offset`, soft values of failed codewords, the `kIncrement` header flag; `test_harq`: OFDM 64QAM 3/4 5 dB under its threshold, 18 of 18 failed codewords decoded with one increment, 12 with the same bits again). |
| 2026-12-02 | X4 (before its own repository): short bursts for ACKs; the link layer (Ladder, Engine, Phy); the KISS TNC over TCP and a pseudo-terminal; AX25Toolkit's AX.25 over SpeedX; the OFDM receiver about 70x faster on noise. |
| 2026-12-02 | X3b (before its own repository): floor levels F0-F4. |
| 2026-12-01 | X1-X3 (before its own repository): channel simulator, LDPC code, HF-2750 OFDM levels. |

## 0. Decisions

| # | Decision |
|---|---|
| D1 | **Strict C++11, no third-party libraries**; MIT; every part a library with a documented API. |
| D2 | **Independent**: no tables, seeds or code from any other modem. Other modems appear only as published or measured comparison numbers. |
| D3 | **Nothing claimed until measured**: every figure comes from the simulator (`src/sim`). |
| D4 | **Our own rate-compatible QC-LDPC code** at every level (8/9 down to 1/4, K = 1024 and 4096), designed by PEXIT and lifted against short cycles. |
| D5 | **Coherent OFDM with scattered pilots for the speed; coherent floor levels for the bottom** (a long coherent preamble, repetition, decision-directed estimation): measured better than non-coherent tone shifting at every SNR tried. |
| D6 | **The link layer is a clock-driven engine** (no threads, no audio inside), so one engine runs on a radio, in a simulation of many stations, or in a test; reliability in 116-byte slots with a 12-byte ACK after each data burst; the channel shared by carrier sense, reservations and p-persistence. |
| D7 | **AX.25 is not reimplemented**: SpeedX is a KISS TNC, and AX.25 programs (AX25Toolkit) run on it unchanged. |
| D9 | **Sessions**: data between two stations only within a session opened by CALL / ACCEPT (session id, full callsigns, the first rate from the SNR heard); a new session restarts both directions and re-queues whole every datagram not known delivered — a datagram may come twice across a restart, never lost or reordered (AX.25 above tolerates duplicates); a station without a session answers RESET, so restarts recover. |
| D8 | **Incremental redundancy**: a failed codeword is sent again from where its bits stopped in the rate-1/4 mother codeword (a circle); the receiver adds the soft values. Increments go up to 2 rungs faster (shorter): measured never slower, where same-rung increments were up to 20 % slower. |

## 1. Files and build

| Path | Contents |
|---|---|
| `src/speedx/` | physical layer: Ldpc, LdpcDesign, LdpcTables, Ofdm, Floor, Harq, Fft, Common |
| `src/link/` | link layer: Ladder, Engine, Phy, Kiss |
| `src/sim/` | channel simulator |
| `src/live/`, `src/audio/`, `src/radio/`, `src/app/` | live station and streaming receiver; sound in and out; PTT, the sound-card link and the HackRF link; the `speedx` program (run, tui, decode) |
| `src/usb/`, `src/hackrf/` | our own USB layer (IOKit, Linux usbfs) and the HackRF One driver |
| `licenses/` | third-party notices (libhackrf's BSD-3-Clause, for the protocol the driver follows) |
| `external/Graphicx` | submodule: the TUI's widgets |
| `tools/` | speedx-curve, link-curve, ldpc-design, ldpc-curve |
| `tests/` | test_fft, test_sim, test_ldpc, test_ofdm, test_floor, test_harq, test_link, test_link_audio, test_kiss, test_ax25, test_live, test_audio_io, test_fm, test_sdr, test_hackrf_tx, test_hf_profiles |
| `docs/PROTOCOL.md`, `docs/RESULTS.md` | the protocol (CC BY 4.0) and the measurements |
| `external/AX25Toolkit` | submodule, for test_ax25 only |

`make`, `make test`, `make clean`.

## 2. Requirements

| # | Requirement | Status |
|---|---|---|
| R1 | Faster than the best-known HF modems at every SNR measured | done except 10-15 dB under fading (0.93-0.95x, within the spread) and −15 dB under fading (nobody delivers) — E3, E4 |
| R2 | Down to about −15 dB | 25 bps at −15 dB on a clean channel (E4) |
| R3 | Many stations on one channel; reliable datagrams | done (E5) |
| R4 | Works with AX.25 programs | KISS TNC, AX25Toolkit sessions (E6) |
| R5 | Fully free | MIT, specification CC BY 4.0 |
| R6 | Other profiles (HF-2300, HF-500, Robust, FM, SDR); a live program | done: every profile built and measured (E12, E13, E16); live program and TUI on a sound card (E11) and a HackRF (E14) |

## 3. Evidence

| # | What | Result |
|---|---|---|
| E1 | `test_fft` 6/6, `test_sim` 13/13 | FFT within 1e-12 of a direct DFT (lengths 1-3840); the simulator's Doppler, delays, SNR, offset, clock, filter and clipping as asked |
| E2 | `test_ldpc` 12/12, docs/RESULTS.md | thresholds 3.22 / 1.14 / 0.27 / −0.65 dB at 8/9, 2/3, 1/2, 1/4; 1 % lost at 0.25-3.75 dB |
| E3 | `test_ofdm` 35/35, docs/RESULTS.md | every level at its target SNR; short bursts 10/10 at 0 dB; 1.22-2.11x the comparison above 5 dB clean, 1.27-1.56x from 20 dB under fading |
| E4 | `test_floor` 25/25, docs/RESULTS.md | F0-F4: 25 bps at −15 dB (comparison 0), 2.5-3.8x from −12.5 to 0 dB under fading |
| E5 | `test_link` 18/18, `test_link_audio` 5/5 | 40 kB at 15 dB at 71 % of the level's rate; four stations at once all delivered; real audio at 12, 3 (fading) and −7 dB |
| E6 | `test_kiss` 8/8, `test_ax25` 5/5 | two TNCs over TCP and pseudo-terminals; AX25Toolkit: two sessions at once, 1.5 kB each way, APRS UI to all, clean disconnects |
| E9 | `test_link` 18/18 (sessions) | CALL / ACCEPT with both stations calling at once (one session, callsigns learned both ways); the receiver restarted mid-transfer (40 of 120 datagrams in): RESET, a new session, all 120 delivered in order; the sender restarted: new datagrams delivered after the old ones, no stall; BYE closes both sides; at −9 dB the CALL walks down (3 CALLs) to F2; nobody answering gives up after 8 CALLs (134 s, was 553 s); both ways at once 98 s (80 s before sessions: the two first CALLs collide) |
| E8 | `link-curve`, 72 transfers over real audio (docs/RESULTS.md) | with IR-HARQ (increments 2 rungs faster) never slower than without, +2 % to +35 % (disturbed fading at 10 dB: 71 s against 108 s); every transfer whole and in order |
| E7 | `test_harq` 4/4 | one increment decodes every failed codeword 5 dB under the level's threshold (OFDM 64QAM 3/4: 18/18; same bits again: 12/18); floor F4 12/12 |
| E12 | `test_fm` 7/7, docs/RESULTS.md | the FM paths' SNR and noise slope as asked; every ladder level through its FM path at 40 dB; two engines at 20 dB over each FM path, 4 kB whole; FM-Data 28,351 bps from 25 dB (1.12× VARA FM wide), FM-Voice 8,628 behind a 6 dB limiter, 12,138 behind 9 dB |
| E13 | `test_sdr` 10/10, docs/RESULTS.md | IQ channel SNR 10.00 dB for 10; every level of SDR-25/50/100 at 35 dB, 120 Hz off; short bursts at 0 dB; 114 / 226 / 385 kbps at 25 dB, the same thresholds for all three |
| E16 | `test_hf_profiles` 12/12, docs/RESULTS.md | HF-2300, HF-500, HF-Robust through SSB filters fitting each: every ladder level at 30 dB, short bursts at 5 dB, two engines over real audio (3 kB at 15 dB in 9-10 s; HF-500 1 kB at 20 dB in 21 s). Curves: HF-2300 up to 10,975 bps (84 % of HF-2750); HF-500 up to 1,423 bps on noise, weak under fading; HF-Robust on NVIS (7 ms) 0.3-1.3 kbps where HF-2750 hardly works, ahead under disturbed fading from 15 dB. |
| E15 | `test_link` 25/25 | SHA-256 (FIPS 180-4 vectors), HMAC-SHA-256 (RFC 4231 case 2); a tag accepted 2 minutes off, not 3, not with another key or for another station; signed session with the same key delivers, with another key every CALL is refused; idle timeout 30 s closes a session; two stations calling at once: 1 CALL, 7 s; hidden stations (two senders that cannot hear each other, five runs): 29 collisions / 864 s with the holds against 48 / 1193 s without, everything delivered. Live at −7 dB over five seeds: 70-219 s with the first-CALL delay, 56-171 s without (the spread is lost floor CALLs, not the delay). |
| E14 | `test_hackrf_tx` 76/76, `test_sdr` 12/12 | the HackRF link in IQ mode on a fake board: an sdr-25 burst sent at 2.016 MS/s, captured, brought down and decoded whole, the receiver given exactly the silence sent (44,256 samples); the real form loses nothing (level 8 at 12 dB: 24/24 codewords through IQ and through the real form); two live sdr-25 stations over simulated IQ at 15 dB, offsets ±200 Hz: 20 kB and 5 kB both ways in 12.6 s. Not yet on a real board. |
| E11 | `test_live` 4/4, `speedx` on this Mac | streaming receiver: 5 kinds of burst, each heard once within 0.16 s of its end; two live stations over simulated audio: 3 + 1 kB at 12 dB in 36 s, 1.5 kB at 3 dB under fading in 53 s, 300 bytes at −7 dB in 56 s; `speedx run` on the Mac's microphone: KISS TCP and pseudo-terminal up, status lines, clean stop; `speedx decode` on a WAV: OFDM data, ACK and floor bursts |

## 4. Open problems

| # | Problem | Next step |
|---|---|---|
| P1 | Signed sessions sign control messages only: a station that knows a session's id and a peer's hash could inject data bursts into it (12 + 8 bits to guess); tags replay within 5 minutes. | Sign data bursts' headers too if this matters on air. |
| P2 | Live is shown on simulated audio, on this Mac's microphone and on a fake HackRF, not yet between two radios. On the microphone (room sound, not white noise) a preamble search sometimes fires: a burst "awaited" and the channel busy until it times out. A floor burst now decodes in 1.5-10 % of its length (it was 20-70 %). | Two radios on air (a cable first), and tune the detection thresholds on real radio noise. |
| P3 | Hidden stations: the holds (E15) halve collisions, not remove them — the CALLs of two hidden stations can still meet at the callee. | Measure on air. |
| P4 | z = 256 codewords use 93 % of their bytes for slots (7 % lost to the fixed 116-byte slot). Floor answers are now as short as the SNR heard allows (an OFDM short burst from 0 dB), but stay long on a path that is really weak (F0: 17.7 s). | Slots sized per codeword (a protocol change: kept until X7 is settled). |
| P5 | 10-15 dB under fading measured with 8 bursts a point (0.93-0.95x). | Remeasure with more bursts; decision-directed estimation for the OFDM levels. |
| P6 | Nothing tried on a real radio. | X6, then two stations on air. |

## 5. Plan

X4 done → X5 profiles done → X6 a live program (sound card and HackRF) done
and streaming receiver → X7 the bit-exact specification. Users of the libraries (in
their own repositories): modem programs, SDR receivers (decoding), an
AX.25 / IP / IRC stack.

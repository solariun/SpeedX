# SpeedX

An open, free data protocol and modem for amateur radio: as fast as a voice channel
allows, and still working far below the noise. Strict C++11, no dependencies, MIT
licence; the protocol specification is CC BY 4.0, so anyone may implement it.

* **Physical layer** — HF-2750: 54 OFDM carriers 50 Hz apart (200–2850 Hz), our own
  rate-compatible QC-LDPC code, 13 OFDM levels from BPSK 1/4 to 256QAM 7/8 (up to
  13 kbps), and 5 floor levels (BPSK/QPSK with repetition, a long coherent preamble,
  decision-directed channel estimation) from 745 bps down to 33 bps at −15 dB.
  Incremental redundancy: a codeword that fails is completed with new parity.
  Other profiles: **HF-2300** (narrower filters, up to 11 kbps), **HF-500** (a 500 Hz
  slot, up to 1.4 kbps), **HF-Robust** (NVIS and disturbed paths: 7 ms of delay spread),
  **FM-Voice** (an FM radio's microphone and speaker, up to 9.3-12.9 kbps)
  and **FM-Data** (its 9600 data port, up to 28 kbps), and **SDR-25/50/100**
  (complex baseband for an SDR, up to 114 / 226 / 385 kbps) — measured in
  [docs/RESULTS.md](docs/RESULTS.md).
* **Link layer** — reliable, in-order datagrams between stations; many stations on one
  channel (carrier sense, reservations, p-persistence, the turn passing after an ACK);
  the rate follows the SNR the other station reports.
* **A KISS TNC** — over TCP and a pseudo-terminal, so every AX.25 program works over
  SpeedX unchanged (shown with [AX25Toolkit](https://github.com/solariun/AX25Toolkit):
  several connected sessions at once).
  A radio with a Bluetooth KISS TNC (BLE or Classic) becomes a serial or TCP KISS port
  with [BTKissBridge](https://github.com/solariun/BTKissBridge), so the same AX.25
  programs run over either. [AX25Net](https://github.com/solariun/AX25Net) puts a
  whole network on it: a TCP gateway and host API, peer links, an IRC server, IP over
  AX.25 — over SpeedX, VARA or any KISS TNC.
* **A channel simulator** — ITU-R F.1487 HF fading, noise, offset, clock error, SSB
  filter, clipping, FM — every figure is measured, not estimated.

Measured on the simulator (net bits per second while sending; [docs/RESULTS.md](docs/RESULTS.md)):

| SNR (2.5 kHz) | noise only | mid-latitude moderate fading |
|---|---|---|
| −15 dB | 25 | 0 |
| −10 dB | 97 | 73 |
| −5 dB | 229 | 210 |
| 0 dB | 745 | 543 |
| 5 dB | 2,131 | 961 |
| 10 dB | 4,376 | 2,290 |
| 15 dB | 6,622 | 3,765 |
| 20 dB | 9,249 | 5,467 |
| 30 dB | 13,022 | 10,397 |

## Build

```bash
git clone --recursive https://github.com/solariun/SpeedX.git
```

```bash
make
```

```bash
make test
```

`make` builds the libraries (`build/lib`), `bin/speedx` and the tools (`bin`);
`make test` runs every test; `sudo make install` puts `speedx` in /usr/local/bin. AX25Toolkit is a submodule used only by `tests/test_ax25.cpp`. Every `make` first fetches / updates the submodules (`git submodule update --init --recursive`); `make UPDATE=0` skips that.

## On air: the speedx program

`speedx` runs SpeedX on a transceiver's sound card (any radio: audio in and out, PTT by
a serial line, CAT or VOX) and offers it to other programs as a KISS TNC:

```bash
speedx devices
```

```bash
speedx run --callsign N0CALL --input "USB Audio CODEC" --output "USB Audio CODEC" --ptt rts:/dev/ttyUSB0 --save
```

```bash
speedx decode recording.wav
```

```bash
speedx tui
```

`tui` is `run` in a terminal interface (Graphicx widgets): the received spectrum and
level, the stations (session, rate, the SNR each reports, margin, what is queued and in
flight), every burst heard and sent on a 2-minute timeline, a log with the datagrams
delivered, and the settings as a form (Apply saves and restarts the station); `t` sends
a text to everyone (an AX.25 UI frame to CQ), `c` closes a station's session.

![speedx tui](docs/img/tui-main.png)
![speedx tui: settings](docs/img/tui-settings.png)

`run` listens all the time, decodes each burst as soon as it ends, answers within its
ACK gap, and serves KISS on TCP (`kiss_port`, default 8001 on 127.0.0.1) and, with
`--kiss_pty yes`, on a pseudo-terminal linked at `/tmp/speedx-kiss` — so AX.25 programs
(AX25Toolkit's `ax25tnc` and `bbs`, Linux `kissattach`, APRS clients) work over it. A
status line every 10 s shows the stations, their rate and SNR. Settings live in
`~/.config/speedx/speedx.ini` (`speedx config` prints them, `--save` writes them,
`speedx help` lists them); nothing is sent without a callsign. `--for SECONDS` stops it
after a while. `speedx tui` draws in 24-bit color; `--256` uses the xterm 256-color
palette instead (older terminals, slow links). `--profile` picks the radio path: `hf2750` (SSB, the default), `fm-voice`
(an FM radio's microphone and speaker) or `fm-data` (its 9600 data port); both stations
must use the same one (`hf2300`, `hf500`, `hf-robust` too; `sdr-25`, `sdr-50`, `sdr-100`
need a HackRF). PTT specs: `vox`, `rts:PORT`, `dtr:PORT`, `rtsdtr:PORT` (`:inv` to
invert), `civ:PORT[:ADDR[:BAUD]]` (Icom), `yaesu:PORT[:BAUD]`, `kenwood:PORT[:BAUD]`.

### A HackRF One instead of a transceiver

`--radio hackrf` drives a HackRF One directly (no sound card, our own USB driver: no
libhackrf, no libusb). With `--profile hf2750` it sends and receives upper sideband
at `--frequency` (the dial, Hz) like an SSB transceiver; with `--profile sdr-25`,
`sdr-50` or `sdr-100` it carries SpeedX's wide profiles as complex baseband (the
signal from 2 / 3 / 5 kHz above the frequency up to 27 / 53 / 105 kHz above it).
`speedx devices` lists the boards.

```bash
speedx run --callsign N0CALL --radio hackrf --profile sdr-25 --frequency 432100000 --tx_allowed yes --tx_gain 10
```

Nothing is sent unless `tx_allowed` is yes and a callsign is set; the TX gain starts
at 0 dB and the amplifier off. A HackRF puts out milliwatts with strong harmonics:
use a band filter, and transmit only on bands and bandwidths your licence allows
(25-100 kHz wide data is allowed only in some segments of 2 m / 70 cm and up).
`speedx decode FILE.wav --profile sdr-25` decodes an I/Q recording (two channels at
the profile's rate).

## Libraries

| Library | What |
|---|---|
| [`libspeedx`](src/speedx/README.md) | the physical layer: LDPC, OFDM and floor bursts, short bursts, IR-HARQ, FFT |
| [`libspeedx-link`](src/link/README.md) | the link layer and the KISS TNC |
| [`libspeedx-sim`](src/sim/README.md) | the HF channel simulator |
| [`libspeedx-live`](src/live/README.md) | SpeedX on a running radio: the streaming receiver, the station |
| [`libspeedx-radio`](src/radio/README.md) | the path to the air: sound-card link, PTT (serial lines, Icom CI-V, Yaesu, Kenwood, VOX), the HackRF link (SSB or IQ) |
| [`libspeedx-hackrf`](src/hackrf/README.md), `libspeedx-usb` | the HackRF One driver (receive and transmit) on our own USB layer (IOKit, Linux usbfs) |
| [`libspeedx-audio`](src/audio/README.md) | sound in and out (CoreAudio, ALSA), device lists, WAV / FLAC reading |

## Tools

* `speedx-curve PROFILE "LEVEL|F0..F4,..." "SNR,..." BURSTS [SEED]` — throughput against SNR;
  PROFILE is an HF channel (`awgn`, `mid-moderate`, …), `fm-voice`, `fm-data`, or
  `hf2300` / `hf500` / `hf-robust` / `sdr-25` / `sdr-50` / `sdr-100` (optionally `:CHANNEL`).
* `link-curve PROFILE "SNR,..." BYTES "SEED,..." [STEP]` — whole transfers between two
  stations over real SpeedX audio, incremental redundancy off, on, and on with faster
  increments.
* `ldpc-design`, `ldpc-curve` — the LDPC code's design and its error curves.

## Documents

* [docs/PROTOCOL.md](docs/PROTOCOL.md) — design and specification (CC BY 4.0).
* [docs/RESULTS.md](docs/RESULTS.md) — every measurement.
* [spec.md](spec.md) — the repository's specification: decisions, requirements,
  evidence, open problems, changelog.

## Licence

Code: [MIT](LICENSE). Specification (docs/PROTOCOL.md): CC BY 4.0. The HackRF driver
speaks the USB requests libhackrf sends (its BSD-3-Clause notice:
[licenses/libhackrf-BSD-3-Clause.txt](licenses/libhackrf-BSD-3-Clause.txt)).

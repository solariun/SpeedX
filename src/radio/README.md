<!--
  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
  SPDX-License-Identifier: MIT
  File:   src/radio/README.md
  Layer:  Radio control
  What this file does: short API guide to the radio library (libspeedx-radio).
-->
# radio: transmitter keying (PTT)

Namespace `radio`, library `build/lib/libspeedx-radio.a`, header `Ptt.h`.
POSIX only (termios + ioctl): macOS `/dev/cu.*`, Linux `/dev/ttyUSB*`,
`/dev/ttyACM*`, `/dev/ttyS*`.

| Class       | Keys the radio by                                             |
|-------------|---------------------------------------------------------------|
| `NullPtt`   | nothing (VOX, SignaLink-style interfaces)                     |
| `SerialPtt` | RTS and/or DTR of a serial port (optionally inverted)         |
| `CatPtt`    | a CAT command: Icom CI-V `FE FE <rig> E0 1C 00 01/00 FD`, Yaesu `TX1;`/`TX0;`, Kenwood `TX;`/`RX;` |

`radio::serialPorts()` lists the ports to choose from.

## Safety rules (part of the API)

- **Watchdog**: a key longer than `maxKeySeconds()` (default 120 s, always
  > 0, set with `setMaxKeySeconds()` or the factory argument) is ended by
  the watchdog: it unkeys, counts `watchdogTrips()` and calls the handler set
  with `setWatchdogHandler()` (on its own thread; abort the transmission
  there, do not call `key()`).
- **Destructor unkeys**, always.
- **Opening never keys**: `SerialPtt` drops its lines at open (a port without
  modem-control lines is refused right there); `CatPtt` sends nothing until
  `key()` and drops RTS/DTR unless `Config::dropRtsDtr` is false.
- A failed `key(false)` leaves `keyed()` true and the watchdog retries the
  unkey every second. `lastError()` says what failed.
- Nothing blocks for long: a CAT write gives up after about 0.5 s.

## Example

```cpp
#include "radio/Ptt.h"

radio::CatPtt::Config cfg;
cfg.protocol    = radio::CatPtt::kIcomCiv;
cfg.civAddress  = 0x94;          // IC-7300
cfg.serial.baud = 19200;
std::string err;
std::unique_ptr<radio::Ptt> ptt = radio::CatPtt::open("/dev/cu.usbserial-110", cfg, err);
if (!ptt) { /* err */ }
ptt->setWatchdogHandler([&] { modem.abortTx(); });

if (ptt->key(true)) {
    playTransmitAudio();         // then wait until it has drained
    ptt->key(false);
}
```

RTS keying (a USB interface cable):

```cpp
auto ptt = radio::SerialPtt::open("/dev/ttyUSB0", radio::SerialPtt::kRts, err);
```


## The path to the air — `radio/Link.h`, `SoundCardLink.h`, `LinkFactory.h`

`radio::Link` is what a modem needs from a radio: received audio (mono, at `rate()`:
48 kHz, or for a HackRF in IQ mode an SDR profile's rate) to a callback, and `transmit(audio)` that keys, sends and unkeys (half duplex:
while sending, silence is delivered in place of what is received, so a receiver's
sample clock keeps going; `abort()` stops at once).

* `SoundCardLink` — a transceiver's sound card plus a `Ptt` (null for VOX). Transmit:
  key, `txDelay`, the audio at `drive`, paced by the clock and the card's queue, the
  card drained, `txTail`, unkey. Other card rates are converted (windowed sinc).
* `makeLink(LinkSpec)` — opens one from settings; `makePtt(spec)` and
  `checkPttSpec(spec)` take `vox`, `rts:PORT`, `dtr:PORT`, `rtsdtr:PORT[:inv]`,
  `civ:PORT[:ADDR[:BAUD]]`, `yaesu:PORT[:BAUD]`, `kenwood:PORT[:BAUD]`.
* `HackRfAirLink` (`HackRfAirLink.h`, on `HackRfRadio.h` and the driver in
  `src/hackrf`) — a HackRF One, no sound card, half duplex, the same silence while
  sending. Two modes:
  * **SSB** (default): 48 kHz audio as upper sideband at `dialHz`, as a transceiver
    would send it (hf2750 on HF);
  * **IQ** (`iqRate` > 0, SpeedX's sdr-25/50/100): the samples are the real form of
    complex baseband at that rate — the IQ's real part, the band wholly above 0 Hz — so
    the rest of SpeedX handles them as audio. `AnalyticFilter` turns the real form
    into IQ (`iqFromReal`) and received IQ into the real form (`realFromIq`) without
    folding the negative frequencies' noise into the band.
  The board runs at 2.016 MS/s (48, 96, 144 and 252 kS/s all divide it), tuned 252 kHz
  below the wanted frequency so its LO leak stays outside the signal. Nothing is sent
  unless `txAllowed`; TX gain 0 dB and the amplifier off by default; a watchdog ends a
  transmission after `maxTxSeconds`. On the air a HackRF needs a band filter and a
  licence for the band and the bandwidth.
* `HackRfRadio.h` pieces, each usable alone: `Upconverter` / `Downconverter`
  (polyphase Kaiser filters, an NCO, int8 I/Q), `SsbModulator` / `SsbDemodulator`,
  `AnalyticFilter`, `HackRfLink` (baseband at any rate to and from a board).

```cpp
radio::LinkSpec spec;
spec.input = spec.output = "USB Audio CODEC";   // the rig's sound card
spec.ptt = "civ:/dev/cu.usbserial-1420:94";     // an IC-7300
std::string error;
std::unique_ptr<radio::Link> link = radio::makeLink(spec, error);
link->startReceive([](const float* audio, std::size_t n) { /* to a receiver */ }, error);
link->transmit(audio48k, error);                // keys, sends, unkeys
```

A HackRF for SpeedX's sdr-25 profile on 70 cm:

```cpp
radio::LinkSpec spec;
spec.kind = "hackrf";
spec.dialHz = 432100000;                        // the signal: 432.102-432.1268 MHz
spec.iqRate = speedx::sdr25().rate;             // 96 kS/s, IQ mode
spec.iqTransitionHz = 1.6 * speedx::sdr25().lowHz();
spec.txAllowed = true;                          // with a callsign, a filter, a licence
spec.txGainDb = 10;
std::unique_ptr<radio::Link> link = radio::makeLink(spec, error);
```

Tests: `tests/test_hackrf_tx.cpp` (the converters, the driver's safety rules and
watchdog on a fake USB board, the SSB link, the IQ-mode link: an sdr-25 burst sent,
captured, brought down and decoded whole, the silence while sending counted).

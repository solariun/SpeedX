<!--
  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
  SPDX-License-Identifier: MIT
  File:   src/hackrf/README.md
  Layer:  HackRF driver
  What this file does: short API guide to the HackRF driver (libspeedx-hackrf).
-->
# hackrf: HackRF One driver (receive and transmit)

Namespace `hackrf`, library `build/lib/libspeedx-hackrf.a`, header `HackRf.h`.
No libhackrf, no libusb: it speaks the firmware's USB vendor requests (as
libhackrf sends them) through our own USB layer (`src/usb`: IOKit on macOS,
usbfs on Linux). Also drives the Jawbreaker and rad1o. Samples are signed
8-bit I,Q; receive streams bulk IN 0x81, transmit bulk OUT 0x02.

| Request (`HACKRF_VENDOR_REQUEST_*`) | #  | Used for                           |
|-------------------------------------|----|------------------------------------|
| `SET_TRANSCEIVER_MODE`              | 1  | 0 OFF, 1 RECEIVE, 2 TRANSMIT       |
| `SAMPLE_RATE_SET`                   | 6  | rate (Hz, divider 1)               |
| `BASEBAND_FILTER_BANDWIDTH_SET`     | 7  | MAX2837 filter, 1.75-28 MHz        |
| `BOARD_ID_READ` / `VERSION_STRING_READ` | 14 / 15 | identity               |
| `SET_FREQ`                          | 16 | MHz + Hz remainder                 |
| `AMP_ENABLE`                        | 17 | RF amplifier (RX and TX settings separate) |
| `BOARD_PARTID_SERIALNO_READ`        | 18 | serial number                      |
| `SET_LNA_GAIN` / `SET_VGA_GAIN`     | 19 / 20 | receive gains                 |
| `SET_TXVGA_GAIN`                    | 21 | transmit gain, 0-47 dB             |
| `ANTENNA_ENABLE`                    | 23 | antenna port power (bias tee)      |

## Receive

```cpp
std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
hackrf::HackRf rf;
if (boards.empty() || !rf.open(boards[0])) { /* rf.error() */ }
rf.setSampleRate(8000000);
rf.setCenterFrequency(433920000);
rf.setGain(30);                       // or setLnaGain / setVgaGain / setAmp / setAutoGain
rf.start([](const std::int8_t* iq, std::size_t bytes) { /* USB thread */ });
rf.stop();
```

## Transmit

```cpp
rf.setSampleRate(2016000);
rf.setCenterFrequency(14000000);
rf.setTxVgaGain(10);                  // 0-47 dB; 0 at open
rf.setTxAmp(false);                   // off at open; the RX setAmp() never carries into TX
rf.setMaxTxSeconds(120);              // watchdog; 0 = none (at open)
rf.setTxAllowed(true);                // the interlock: startTx() refuses without it
rf.startTx([](std::int8_t* iq, std::size_t bytes) -> std::size_t {
    // fill up to `bytes` bytes of I,Q; returning fewer ends the transmission
    return bytes;
});
while (rf.isTransmitting()) { /* ... */ }
std::string why = rf.txStopReason();  // "stopped", "end of data", "watchdog", "USB: ..."
rf.stopTx();                          // at once (queued samples dropped)
```

Contract:

- **Interlock.** `startTx()` refuses (false + `error()`) until
  `setTxAllowed(true)`, and also before a sample rate and frequency are
  set. `setTxAllowed(false)` while transmitting stops at once. `close()`
  resets the interlock, the TX gain (0), the TX amplifier (off) and the
  watchdog (none).
- **Half duplex, clean switching.** `startTx()` stops a reception and
  `start()` stops a transmission: stream stopped, mode OFF, then the other
  mode. After the mode switch the RF path is sent again (frequency, TX
  amplifier, antenna power off, TX VGA), as for receive.
- **End of data.** When the fill callback returns fewer bytes than asked,
  the rest of that buffer and a 64 KiB tail are sent as silence (so the
  firmware's own buffer plays out), then the board switches OFF by itself.
- **Watchdog.** With `setMaxTxSeconds(s)`, a transmission longer than `s`
  stops being fed and is switched OFF by the supervisor thread.
- **After transmit** the receive amplifier and antenna-power settings are
  restored.
- **Callbacks** (sample and fill) run on the USB thread, must return
  quickly and must not call any `HackRf` method (the fill callback may even
  run inside `startTx()`).

A modem-level layer (complex baseband, offset tuning, SSB) is in
`src/radio/HackRfRadio.h`; see `src/radio/README.md`.

## USB layer additions (src/usb)

`usb::Device` gained `bulkWrite()` (synchronous OUT), `startOutStream()`
(N OUT transfers in flight, each filled by a callback, macOS
`WritePipeAsync` on the run-loop thread, Linux usbfs OUT URBs) and
`streamActive()`. `stopStream()` stops either direction. These have
default "not supported" bodies so receive-only test doubles still compile.

## Status

Transmit has been tested only against a fake USB device
(`tests/test_hackrf_tx.cpp`): the request sequence, interlock, watchdog and
end-of-data logic are verified; on-air behaviour with a real board (output
spectrum, gain, firmware underrun behaviour, the 64 KiB tail being enough)
is not yet verified. On the air a HackRF needs a band filter and a licence.

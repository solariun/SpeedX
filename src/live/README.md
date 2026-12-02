# libspeedx-live — SpeedX on a running radio

SpeedX live: a receiver for a continuous stream of audio, and a station that answers
within its ACK gap. Strict C++11, MIT. Used by the `speedx` program (src/app).

| Part | Files | What |
|---|---|---|
| StreamReceiver | `StreamReceiver.h/.cpp` | audio in as it comes; finds bursts as they begin (OFDM every 0.1 s, floor preambles every 0.5 s), decodes each once when its end has arrived (within about 0.2 s), reports carrier (a burst under way, or energy in SpeedX's band over its noise floor; nothing that would start while the station was deaf) |
| Core | `Station.h/.cpp` | the link engine, the streaming receiver and the transmitter on the received audio's clock, no threads: `receive()` audio, `next()` the burst to send |
| Station | `Station.h/.cpp` | a Core on a `radio::Link` (a sound card and its PTT), with its threads; the engine reached under its lock (`with()`) |

```cpp
#include "live/Station.h"
#include "radio/LinkFactory.h"

radio::LinkSpec ls;                       // a transceiver's sound card
ls.input = "USB Audio CODEC";
ls.output = "USB Audio CODEC";
ls.ptt = "rts:/dev/ttyUSB0";
std::string error;
sxlive::Config c;
c.link.callsign = "N0CALL";
sxlive::Station station(radio::makeLink(ls, error), c);
station.start(error);
station.with([](sxlink::Engine& e) {      // the engine, under the station's lock
    std::string err;
    e.send("N1CALL", std::vector<std::uint8_t>{'h', 'i'}, err);
});
```

Every profile works live: hf2750, fm-voice and fm-data on 48 kHz audio; sdr-25/50/100 on
their real form at 96 / 144 / 252 kS/s (the IQ's real part, from a HackRF in IQ mode:
src/radio). `Station::start` refuses a link whose rate is not the profile's.

The clock is the received audio: seconds of samples received. While the station
transmits, the sound card gives silence (half duplex) and the clock goes on.

Live defaults differ from the engine's: ACK gap 0.5 s, grace 1 s — room for the
receiver's latency and the radio's switch-over.

Tests: `tests/test_live.cpp` (the streaming receiver on a stream with bursts of every
kind; two cores in simulated time over simulated audio, noise always on, at 12, 3 under
fading and −7 dB); `tests/test_sdr.cpp` (two sdr-25 cores over simulated IQ at 15 dB).

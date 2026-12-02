# libspeedx-link — the link layer and KISS TNC

Datagrams in, SpeedX bursts out, and back: reliable and in order between two stations,
or to everyone; many stations sharing one channel; and SpeedX as a KISS TNC so every
AX.25 program works over it. Protocol: [docs/PROTOCOL.md §5.2](../../docs/PROTOCOL.md);
measurements: [docs/RESULTS.md](../../docs/RESULTS.md). Strict C++11, MIT.

| Part | Files | What |
|---|---|---|
| Ladder | `Ladder.h/.cpp` | the 17 rungs (F0-F4, OFDM 3-14), thresholds, burst and ACK durations |
| Engine | `Engine.h/.cpp` | one station: queues, 116-byte slots, ACKs and selective repeat, incremental redundancy, rate, channel access — driven by the caller's clock, no threads |
| Phy | `Phy.h/.cpp` | an engine's bursts as SpeedX audio and back (both demodulators) |
| KISS | `Kiss.h/.cpp` | KISS framing; `KissTnc`: clients over TCP and a pseudo-terminal, AX.25 UI frames as broadcasts, the rest reliably to their destination |

```cpp
#include "link/Engine.h"
#include "link/Kiss.h"
#include "link/Phy.h"

sxlink::Engine::Config c;
c.callsign = "N0CALL";
sxlink::Engine engine(c);
sxlink::KissTnc tnc(engine);                 // what arrives goes to the KISS clients
std::string error;
tnc.listenTcp(8001, error);                  // e.g. AX25Toolkit, kissattach, an APRS client
sxlink::Phy phy;

for (;;) {                                   // the station's loop (radio side)
    tnc.poll(10);
    double now = clock();                    // seconds
    engine.carrier(receiverBusy(), now);
    for (const sxlink::Rx& rx : phy.hear(newAudio(), audioStart())) engine.heard(rx, now);
    sxlink::Tx tx;
    if (!transmitting() && engine.poll(now, tx)) {
        speedx::Audio audio;
        phy.render(tx, audio, error);
        transmit(audio);                     // tx.duration seconds, from now
    }
}
```

Without KISS: `engine.send("N1CALL", bytes, error)`, `engine.broadcast(bytes, error)`,
`engine.setDeliver(...)`.

Tests: `tests/test_link.cpp` (model of the air: two to four stations, losses, collisions,
the floor, the rate, broadcasts, link failure), `tests/test_link_audio.cpp` (real SpeedX
audio), `tests/test_kiss.cpp` (framing, AX.25 addresses, two TNCs over TCP and
pseudo-terminals), `tests/test_ax25.cpp` (AX25Toolkit's AX.25, from the
`external/AX25Toolkit` submodule, unchanged: two sessions at once over SpeedX).

<!--
  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
  SPDX-License-Identifier: MIT
  File:   src/audio/README.md
  Layer:  Sound input and output
  What this file does: short API guide to the audio library (libspeedx-audio).
-->
# audio: sound-card input and output

Namespace `audio`, library `build/lib/libspeedx-audio.a`. It uses only the OS:
AudioToolbox/CoreAudio on macOS, ALSA kernel ioctls on `/dev/snd` on Linux
(or a `pw-cat`/`parec`/`arecord`/`aplay` child process when a sound server
owns the card). Samples are interleaved floats in -1..1.

| Header          | What                                                        |
|-----------------|-------------------------------------------------------------|
| `AudioDevice.h` | `DeviceInfo`, `listDevices()`, `findDevice()`               |
| `AudioInput.h`  | `AudioInput` (capture), `NullInput` (fed from a buffer), `SampleRing` |
| `AudioOutput.h` | `AudioOutput` (playback, stereo), `FrameRing`               |
| `AudioFile.h`   | reading WAV and FLAC recordings                             |

## Picking the radio's sound card

```cpp
for (const audio::DeviceInfo& d : audio::AudioInput::devices())
    std::printf("%-30s %s in=%d out=%d\n", d.name.c_str(), d.id.c_str(), d.inputChannels, d.outputChannels);
```

A device selector, for `AudioInput::create()` and `AudioOutput::create()`:

- `""` — the system default;
- an exact `id` — a CoreAudio UID on macOS, `hw:CARD,DEV` on Linux;
- part of a name, any case — `"usb audio codec"`, `"signalink"`;
- Linux only: `pipe:<command>` (raw S16_LE through a command's stdin/stdout).

## Capture

```cpp
std::unique_ptr<audio::AudioInput> in = audio::AudioInput::create("USB Audio CODEC");
std::string err;
if (!in->start(48000, 1, err)) { /* err says why */ }
std::vector<float> block(1024 * in->channels());
for (;;) {                                // the receiver's thread
    std::size_t n = in->read(&block[0], 1024);   // frames, never blocks
    if (n) demodulate(&block[0], n, in->rate());
    else   std::this_thread::sleep_for(std::chrono::milliseconds(10));
}
in->stop();
```

Or pass a callback as the 4th argument of `start()` to get every block on
the audio thread instead (then the ring is unused; keep the callback short).

- `rate()`/`channels()`: what is actually delivered (Linux may fall back to
  48000 or 44100 Hz).
- `overruns()`: times samples were lost (ring full, or the device overran);
  `droppedFrames()`: frames the ring dropped (the oldest go first).
- The ring holds `ringSeconds` (argument of `create`, default 2 s).

## Tests and replay

```cpp
std::unique_ptr<audio::NullInput> in = audio::AudioInput::createNull();
in->start(8000, 1, err);
in->feed(samples, frames);     // as if captured
```

## Playback

```cpp
std::unique_ptr<audio::AudioOutput> out = audio::AudioOutput::create("SignaLink");
out->open(48000, err);
out->write(stereo, frames);    // queued, never blocks
```

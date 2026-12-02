// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/audio/AudioDevice.h
//  Layer:  Sound devices
//
//  What this file does
//  -------------------
//  Declares audio::DeviceInfo and the sound-card listing shared by
//  AudioInput and AudioOutput, so a user can pick the sound card of the
//  radio interface (a SignaLink, a rig's built-in USB codec) by name.
//
//  How it fits in
//  --------------
//  listDevices() is implemented per platform:
//    AudioInputMac.cpp    CoreAudio HAL (every device, inputs and outputs;
//                         id = the device UID, stable across reboots)
//    AudioInputLinux.cpp  the ALSA PCM nodes in /dev/snd (id = "hw:C,D";
//                         names from /proc/asound)
//  findDevice() is portable (AudioInput.cpp): it turns what the user typed
//  into one device.  AudioInput::create() and AudioOutput::create() accept
//  the same selectors.
// ============================================================================
#ifndef SPEEDX_AUDIO_AUDIODEVICE_H
#define SPEEDX_AUDIO_AUDIODEVICE_H

#include <string>
#include <vector>

namespace audio {

struct DeviceInfo {
    std::string name;     // human-readable ("USB Audio CODEC", "SignaLink USB")
    std::string id;       // what to pass to create(): a CoreAudio UID, or "hw:C,D" on Linux
    int inputChannels;    // 0: cannot capture
    int outputChannels;   // 0: cannot play
    bool defaultInput;    // the system's default capture device
    bool defaultOutput;   // the system's default playback device

    DeviceInfo() : inputChannels(0), outputChannels(0), defaultInput(false), defaultOutput(false) {}
};

// Every sound device the OS reports, inputs and outputs together (a device
// that does both is listed once).  Never throws; empty when there is no
// sound hardware or the listing is not available.  On Linux a device that
// is busy (owned by a sound server) is still listed, with 2 channels in each
// direction it has a node for.
std::vector<DeviceInfo> listDevices();

// Resolves a device selector for one direction (input = capture):
//   ""             the default device for that direction (found = false
//                  when the OS reports none; callers then use the OS
//                  default implicitly)
//   an exact id    ("hw:1,0", a CoreAudio UID)
//   otherwise      the first device whose name contains the text, ignoring
//                  case ("signalink", "usb audio codec")
// Only devices with channels in that direction match.  true + out on a
// match; false + error otherwise.
bool findDevice(const std::string& selector, bool input, DeviceInfo& out, std::string& error);

}  // namespace audio

#endif

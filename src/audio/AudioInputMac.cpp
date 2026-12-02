// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/audio/AudioInputMac.cpp
//  Layer:  Sound input (macOS)
//
//  What this file does
//  -------------------
//  audio::AudioInput on macOS with an AudioQueue input (AudioToolbox, part
//  of the OS): 32-bit float, the channels asked, 4 buffers of ~20 ms.  The
//  queue converts from the device's own rate and channel layout, so rate()
//  and channels() are what was asked.  A device is chosen by setting the
//  queue's kAudioQueueProperty_CurrentDevice to the device UID before start.
//
//  Also audio::listDevices() for macOS, from the CoreAudio HAL (every device,
//  with its UID, name and channel count in each direction, and which are
//  the system defaults).
//
//  Contributing
//  ------------
//  The HAL calls (AudioObjectGetPropertyData...) live in CoreAudio.framework,
//  which the build does not link (only AudioToolbox, which loads it): they
//  are looked up at run time with dlsym from the already-loaded framework.
//  A missing symbol just means an empty device list.
//  The first capture may make macOS ask the user for microphone access;
//  until granted the queue delivers silence, it does not fail.
//  Keep the queue callback short: it runs on the audio thread.
// ============================================================================
#ifdef __APPLE__

#include <AudioToolbox/AudioToolbox.h>
#include <CoreAudio/CoreAudio.h>
#include <dlfcn.h>

#include <atomic>
#include <cstring>

#include "AudioInput.h"

namespace audio {

namespace {

// ---- CoreAudio HAL, looked up at run time

typedef OSStatus (*GetSizeFn)(AudioObjectID, const AudioObjectPropertyAddress*, UInt32, const void*, UInt32*);
typedef OSStatus (*GetDataFn)(AudioObjectID, const AudioObjectPropertyAddress*, UInt32, const void*, UInt32*, void*);

struct Hal {
    GetSizeFn getSize;
    GetDataFn getData;
    Hal() : getSize(0), getData(0) {
        void* h = dlopen("/System/Library/Frameworks/CoreAudio.framework/CoreAudio", RTLD_LAZY | RTLD_LOCAL);
        if (!h) return;
        getSize = reinterpret_cast<GetSizeFn>(dlsym(h, "AudioObjectGetPropertyDataSize"));
        getData = reinterpret_cast<GetDataFn>(dlsym(h, "AudioObjectGetPropertyData"));
        if (!getSize || !getData) getSize = 0, getData = 0;
    }
};

const Hal& hal() {
    static const Hal h;  // (thread-safe initialisation in C++11)
    return h;
}

AudioObjectPropertyAddress address(AudioObjectPropertySelector sel, AudioObjectPropertyScope scope) {
    AudioObjectPropertyAddress a;
    a.mSelector = sel;
    a.mScope = scope;
    a.mElement = 0;  // (kAudioObjectPropertyElementMain)
    return a;
}

std::string toString(CFStringRef s) {
    if (!s) return std::string();
    CFIndex len = CFStringGetMaximumSizeForEncoding(CFStringGetLength(s), kCFStringEncodingUTF8) + 1;
    std::string r(static_cast<std::size_t>(len), '\0');
    if (!CFStringGetCString(s, &r[0], len, kCFStringEncodingUTF8)) return std::string();
    r.resize(std::strlen(r.c_str()));
    return r;
}

std::string stringProperty(AudioObjectID id, AudioObjectPropertySelector sel) {
    CFStringRef s = 0;
    UInt32 size = sizeof(s);
    AudioObjectPropertyAddress a = address(sel, kAudioObjectPropertyScopeGlobal);
    if (hal().getData(id, &a, 0, 0, &size, &s) != noErr || !s) return std::string();
    std::string r = toString(s);
    CFRelease(s);
    return r;
}

int channelCount(AudioObjectID id, AudioObjectPropertyScope scope) {
    AudioObjectPropertyAddress a = address(kAudioDevicePropertyStreamConfiguration, scope);
    UInt32 size = 0;
    if (hal().getSize(id, &a, 0, 0, &size) != noErr || size < sizeof(AudioBufferList)) return 0;
    std::vector<unsigned char> buf(size);
    AudioBufferList* list = reinterpret_cast<AudioBufferList*>(&buf[0]);
    if (hal().getData(id, &a, 0, 0, &size, list) != noErr) return 0;
    int n = 0;
    for (UInt32 i = 0; i < list->mNumberBuffers; ++i) n += static_cast<int>(list->mBuffers[i].mNumberChannels);
    return n;
}

AudioObjectID defaultDevice(AudioObjectPropertySelector sel) {
    AudioObjectID id = 0;
    UInt32 size = sizeof(id);
    AudioObjectPropertyAddress a = address(sel, kAudioObjectPropertyScopeGlobal);
    if (hal().getData(kAudioObjectSystemObject, &a, 0, 0, &size, &id) != noErr) return 0;
    return id;
}

// ---- the input

class MacInput : public AudioInput {
public:
    MacInput(const std::string& device, double ringSeconds)
        : device_(device), queue_(0), rate_(48000), channels_(1), frames_(960), running_(false) {
        ringSeconds_ = ringSeconds;
    }
    ~MacInput() { stop(); }

    bool start(int rate, int channels, std::string& error, const Callback& callback) {
        stop();
        if (channels < 1 || channels > 8) {
            error = "channels must be 1..8";
            return false;
        }
        rate_ = rate > 0 ? rate : 48000;
        channels_ = channels;
        frames_ = rate_ / 50 > 64 ? rate_ / 50 : 64;  // ~20 ms per buffer
        std::string uid, label = "default input";
        if (!device_.empty()) {
            DeviceInfo info;
            if (!findDevice(device_, true, info, error)) return false;
            uid = info.id;
            label = info.name;
        } else {
            DeviceInfo info;
            std::string ignored;
            if (findDevice("", true, info, ignored)) label = info.name;
        }
        prepare(rate_, channels_, callback);

        AudioStreamBasicDescription f;
        std::memset(&f, 0, sizeof(f));
        const UInt32 bytesPerFrame = 4u * static_cast<UInt32>(channels_);
        f.mSampleRate = rate_;
        f.mFormatID = kAudioFormatLinearPCM;
        f.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
        f.mChannelsPerFrame = static_cast<UInt32>(channels_);
        f.mBitsPerChannel = 32;
        f.mBytesPerFrame = bytesPerFrame;
        f.mFramesPerPacket = 1;
        f.mBytesPerPacket = bytesPerFrame;
        OSStatus st = AudioQueueNewInput(&f, &MacInput::callback, this, 0, kCFRunLoopCommonModes, 0, &queue_);
        if (st != noErr) {
            error = "AudioQueueNewInput failed (" + std::to_string(static_cast<long>(st)) + ")";
            queue_ = 0;
            return false;
        }
        if (!uid.empty()) {
            CFStringRef s = CFStringCreateWithCString(0, uid.c_str(), kCFStringEncodingUTF8);
            st = s ? AudioQueueSetProperty(queue_, kAudioQueueProperty_CurrentDevice, &s, sizeof(s)) : -1;
            if (s) CFRelease(s);
            if (st != noErr) {
                error = "cannot select input device \"" + label + "\" (" + std::to_string(static_cast<long>(st)) + ")";
                dispose();
                return false;
            }
        }
        for (int i = 0; i < kBuffers; ++i) {
            AudioQueueBufferRef b = 0;
            if (AudioQueueAllocateBuffer(queue_, static_cast<UInt32>(frames_) * bytesPerFrame, &b) != noErr ||
                AudioQueueEnqueueBuffer(queue_, b, 0, 0) != noErr) {
                error = "AudioQueueAllocateBuffer failed";
                dispose();
                return false;
            }
        }
        running_ = true;
        st = AudioQueueStart(queue_, 0);
        if (st != noErr) {
            error = "AudioQueueStart (input) failed (" + std::to_string(static_cast<long>(st)) + ")";
            dispose();
            return false;
        }
        name_ = "CoreAudio " + label;
        return true;
    }

    void stop() { dispose(); }
    bool running() const { return running_; }
    int rate() const { return rate_; }
    int channels() const { return channels_; }
    std::string name() const { return name_.empty() ? std::string("CoreAudio") : name_; }

private:
    enum { kBuffers = 4 };

    void dispose() {
        running_ = false;
        if (!queue_) return;
        AudioQueueStop(queue_, true);  // (synchronous: no callback after this)
        AudioQueueDispose(queue_, true);
        queue_ = 0;
    }

    static void callback(void* user, AudioQueueRef queue, AudioQueueBufferRef buffer, const AudioTimeStamp*, UInt32,
                         const AudioStreamPacketDescription*) {
        MacInput* self = static_cast<MacInput*>(user);
        if (!self->running_) return;
        const std::size_t frames = buffer->mAudioDataByteSize / (4u * static_cast<unsigned>(self->channels_));
        self->deliver(static_cast<const float*>(buffer->mAudioData), frames);
        AudioQueueEnqueueBuffer(queue, buffer, 0, 0);
    }

    std::string device_, name_;
    AudioQueueRef queue_;
    int rate_, channels_, frames_;
    std::atomic<bool> running_;
};

}  // namespace

std::vector<DeviceInfo> listDevices() {
    std::vector<DeviceInfo> out;
    if (!hal().getSize) return out;
    AudioObjectPropertyAddress a = address(kAudioHardwarePropertyDevices, kAudioObjectPropertyScopeGlobal);
    UInt32 size = 0;
    if (hal().getSize(kAudioObjectSystemObject, &a, 0, 0, &size) != noErr || size == 0) return out;
    std::vector<AudioObjectID> ids(size / sizeof(AudioObjectID));
    if (hal().getData(kAudioObjectSystemObject, &a, 0, 0, &size, &ids[0]) != noErr) return out;
    ids.resize(size / sizeof(AudioObjectID));
    const AudioObjectID defIn = defaultDevice(kAudioHardwarePropertyDefaultInputDevice);
    const AudioObjectID defOut = defaultDevice(kAudioHardwarePropertyDefaultOutputDevice);
    for (std::size_t i = 0; i < ids.size(); ++i) {
        DeviceInfo d;
        d.id = stringProperty(ids[i], kAudioDevicePropertyDeviceUID);
        d.name = stringProperty(ids[i], kAudioObjectPropertyName);
        if (d.id.empty()) continue;
        if (d.name.empty()) d.name = d.id;
        d.inputChannels = channelCount(ids[i], kAudioDevicePropertyScopeInput);
        d.outputChannels = channelCount(ids[i], kAudioDevicePropertyScopeOutput);
        d.defaultInput = ids[i] == defIn && d.inputChannels > 0;
        d.defaultOutput = ids[i] == defOut && d.outputChannels > 0;
        out.push_back(d);
    }
    return out;
}

std::unique_ptr<AudioInput> AudioInput::create(const std::string& device, double ringSeconds) {
    return std::unique_ptr<AudioInput>(new MacInput(device, ringSeconds));
}

}  // namespace audio

#endif

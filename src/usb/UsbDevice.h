// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/usb/UsbDevice.h
//  Layer:  USB access (no libusb: talks to the operating system directly)
//
//  What this file does
//  -------------------
//  Declares usb::Device, the small piece of USB the SDR drivers need:
//  finding a device by vendor/product id, vendor control transfers,
//  synchronous bulk reads and writes, and a continuous stream of bulk
//  transfers in either direction: IN (completed transfers delivered to a
//  callback) or OUT (a callback fills each buffer before it is sent).
//
//  How it fits in
//  --------------
//  Two implementations, chosen at compile time:
//    UsbLinux.cpp   Linux usbfs (/dev/bus/usb/BBB/DDD + ioctl), the same
//                   kernel interface libusb uses; works in a fully static
//                   binary.  Detaches a bound kernel driver (an RTL-SDR's
//                   dvb_usb_rtl28xxu TV driver).
//    UsbMac.cpp     macOS IOKit (IOUSBDeviceInterface / IOUSBInterface).
//  hackrf::HackRf (src/hackrf) uses it for receive (IN stream on 0x81) and
//  transmit (OUT stream on 0x02).
//
//  Contributing
//  ------------
//  Keep this interface minimal and blocking-free for the stream: the
//  callbacks run on the stream's own thread and must return quickly.  The
//  bulk-OUT calls have default bodies that fail ("not supported"), so a
//  test double or another backend that only receives still compiles.
// ============================================================================
#ifndef SPEEDX_USB_USBDEVICE_H
#define SPEEDX_USB_USBDEVICE_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace usb {

// One USB device found on the bus.
struct DeviceInfo {
    std::uint16_t vendorId;
    std::uint16_t productId;
    std::string manufacturer;  // string descriptors (may be empty)
    std::string product;
    std::string serial;
    std::string path;          // OS-specific address used by open()
};

// Called with each completed bulk transfer (on the stream thread).
typedef std::function<void(const std::uint8_t* data, std::size_t length)> BulkCallback;

// Fills one bulk-OUT buffer of `capacity` bytes and returns how many bytes
// to send (0..capacity; more is treated as capacity).  Returning 0 means
// "no more data": the stream sends nothing further, lets the transfers
// already queued complete, then ends by itself (streamActive() turns
// false).  After a 0 the callback is not called again.
typedef std::function<std::size_t(std::uint8_t* data, std::size_t capacity)> BulkFillCallback;

class Device {
public:
    virtual ~Device() {}

    // Every device whose (vendor, product) pair is in `ids`.
    static std::vector<DeviceInfo> find(const std::vector<std::pair<std::uint16_t, std::uint16_t> >& ids);
    // Opens the device and claims `interfaceNumber` (detaching a kernel
    // driver first where the OS needs it).  nullptr + error text on failure.
    static std::unique_ptr<Device> open(const DeviceInfo& info, int interfaceNumber, std::string& error);

    // Control transfer.  requestType bit 7 set = device-to-host (IN).
    // Returns the number of bytes transferred, or -1 on error.
    virtual int control(std::uint8_t requestType, std::uint8_t request, std::uint16_t value, std::uint16_t index,
                        std::uint8_t* data, std::uint16_t length, unsigned timeoutMs) = 0;

    // Synchronous bulk IN read (used to flush the endpoint).  Returns bytes
    // read or -1.
    virtual int bulkRead(std::uint8_t endpoint, std::uint8_t* data, std::size_t length, unsigned timeoutMs) = 0;

    // Synchronous bulk OUT write of `length` bytes to `endpoint` (the
    // direction bit is ignored: 0x02 and 0x82 both mean OUT endpoint 2).
    // Returns the bytes written or -1 (error or timeout; lastError()).
    virtual int bulkWrite(std::uint8_t endpoint, const std::uint8_t* data, std::size_t length, unsigned timeoutMs) {
        (void)endpoint;
        (void)data;
        (void)length;
        (void)timeoutMs;
        return -1;
    }

    // Starts `transfers` concurrent bulk-IN transfers of `transferSize`
    // bytes each, resubmitted as they complete, and calls `callback` for
    // every completed one, in order, from a thread of its own.
    virtual bool startStream(std::uint8_t endpoint, std::size_t transferSize, int transfers, BulkCallback callback) = 0;

    // The bulk-OUT twin: `transfers` buffers of `transferSize` bytes, each
    // filled by `fill` and sent to OUT `endpoint` (direction bit ignored),
    // refilled and resent as it completes, so the host controller always
    // has data queued.  `fill` is called once per buffer, never twice at
    // once; the first calls may run on the calling thread inside
    // startOutStream(), the rest on the stream thread.  Fails (false +
    // lastError()) on bad arguments, an unknown endpoint, or when the very
    // first fill returns 0.  One stream at a time per device: starting
    // either kind stops the one running.
    virtual bool startOutStream(std::uint8_t endpoint, std::size_t transferSize, int transfers,
                                BulkFillCallback fill) {
        (void)endpoint;
        (void)transferSize;
        (void)transfers;
        (void)fill;
        return false;
    }

    // Stops the stream of either direction at once and waits for its
    // thread.  Queued OUT data is discarded (to finish cleanly, return 0
    // from the fill callback and wait for streamActive() to turn false).
    // Safe to call twice; never call it from a stream callback.
    virtual void stopStream() = 0;

    // True while a stream (IN or OUT) is running: false before the first
    // start, after stopStream(), after an OUT stream drained, and after
    // the stream died (unplugged, too many errors; lastError()).
    virtual bool streamActive() const { return false; }

    // Last error text (for messages).
    virtual std::string lastError() const = 0;
};

}  // namespace usb

#endif

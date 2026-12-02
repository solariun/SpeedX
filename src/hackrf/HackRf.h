// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/hackrf/HackRf.h
//  Layer:  HackRF driver (in software, no libhackrf, no libusb)
//
//  What this file does
//  -------------------
//  Declares hackrf::HackRf: a Great Scott Gadgets HackRF One (also the
//  Jawbreaker and the rad1o, which speak the same protocol), driven over
//  usb::Device.  It opens the board, reads its identity, sets sample rate,
//  frequency, the three gain stages, the baseband filter, frequency
//  correction and antenna power, streams receive samples, and transmits.
//
//      std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
//      hackrf::HackRf rf;
//      if (boards.empty() || !rf.open(boards[0])) { /* rf.error() */ }
//      rf.setSampleRate(8000000);
//      rf.setCenterFrequency(433920000);
//      rf.setGain(30);                  // or setLnaGain / setVgaGain / setAmp
//      rf.start([](const std::int8_t* iq, std::size_t bytes) { ... });
//      rf.stop();
//
//  The board is a wideband receiver: 1 MHz to 6 GHz, 2 to 20 MS/s, signed
//  8-bit I/Q.  Its gain is three stages: the RF amplifier (0 or 14 dB), the
//  IF LNA (0-40 dB in 8 dB steps) and the baseband VGA (0-62 dB in 2 dB
//  steps); setGain() spreads one figure over them.  Opened at LNA 16 dB,
//  VGA 24 dB, amplifier off.  The hardware has no automatic gain:
//  setAutoGain() turns on the driver's own, which measures the samples as
//  they stream and moves the VGA (the LNA only when the VGA runs out, never
//  the RF amplifier) to keep them near -20 dBFS, backing off at once on
//  clipping; it decides on the USB thread and writes from a thread of its
//  own, so the stream never waits for a USB request.
//
//  Transmit (half duplex: one of receive / transmit at a time)
//  --------
//      rf.setSampleRate(2016000);
//      rf.setCenterFrequency(14000000);
//      rf.setTxVgaGain(10);             // 0-47 dB, opened at 0
//      rf.setMaxTxSeconds(120);         // optional watchdog
//      rf.setTxAllowed(true);           // nothing transmits without it
//      rf.startTx([](std::int8_t* iq, std::size_t bytes) -> std::size_t {
//          ...fill up to `bytes` (even) bytes of I,Q...; return how many;
//      });                              // fewer than `bytes` = the end
//      ...  rf.isTransmitting()  ...    // false once the end was sent
//      rf.stopTx();                     // at once (or let it end)
//
//  Safety is in the API: the TX gain opens at 0 dB, the TX amplifier
//  (setTxAmp) off, and startTx() refuses until setTxAllowed(true); the
//  RX amplifier setting (setAmp) never carries into transmit.  The antenna
//  port power (bias tee) is switched off while transmitting.  With
//  setMaxTxSeconds() a watchdog ends any transmission that runs longer.
//  Starting one direction stops the other cleanly: stream stopped,
//  transceiver OFF, then the new mode.  The board itself is a few
//  milliwatts with strong harmonics: on the air it needs a band filter.
//
//  How it fits in
//  --------------
//  Speaks the HackRF firmware's USB vendor requests as libhackrf (BSD-3-Clause,
//  Copyright Great Scott Gadgets, Michael Ossmann, Benjamin Vernoux, Jared
//  Boone; its notice: licenses/libhackrf-BSD-3-Clause.txt) sends them.  The USB layer (src/usb) streams IN on 0x81 for
//  receive and OUT on 0x02 for transmit.  src/radio/HackRfRadio.h builds a
//  complex-baseband modem link on top.
//
//  Threading
//  ---------
//  Control calls are serialised by a mutex, so one thread may retune while
//  samples flow.  The sample and fill callbacks run on the USB thread; they
//  must not call any HackRf method (the fill callback may even run inside
//  startTx(), with its lock held) and end a transmission by returning
//  less than asked.
//  A transmission is supervised by a thread of its own (watchdog, end of
//  data), which switches the board off without the caller.
//
//  Contributing
//  ------------
//  Every public call returns false + error() on failure and never throws.
//  Vendor request numbers and payload layouts are the firmware's: keep the
//  comments naming them (HACKRF_VENDOR_REQUEST_*).
// ============================================================================
#ifndef SPEEDX_HACKRF_HACKRF_H
#define SPEEDX_HACKRF_HACKRF_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "../usb/UsbDevice.h"

namespace hackrf {

// Called with raw interleaved signed 8-bit I,Q bytes (on the USB thread).
typedef std::function<void(const std::int8_t* iq, std::size_t bytes)> SampleCallback;

// Fills `iq` with up to `bytes` bytes of interleaved signed 8-bit I,Q to
// transmit and returns how many it wrote (on the USB thread).  Returning
// fewer than `bytes` (0 included) ends the transmission: the rest is sent
// as silence, a short tail of silence follows so the board's own buffer
// empties, then the board switches off.  It is not called again after.
typedef std::function<std::size_t(std::int8_t* iq, std::size_t bytes)> TxCallback;

class HackRf {
public:
    // Limits of the hardware (HackRF One).
    static const std::uint64_t kMinFrequency = 1000000;      // 1 MHz
    static const std::uint64_t kMaxFrequency = 6000000000u;  // 6 GHz
    static const std::uint32_t kMinSampleRate = 2000000;     // 2 MS/s (below, the clock is not specified)
    static const std::uint32_t kMaxSampleRate = 20000000;    // 20 MS/s
    static const int kMaxLnaGain = 40;                       // dB, steps of 8
    static const int kMaxVgaGain = 62;                       // dB, steps of 2
    static const int kAmpGain = 14;                          // dB, on or off
    static const int kMaxTxVgaGain = 47;                     // dB, steps of 1 (transmit)

    HackRf();
    ~HackRf();

    // Boards on the bus (HackRF One, Jawbreaker, rad1o).
    static std::vector<usb::DeviceInfo> find();

    // Opens the board.  false + error() on failure.
    bool open(const usb::DeviceInfo& info);
    // The same on a device opened elsewhere (another USB layer, a test
    // double); HackRf owns it from now on.
    bool open(std::unique_ptr<usb::Device> device, const usb::DeviceInfo& info);
    void close();
    bool isOpen() const;
    const std::string& error() const { return error_; }

    // ---- identity (read on open)
    std::string boardName() const;        // "HackRF One", "Jawbreaker", "rad1o", ...
    std::string firmwareVersion() const;  // e.g. "2024.02.1"
    std::string serialNumber() const;     // 32 hex digits ("" if not read)

    // ---- tuning
    // 2-20 MS/s; the baseband filter follows (the widest below 3/4 of the
    // rate) unless setBasebandFilter() chose one.
    bool setSampleRate(std::uint32_t hz);
    std::uint32_t sampleRate() const;
    // 1 MHz - 6 GHz.
    bool setCenterFrequency(std::uint64_t hz);
    std::uint64_t centerFrequency() const;
    // The board's crystal error: frequency and sample rate are corrected
    // by it (the hardware has no correction of its own).
    bool setFrequencyCorrection(double ppm);
    double frequencyCorrection() const;
    // An explicit baseband filter (1.75-28 MHz, the nearest step below);
    // 0 = automatic (follows the sample rate).
    bool setBasebandFilter(std::uint32_t hz);
    // The MAX2837's filter steps, Hz (1.75 ... 28 MHz).
    static std::vector<std::uint32_t> basebandFilters();

    // ---- gain
    // The three stages directly (rounded down to their steps).
    bool setLnaGain(int dB);
    bool setVgaGain(int dB);
    bool setAmp(bool on);
    // One figure over the three stages (nearest of gains()): LNA first,
    // then VGA, the RF amplifier only for the top 14 dB.
    bool setGain(double dB);
    // The driver's software gain control (until a manual gain is set).
    bool setAutoGain();
    bool autoGain() const;
    // The gain the board has now (LNA + VGA + amplifier), dB; under
    // automatic gain, where the control has moved it.
    int currentGain() const;
    int lnaGain() const;
    int vgaGain() const;
    bool amp() const;
    std::vector<double> gains() const;    // 0-116 dB in 2 dB steps
    // How setGain(dB) splits (for display and tests).
    static void splitGain(double dB, int& lna, int& vga, bool& amp);

    // Power on the antenna port (3.3 V, for an active antenna or LNA).
    bool setAntennaPower(bool on);

    // ---- streaming (receive)
    // Starts receiving; bufferBytes per USB transfer (multiple of 512).
    // Stops a transmission first.
    bool start(SampleCallback callback, std::size_t bufferBytes = 32768, int transfers = 16);
    void stop();
    bool isReceiving() const;

    // ---- transmit
    // The interlock: startTx() refuses until this is true.  false while
    // transmitting stops the transmission.  Off at open and at close.
    void setTxAllowed(bool allowed);
    bool txAllowed() const;
    // The MAX2837 TX VGA, 0-47 dB (HACKRF_VENDOR_REQUEST_SET_TXVGA_GAIN);
    // outside the range: false, nothing changes.  0 at open.  Sent at once
    // and again when a transmission starts.
    bool setTxVgaGain(int dB);
    int txVgaGain() const;
    // The RF amplifier during transmit (the same AMP_ENABLE request as
    // setAmp(), a separate setting).  Off at open; applied when a
    // transmission starts.
    bool setTxAmp(bool on);
    bool txAmp() const;
    // The watchdog: a transmission longer than this is ended (the fill
    // callback is no longer called, the board switches off).  0 = none
    // (at open).  Read when a transmission starts.
    bool setMaxTxSeconds(double seconds);
    double maxTxSeconds() const;
    // Starts transmitting at the current frequency and sample rate (both
    // must have been set) with `fill` supplying the samples; bufferBytes
    // per USB transfer (multiple of 512), `transfers` queued.  Stops
    // receiving first.  false + error() if not allowed, not tuned, or the
    // board refused; the board is left OFF then.
    bool startTx(TxCallback fill, std::size_t bufferBytes = 32768, int transfers = 8);
    // Ends the transmission at once (queued samples are dropped) and
    // switches the board off.  Safe when not transmitting.
    void stopTx();
    // True from startTx() until the transmission ended (stopTx, end of
    // data, watchdog, USB failure).
    bool isTransmitting() const;
    // Why the last transmission ended: "stopped", "end of data",
    // "watchdog", "USB: ..." ("" before the first).
    std::string txStopReason() const;

    // Signed samples to the unsigned form most SDR code uses (127.5 = 0,
    // as an RTL-SDR's): out[i] = in[i] + 128.
    static void toUnsigned(const std::int8_t* in, std::uint8_t* out, std::size_t bytes);

private:
    HackRf(const HackRf&);
    HackRf& operator=(const HackRf&);

    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::string error_;
};

}  // namespace hackrf

#endif

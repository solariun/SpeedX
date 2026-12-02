// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/radio/HackRfAirLink.cpp
//  Layer:  Radio (the HackRF One, no sound card)
//
//  What this file does
//  -------------------
//  HackRfAirLink.h: the Link contract on HackRfLink, with the SSB modulator
//  and demodulator of HackRfRadio.h in between.
// ============================================================================
#include "HackRfAirLink.h"

#include <algorithm>

#include <chrono>
#include <thread>

namespace radio {

namespace {
const double kAudioRate = 48000;
}

std::unique_ptr<HackRfAirLink> HackRfAirLink::open(const std::string& serial, const Config& config, std::string& error) {
    const std::vector<usb::DeviceInfo> boards = hackrf::HackRf::find();
    for (std::size_t i = 0; i < boards.size(); ++i) {
        std::unique_ptr<hackrf::HackRf> rf(new hackrf::HackRf());
        if (!rf->open(boards[i])) {
            error = rf->error();
            continue;
        }
        const std::string sn = rf->serialNumber();
        if (!serial.empty() && (sn.size() < serial.size() || sn.compare(sn.size() - serial.size(), serial.size(), serial) != 0)) continue;
        return std::unique_ptr<HackRfAirLink>(new HackRfAirLink(std::move(rf), config));
    }
    if (error.empty()) error = boards.empty() ? "no HackRF found" : "no HackRF with serial number ending " + serial;
    return std::unique_ptr<HackRfAirLink>();
}

HackRfAirLink::HackRfAirLink(std::unique_ptr<hackrf::HackRf> rf, const Config& config)
    : rf_(std::move(rf)), config_(config), receiving_(false), transmitting_(false), abort_(false) {
    link_.reset(new HackRfLink(*rf_));
    rf_->setFrequencyCorrection(config_.ppm);
    if (config_.rxGainDb < 0) rf_->setAutoGain();
    else rf_->setGain(config_.rxGainDb);
    link_->setTxLevel(config_.txLevel);
    std::string ignored;
    setTxSettings(config_.txAllowed, config_.txGainDb, config_.txAmp, ignored);
}

HackRfAirLink::~HackRfAirLink() {
    abort();
    stopReceive();
    link_.reset();  // (stops TX and RX before the board goes)
}

std::string HackRfAirLink::name() const {
    return "HackRF " + rf_->boardName() + " (" + rf_->serialNumber().substr(rf_->serialNumber().size() > 8 ? rf_->serialNumber().size() - 8 : 0) +
           ")" + (config_.txAllowed ? ", transmit allowed" : ", receive only");
}

bool HackRfAirLink::setTxSettings(bool allowed, int gainDb, bool amp, std::string& error) {
    if (transmitting_) {
        error = "not while transmitting";
        return false;
    }
    if (gainDb < 0 || gainDb > hackrf::HackRf::kMaxTxVgaGain) {
        error = "TX gain is 0 to 47 dB";
        return false;
    }
    config_.txAllowed = allowed;
    config_.txGainDb = gainDb;
    config_.txAmp = amp;
    rf_->setTxAllowed(allowed);
    rf_->setTxVgaGain(gainDb);
    rf_->setTxAmp(amp);
    rf_->setMaxTxSeconds(config_.maxTxSeconds);
    return true;
}

bool HackRfAirLink::startRxLocked(std::string& error) {
    if (!(config_.dialHz >= hackrf::HackRf::kMinFrequency && config_.dialHz <= hackrf::HackRf::kMaxFrequency)) {
        error = "set the dial first (1 MHz to 6 GHz)";
        return false;
    }
    Receiver receiver = receiver_;
    std::shared_ptr<std::vector<float> > audio(new std::vector<float>);
    bool ok;
    if (config_.iqRate > 0) {
        std::shared_ptr<AnalyticFilter> f(new AnalyticFilter(config_.iqRate, config_.iqTransitionHz));
        std::shared_ptr<std::vector<Cf> > z(new std::vector<Cf>);
        ok = link_->startRx(config_.dialHz, config_.iqRate, [f, z, audio, receiver](const Cf* in, std::size_t n) {
            z->clear();
            f->process(in, n, *z);
            audio->resize(z->size());
            for (std::size_t i = 0; i < z->size(); ++i) (*audio)[i] = (*z)[i].real();
            if (receiver && !audio->empty()) receiver(&(*audio)[0], audio->size());
        });
    } else {
        demod_.reset(new SsbDemodulator());
        std::shared_ptr<SsbDemodulator> demod = demod_;
        ok = link_->startRx(config_.dialHz, kAudioRate, [demod, audio, receiver](const Cf* in, std::size_t n) {
            audio->clear();
            demod->process(in, n, *audio);
            if (receiver && !audio->empty()) receiver(&(*audio)[0], audio->size());
        });
    }
    if (!ok) {
        error = "HackRF: " + rf_->error();
        return false;
    }
    receiving_ = true;
    return true;
}

bool HackRfAirLink::startReceive(Receiver receiver, std::string& error) {
    std::lock_guard<std::mutex> lock(mutex_);
    link_->stopRx();
    receiver_ = receiver;
    return startRxLocked(error);
}

void HackRfAirLink::stopReceive() {
    std::lock_guard<std::mutex> lock(mutex_);
    link_->stopRx();
    receiving_ = false;
    receiver_ = Receiver();
}

bool HackRfAirLink::setDialHz(double hz, std::string& error) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (transmitting_) {
        error = "not while transmitting";
        return false;
    }
    if (!(hz >= hackrf::HackRf::kMinFrequency && hz <= hackrf::HackRf::kMaxFrequency)) {
        error = "the HackRF tunes 1 MHz to 6 GHz";
        return false;
    }
    config_.dialHz = hz;
    if (!receiving_) return true;
    link_->stopRx();
    return startRxLocked(error);
}

void HackRfAirLink::abort() {
    abort_ = true;
    if (transmitting_) link_->stopTx();
}

bool HackRfAirLink::transmit(const std::vector<float>& audio, std::string& error) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!config_.txAllowed || !rf_->txAllowed()) {
        error = "transmitting is not allowed (set it in the settings, with your callsign)";
        return false;
    }
    if (!(config_.dialHz >= hackrf::HackRf::kMinFrequency && config_.dialHz <= hackrf::HackRf::kMaxFrequency)) {
        error = "set the dial first";
        return false;
    }
    const bool wasReceiving = receiving_;
    link_->stopRx();
    receiving_ = false;
    const std::vector<Cf> bb = config_.iqRate > 0 ? iqFromReal(audio, config_.iqRate, config_.iqTransitionHz) : ssbFromAudio(audio);
    abort_ = false;
    transmitting_ = true;
    bool ok = link_->transmit(config_.dialHz, rate(), bb);
    if (!ok) error = "HackRF: " + rf_->error();
    lock.unlock();
    while (ok && link_->transmitting()) {
        if (abort_) {
            link_->stopTx();
            ok = false;
            error = "aborted";
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    lock.lock();
    if (ok && rf_->txStopReason() == "watchdog") {
        ok = false;
        error = "stopped by the watchdog";
    }
    transmitting_ = false;
    if (wasReceiving) {
        // (half duplex: as much silence as was sent, so the receiver's clock goes on)
        if (receiver_) {
            const std::vector<float> silence(4800, 0.0f);
            for (std::size_t left = audio.size(); left > 0;) {
                const std::size_t n = std::min(left, silence.size());
                receiver_(&silence[0], n);
                left -= n;
            }
        }
        std::string e;
        startRxLocked(e);
    }
    return ok;
}

}  // namespace radio

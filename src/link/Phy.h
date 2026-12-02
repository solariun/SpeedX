// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Phy.h
//  Layer:  Link (SpeedX's link layer)
//
//  What this file does
//  -------------------
//  The link engine's bursts as SpeedX audio and back: render() makes the
//  48 kHz audio of a Tx (OFDM or floor, data or short); hear() runs both
//  demodulators over a stretch of audio and gives every burst found as an
//  Rx, its end on the caller's clock (the stretch's start + where the burst
//  ends in it).
// ============================================================================
#ifndef SPEEDX_LINK_PHY_H
#define SPEEDX_LINK_PHY_H

#include <string>
#include <vector>

#include "Engine.h"
#include "speedx/Floor.h"
#include "speedx/Ofdm.h"

namespace sxlink {

class Phy {
public:
    explicit Phy(const speedx::Profile& p = speedx::hf2750());
    const speedx::Profile& profile() const { return *p_; }
    bool render(const Tx& tx, speedx::Audio& out, std::string& error, float amplitude = 0.5f) const;
    // Every burst in x, which began at `start` seconds; floor bursts are looked for too unless floor is false.
    // floorStart > 0: only floor bursts whose preamble starts in x's first floorStart seconds (faster).
    std::vector<Rx> hear(const speedx::Audio& x, double start, bool floor = true, double floorStart = 0) const;
    // How long a heard burst lasted (from its header).
    static double lengthOf(const speedx::Burst& b, bool floor, const speedx::Profile& p = speedx::hf2750());

private:
    const speedx::Profile* p_;
    speedx::Modulator mod_;
    speedx::FloorModulator fmod_;
    speedx::Demodulator demod_;
    speedx::FloorDemodulator fdemod_;
};

}  // namespace sxlink

#endif

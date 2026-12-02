// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Phy.cpp
//  Layer:  Link (SpeedX's link layer)
//
//  What this file does
//  -------------------
//  Phy.h: Tx to audio through src/speedx; audio to Rx through both
//  demodulators.
// ============================================================================
#include "Phy.h"

#include <algorithm>

namespace sxlink {

Phy::Phy(const speedx::Profile& p) : p_(&p), mod_(p), demod_(p) {}

bool Phy::render(const Tx& tx, speedx::Audio& out, std::string& error, float amplitude) const {
    if (tx.floor) {
        if (tx.isShort) return fmod_.shortBurst(tx.header, tx.shortData, out, error, amplitude);
        return fmod_.burst(tx.header, tx.codewords, out, error, amplitude);
    }
    if (tx.isShort) return mod_.shortBurst(tx.header, tx.shortData, out, error, amplitude);
    return mod_.burst(tx.header, tx.codewords, out, error, amplitude);
}

double Phy::lengthOf(const speedx::Burst& b, bool floor, const speedx::Profile& p) {
    if (floor) {
        const speedx::FloorLevel* l = speedx::floorLevelByNumber(b.header.level);
        if (!l) return 0;
        return b.header.codewords == 0 ? speedx::FloorModulator::shortDuration(*l) : speedx::FloorModulator::duration(*l, b.header.codewords);
    }
    if (b.header.codewords == 0) return speedx::Modulator::shortDuration(p);
    const speedx::Level* l = speedx::levelByNumber(b.header.level);
    return l ? speedx::Modulator::duration(*l, b.header.codewords, p) : 0;
}

std::vector<Rx> Phy::hear(const speedx::Audio& x, double start, bool floor, double floorStart) const {
    std::vector<Rx> out;
    const std::vector<speedx::Burst> a = demod_.receive(x);
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (!a[i].headerOk) continue;
        Rx r;
        r.floor = false;
        r.burst = a[i];
        r.end = start + a[i].when + lengthOf(a[i], false, *p_);
        out.push_back(r);
    }
    if (floor && p_ == &speedx::hf2750()) {  // (the floor levels are HF-2750's)
        const std::vector<speedx::Burst> b = fdemod_.receive(x, floorStart);
        for (std::size_t i = 0; i < b.size(); ++i) {
            if (!b[i].headerOk) continue;
            Rx r;
            r.floor = true;
            r.burst = b[i];
            r.end = start + b[i].when + lengthOf(b[i], true);
            out.push_back(r);
        }
    }
    std::sort(out.begin(), out.end(), [](const Rx& p, const Rx& q) { return p.end < q.end; });
    return out;
}

}  // namespace sxlink

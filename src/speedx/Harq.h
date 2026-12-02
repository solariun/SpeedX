// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Harq.h
//  Layer:  SpeedX (the physical layer)
//
//  What this file does
//  -------------------
//  Incremental redundancy (IR-HARQ) for SpeedX codewords.  Every level
//  sends the first n bits of a codeword's mother codeword (our LDPC code at
//  rate 1/4, src/speedx/Ldpc.h); a codeword that does not decode can be
//  sent again from Codeword::offset = the bits already sent, so it brings
//  new parity instead of the same bits (the mother codeword read as a
//  circle: past its end the bits come round again and add up).
//
//  SoftCodeword is what the receiver keeps of such a codeword: the soft
//  values of every mother bit received so far.  add() takes the next
//  sending's soft values (Codeword::soft, from either demodulator), adds
//  them where they belong and decodes the whole.
// ============================================================================
#ifndef SPEEDX_SPEEDX_HARQ_H
#define SPEEDX_SPEEDX_HARQ_H

#include <vector>

#include "Ofdm.h"

namespace speedx {

class SoftCodeword {
public:
    explicit SoftCodeword(int z = 64);
    int z() const { return z_; }
    // Mother-codeword bits received so far: the offset the next sending starts at.
    int received() const { return received_; }
    // Add a sending's soft values (from received()), decode.  out.ok when the CRC-32 holds.
    bool add(const std::vector<float>& soft, Codeword& out);
    // The same in two steps: keep a sending's soft values; decode what is kept.
    void keep(const std::vector<float>& soft);
    bool decode(Codeword& out) const;

private:
    int z_;
    std::vector<float> acc_;
    int received_;
};

}  // namespace speedx

#endif

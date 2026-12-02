// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Harq.cpp
//  Layer:  SpeedX (the physical layer)
//
//  What this file does
//  -------------------
//  Harq.h: soft values added by mother-codeword position, then decoded.
// ============================================================================
#include "Harq.h"

#include "Common.h"
#include "Ldpc.h"

namespace speedx {

SoftCodeword::SoftCodeword(int z) : z_(z), received_(0) {
    const LdpcCode code(z);
    acc_.assign(static_cast<std::size_t>(code.valid() ? code.maxTxBits() : 0), 0.0f);
}

void SoftCodeword::keep(const std::vector<float>& soft) {
    if (acc_.empty()) return;
    const std::size_t N = acc_.size();
    for (std::size_t i = 0; i < soft.size(); ++i) acc_[(static_cast<std::size_t>(received_) + i) % N] += soft[i];
    received_ = static_cast<int>((static_cast<std::size_t>(received_) + soft.size()) % (1u << 30));
}

bool SoftCodeword::decode(Codeword& out) const {
    out = Codeword();
    if (acc_.empty()) return false;
    const LdpcCode code(z_);
    std::vector<std::uint8_t> info;
    int iterations = 0;
    code.decode(&acc_[0], acc_.size(), info, 100, &iterations);
    out = detail::unpackCodeword(info, code.infoBits());
    out.iterations = iterations;
    return out.ok;
}

bool SoftCodeword::add(const std::vector<float>& soft, Codeword& out) {
    keep(soft);
    return decode(out);
}

}  // namespace speedx

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Common.h
//  Layer:  SpeedX (the physical layer, shared parts)
//
//  What this file does
//  -------------------
//  The pieces every SpeedX burst type shares (the OFDM levels, src/speedx/
//  Ofdm.h, and the floor levels, src/speedx/Floor.h):
//    - SpeedX's pseudo-random sequences (xorshift32 from our own seeds);
//    - CRC-16 (CCITT, header) and CRC-32 (IEEE, codewords);
//    - the header code: convolutional, K = 7 (133, 171), rate 1/2,
//      terminated, with a soft-input Viterbi decoder;
//    - the burst header's 56 bits (40 + CRC-16);
//    - the burst interleaver's step (i -> i * a mod L);
//    - a codeword's bytes [sequence][length 2][data][padding][CRC-32] to the
//      LDPC information bits and back;
//    - the band-limited analytic signal of the received audio.
//  Internal to the speedx library (namespace speedx::detail).
// ============================================================================
#ifndef SPEEDX_SPEEDX_COMMON_H
#define SPEEDX_SPEEDX_COMMON_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "Ofdm.h"

namespace speedx {
namespace detail {

const double kPi = 3.14159265358979323846;
const int kHeaderBits = 40, kHeaderCrcBits = 16;

std::uint32_t xorshift(std::uint32_t& s);
// n bits (0/1) of the sequence started from `seed`.
std::vector<std::uint8_t> bitSequence(std::uint32_t seed, std::size_t n);

std::uint16_t crc16(const std::uint8_t* d, std::size_t n);
std::uint32_t crc32(const std::uint8_t* d, std::size_t n);

// Rate 1/2, 6 tail bits: 2 * (bits + 6) out.
std::vector<std::uint8_t> convEncode(const std::vector<std::uint8_t>& bits);
// llr: positive = 0.  The n information bits.
std::vector<std::uint8_t> viterbi(const std::vector<double>& llr, std::size_t n);

// The header's 56 bits: version 2, level 4, codewords 6, flags 4, source 12,
// destination 12, CRC-16.
std::vector<std::uint8_t> headerBits(const Header& h);
// false when the CRC fails; the fields are not checked.
bool headerFromBits(const std::vector<std::uint8_t>& b, Header& h);

// The pilot at symbol s (counted from the first symbol after the preambles), carrier c: +1 or -1.
int pilotValue(int s, int c);
// Delay-domain denoising of channel snapshots (each the channel on equally
// spaced carriers): the delay taps whose power over all snapshots stays
// under 4x the noise (`noiseVar` per carrier) are dropped, with neighbours kept.
void denoise(std::vector<std::vector<std::complex<double> > >& snaps, double noiseVar);

// About 0.618 L, prime to L.
std::size_t interleaveStep(std::size_t L);

// K information bits (K / 8 bytes) of a codeword; false when the data does
// not fit (capacity = K / 8 - 7).
bool packCodeword(const Codeword& cw, int K, std::vector<std::uint8_t>& info);
// The codeword back from K decoded bits: ok when the CRC-32 holds and the length fits.
Codeword unpackCodeword(const std::vector<std::uint8_t>& info, int K);

// The analytic signal of real audio (48 kHz), only lo..hi Hz kept.
std::vector<std::complex<double> > analyticOf(const Audio& x, double lo = 150, double hi = 2950, double rate = 48000);
// Complex baseband (IQ at `rate`), only lo..hi Hz kept (both may be negative).
std::vector<std::complex<double> > bandOf(const std::vector<std::complex<double> >& z, double rate, double lo, double hi);

}  // namespace detail
}  // namespace speedx

#endif

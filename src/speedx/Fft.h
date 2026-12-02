// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Fft.h
//  Layer:  SpeedX (signal processing)
//
//  What this file does
//  -------------------
//  A double-precision complex FFT of any length: iterative radix-2 for
//  powers of two, Bluestein's chirp-z (through a power-of-two FFT) for
//  every other length (SpeedX's symbols are 960 samples).  Forward:
//  X[k] = sum x[j] e^{-2 pi i jk/N}; inverse: the conjugate sum divided by
//  N.  The plan is made once; transform() does not allocate.
// ============================================================================
#ifndef SPEEDX_FFT_H
#define SPEEDX_FFT_H

#include <complex>
#include <cstddef>
#include <vector>

namespace speedx {

class Fft {
public:
    typedef std::complex<double> Cx;
    explicit Fft(std::size_t n = 0);
    void resize(std::size_t n);
    std::size_t size() const { return n_; }
    void transform(Cx* data, bool inverse = false) const;
    void transform(std::vector<Cx>& data, bool inverse = false) const { transform(&data[0], inverse); }

private:
    void radix2(Cx* data, std::size_t n, const std::vector<Cx>& tw, const std::vector<std::size_t>& rev, bool inverse) const;
    std::size_t n_, m_;                    // length; Bluestein's power-of-two length (0: n_ is a power of two)
    std::vector<Cx> tw_;                   // twiddles for the power-of-two length in use
    std::vector<std::size_t> rev_;         // its bit reversal
    std::vector<Cx> chirp_, chirpFft_;     // Bluestein
    mutable std::vector<Cx> work_;
};

}  // namespace speedx

#endif

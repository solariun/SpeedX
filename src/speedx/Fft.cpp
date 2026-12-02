// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/speedx/Fft.cpp
//  Layer:  SpeedX (signal processing)
//
//  What this file does
//  -------------------
//  Fft.h: radix-2 decimation in time over a bit-reversed copy; Bluestein:
//  x[j] w[j] (w = e^{-i pi j^2 / N}) convolved with conj(w) through a
//  power-of-two FFT of at least 2N - 1, times w[k].
// ============================================================================
#include "Fft.h"

#include <cmath>

namespace speedx {

namespace {

const double kPi = 3.14159265358979323846;

bool powerOfTwo(std::size_t n) { return n && !(n & (n - 1)); }

void plan(std::size_t n, std::vector<Fft::Cx>& tw, std::vector<std::size_t>& rev) {
    tw.resize(n / 2);
    for (std::size_t k = 0; k < n / 2; ++k) tw[k] = std::polar(1.0, -2 * kPi * static_cast<double>(k) / static_cast<double>(n));
    rev.resize(n);
    std::size_t bits = 0;
    while ((static_cast<std::size_t>(1) << bits) < n) ++bits;
    for (std::size_t i = 0; i < n; ++i) {
        std::size_t r = 0;
        for (std::size_t b = 0; b < bits; ++b) r |= ((i >> b) & 1) << (bits - 1 - b);
        rev[i] = r;
    }
}

}  // namespace

Fft::Fft(std::size_t n) : n_(0), m_(0) { resize(n); }

void Fft::resize(std::size_t n) {
    n_ = n;
    m_ = 0;
    chirp_.clear();
    chirpFft_.clear();
    if (n < 2) return;
    if (powerOfTwo(n)) {
        plan(n, tw_, rev_);
        return;
    }
    m_ = 1;
    while (m_ < 2 * n - 1) m_ <<= 1;
    plan(m_, tw_, rev_);
    chirp_.resize(n);
    for (std::size_t j = 0; j < n; ++j) {
        // j^2 mod 2N keeps the angle exact for large j
        const std::size_t q = (j * j) % (2 * n);
        chirp_[j] = std::polar(1.0, -kPi * static_cast<double>(q) / static_cast<double>(n));
    }
    chirpFft_.assign(m_, Cx(0, 0));
    chirpFft_[0] = std::conj(chirp_[0]);
    for (std::size_t j = 1; j < n; ++j) chirpFft_[j] = chirpFft_[m_ - j] = std::conj(chirp_[j]);
    radix2(&chirpFft_[0], m_, tw_, rev_, false);
    work_.resize(m_);
}

void Fft::radix2(Cx* a, std::size_t n, const std::vector<Cx>& tw, const std::vector<std::size_t>& rev, bool inverse) const {
    for (std::size_t i = 0; i < n; ++i)
        if (i < rev[i]) std::swap(a[i], a[rev[i]]);
    for (std::size_t len = 2; len <= n; len <<= 1) {
        const std::size_t half = len / 2, step = n / len;
        for (std::size_t i = 0; i < n; i += len)
            for (std::size_t k = 0; k < half; ++k) {
                const Cx w = inverse ? std::conj(tw[k * step]) : tw[k * step];
                const Cx t = a[i + k + half] * w;
                a[i + k + half] = a[i + k] - t;
                a[i + k] += t;
            }
    }
}

void Fft::transform(Cx* data, bool inverse) const {
    if (n_ < 2) return;
    if (!m_) {
        radix2(data, n_, tw_, rev_, inverse);
    } else {
        // inverse: conj(FFT(conj(x)))
        for (std::size_t j = 0; j < n_; ++j) work_[j] = (inverse ? std::conj(data[j]) : data[j]) * chirp_[j];
        for (std::size_t j = n_; j < m_; ++j) work_[j] = Cx(0, 0);
        radix2(&work_[0], m_, tw_, rev_, false);
        for (std::size_t j = 0; j < m_; ++j) work_[j] *= chirpFft_[j];
        radix2(&work_[0], m_, tw_, rev_, true);
        const double s = 1.0 / static_cast<double>(m_);
        for (std::size_t k = 0; k < n_; ++k) {
            const Cx v = work_[k] * s * chirp_[k];
            data[k] = inverse ? std::conj(v) : v;
        }
    }
    if (inverse) {
        const double s = 1.0 / static_cast<double>(n_);
        for (std::size_t k = 0; k < n_; ++k) data[k] *= s;
    }
}

}  // namespace speedx

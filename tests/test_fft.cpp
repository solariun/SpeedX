// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tests/test_fft.cpp
//  Layer:  Tests (signal processing)
//
//  What this file does
//  -------------------
//  Self-checking test of src/speedx/Fft.h against a direct DFT: lengths 1,
//  2, 7, 960 (Bluestein), 1024 and 3840; forward and inverse; the inverse
//  of the forward gives the input back.
// ============================================================================
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "speedx/Fft.h"

namespace {

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    ++g_checks;
    if (!ok) ++g_failures;
    std::printf("%s  %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : "  -- ", detail.c_str());
}

typedef std::complex<double> Cx;

std::vector<Cx> dft(const std::vector<Cx>& x, bool inverse) {
    const std::size_t n = x.size();
    std::vector<Cx> y(n);
    const double pi = 3.14159265358979323846;
    for (std::size_t k = 0; k < n; ++k) {
        Cx s(0, 0);
        for (std::size_t j = 0; j < n; ++j) s += x[j] * std::polar(1.0, (inverse ? 2 : -2) * pi * static_cast<double>((j * k) % n) / static_cast<double>(n));
        y[k] = inverse ? s / static_cast<double>(n) : s;
    }
    return y;
}

double maxErr(const std::vector<Cx>& a, const std::vector<Cx>& b) {
    double m = 0;
    for (std::size_t i = 0; i < a.size(); ++i) m = std::max(m, std::abs(a[i] - b[i]));
    return m;
}

}  // namespace

int main() {
    std::mt19937 rng(3);
    std::normal_distribution<double> g(0, 1);
    const std::size_t sizes[] = {1, 2, 7, 960, 1024, 3840};
    for (std::size_t si = 0; si < sizeof sizes / sizeof sizes[0]; ++si) {
        const std::size_t n = sizes[si];
        std::vector<Cx> x(n);
        for (std::size_t i = 0; i < n; ++i) x[i] = Cx(g(rng), g(rng));
        speedx::Fft f(n);
        std::vector<Cx> y(x), z;
        f.transform(y, false);
        const double ef = maxErr(y, dft(x, false));
        z = y;
        f.transform(z, true);
        const double eb = maxErr(z, x), ei = maxErr(dft(x, true), [&]() {
            std::vector<Cx> w(x);
            f.transform(w, true);
            return w;
        }());
        char name[96], det[96];
        std::snprintf(name, sizeof name, "length %zu: forward and inverse match a direct DFT, the round trip gives the input", n);
        std::snprintf(det, sizeof det, "errors %.1e, %.1e, %.1e", ef, ei, eb);
        check(ef < 1e-8 * (n + 1) && ei < 1e-10 * (n + 1) && eb < 1e-10, name, det);
    }
    std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   tools/speedx-vectors.cpp
//  Layer:  Tools (the specification)
//
//  What this file does
//  -------------------
//  Prints, as Markdown, the generated tables and the test vectors of
//  docs/SPEC.md, from the library itself: profiles, levels, floor levels
//  and their preamble signs, the floor symbol, the LDPC base matrices, and
//  vectors (CRCs, station hashes, sequences, a header's coded bits, a
//  short burst's bits, a codeword's packing and LDPC bits, an ACK, a
//  control message and its tag, SHA-256 of whole bursts).
//
//      speedx-vectors [tables | matrices | vectors | all]   (default all)
// ============================================================================
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "link/Auth.h"
#include "link/Engine.h"
#include "link/Ladder.h"
#include "speedx/Common.h"
#include "speedx/Floor.h"
#include "speedx/Ldpc.h"
#include "speedx/Ofdm.h"

namespace {

using namespace speedx;
using namespace speedx::detail;

std::string hexBytes(const std::vector<std::uint8_t>& b) {
    std::string s;
    char t[4];
    for (std::size_t i = 0; i < b.size(); ++i) {
        std::snprintf(t, sizeof t, "%02X", b[i]);
        if (i) s += ' ';
        s += t;
    }
    return s;
}

// Bits (0/1) as hex, 4 bits a digit, first bit the top bit of the first digit (padded with zeros).
std::string hexBits(const std::vector<std::uint8_t>& b, std::size_t n = 0) {
    if (!n || n > b.size()) n = b.size();
    std::string s;
    for (std::size_t i = 0; i < n; i += 4) {
        int v = 0;
        for (std::size_t k = 0; k < 4; ++k) v = (v << 1) | (i + k < n ? (b[i + k] & 1) : 0);
        s += "0123456789ABCDEF"[v];
    }
    return s;
}

std::string sha(const std::vector<std::uint8_t>& d) {
    const std::vector<std::uint8_t> h = sxlink::sha256(d.empty() ? 0 : &d[0], d.size());
    std::string s;
    char t[4];
    for (std::size_t i = 0; i < h.size(); ++i) std::snprintf(t, sizeof t, "%02x", h[i]), s += t;
    return s;
}

// float32 samples, little-endian, as bytes
std::vector<std::uint8_t> floatBytes(const std::vector<float>& x) {
    std::vector<std::uint8_t> b;
    for (std::size_t i = 0; i < x.size(); ++i) {
        std::uint32_t u;
        std::memcpy(&u, &x[i], 4);
        for (int k = 0; k < 4; ++k) b.push_back(static_cast<std::uint8_t>(u >> (8 * k)));
    }
    return b;
}

std::vector<std::uint8_t> bitsToBytes(const std::vector<std::uint8_t>& b) {
    std::vector<std::uint8_t> o((b.size() + 7) / 8, 0);
    for (std::size_t i = 0; i < b.size(); ++i) o[i / 8] = static_cast<std::uint8_t>(o[i / 8] | ((b[i] & 1) << (7 - i % 8)));
    return o;
}

const Profile* const kProfiles[] = {&hf2750(), &hf2300(), &hf500(), &hfRobust(), &fmVoice(), &fmData(), &sdr25(), &sdr50(), &sdr100()};

int dataCellsOf(int s, const Profile& p) {
    int n = 0;
    for (int c = 0; c < p.carriers; ++c) n += !isPilot(s, c, p.carriers);
    return n;
}

// ---- the floor's sequences, as docs/SPEC.md gives them ------------------------------------------
const std::uint32_t kFloorSeed = 0xF1005Du;

std::vector<int> floorQ() {
    std::vector<int> q;
    std::uint32_t s = kFloorSeed;
    for (int i = 0; i < 54; ++i) q.push_back(static_cast<int>((xorshift(s) >> 9) & 3));
    return q;
}

std::vector<int> floorSigns(int number, int np, bool isShort) {
    std::vector<int> v;
    std::uint32_t x = kFloorSeed ^ (0x9E3779B9u * static_cast<std::uint32_t>(number + 1 + (isShort ? 16 : 0)));
    for (int i = 0; i < 4; ++i) xorshift(x);
    for (int j = 0; j < np; ++j) v.push_back((xorshift(x) >> 13) & 1 ? -1 : 1);
    return v;
}

std::string signString(const std::vector<int>& s) {
    std::string o;
    for (std::size_t i = 0; i < s.size(); ++i) o += s[i] > 0 ? '+' : '-';
    return o;
}

int symbolsFor(long cells, int s0, long& have) {
    have = 0;
    int n = 0;
    for (int s = s0; have < cells; ++s, ++n) have += dataCellsOf(s, hf2750());
    return n;
}

// ---- tables -------------------------------------------------------------------------------------
void tables() {
    std::printf("### Profiles (generated)\n\n");
    std::printf("| Profile | Rate (S/s) | Form | N (FFT) | Spacing (Hz) | First bin | Carriers | Band (Hz) | CP normal | CP short | Symbol (ms, normal CP) | Header symbols | Short-burst data symbols | Short burst (s) |\n");
    std::printf("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    for (std::size_t i = 0; i < sizeof kProfiles / sizeof kProfiles[0]; ++i) {
        const Profile& p = *kProfiles[i];
        std::printf("| `%s` | %d | %s | %d | %g | %d | %d | %g-%g | %d (%g ms) | %d (%g ms) | %g | %d | %d | %.4f |\n", p.name, p.rate, p.iq ? "complex (IQ)" : "real audio",
                    p.fftSize, static_cast<double>(p.rate) / p.fftSize, p.firstBin, p.carriers, p.lowHz(), p.highHz(), p.cpNormal, 1000.0 * p.cpNormal / p.rate,
                    p.cpShort, 1000.0 * p.cpShort / p.rate, 1000.0 * (p.fftSize + p.cpNormal) / p.rate, p.headerSymbols, p.shortSymbols,
                    Modulator::shortDuration(p));
    }
    std::printf("\n### Data cells per symbol (generated)\n\nSymbol s counted from the first header symbol; the pattern repeats every 4 symbols.\n\n");
    std::printf("| Profile | s mod 4 = 0 | 1 | 2 | 3 | Pilots, s mod 4 = 0 |\n|---|---|---|---|---|---|\n");
    for (std::size_t i = 0; i < sizeof kProfiles / sizeof kProfiles[0]; ++i) {
        const Profile& p = *kProfiles[i];
        std::string pil;
        for (int c = 0; c < p.carriers; ++c)
            if (isPilot(0, c, p.carriers)) pil += (pil.empty() ? "" : ",") + std::to_string(c);
        std::printf("| `%s` | %d | %d | %d | %d | %s |\n", p.name, dataCellsOf(0, p), dataCellsOf(1, p), dataCellsOf(2, p), dataCellsOf(3, p), pil.c_str());
    }

    std::printf("\n### OFDM levels (generated)\n\n");
    std::printf("| Level | Name | Bits a cell | Rate | z | K (info bits) | n (bits sent) | Capacity (bytes) | Prefix |\n|---|---|---|---|---|---|---|---|---|\n");
    for (std::size_t i = 0; i < levels().size(); ++i) {
        const Level& l = levels()[i];
        const LdpcCode code(l.z);
        std::printf("| %d | %s | %d | %d/%d | %d | %d | %d | %d | %s |\n", l.number, l.name, l.bps, l.num, l.den, l.z, code.infoBits(), code.txBits(l.num, l.den),
                    codewordCapacity(l), l.shortCp ? "short" : "normal");
    }
    std::printf("\n### Burst durations, HF-2750 (generated)\n\nSeconds for 1, 4 and 16 codewords, and the net rate at 16.\n\n");
    std::printf("| Level | 1 cw (s) | 4 cw (s) | 16 cw (s) | net bps at 16 |\n|---|---|---|---|---|\n");
    for (std::size_t i = 0; i < levels().size(); ++i) {
        const Level& l = levels()[i];
        std::printf("| %d | %.4f | %.4f | %.4f | %.0f |\n", l.number, Modulator::duration(l, 1), Modulator::duration(l, 4), Modulator::duration(l, 16),
                    Modulator::netRate(l, 16));
    }

    std::printf("\n### Floor levels (generated)\n\n");
    std::printf("| Level | Cells | Repeat | Bits a codeword sent (n x repeat) | Preamble Np | Window | One codeword a burst | Header cells (min) | Header region symbols | Capacity (bytes) | 1 cw (s) | Short burst cells | Short burst symbols | Short burst (s) |\n");
    std::printf("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    for (std::size_t i = 0; i < floorLevels().size(); ++i) {
        const FloorLevel& l = floorLevels()[i];
        const LdpcCode code(64);
        const int n = code.txBits(l.num, l.den);
        const int per = static_cast<int>(std::ceil(l.repeat * n));
        const int hc = l.single ? 0 : 124 * std::max(4, static_cast<int>(std::ceil(4.0 * l.repeat * l.den / (4.0 * l.num) / l.bps)));
        long hHave = 0, h1 = 0;
        const int hs = symbolsFor(hc, 0, hHave);
        const int region = hs + symbolsFor((per + l.bps - 1) / l.bps, hs, h1);
        const int sc = 316 * std::max(4, static_cast<int>(std::ceil(8.0 * l.repeat * l.den / (4.0 * l.num) / l.bps)));
        long sh = 0;
        const int ss = symbolsFor(sc, 0, sh);
        std::printf("| F%d | %s | %g | %d | %d | %d | %s | %d (%ld in %d symbols) | %d | %d | %.3f | %d | %d | %.3f |\n", l.number, l.bps == 1 ? "BPSK" : "QPSK", l.repeat, per,
                    l.preamble, l.window, l.single ? "yes" : "no", hc, hHave, hs, region, floorCodewordCapacity(l), FloorModulator::duration(l, 1), sc, ss,
                    FloorModulator::shortDuration(l));
    }
    std::printf("\n### Floor preamble signs (generated)\n\n| Level | Np | Data burst signs | Short burst signs |\n|---|---|---|---|\n");
    for (std::size_t i = 0; i < floorLevels().size(); ++i) {
        const FloorLevel& l = floorLevels()[i];
        std::printf("| F%d | %d | `%s` | `%s` |\n", l.number, l.preamble, signString(floorSigns(l.number, l.preamble, false)).c_str(),
                    signString(floorSigns(l.number, l.preamble, true)).c_str());
    }
    std::printf("\n### The floor symbol (generated)\n\nq for carriers 0..53 (the cell is e^{j(pi/4 + q pi/2)}):\n\n```\n");
    const std::vector<int> q = floorQ();
    for (std::size_t i = 0; i < q.size(); ++i) std::printf("%d%s", q[i], i + 1 == q.size() ? "\n" : (i % 27 == 26 ? "\n" : " "));
    std::printf("```\n");

    std::printf("\n### Ladders (generated)\n\nIndex, kind and level, threshold (dB in 2.5 kHz), slots a codeword.\n\n");
    const char* names[] = {"hf2750", "hf2300", "hf500", "hf-robust", "fm-voice", "fm-data", "sdr-25 / sdr-50 / sdr-100"};
    const Profile* ps[] = {&hf2750(), &hf2300(), &hf500(), &hfRobust(), &fmVoice(), &fmData(), &sdr25()};
    for (int k = 0; k < 7; ++k) {
        const std::vector<sxlink::Rung>& lad = sxlink::ladder(*ps[k]);
        std::printf("* `%s`: ", names[k]);
        for (std::size_t i = 0; i < lad.size(); ++i)
            std::printf("%s%zu %s%d %g dB x%d", i ? "; " : "", i, lad[i].floor ? "F" : "L", lad[i].level, lad[i].thresholdDb, lad[i].slots);
        std::printf("\n");
    }
    std::printf("\n### txBits (generated)\n\n| Rate | z = 64 | z = 256 |\n|---|---|---|\n");
    const int rates[][2] = {{8, 9}, {7, 8}, {5, 6}, {3, 4}, {2, 3}, {1, 2}, {1, 3}, {1, 4}};
    for (int i = 0; i < 8; ++i)
        std::printf("| %d/%d | %d | %d |\n", rates[i][0], rates[i][1], LdpcCode(64).txBits(rates[i][0], rates[i][1]), LdpcCode(256).txBits(rates[i][0], rates[i][1]));
}

void matrices() {
    const int zs[] = {64, 256};
    for (int k = 0; k < 2; ++k) {
        BaseMatrix m;
        baseMatrix(zs[k], m);
        std::printf("\n### Base matrix, z = %d (generated)\n\nOne line a row r (0..49): `column:shift` for every entry that is not -1.\n\n```\n", zs[k]);
        for (int r = 0; r < kRows; ++r) {
            std::printf("%2d:", r);
            for (int c = 0; c < kCols; ++c)
                if (m.at(r, c) >= 0) std::printf(" %d:%d", c, m.at(r, c));
            std::printf("\n");
        }
        std::printf("```\n");
    }
}

// ---- vectors -------------------------------------------------------------------------------------
void vectors() {
    const char* nine = "123456789";
    const std::uint8_t* n9 = reinterpret_cast<const std::uint8_t*>(nine);
    std::printf("### CRCs\n\n* CRC-16 of ASCII `123456789`: 0x%04X\n* CRC-32 of ASCII `123456789`: 0x%08X\n\n", crc16(n9, 9), crc32(n9, 9));

    std::printf("### Station hashes\n\n| Callsign | stationHash |\n|---|---|\n");
    const char* calls[] = {"N0CALL", "n0call", "W1AW", "PY2XYZ", "DL1ABC", "VK2RG", "N0CALL-7", "A"};
    for (int i = 0; i < 8; ++i) std::printf("| `%s` | 0x%03X |\n", calls[i], stationHash(calls[i]));

    std::printf("\n### Sequences\n\nThe first 64 bits of bitSequence(seed), as hex (first bit = top bit of the first digit).\n\n| Seed | Use | First 64 bits |\n|---|---|---|\n");
    const struct {
        std::uint32_t seed;
        const char* use;
    } seeds[] = {{0x5C4A86u, "OFDM data scrambling"},       {0x5C4A86u ^ 0xA5A5u, "OFDM filler"},     {0x5EAD86u, "OFDM header scrambling"},
                 {0x5A0C86u, "OFDM short burst scrambling"}, {0x5F1C4Au, "floor data scrambling"},  {0x5F1C4Au ^ 0xA5A5u, "floor filler"},
                 {0x5F1EADu, "floor header scrambling"},      {0x5F150Cu, "floor short scrambling"}};
    for (int i = 0; i < 8; ++i) std::printf("| 0x%06X | %s | %s |\n", seeds[i].seed, seeds[i].use, hexBits(bitSequence(seeds[i].seed, 64)).c_str());
    std::printf("\nPilot values pilotValue(s, c), c = 0..15, for s = 0..3 (+ is +1):\n\n```\n");
    for (int s = 0; s < 4; ++s) {
        std::printf("s=%d ", s);
        for (int c = 0; c < 16; ++c) std::printf("%c", pilotValue(s, c) > 0 ? '+' : '-');
        std::printf("\n");
    }
    std::printf("```\n\ninterleaveStep(L): ");
    const std::size_t Ls[] = {236, 1000, 1024, 2048, 4096, 11232, 16384};
    for (int i = 0; i < 7; ++i) std::printf("%s%zu -> %zu", i ? ", " : "", Ls[i], interleaveStep(Ls[i]));
    std::printf("\n\n");

    Header h;
    h.version = 0;
    h.level = 7;
    h.codewords = 3;
    h.flags = sxlink::kData | sxlink::kMore;
    h.source = stationHash("N0CALL");
    h.destination = stationHash("W1AW");
    const std::vector<std::uint8_t> hb = headerBits(h);
    const std::vector<std::uint8_t> hc = convEncode(hb);
    std::vector<std::uint8_t> hcells;
    const std::vector<std::uint8_t> hscr = bitSequence(0x5EAD86u, 1024);
    for (std::size_t i = 0; i < 2 * 124; ++i) hcells.push_back(static_cast<std::uint8_t>(hc[i % hc.size()] ^ hscr[i]));
    std::printf("### A header\n\nversion 0, level 7, codewords 3, flags 0x%X (data, kMore), source 0x%03X (N0CALL), destination 0x%03X (W1AW).\n\n", h.flags, h.source,
                h.destination);
    std::printf("* 56 bits (40 + CRC-16): `%s`\n* coded, 124 bits: `%s`\n* the first 248 header cells' bits (coded XOR scrambling, 0 = +1): `%s`\n\n", hexBits(hb).c_str(),
                hexBits(hc).c_str(), hexBits(hcells).c_str());

    std::vector<std::uint8_t> sd;
    for (int i = 0; i < 12; ++i) sd.push_back(static_cast<std::uint8_t>(0x11 * (i + 1)));
    std::vector<std::uint8_t> sb;
    for (int i = 0; i < 12; ++i)
        for (int k = 7; k >= 0; --k) sb.push_back(static_cast<std::uint8_t>((sd[static_cast<std::size_t>(i)] >> k) & 1));
    const std::uint16_t sc = crc16(&sd[0], 12);
    for (int k = 15; k >= 0; --k) sb.push_back(static_cast<std::uint8_t>((sc >> k) & 1));
    const std::vector<std::uint8_t> scod = convEncode(sb);
    const std::vector<std::uint8_t> sscr = bitSequence(0x5A0C86u, 256);
    std::vector<std::uint8_t> scells;
    for (int i = 0; i < 256; ++i) scells.push_back(static_cast<std::uint8_t>(scod[static_cast<std::size_t>(i) % scod.size()] ^ sscr[static_cast<std::size_t>(i)]));
    std::printf("### An OFDM short burst's payload\n\n12 bytes `%s`; CRC-16 0x%04X.\n\n* 112 bits: `%s`\n* coded, 236 bits: `%s`\n* the first 256 data cells' bits (coded, repeated, XOR 0x5A0C86's sequence): `%s`\n\n",
                hexBytes(sd).c_str(), sc, hexBits(sb).c_str(), hexBits(scod).c_str(), hexBits(scells).c_str());

    Codeword cw;
    cw.sequence = 5;
    for (int i = 0; i < 100; ++i) cw.data.push_back(static_cast<std::uint8_t>(i));
    std::vector<std::uint8_t> info;
    packCodeword(cw, 1024, info);
    const std::vector<std::uint8_t> ib = bitsToBytes(info);
    std::vector<std::uint8_t> mother;
    LdpcCode(64).encode(&info[0], mother);
    std::printf("### A codeword (z = 64)\n\nsequence 5, data the %zu bytes 00 01 02 ... 63 (hex).\n\n* the 128 information bytes: first 16 `%s`, last 4 (CRC-32) `%s`\n", cw.data.size(),
                hexBytes(std::vector<std::uint8_t>(ib.begin(), ib.begin() + 16)).c_str(), hexBytes(std::vector<std::uint8_t>(ib.end() - 4, ib.end())).c_str());
    std::printf("* the mother codeword in transmit order (4096 bits): first 128 bits `%s`; bits 896..1023 (the start of the core parity) `%s`; SHA-256 of its 512 bytes (first bit = top bit) `%s`\n",
                hexBits(mother, 128).c_str(), hexBits(std::vector<std::uint8_t>(mother.begin() + 896, mother.begin() + 1024)).c_str(), sha(bitsToBytes(mother)).c_str());
    packCodeword(cw, 4096, info);
    LdpcCode(256).encode(&info[0], mother);
    const std::vector<std::uint8_t> ib2 = bitsToBytes(info);
    std::printf("* the same data at z = 256 (512 information bytes; 16384 mother bits): CRC-32 bytes `%s`, SHA-256 of the mother codeword `%s`\n\n",
                hexBytes(std::vector<std::uint8_t>(ib2.end() - 4, ib2.end())).c_str(), sha(bitsToBytes(mother)).c_str());

    std::uint64_t bm = 0;
    bm |= 1ull << 63;  // slot expect + 1
    bm |= 1ull << 60;  // slot expect + 4
    const std::vector<std::uint8_t> ack = sxlink::encodeAck(300, bm, 12.3, 2.47);
    std::printf("### An ACK\n\nnext expected slot 300, slots 302 and 305 received beyond it, SNR 12.3 dB, hold 2.47 s: `%s`\n\n", hexBytes(ack).c_str());

    sxlink::Control c;
    c.type = sxlink::kAccept;
    c.session = 0x2A;
    c.callsign = "PY2XYZ";
    c.snrDb = -3.5;
    std::vector<std::uint8_t> cm = sxlink::encodeControl(c);
    std::printf("### A control message and its tag\n\nACCEPT, session 0x2A, callsign PY2XYZ, SNR -3.5 dB: `%s`\n\n", hexBytes(cm).c_str());
    const unsigned src = stationHash("PY2XYZ"), dst = stationHash("N0CALL");
    const long long minute = 29000000;
    sxlink::signControl(cm, "secret", src, dst, minute);
    std::vector<std::uint8_t> tin(cm.begin(), cm.begin() + 9);
    tin.push_back(static_cast<std::uint8_t>(src >> 8));
    tin.push_back(static_cast<std::uint8_t>(src));
    tin.push_back(static_cast<std::uint8_t>(dst >> 8));
    tin.push_back(static_cast<std::uint8_t>(dst));
    for (int i = 3; i >= 0; --i) tin.push_back(static_cast<std::uint8_t>(static_cast<std::uint32_t>(minute) >> (8 * i)));
    std::printf("Signed with key ASCII `secret`, source 0x%03X (PY2XYZ), destination 0x%03X (N0CALL), UTC minute %lld:\n\n* HMAC input (17 bytes): `%s`\n* HMAC-SHA-256: `%s`\n* the message as sent: `%s`\n\n",
                src, dst, minute, hexBytes(tin).c_str(), hexBytes(sxlink::hmacSha256("secret", &tin[0], tin.size())).c_str(), hexBytes(cm).c_str());
    sxlink::Control call;
    call.type = sxlink::kCall;
    call.session = 7;
    call.callsign = "N0CALL";
    std::printf("CALL, session 7, callsign N0CALL, unsigned: `%s`\n\n", hexBytes(sxlink::encodeControl(call)).c_str());

    // whole bursts
    std::printf("### Whole bursts\n\nSHA-256 of the samples as float32 little-endian (real audio; IQ: re, im interleaved), peak amplitude 0.5, and the first samples. Floating point differs by platform and FFT: compare samples within about 1e-5, the hash only against this implementation.\n\n");
    std::printf("| Burst | Samples | First 6 samples | SHA-256 |\n|---|---|---|---|\n");
    auto row = [](const char* what, const std::vector<float>& x) {
        std::string first;
        char t[32];
        for (int i = 0; i < 6 && i < static_cast<int>(x.size()); ++i) std::snprintf(t, sizeof t, "%s%.6f", i ? " " : "", x[static_cast<std::size_t>(i)]), first += t;
        std::printf("| %s | %zu | %s | `%s` |\n", what, x.size(), first.c_str(), sha(floatBytes(x)).c_str());
    };
    std::string err;
    {
        Header bh;
        bh.level = 4;
        bh.flags = sxlink::kData;
        bh.source = stationHash("N0CALL");
        bh.destination = stationHash("W1AW");
        std::vector<Codeword> cws(2);
        cws[0] = cw;
        cws[1].sequence = 6;
        cws[1].data.assign(100, 0xA5);
        Audio a;
        Modulator(hf2750()).burst(bh, cws, a, err);
        row("hf2750 level 4, 2 codewords (the codeword above, then sequence 6 with 100 x 0xA5)", a);
        cws[1].offset = 2048;
        Modulator(hf2750()).burst(bh, cws, a, err);
        row("the same, the second codeword from offset 2048", a);
        bh.level = 12;
        Modulator(hf2750()).burst(bh, std::vector<Codeword>(1, cw), a, err);
        row("hf2750 level 12 (short prefix), 1 codeword (the codeword above)", a);
        Header ah;
        ah.flags = sxlink::kAck;
        ah.source = stationHash("W1AW");
        ah.destination = stationHash("N0CALL");
        Modulator(hf2750()).shortBurst(ah, ack, a, err);
        row("hf2750 short burst, the ACK above, source W1AW, destination N0CALL", a);
        Modulator(hf500()).shortBurst(ah, ack, a, err);
        row("hf500 short burst, the same", a);
        Modulator(fmData()).burst(bh, std::vector<Codeword>(1, cw), a, err);
        row("fm-data level 12, 1 codeword", a);
        IQ iq;
        Modulator(sdr25()).burstIQ(bh, std::vector<Codeword>(1, cw), iq, err);
        std::vector<float> f;
        for (std::size_t i = 0; i < iq.size(); ++i) f.push_back(iq[i].real()), f.push_back(iq[i].imag());
        row("sdr-25 level 12, 1 codeword, IQ (burstIQ)", f);
        Header fh = bh;
        fh.level = 4;
        Codeword small = cw;
        FloorModulator().burst(fh, std::vector<Codeword>(1, small), a, err);
        row("floor F4, 1 codeword (the codeword above)", a);
        fh.level = 2;
        FloorModulator().burst(fh, std::vector<Codeword>(1, small), a, err);
        row("floor F2, 1 codeword (header fields inside)", a);
        ah.level = 3;
        FloorModulator().shortBurst(ah, ack, a, err);
        row("floor F3 short burst, the ACK above", a);
    }
}

}  // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "all";
    if (what == "tables" || what == "all") tables();
    if (what == "matrices" || what == "all") matrices();
    if (what == "vectors" || what == "all") vectors();
    if (what != "tables" && what != "matrices" && what != "vectors" && what != "all") {
        std::fprintf(stderr, "usage: speedx-vectors [tables | matrices | vectors | all]\n");
        return 2;
    }
    return 0;
}

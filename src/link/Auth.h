// ============================================================================
//  SpeedX - an open, free HF/VHF data protocol and modem, in C++11.
//  SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------
//  File:   src/link/Auth.h
//  Layer:  Link (SpeedX's link layer)
//
//  What this file does
//  -------------------
//  Signed (not encrypted) session control, for stations that share a key:
//    - sha256(), hmacSha256(): FIPS 180-4 and RFC 2104, our own code
//      (checked against the RFC 4231 vectors in tests/test_link.cpp);
//    - signControl() / controlSigned(): a control message's last three
//      bytes (9-11) carry the first three bytes of
//        HMAC-SHA-256(key, bytes 0-8 | source hash | destination hash |
//                     UTC minute)
//      (hashes 2 bytes each, big-endian; the minute 4 bytes, big-endian, of
//      seconds since 1970 / 60).  A message is accepted when the tag matches
//      for a minute within 2 of the receiver's.  So only a station with the
//      key opens, resets or closes a session, the tag binds the message to
//      both stations, and a recorded one replays for 5 minutes at most.
//      24 bits: one guess in 16.7 million passes.  The contents stay in
//      clear, as amateur rules require.
// ============================================================================
#ifndef SPEEDX_LINK_AUTH_H
#define SPEEDX_LINK_AUTH_H

#include <cstdint>
#include <string>
#include <vector>

namespace sxlink {

std::vector<std::uint8_t> sha256(const std::uint8_t* data, std::size_t n);
std::vector<std::uint8_t> hmacSha256(const std::string& key, const std::uint8_t* data, std::size_t n);

// d: a 12-byte control message (encodeControl); its bytes 9-11 are set.
void signControl(std::vector<std::uint8_t>& d, const std::string& key, unsigned source, unsigned destination, long long utcMinute);
bool controlSigned(const std::vector<std::uint8_t>& d, const std::string& key, unsigned source, unsigned destination, long long utcMinute);

}  // namespace sxlink

#endif

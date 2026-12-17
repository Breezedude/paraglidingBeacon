#pragma once
// ===========================================================================
//  FLARM legacy air protocol, transmit side
// ---------------------------------------------------------------------------
//  Two frame formats are in use. The older one (V6) is still required by
//  receivers that predate the 2024 update; the newer one (V7) carries the same
//  information with finer quantisation.
//
//  This layer is pure: it turns a position into the bytes that go on the air
//  and knows nothing about any radio. That keeps it testable on a host.
//
//  Frame construction:
//    24 byte payload  ->  CRC-16 appended  ->  Manchester encoded  ->  52 bytes
// ===========================================================================

#include <cstddef>
#include <cstdint>

#include "report.h"

namespace proto::flarm {

enum class Format : uint8_t { V6, V7 };

// The format for a frame when both are sent in turn. Two frames a second, one
// in each slot, always of different formats, so that both are on the air every
// second. Which slot gets which is pseudo-random per second: receivers listen
// to one slot in a pattern of their own, alternating by second, or only every
// fourth second, and any regular pattern on this side met one of them in step,
// so that it only ever heard one format. Seen with a ground station that
// alternates its slot by second.
inline Format alternateFormat(uint32_t utcSeconds, bool secondSlot) {
  uint32_t h = utcSeconds * 2654435761u;     // Knuth's multiplicative hash
  h ^= h >> 16;
  return ((h ^ (secondSlot ? 1u : 0u)) & 1u) ? Format::V7 : Format::V6;
}


enum class Aircraft : uint8_t {
  Unknown = 0, Glider, TowPlane, Helicopter, Parachute, DropPlane,
  HangGlider, Paraglider, Powered, Jet, Ufo, Balloon, Zeppelin, Uav,
  Reserved, Static
};

inline constexpr std::size_t kPayloadBytes = 24;
inline constexpr std::size_t kFrameBytes   = 2 * (kPayloadBytes + 2);

// Everything the encoder needs. Units are SI unless stated otherwise.
struct State {
  double   latitude    = 0.0;   // degrees
  double   longitude   = 0.0;   // degrees
  float    altitude    = 0.0f;  // metres above the WGS84 ellipsoid, not sea level
  float    groundSpeed = 0.0f;  // m/s
  float    climbRate   = 0.0f;  // m/s, positive up
  float    track       = 0.0f;  // degrees true
  uint32_t utcSeconds  = 0;     // unix time, must be exact: it keys the cipher
  uint32_t address     = 0;     // 24 bit device address
  bool     airborne    = false; // decided by the caller: a glider soaring into
                                // wind has no ground speed and still flies
  Aircraft aircraft    = Aircraft::Paraglider;
};

// Builds the plaintext 24 byte payload. Exposed for testing.
void buildPayload(const State& s, Format fmt, uint8_t out[kPayloadBytes]);

// Builds the complete on-air frame: payload, CRC, Manchester encoding.
void buildFrame(const State& s, Format fmt, uint8_t out[kFrameBytes]);


// ---------------------------------------------------------------------------
//  Receive side
// ---------------------------------------------------------------------------
//  Decoding needs the receiver's own position and clock. Positions are sent
//  with their most significant bits removed, so they are only meaningful
//  relative to a nearby reference, and the timestamp keys the cipher.
//
//  The checksum covers the encrypted frame and says nothing about whether it
//  was decrypted with the right key, so every result is checked against what
//  the plaintext has to contain. That matters most for V7, whose key changes
//  little from one time block to the next: a frame decrypted with the
//  neighbouring key often still has the right latitude and altitude, next to
//  a longitude and a speed that are nonsense.
struct Reference {
  double   latitude   = 0.0;
  double   longitude  = 0.0;
  uint32_t utcSeconds = 0;
};

// Sender and receiver clocks may disagree by this much.
inline constexpr int kClockToleranceS = 2;

// Positions further away than this are taken for a failed decryption.
inline constexpr double kMaxRangeM = 100000.0;

// Validates and decodes a received frame. Returns false for a corrupted
// symbol, a bad checksum, an unknown frame format, or a frame that does not
// decrypt to anything sound within the clock tolerance.
bool decodeFrame(const uint8_t in[kFrameBytes], const Reference& ref,
                 Traffic& out);

}  // namespace proto::flarm

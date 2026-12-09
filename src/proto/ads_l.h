#pragma once
// ===========================================================================
//  ADS-L (SRD-860) air protocol, per EASA ED Decision 2022/024/R
// ---------------------------------------------------------------------------
//  Transmit side and receive side. Frame construction mirrors the reference
//  implementation (ADS-L Tx/Rx demo, pjalocha):
//    Version 1 byte, 20 byte body, 24 bit Mode-S CRC  -> 24 bytes.
//  The body is XXTEA scrambled with the fixed "Key0" variant (6 rounds);
//  deciphering the air protocol expects the receiver to own (or derive) keys,
//  but Key0 is the unscrambled baseline that all receivers must handle, and
//  key bits "3" carry the body in plaintext.
//
//  This layer is pure: it turns a position into the bytes that go on the air
//  and knows nothing about any radio. That keeps it testable on a host.
// ===========================================================================

#include <cstddef>
#include <cstdint>

namespace proto::ads_l {

inline constexpr std::size_t kPayloadBytes = 20;
inline constexpr std::size_t kCrcBytes     = 3;
inline constexpr std::size_t kFrameBytes   = 1 + kPayloadBytes + kCrcBytes;

// The O-band low data rate channel wraps the same frame differently (spec
// D.1.2): a fixed header in front, a CRC-8 behind.
inline constexpr std::size_t kLdrHeaderBytes = 6;
inline constexpr std::size_t kLdrPacketBytes = kLdrHeaderBytes + kFrameBytes + 1;

// Aircraft categories, spec G.1.3.
enum class Aircraft : uint8_t {
  None = 0, LightFixedWing, SmallToHeavyFixedWing, Rotorcraft, Glider,
  LighterThanAir, Ultralight, HangGliderParaglider, Parachutist, Evtol,
  Gyrocopter, UasOpen, UasSpecific, UasCertified
};

// Everything the encoder needs. Units are SI unless stated otherwise.
struct State {
  double   latitude    = 0.0;   // degrees
  double   longitude   = 0.0;   // degrees
  float    altitude    = 0.0f;  // metres above the WGS84 ellipsoid
  float    groundSpeed = 0.0f;  // m/s
  float    climbRate   = 0.0f;  // m/s, positive up
  float    track       = 0.0f;  // degrees true
  uint8_t  timestamp   = 0;     // quarter seconds into the current hour, 0..59
  uint8_t  flightState = 1;     // 1 = on ground, 2 = airborne (spec G.1.2)
  uint8_t  aircraft    = uint8_t(Aircraft::None);  // spec G.1.3
  uint8_t  emergency   = 1;     // 1 = no emergency (spec G.1.4)
  uint8_t  addressTable = 7;    // OGN table
  uint32_t address      = 0;    // 24 bit device address within the table
  uint8_t  horizontalAccuracy = 0;   // spec G.1.14, see horizontalAccuracyCode()
};

// Horizontal accuracy category (spec G.1.14) for a 95 % bound in metres. A
// receiver that reports no such bound gives HDOP instead, and the spec derives
// the bound from it as 2 * HDOP * 6 m. Uncertified devices have to report it:
// G.1.17 forbids leaving all quality fields at zero.
uint8_t horizontalAccuracyCode(float hfomM);
inline float hfomFromHdop(float hdop) { return 2.0f * hdop * 6.0f; }

// What decodeFrame recovers from a position packet.
struct Decoded {
  uint8_t  version      = 0;
  uint8_t  addressTable = 0;
  uint32_t address      = 0;
  bool     relay        = false;
  uint8_t  timestamp    = 0;    // quarter seconds, 0..59
  uint8_t  flightState  = 0;
  uint8_t  aircraft     = 0;
  uint8_t  emergency    = 0;
  double   latitude     = 0.0;  // degrees
  double   longitude    = 0.0;  // degrees
  float    altitude     = 0.0f; // metres HAE
  float    groundSpeed  = 0.0f; // m/s
  float    climbRate    = 0.0f; // m/s
  float    track        = 0.0f; // degrees true
  // Fields the sender marked as unavailable (spec G.1.7 to G.1.10).
  bool     altitudeValid = true;
  bool     speedValid    = true;
  bool     climbValid    = true;
};

// Builds the complete 24 byte frame: Version, scrambled body, CRC.
void buildFrame(const State& s, uint8_t out[kFrameBytes]);

// Builds the plaintext 20 byte body before scrambling. Exposed for testing.
void buildBody(const State& s, uint8_t out[kPayloadBytes]);

// The data link packet of the O-band LDR channel for a finished frame: the
// fixed header 00 00 00 00 18 71, the frame unchanged, and a CRC-8 over the
// frame. The header is what the channel's older receivers expect in front of
// every packet; read against the format it comes from, it is four address
// bytes, the length of the frame, and the value the CRC-8 starts from.
void buildLdrPacket(const uint8_t frame[kFrameBytes], uint8_t out[kLdrPacketBytes]);

// The CRC-8 of the LDR channel: polynomial 0x07, starting value 0x71.
uint8_t ldrCrc8(const uint8_t* data, std::size_t bytes);

// The three CRC bytes to append to `bytes` payload bytes (MSB first).
uint32_t crcAppend(const uint8_t* data, std::size_t bytes);

// CRC run over the whole frame including the CRC bytes; 0 marks a valid frame.
uint32_t checkPI(const uint8_t* frame, std::size_t bytes);

// Repairs a single corrupted bit using the CRC residual syndrome.
// Returns 0 (already correct), 1 (one bit repaired), -1 (not repairable).
int correctFrame(uint8_t* frame, std::size_t bytes);

// Validates, descrambles and parses a 24 byte frame. Handles the Key0 and the
// plaintext variant; frames with derived-key scrambling are rejected, as are
// protocol versions above Issue 2 and positions marked as no fix.
bool decodeFrame(const uint8_t in[kFrameBytes], Decoded& out);

}  // namespace proto::ads_l
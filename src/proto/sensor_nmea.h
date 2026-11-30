#pragma once
// ===========================================================================
//  NMEA output of the vario sensors, for flight software
// ---------------------------------------------------------------------------
//  $LK8EX1  pressure, altitude, climb rate, temperature, battery. Defined by
//           LK8000 and read by XCTrack, XCSoar and others as an external
//           pressure sensor. Fields:
//             pressure    Pa, 999999 if not available
//             altitude    m at QNH 1013.25, 99999 if not available; ignored
//                         by readers when a pressure is given
//             vario       cm/s, 9999 if not available
//             temperature degrees C, 99 if not available
//             battery     1000 + percent
//
//  $PCPROBE attitude and acceleration, from LK8000's C-Probe. XCTrack lists it
//           among the sentences it accepts; what it does with it is not
//           documented. Fields after "T", as hexadecimal 16 bit two's
//           complement:
//             q0..q3      attitude quaternion x 1000
//             ax, ay, az  acceleration in 0.001 g
//             temp        0.1 degrees C
//             rh          relative humidity, left empty
//             batt        battery percent
//             delta_press, abs_press   left empty: the pressure goes in $LK8EX1
// ===========================================================================

#include <cstddef>
#include <cstdint>

namespace proto::nmea {

struct Barometric {
  bool  pressureValid = false;
  float pressurePa    = 0.0f;
  float altitudeM     = 0.0f;
  bool  climbValid    = false;
  float climbMs       = 0.0f;
  bool  temperatureValid = false;
  float temperatureC  = 0.0f;
  int   batteryPercent = -1;     // -1 if not known
};

std::size_t buildLk8ex1(char* out, std::size_t cap, const Barometric& b);

struct Attitude {
  float q[4];                    // body to world, w x y z
  float accelG[3];               // in sensor axes
  float temperatureC;
  int   batteryPercent;          // -1 if not known
};

std::size_t buildPcprobe(char* out, std::size_t cap, const Attitude& a);

}  // namespace proto::nmea

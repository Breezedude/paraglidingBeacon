#pragma once
// ===========================================================================
//  Arithmetic behind the pressure, motion and magnetic sensors
// ---------------------------------------------------------------------------
//  Kept apart from the drivers so it can be tested on the host: the SPA06-003
//  calibration, pressure to altitude, and the magnetic heading.
// ===========================================================================

#include <stdint.h>

namespace sensors {

// ---- SPA06-003 barometer ----------------------------------------------------
// Calibration coefficients, read once from registers 0x10..0x24. The layout is
// the SPL06's with two more terms, c31 and c40.
struct Spa06Coefficients {
  int32_t c0, c1, c00, c10, c01, c11, c20, c21, c30, c31, c40;
};

Spa06Coefficients spa06Parse(const uint8_t raw[21]);

// Scale factor for an oversampling setting (0 = once, ... 7 = 128 times).
float spa06Scale(uint8_t oversampling);

// 24 bit two's complement as read from the result registers.
int32_t signExtend24(uint32_t raw);

float spa06TemperatureC(const Spa06Coefficients &c, int32_t tempRaw, float tempScale);
float spa06PressurePa(const Spa06Coefficients &c, int32_t presRaw, float presScale,
                      int32_t tempRaw, float tempScale);

// ---- altitude -----------------------------------------------------------------
// Pressure altitude in the standard atmosphere, the same QNH of 1013.25 hPa
// that navigation software assumes when it is given a pressure.
float pressureAltitudeM(float pressurePa);

// ---- heading --------------------------------------------------------------------
// The magnetic heading, in degrees clockwise from magnetic north, of the
// sensor's x axis, from the field and the direction of "up", both in sensor
// axes. NaN when either is too short or the field points straight up or down.
float magneticHeadingDeg(const float up[3], const float field[3]);

// The attitude quaternion (body to world, w x y z) with its rotation about the
// vertical replaced, so that the world's y axis points to magnetic north. The
// tilt is kept as it was.
void alignToNorth(const float q[4], float headingDeg, float out[4]);

}  // namespace sensors

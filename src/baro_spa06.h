#pragma once
// ===========================================================================
//  SPA06-003 barometer (MeshTracker X1)
// ---------------------------------------------------------------------------
//  Runs on its own in continuous mode: pressure 32 times a second with eight
//  fold oversampling, temperature four times a second, which is all the
//  compensation needs. 32 Hz is the rate the fusion's barometer weights are
//  given for (FUSION_BARO_RATE_REF).
//
//  The register layout follows the SPL06 with two more coefficients; the
//  arithmetic is in sensor_math.cpp, where it is tested.
// ===========================================================================

#include <stdint.h>

#include "sensor_math.h"

class Spa06 {
public:
  static constexpr uint8_t kAddress = 0x77;
  static constexpr float   kRateHz  = 32.0f;

  // false: not found, or it did not come ready.
  bool begin();
  bool ok() const { return ok_; }

  // Reads a new pressure sample if one is waiting. Returns true with the
  // values filled in when there was one.
  bool poll(float &pressurePa, float &temperatureC);

  // Stops measuring. The sensor keeps its supply; the board switches that.
  void sleep();

private:
  bool ok_ = false;
  sensors::Spa06Coefficients coef_{};
  int32_t tempRaw_  = 0;
  bool    haveTemp_ = false;
};

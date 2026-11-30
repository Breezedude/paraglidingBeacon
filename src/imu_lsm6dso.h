#pragma once
// ===========================================================================
//  LSM6DSO accelerometer and gyroscope (planned for a later MeshTracker X1)
// ---------------------------------------------------------------------------
//  Not on any board yet: written to the data sheet and untested. If nothing
//  answers at its address, begin() returns false and the vario runs on the
//  barometer alone.
//
//  104 samples a second, +-8 g and +-2000 deg/s: a paraglider in a spiral sees
//  3 to 4 g and 150 deg/s, and the fusion's limits are set for that.
// ===========================================================================

#include <stdint.h>

class Lsm6dso {
public:
  static constexpr float kRateHz = 104.0f;

  bool begin();
  bool ok() const { return ok_; }

  // Reads a new sample if one is waiting: gyro in rad/s, acceleration in m/s^2,
  // both in sensor axes.
  bool poll(float gyro[3], float accel[3]);

  void sleep();

private:
  uint8_t address_ = 0;
  bool    ok_ = false;
};

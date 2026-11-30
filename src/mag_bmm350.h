#pragma once
// ===========================================================================
//  BMM350 magnetometer (planned for a later MeshTracker X1)
// ---------------------------------------------------------------------------
//  Driven through Bosch's SensorAPI (lib/bmm350, BSD-3-Clause), which carries
//  the chip's compensation. Not on any board yet and untested; without it the
//  attitude simply has no north, and nothing else changes.
//
//  25 samples a second with eight fold averaging, the lowest noise setting:
//  the heading only needs to follow the turns of a glider.
// ===========================================================================

#include <stdint.h>

class Bmm350 {
public:
  static constexpr uint8_t  kAddress  = 0x14;
  static constexpr uint32_t kPeriodMs = 40;

  bool begin();
  bool ok() const { return ok_; }

  // Reads a sample once per period: field in microtesla, sensor axes.
  bool poll(float field[3]);

  void sleep();

private:
  bool     ok_ = false;
  uint32_t lastMs_ = 0;
};

#pragma once
// ===========================================================================
//  Vario tones on the buzzer
// ---------------------------------------------------------------------------
//  The tone map and its rules come from UltraBeep (vario_tones.h): beeps that
//  get higher and faster with the climb, a continuous low tone below the sink
//  alarm, an optional tick in weak lift, and the climb rate damped by the
//  integration time first. The pitches are moved up from UltraBeep's: its
//  sink tones start at 62 Hz, which this small piezo does not reproduce.
//
//  tick() is called on every loop pass and never waits. A blocking melody in
//  between simply delays the next period.
// ===========================================================================

#include <stdint.h>

#include "vario_tones.h"

class VarioSound {
public:
  void begin();

  // climbMs: the current climb rate. airborne: whether the sink alarm and the
  // weak-lift tick may sound; on the ground only lift is heard, and only
  // during the trial below.
  void tick(float climbMs, bool climbValid, bool airborne, uint8_t volume);

  // A short stretch with sound on the ground, after the mode was switched on,
  // so the pilot hears that it works by lifting the device.
  void startTrial();

  void stop();

private:
  enum class Kind : uint8_t { Lift, Sink, Weak };

  vario::vario_tones_t tones_{};
  vario::vario_tone_t  cur_{};
  Kind     kind_ = Kind::Lift;
  bool     inPeriod_ = false;
  bool     toneOn_ = false;
  uint32_t periodStart_ = 0;
  float    damped_ = 0.0f;
  uint32_t dampedMs_ = 0;
  bool     dampedValid_ = false;
  uint32_t trialUntil_ = 0;
};

extern VarioSound varioSound;

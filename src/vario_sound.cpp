#include "vario_sound.h"

#include <Arduino.h>
#include <math.h>

#include "buzzer.h"

VarioSound varioSound;

namespace {

// A running beep or sink tone continues this far past its threshold, against
// flicker on and off at the boundary (UltraBeep's HYSTERESIS_M_S).
constexpr float kHysteresisMs = 0.05f;

constexpr uint32_t kTrialMs = 60000;

// UltraBeep's stock curve with the pitches moved into what the piezo can
// play: the climb rates, periods and duty cycles are unchanged.
const vario::vario_tone_point_t kPoints[VARIO_TONE_POINTS] = {
    {-500, 250, 450, 50},  {-350, 300, 450, 100}, {-50, 400, 450, 100},  {5, 880, 875, 50},
    {80, 1000, 770, 26},   {120, 1250, 500, 27},  {300, 1600, 370, 30},  {800, 2000, 230, 45},
};

}  // namespace

void VarioSound::begin() {
  vario::vario_tones_defaults(&tones_);
  for (int i = 0; i < VARIO_TONE_POINTS; ++i) tones_.point[i] = kPoints[i];
  stop();
}

void VarioSound::startTrial() { trialUntil_ = millis() + kTrialMs; }

void VarioSound::stop() {
  if (toneOn_) toneOff();
  toneOn_ = false;
  inPeriod_ = false;
  dampedValid_ = false;
}

void VarioSound::tick(float climbMs, bool climbValid, bool airborne, uint8_t volume) {
  const uint32_t now = millis();
  const bool trial = trialUntil_ && int32_t(trialUntil_ - now) > 0;
  if (!trial) trialUntil_ = 0;

  if (!climbValid || volume == 0 || (!airborne && !trial)) {
    stop();
    return;
  }

  // Integration time: the tones follow a damped climb rate.
  const float dt = dampedValid_ ? float(now - dampedMs_) / 1000.0f : 0.0f;
  dampedMs_ = now;
  if (!dampedValid_ || dt > 1.0f) {
    damped_ = climbMs;
    dampedValid_ = true;
  } else {
    const float tau = vario::vario_integration_tau_s(tones_.integration_pct);
    damped_ += dt / (tau + dt) * (climbMs - damped_);
  }
  const float climb = damped_;

  // On the ground the sink tone would sound every time the device is put
  // down, so only lift is played there.
  tones_.sink_alarm = airborne;

  // The running period goes on unless lift should be heard at once.
  if (inPeriod_ && now - periodStart_ < cur_.period_ms &&
      !vario::vario_tone_cut_short(&tones_, climb, kind_ == Kind::Lift, cur_.on_ms,
                                   now - periodStart_)) {
    const bool on = now - periodStart_ < cur_.on_ms;
    if (toneOn_ && !on) {
      toneOff();
      toneOn_ = false;
    }
    if (toneOn_ && tones_.sweep && kind_ != Kind::Weak) {
      // The pitch follows the climb rate while the beep sounds. Restarting the
      // PWM costs a few microseconds, so only for a change that can be heard.
      const vario::vario_tone_t live = vario::vario_tone(&tones_, climb);
      if (live.sound && abs(int(live.freq_hz) - int(cur_.freq_hz)) >= 8) {
        cur_.freq_hz = live.freq_hz;
        toneOn(cur_.freq_hz, volume);
      }
    }
    return;
  }

  // Start of the next period, or silence.
  const float lift = tones_.lift_start_cms / 100.0f;
  const float sink = tones_.sink_start_cms / 100.0f;
  float c = climb;
  if (inPeriod_ && kind_ == Kind::Lift && c < lift && c >= lift - kHysteresisMs) {
    c = lift;
  } else if (inPeriod_ && kind_ == Kind::Sink && tones_.sink_alarm && c > sink &&
             c <= sink + kHysteresisMs) {
    c = sink;
  }
  vario::vario_tone_t next = vario::vario_tone(&tones_, c);
  Kind kind = c >= lift ? Kind::Lift : Kind::Sink;
  if (!next.sound && airborne) {
    next = vario::vario_tone_weak(&tones_, c);   // the tick between sink and lift
    kind = Kind::Weak;
  }
  if (!next.sound) {
    if (toneOn_) toneOff();
    toneOn_ = false;
    inPeriod_ = false;
    return;
  }

  cur_ = next;
  kind_ = kind;
  periodStart_ = now;
  inPeriod_ = true;
  toneOn(cur_.freq_hz, volume);   // a continuous tone simply carries on
  toneOn_ = true;
}

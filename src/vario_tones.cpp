// ===========================================================================
//  Ported from UltraBeep (github.com/Breezedude/UltraBeep, firmware/src/app/vario.c,
//  revision 662e96f), by the same author. This file is under the Mozilla
//  Public License 2.0, http://mozilla.org/MPL/2.0/, as its original is; the
//  rest of the project is not affected by that, see LICENSE.txt.
//
//  Changes from the original: C++ namespace, without the TONES text command.
//  Keep the two in step: a fix found in flight belongs in both.
// ===========================================================================
#include "vario_tones.h"

#include <string.h>

namespace vario {

/* ---- tone map ---- */

void vario_tones_defaults(vario_tones_t *t)
{
  /* Stock "custom" preset of the original configuration. */
  static const vario_tone_point_t stock[VARIO_TONE_POINTS] = {
    {-500, 62, 450, 50}, {-350, 75, 450, 100}, {-50, 100, 450, 100}, {5, 440, 875, 50},
    {80, 513, 770, 26},  {120, 675, 500, 27},  {300, 845, 370, 30},  {800, 1000, 230, 45},
  };
  memcpy(t->point, stock, sizeof(stock));
  t->lift_start_cms = 10;
  t->sink_start_cms = -250;
  t->sink_alarm = true;
  t->sweep = true;
  t->lifty = true;
  t->integration_pct = 25; /* the stock default presets use 25 or 50 % */
}

static float lerp(float a, float b, float x)
{
  return a + (b - a) * x;
}

/* The curve at vz [cm/s]: linear between the points, flat beyond them. */
static void interpolate(const vario_tones_t *t, float vz, float *freq, float *period, float *duty)
{
  const vario_tone_point_t *p = t->point;
  if (vz <= p[0].vz_cms) {
    *freq = p[0].freq_hz;
    *period = p[0].period_ms;
    *duty = p[0].duty;
  } else if (vz >= p[VARIO_TONE_POINTS - 1].vz_cms) {
    *freq = p[VARIO_TONE_POINTS - 1].freq_hz;
    *period = p[VARIO_TONE_POINTS - 1].period_ms;
    *duty = p[VARIO_TONE_POINTS - 1].duty;
  } else {
    int i = 0;
    while (i < VARIO_TONE_POINTS - 2 && vz > p[i + 1].vz_cms) {
      i++;
    }
    float span = (float)(p[i + 1].vz_cms - p[i].vz_cms);
    float x = span > 0.0f ? (vz - p[i].vz_cms) / span : 0.0f;
    *freq = lerp(p[i].freq_hz, p[i + 1].freq_hz, x);
    *period = lerp(p[i].period_ms, p[i + 1].period_ms, x);
    *duty = lerp(p[i].duty, p[i + 1].duty, x);
  }
}

vario_tone_t vario_tone(const vario_tones_t *t, float climb_ms)
{
  vario_tone_t out = {false, 0, 0, 0};
  float vz = climb_ms * 100.0f;
  bool lift = vz >= (float)t->lift_start_cms;
  bool sink = t->sink_alarm && vz <= (float)t->sink_start_cms;
  if (!lift && !sink) {
    return out;
  }

  float freq, period, duty;
  interpolate(t, vz, &freq, &period, &duty);
  if (period < 20.0f) {
    period = 20.0f;
  }
  out.sound = freq >= 10.0f;
  out.freq_hz = (uint16_t)(freq + 0.5f);
  out.period_ms = (uint16_t)(period + 0.5f);
  out.on_ms = duty >= 99.5f ? out.period_ms : (uint16_t)(period * duty / 100.0f + 0.5f);
  return out;
}

vario_tone_t vario_tone_weak(const vario_tones_t *t, float climb_ms)
{
  vario_tone_t out = {false, 0, 0, 0};
  float vz = climb_ms * 100.0f;
  if (!t->lifty || vz >= (float)t->lift_start_cms || vz < (float)(t->lift_start_cms - VARIO_WEAK_BAND_CMS)) {
    return out;
  }
  float freq, period, duty;
  interpolate(t, vz, &freq, &period, &duty);
  out.sound = freq >= 10.0f;
  out.freq_hz = (uint16_t)(freq + 0.5f);
  out.period_ms = VARIO_WEAK_PERIOD_MS;
  out.on_ms = VARIO_WEAK_ON_MS;
  return out;
}

float vario_integration_tau_s(uint8_t pct)
{
  static const float tau[5] = {0.1f, 0.5f, 1.2f, 2.6f, 5.5f}; /* at 0, 25, 50, 75, 100 % */
  if (pct >= 100U) {
    return tau[4];
  }
  unsigned i = pct / 25U;
  return lerp(tau[i], tau[i + 1], (float)(pct % 25U) / 25.0f);
}

bool vario_tone_cut_short(const vario_tones_t *t, float climb_ms, bool lift_running, uint16_t on_ms,
                          uint32_t elapsed_ms)
{
  if (climb_ms * 100.0f < (float)t->lift_start_cms) {
    return false;
  }
  vario_tone_t next = vario_tone(t, climb_ms);
  if (!next.sound) {
    return false;
  }
  if (!lift_running) {
    return true;
  }
  return elapsed_ms >= on_ms && elapsed_ms >= next.period_ms;
}

}  // namespace vario

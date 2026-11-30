// Host tests for the vario: the barometer + IMU fusion, the barometer-only
// filter and the tone map. Ported with the code from UltraBeep's logic tests
// (tests/logic_tests.c), so the same cases guard both copies.

#include <unity.h>

#include <math.h>

#include "vario_fusion.h"
#include "vario_tones.h"

using namespace vario;

namespace {

constexpr float kPi = 3.14159265f;

uint32_t rng_state = 12345U;

// Approximately normal noise with standard deviation 1 (sum of 12 uniforms).
float noise() {
  float s = 0.0f;
  for (int i = 0; i < 12; i++) {
    rng_state = rng_state * 1664525U + 1013904223U;
    s += float(rng_state >> 8) / 16777216.0f;
  }
  return s - 6.0f;
}

float settle_peak;          // largest climb rate error between 2 s and 12 s (start-up)
int   baro_every = 3;       // IMU samples per barometer sample (3: 33 Hz)
float baro_noise = 0.05f;   // barometric altitude noise per sample [m]

// Device lying tilted (up = (3, 4, 8) in sensor axes), accelerometer 2.6 % too
// high, gyro bias 0.6 deg/s. climb_from: start of a 2 m/s^2 vertical
// acceleration lasting 1 s (< 0 = none); puff_at: centre of a 0.5 m pressure
// puff (< 0 = none).
void run_fusion(fusion_t *f, float seconds, float climb_from, float puff_at, float *peak_v,
                float *t_1ms, float *v_mean_end) {
  settle_peak = 0.0f;
  const float ux = 0.31800f, uy = 0.42400f, uz = 0.84800f;
  const float dt = 0.01f;
  float h = 500.0f, v = 0.0f;
  float sum = 0.0f;
  int n = 0;
  *peak_v = 0.0f;
  *t_1ms = -1.0f;
  for (int i = 0; i < int(seconds * 100.0f); i++) {
    float t = i * dt;
    float a = (climb_from >= 0.0f && t >= climb_from && t < climb_from + 1.0f) ? 2.0f : 0.0f;
    v += a * dt;
    h += v * dt;
    float sf = 1.026f * (9.80665f + a);
    float acc[3] = {ux * sf + 0.02f * noise(), uy * sf + 0.02f * noise(), uz * sf + 0.02f * noise()};
    float gyr[3] = {0.0105f + 0.002f * noise(), 0.002f * noise(), 0.002f * noise()};
    fusion_imu(f, gyr, acc, dt);
    if (i % baro_every == 0) {
      float bump = 0.0f;
      if (puff_at >= 0.0f) {
        float x = (t - puff_at) / 0.4f;
        bump = 0.5f * expf(-x * x);
      }
      fusion_baro(f, h + bump + baro_noise * noise());
    }
    float err = fabsf(f->v - v);
    if (t > 2.0f && t < 12.0f && err > settle_peak) settle_peak = err;
    if (t > 12.0f && err > *peak_v) *peak_v = err;
    if (*t_1ms < 0.0f && climb_from >= 0.0f && t >= climb_from && f->v >= 1.0f) *t_1ms = t;
    if (t > seconds - 5.0f) {
      sum += f->v;
      n++;
    }
  }
  *v_mean_end = sum / float(n);
}

// Lying still at 500 m; from t = 20 s the barometer reads `squeeze` m more for
// `len` s, or for good if len < 0. hold: the button hold starts with it.
float squeeze_peak(float squeeze, float len, bool hold) {
  static fusion_t f;
  fusion_init(&f);
  const float ux = 0.31800f, uy = 0.42400f, uz = 0.84800f, dt = 0.01f;
  float peak = 0.0f;
  for (int i = 0; i < 4000; i++) {
    float t = i * dt;
    float sf = 1.026f * 9.80665f;
    float acc[3] = {ux * sf + 0.02f * noise(), uy * sf + 0.02f * noise(), uz * sf + 0.02f * noise()};
    float gyr[3] = {0.0105f + 0.002f * noise(), 0.002f * noise(), 0.002f * noise()};
    fusion_imu(&f, gyr, acc, dt);
    if (hold && i == 2000) fusion_hold_baro(&f, FUSION_HOLD_S);
    if (i % 3 == 0) {
      bool on = t >= 20.0f && (len < 0.0f || t < 20.0f + len);
      fusion_baro(&f, 500.0f + (on ? squeeze : 0.0f) + 0.05f * noise());
    }
    if (t >= 20.0f && fabsf(f.v) > peak) peak = fabsf(f.v);
  }
  return peak;
}

void maneuver_imu(fusion_t *f, float load_g, float rate, float nx, float ny, float nz, float dt) {
  float acc[3] = {0.0f, sqrtf(load_g * load_g - 1.0f) * 9.80665f, 9.80665f};
  float n = sqrtf(nx * nx + ny * ny + nz * nz);
  float gyr[3] = {rate * nx / n, rate * ny / n, rate * nz / n};
  fusion_imu(f, gyr, acc, dt);
}

void check_tone(const vario_tones_t *t, float climb, bool sound, int freq, int period, int on) {
  vario_tone_t r = vario_tone(t, climb);
  TEST_ASSERT_EQUAL(sound, r.sound);
  if (sound) {
    TEST_ASSERT_EQUAL(freq, r.freq_hz);
    TEST_ASSERT_EQUAL(period, r.period_ms);
    TEST_ASSERT_EQUAL(on, r.on_ms);
  }
}

}  // namespace

// ---- barometer only ----------------------------------------------------------

void test_baro_filter() {
  const float dt = 1.0f / 32.0f;
  vario_filter_t f;
  vario_filter_init(&f, VARIO_FILTER_Q, VARIO_FILTER_R);
  float h = 1000.0f, sum2 = 0.0f, t_truth = -1.0f, t_filter = -1.0f, peak = 0.0f, v_sum = 0.0f;
  int n2 = 0, v_n = 0;
  for (int i = 0; i < 32 * 20; i++) {
    float t = i * dt;
    float climb = t < 10.0f ? 0.0f : (t < 11.0f ? 2.0f * (t - 10.0f) : 2.0f);
    h += climb * dt;
    vario_filter_update(&f, h + 0.05f * noise(), dt);
    if (t > 5.0f && t < 10.0f) { sum2 += f.v * f.v; n2++; }
    if (t_truth < 0.0f && climb >= 1.0f) t_truth = t;
    if (t_filter < 0.0f && t >= 10.0f && f.v >= 1.0f) t_filter = t;
    if (f.v > peak) peak = f.v;
    if (t > 15.0f) { v_sum += f.v; v_n++; }
  }
  TEST_ASSERT_TRUE_MESSAGE(sum2 / n2 < 0.06f * 0.06f, "noise at rest");
  TEST_ASSERT_TRUE_MESSAGE(t_filter > 0.0f && t_filter - t_truth < 0.6f, "lag");
  TEST_ASSERT_TRUE_MESSAGE(peak < 2.3f, "overshoot");
  const float mean = v_sum / v_n;
  TEST_ASSERT_TRUE_MESSAGE(mean > 1.95f && mean < 2.05f, "steady state");
}

// ---- barometer and IMU ---------------------------------------------------------

void test_fusion_rest_and_climb() {
  float free_pulse = squeeze_peak(-10.0f, 0.6f, false);
  float held_pulse = squeeze_peak(-10.0f, 0.6f, true);
  TEST_ASSERT_TRUE_MESSAGE(free_pulse > 1.0f && held_pulse < 0.3f, "squeezed case and hold");
  TEST_ASSERT_TRUE_MESSAGE(squeeze_peak(5.0f, -1.0f, true) < 0.3f, "pressure offset during a hold");

  fusion_t f;
  float peak, t1, vend;

  // Lying still, one pressure puff: the climb rate stays quiet.
  fusion_init(&f);
  run_fusion(&f, 30.0f, -1.0f, 20.0f, &peak, &t1, &vend);
  TEST_ASSERT_TRUE_MESSAGE(f.at_rest, "rest not detected");
  TEST_ASSERT_TRUE_MESSAGE(peak < 0.09f, "puff on the table");
  TEST_ASSERT_TRUE_MESSAGE(settle_peak < 0.12f, "start-up on the table");
  TEST_ASSERT_TRUE_MESSAGE(fabsf(f.g_ref - 1.026f * 9.80665f) < 0.05f, "g_ref");

  // A gyro bias of 3 deg/s still allows rest and is learned.
  fusion_init(&f);
  for (int i = 0; i < 1000; i++) {
    float acc[3] = {0.02f * noise(), 0.02f * noise(), 10.07f + 0.02f * noise()};
    float gyr[3] = {0.0524f + 0.002f * noise(), 0.002f * noise(), 0.002f * noise()};
    fusion_imu(&f, gyr, acc, 0.01f);
  }
  TEST_ASSERT_TRUE_MESSAGE(f.at_rest && fabsf(f.gyro_bias[0] - 0.0524f) < 0.005f, "gyro bias");

  // A steady turn is no rest, although nothing fluctuates.
  fusion_init(&f);
  for (int i = 0; i < 1000; i++) {
    float load = 9.80665f / 0.9397f;
    float acc[3] = {0.02f * noise(), 0.02f * noise(), load + 0.02f * noise()};
    float gyr[3] = {0.0f, 0.0f, 0.314f};
    fusion_imu(&f, gyr, acc, 0.01f);
  }
  TEST_ASSERT_FALSE_MESSAGE(f.at_rest, "steady turn taken as rest");

  // Climb: 0 -> 2 m/s within 1 s, shows almost at once and holds.
  fusion_init(&f);
  run_fusion(&f, 25.0f, 10.0f, -1.0f, &peak, &t1, &vend);
  TEST_ASSERT_TRUE_MESSAGE(t1 > 0.0f && t1 - 10.5f < 0.1f, "climb shows at once");
  TEST_ASSERT_TRUE_MESSAGE(peak < 0.3f, "climb error");
  TEST_ASSERT_TRUE_MESSAGE(fabsf(vend - 2.0f) < 0.1f, "climb steady");
}

void test_fusion_maneuvers() {
  static fusion_t f;
  const float dt = 0.01f;

  // A spiral: 20 s at rest, 40 s at 3 g at 100 deg/s with a sink of 10 m/s and
  // a +-8 m pressure modulation at the rotation period, then level flight.
  fusion_init(&f);
  fusion_set_baro_rate(&f, 100.0f);
  float err2 = 0.0f, quiet2 = 0.0f, window_50 = 0.0f, bias_19 = 0.0f, bias_79 = 0.0f;
  int n_err = 0, n_quiet = 0, mode_25 = -1, mode_59 = -1, mode_75 = -1;
  for (int i = 0; i < 8000; i++) {
    float t = i * dt;
    bool in = t >= 20.0f && t < 60.0f;
    maneuver_imu(&f, in ? 3.0f : 1.0f, in ? 1.745f : 0.0f, 0.0f, 0.0f, 1.0f, dt);
    float h = t < 20.0f ? 1500.0f
              : in      ? 1500.0f - 10.0f * (t - 20.0f) + 8.0f * sinf(2.0f * kPi * (t - 20.0f) / 3.6f)
                        : 1100.0f;
    fusion_baro(&f, h);
    if (t >= 30.0f && t < 58.0f) { float e = f.vz + 10.0f; err2 += e * e; n_err++; }
    if (t >= 70.0f) { quiet2 += f.vz * f.vz; n_quiet++; }
    if (i == 1900) bias_19 = f.b;
    else if (i == 2500) mode_25 = f.mode;
    else if (i == 5000) window_50 = f.window;
    else if (i == 5900) mode_59 = f.mode;
    else if (i == 7500) mode_75 = f.mode;
    else if (i == 7900) bias_79 = f.b;
  }
  TEST_ASSERT_EQUAL(FUSION_MODE_SPIRAL, mode_25);
  TEST_ASSERT_EQUAL(FUSION_MODE_SPIRAL, mode_59);
  TEST_ASSERT_EQUAL(FUSION_MODE_NORMAL, mode_75);
  TEST_ASSERT_TRUE_MESSAGE(fabsf(window_50 - 3.6f) < 0.2f, "window one rotation");
  TEST_ASSERT_TRUE_MESSAGE(sqrtf(err2 / n_err) < 0.7f, "spiral climb error");
  TEST_ASSERT_TRUE_MESSAGE(sqrtf(quiet2 / n_quiet) < 0.3f, "after the spiral");
  TEST_ASSERT_TRUE_MESSAGE(fabsf(bias_79 - bias_19) < 0.1f, "bias untouched by the spiral");

  // Handling: fast rotations about changing axes. No spiral mode, quiet climb.
  fusion_init(&f);
  fusion_set_baro_rate(&f, 100.0f);
  static const float axes[6][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 1, 0}, {0, 1, 1}, {1, 0, 1}};
  float during2 = 0.0f, after2 = 0.0f;
  int n_during = 0, n_after = 0, mode_13 = -1;
  bool spiral_seen = false;
  for (int i = 0; i < 3000; i++) {
    float t = i * dt;
    if (t >= 10.0f && t < 16.0f) {
      int k = int(t * 5.0f);
      const float *ax = axes[k % 6];
      float sgn = k % 2 ? 1.0f : -1.0f;
      float g = 9.80665f * (1.0f + 0.8f * sinf(2.0f * kPi * t * 1.7f));
      float acc[3] = {0.3f * g, 0.2f * g, g};
      float n = sqrtf(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
      float gyr[3] = {sgn * 5.236f * ax[0] / n, sgn * 5.236f * ax[1] / n, sgn * 5.236f * ax[2] / n};
      fusion_imu(&f, gyr, acc, dt);
    } else {
      maneuver_imu(&f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, dt);
    }
    fusion_baro(&f, 1500.0f);
    if (t >= 11.0f && t < 16.0f) { during2 += f.vz * f.vz; n_during++; }
    else if (t >= 22.0f) { after2 += f.vz * f.vz; n_after++; }
    if (f.mode == FUSION_MODE_SPIRAL) spiral_seen = true;
    if (i == 1300) mode_13 = f.mode;
  }
  TEST_ASSERT_EQUAL(FUSION_MODE_HANDLING, mode_13);
  TEST_ASSERT_FALSE(spiral_seen);
  TEST_ASSERT_TRUE_MESSAGE(sqrtf(during2 / n_during) < 0.5f, "handled");
  TEST_ASSERT_TRUE_MESSAGE(sqrtf(after2 / n_after) < 0.2f, "after handling");
}

// ---- tones ---------------------------------------------------------------------

void test_tones() {
  vario_tones_t t;
  vario_tones_defaults(&t);
  check_tone(&t, 0.8f, true, 513, 770, 200);    // a point of the map
  check_tone(&t, 1.0f, true, 594, 635, 168);    // half way between 0.8 and 1.2
  check_tone(&t, 0.10f, true, 445, 868, 420);   // lift threshold
  check_tone(&t, 0.05f, false, 0, 0, 0);        // below the threshold
  check_tone(&t, -1.0f, false, 0, 0, 0);        // normal sink: silent
  check_tone(&t, -3.0f, true, 79, 450, 450);    // sink alarm, continuous
  check_tone(&t, 10.0f, true, 1000, 230, 104);  // above the map

  vario_tone_t w = vario_tone_weak(&t, 0.0f);
  TEST_ASSERT_TRUE(w.sound && w.period_ms == 1000 && w.on_ms == 40);
  TEST_ASSERT_FALSE(vario_tone_weak(&t, 0.10f).sound);

  TEST_ASSERT_TRUE(fabsf(vario_integration_tau_s(25) - 0.5f) < 1e-4f);
  TEST_ASSERT_TRUE(vario_tone_cut_short(&t, 0.5f, false, 40, 300));
  TEST_ASSERT_FALSE(vario_tone_cut_short(&t, 2.0f, true, 420, 300));
  TEST_ASSERT_TRUE(vario_tone_cut_short(&t, 2.0f, true, 420, 600));
}

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_baro_filter);
  RUN_TEST(test_fusion_rest_and_climb);
  RUN_TEST(test_fusion_maneuvers);
  RUN_TEST(test_tones);
  return UNITY_END();
}

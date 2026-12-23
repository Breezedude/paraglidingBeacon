#include "vario_sensors.h"

#include <Arduino.h>
#include <math.h>

#include "sensor_math.h"

VarioSensors varioSensors;

namespace {

// The first samples after start are the sensor settling; as in UltraBeep, two
// seconds of them count for nothing.
constexpr float kSettleS = 2.0f;

// Motion thresholds. Lying on a table the fused climb stays within a few
// centimetres a second, the baro-only one within about five, the gyro within
// a degree a second and the acceleration within a few hundredths of g.
constexpr float kMotionClimbMs   = 0.3f;
constexpr float kMotionGyroRad   = 0.1f;     // about 6 deg/s
constexpr float kMotionAccelMs2  = 0.5f;

constexpr float kG = 9.80665f;

// How often each sensor is asked whether it has a sample. The loop passes
// every millisecond, and asking that often would keep the bus busy for
// nothing: a few times per sample period is enough not to lose one.
constexpr uint32_t kImuCheckUs  = 3000;   // samples every 9.6 ms
constexpr uint32_t kBaroCheckUs = 5000;   // samples every 31 ms

}  // namespace

bool VarioSensors::begin() {
  baro_.begin();
  imu_.begin();
  mag_.begin();

  vario::fusion_init(&fusion_);
  vario::fusion_set_baro_rate(&fusion_, Spa06::kRateHz);
  vario::vario_filter_init(&filter_, VARIO_FILTER_Q, VARIO_FILTER_R);
  baroSamples_ = 0;
  lastBaroUs_ = lastImuUs_ = 0;
  haveField_ = false;
  return hasBaro() || hasImu() || hasMag();
}

void VarioSensors::poll() {
  const uint32_t nowUs = micros();
  static uint32_t imuCheckUs = 0, baroCheckUs = 0;
  const bool askImu = nowUs - imuCheckUs >= kImuCheckUs;
  const bool askBaro = nowUs - baroCheckUs >= kBaroCheckUs;
  if (askImu) imuCheckUs = nowUs;
  if (askBaro) baroCheckUs = nowUs;

  // IMU first: the fusion predicts with it and corrects with the barometer.
  float gyro[3], accel[3];
  if (askImu && imu_.poll(gyro, accel)) {
    const uint32_t now = micros();
    float dt = lastImuUs_ ? float(now - lastImuUs_) * 1e-6f : 1.0f / Lsm6dso::kRateHz;
    lastImuUs_ = now;
    // A loop pass held up by a melody or a flash write must not appear as one
    // giant step.
    if (dt > 0.05f) dt = 1.0f / Lsm6dso::kRateHz;
    vario::fusion_imu(&fusion_, gyro, accel, dt);

    const float norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
    const float rate = sqrtf(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);
    if (rate > kMotionGyroRad || fabsf(norm - lastAccelNorm_) > kMotionAccelMs2) moved_ = true;
    lastAccelNorm_ = norm;
    for (int k = 0; k < 3; ++k) accel_[k] = accel[k];
  }

  float field[3];
  if (askBaro && mag_.poll(field)) {
    for (int k = 0; k < 3; ++k) field_[k] = field[k];
    haveField_ = true;
  }

  float p, t;
  if (askBaro && baro_.poll(p, t)) {
    const uint32_t now = micros();
    float dt = lastBaroUs_ ? float(now - lastBaroUs_) * 1e-6f : 1.0f / Spa06::kRateHz;
    lastBaroUs_ = now;
    // Measured rather than assumed: the chip's own clock runs a few percent
    // off in continuous mode.
    dt = dt < 0.005f ? 0.005f : (dt > 0.1f ? 0.1f : dt);

    pressure_    = p;
    temperature_ = t;
    altitude_    = sensors::pressureAltitudeM(p);
    ++baroSamples_;

    vario::vario_filter_update(&filter_, altitude_, dt);
    if (fused()) {
      vario::fusion_baro(&fusion_, altitude_);
      climb_ = fusion_.vz;
    } else {
      climb_ = filter_.v;
    }
    if (climbValid() && fabsf(climb_) > kMotionClimbMs) moved_ = true;
  }
}

bool VarioSensors::fused() const { return hasImu() && fusion_.attitude_ok; }

bool VarioSensors::climbValid() const {
  return hasBaro() && baroSamples_ >= uint32_t(kSettleS * Spa06::kRateHz);
}

bool VarioSensors::attitudeValid() const { return hasImu() && fusion_.attitude_ok; }

void VarioSensors::attitude(float q[4]) const {
  for (int k = 0; k < 4; ++k) q[k] = fusion_.q[k];
  if (!haveField_) return;

  // "Up" in sensor axes is the third row of the rotation body -> world.
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  const float up[3] = {2.0f * (x * z - w * y), 2.0f * (y * z + w * x), 1.0f - 2.0f * (x * x + y * y)};
  const float heading = sensors::magneticHeadingDeg(up, field_);
  if (!isnan(heading)) {
    float aligned[4];
    sensors::alignToNorth(q, heading, aligned);
    for (int k = 0; k < 4; ++k) q[k] = aligned[k];
  }
}

void VarioSensors::accelG(float a[3]) const {
  for (int k = 0; k < 3; ++k) a[k] = accel_[k] / kG;
}

void VarioSensors::holdBaro() {
  if (fused()) vario::fusion_hold_baro(&fusion_, FUSION_HOLD_S);
}

bool VarioSensors::motionSince() {
  const bool m = moved_;
  moved_ = false;
  return m;
}

void VarioSensors::sleep() {
  baro_.sleep();
  imu_.sleep();
  mag_.sleep();
}

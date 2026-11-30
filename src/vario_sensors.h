#pragma once
// ===========================================================================
//  Barometer, IMU and magnetometer, fused into climb rate and attitude
// ---------------------------------------------------------------------------
//  Whatever the board carries is found at start and used; nothing is assumed:
//
//    barometer + IMU   UltraBeep's fusion (vario_fusion.h): attitude, then a
//                      Kalman filter over altitude, climb and accelerometer
//                      bias. Fast and steady, and it copes with spirals.
//    barometer only    the two state filter from the same source. About half
//                      a second of lag, little noise.
//    neither           no climb rate here; the caller falls back to the GNSS
//                      climb, which is a few seconds late and coarse.
//    magnetometer      turns the attitude so that it knows north. Without one
//                      the attitude has an arbitrary heading.
//
//  The T1000-E has none of these. The MeshTracker X1 has the barometer; the
//  IMU and the magnetometer are planned for a later revision of it.
//
//  poll() runs from the main loop, which passes every millisecond: well above
//  the 104 Hz of the IMU and the 32 Hz of the barometer, and every sample is
//  flagged by the sensor itself, so none is read twice.
// ===========================================================================

#include <stdint.h>

#include "baro_spa06.h"
#include "imu_lsm6dso.h"
#include "mag_bmm350.h"
#include "vario_fusion.h"

class VarioSensors {
public:
  // Probes the bus, which has to be running. Returns true if anything was found.
  bool begin();
  void poll();
  void sleep();

  bool hasBaro() const { return baro_.ok(); }
  bool hasImu()  const { return imu_.ok(); }
  bool hasMag()  const { return mag_.ok(); }

  // Climb rate from the sensors here, once they have settled.
  bool  climbValid() const;
  float climbMs() const { return climb_; }
  bool  fused() const;

  float pressurePa() const   { return pressure_; }
  float temperatureC() const { return temperature_; }
  float pressureAltitudeM() const { return altitude_; }

  // Attitude (body to world, w x y z; north along world y once a magnetometer
  // has supplied it) and the last acceleration in g.
  bool attitudeValid() const;
  void attitude(float q[4]) const;
  void accelG(float a[3]) const;

  // A press on the button squeezes the case and jumps the pressure; the
  // fusion is told to discount the barometer for a moment.
  void holdBaro();

  // Movement seen since the previous call, for the motion timeout. Only
  // meaningful where motionOk(): with an IMU, rotation or a change of the
  // acceleration; with the barometer alone, a climb or sink that a device
  // lying still does not show.
  bool motionOk() const { return hasImu() || hasBaro(); }
  bool motionSince();

private:
  Spa06   baro_;
  Lsm6dso imu_;
  Bmm350  mag_;

  vario::fusion_t       fusion_{};
  vario::vario_filter_t filter_{};

  uint32_t baroSamples_ = 0;
  uint32_t lastBaroUs_  = 0;
  uint32_t lastImuUs_   = 0;
  float    pressure_    = 0.0f;
  float    temperature_ = 0.0f;
  float    altitude_    = 0.0f;
  float    climb_       = 0.0f;

  float accel_[3] = {0, 0, 9.81f};
  float field_[3] = {0, 0, 0};
  bool  haveField_ = false;

  bool  moved_ = false;
  float lastAccelNorm_ = 0.0f;
};

extern VarioSensors varioSensors;

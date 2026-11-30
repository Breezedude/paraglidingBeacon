#include "imu_lsm6dso.h"

#include <Arduino.h>

#include "i2c_bus.h"

namespace {

// The address depends on how SA0 is strapped.
constexpr uint8_t kAddresses[] = {0x6A, 0x6B};

constexpr uint8_t kRegWhoAmI = 0x0F;
constexpr uint8_t kRegCtrl1  = 0x10;     // accelerometer
constexpr uint8_t kRegCtrl2  = 0x11;     // gyroscope
constexpr uint8_t kRegCtrl3  = 0x12;
constexpr uint8_t kRegStatus = 0x1E;
constexpr uint8_t kRegOutGyro = 0x22;    // gyro x, y, z then accel x, y, z, little endian

constexpr uint8_t kWhoAmI = 0x6C;

constexpr uint8_t kAccel104Hz8g    = 0x4C;   // ODR 104 Hz, +-8 g
constexpr uint8_t kGyro104Hz2000   = 0x4C;   // ODR 104 Hz, +-2000 deg/s
constexpr uint8_t kBduAutoIncrement = 0x44;
constexpr uint8_t kSoftReset       = 0x01;

constexpr float kAccelLsb = 0.244e-3f * 9.80665f;          // m/s^2 per LSB at +-8 g
constexpr float kGyroLsb  = 70.0e-3f * 0.017453293f;       // rad/s per LSB at 2000 deg/s

int16_t le16(const uint8_t *b) { return int16_t(uint16_t(b[0]) | (uint16_t(b[1]) << 8)); }

}  // namespace

bool Lsm6dso::begin() {
  ok_ = false;
  for (uint8_t a : kAddresses) {
    uint8_t id = 0;
    if (i2c::readReg(a, kRegWhoAmI, id) && id == kWhoAmI) { address_ = a; break; }
  }
  if (!address_) return false;

  i2c::writeReg(address_, kRegCtrl3, kSoftReset);
  delay(20);
  if (!i2c::writeReg(address_, kRegCtrl3, kBduAutoIncrement) ||
      !i2c::writeReg(address_, kRegCtrl1, kAccel104Hz8g) ||
      !i2c::writeReg(address_, kRegCtrl2, kGyro104Hz2000)) {
    return false;
  }
  ok_ = true;
  return true;
}

bool Lsm6dso::poll(float gyro[3], float accel[3]) {
  if (!ok_) return false;
  uint8_t status = 0;
  // Both ready: the fusion takes them as one sample.
  if (!i2c::readReg(address_, kRegStatus, status) || (status & 0x03) != 0x03) return false;
  uint8_t b[12];
  if (!i2c::readRegs(address_, kRegOutGyro, b, sizeof(b))) return false;
  for (int k = 0; k < 3; ++k) {
    gyro[k]  = float(le16(b + 2 * k)) * kGyroLsb;
    accel[k] = float(le16(b + 6 + 2 * k)) * kAccelLsb;
  }
  return true;
}

void Lsm6dso::sleep() {
  if (ok_) {
    i2c::writeReg(address_, kRegCtrl1, 0x00);
    i2c::writeReg(address_, kRegCtrl2, 0x00);
  }
  ok_ = false;
}

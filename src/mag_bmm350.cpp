#include "mag_bmm350.h"

#include <Arduino.h>
#include <Wire.h>

#include "bmm350.h"

namespace {

bmm350_dev dev;
uint8_t    address = Bmm350::kAddress;

// The SensorAPI adds and strips the dummy bytes the chip sends before its
// data, so these move plain bytes.
BMM350_INTF_RET_TYPE busRead(uint8_t reg, uint8_t *data, uint32_t len, void *) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(address, uint8_t(len)) != len) return -1;
  for (uint32_t i = 0; i < len; ++i) data[i] = uint8_t(Wire.read());
  return 0;
}

BMM350_INTF_RET_TYPE busWrite(uint8_t reg, const uint8_t *data, uint32_t len, void *) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  for (uint32_t i = 0; i < len; ++i) Wire.write(data[i]);
  return Wire.endTransmission() == 0 ? 0 : -1;
}

void waitUs(uint32_t us, void *) { delayMicroseconds(us); }

}  // namespace

bool Bmm350::begin() {
  ok_ = false;
  Wire.beginTransmission(address);
  if (Wire.endTransmission() != 0) return false;

  dev = bmm350_dev{};
  dev.read     = busRead;
  dev.write    = busWrite;
  dev.delay_us = waitUs;
  dev.intf_ptr = &address;

  if (bmm350_init(&dev) != BMM350_OK) return false;
  if (bmm350_set_odr_performance(BMM350_DATA_RATE_25HZ, BMM350_AVERAGING_8, &dev) != BMM350_OK)
    return false;
  if (bmm350_enable_axes(BMM350_X_EN, BMM350_Y_EN, BMM350_Z_EN, &dev) != BMM350_OK) return false;
  if (bmm350_set_powermode(BMM350_NORMAL_MODE, &dev) != BMM350_OK) return false;
  ok_ = true;
  lastMs_ = millis();
  return true;
}

bool Bmm350::poll(float field[3]) {
  if (!ok_) return false;
  const uint32_t now = millis();
  if (now - lastMs_ < kPeriodMs) return false;
  lastMs_ = now;

  bmm350_mag_temp_data d{};
  if (bmm350_get_compensated_mag_xyz_temp_data(&d, &dev) != BMM350_OK) return false;
  field[0] = d.x;
  field[1] = d.y;
  field[2] = d.z;
  return true;
}

void Bmm350::sleep() {
  if (ok_) bmm350_set_powermode(BMM350_SUSPEND_MODE, &dev);
  ok_ = false;
}

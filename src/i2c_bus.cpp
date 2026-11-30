#include "i2c_bus.h"

#include <Wire.h>

namespace i2c {

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, uint8_t(len)) != len) return false;
  for (size_t i = 0; i < len; ++i) buf[i] = uint8_t(Wire.read());
  return true;
}

bool readReg(uint8_t addr, uint8_t reg, uint8_t &value) { return readRegs(addr, reg, &value, 1); }

bool present(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

}  // namespace i2c

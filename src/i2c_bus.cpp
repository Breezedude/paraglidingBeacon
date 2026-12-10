#include "i2c_bus.h"

#include <Arduino.h>
#include <Wire.h>
#include <nrf_gpio.h>

#include "board.h"

namespace i2c {

// The bus driver of the core waits for the end of a transfer without any
// limit. A line held low, by a part that hung in the middle of a byte or by
// a fault on the board, makes that wait endless: the device stands still
// until the watchdog resets it, and then does the same again at the next
// start. Both lines are high between transfers, so a line that is low before
// one begins is the sign, and the transfer is not started.
bool busFree() {
  const uint32_t sda = g_ADigitalPinMap[board().i2cSda];
  const uint32_t scl = g_ADigitalPinMap[board().i2cScl];
  for (int tries = 0; tries < 5; ++tries) {
    if (nrf_gpio_pin_read(sda) && nrf_gpio_pin_read(scl)) return true;
    delayMicroseconds(200);
  }
  return false;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  if (!busFree()) return false;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  if (!busFree()) return false;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, uint8_t(len)) != len) return false;
  for (size_t i = 0; i < len; ++i) buf[i] = uint8_t(Wire.read());
  return true;
}

bool readReg(uint8_t addr, uint8_t reg, uint8_t &value) { return readRegs(addr, reg, &value, 1); }

bool present(uint8_t addr) {
  if (!busFree()) return false;
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

}  // namespace i2c

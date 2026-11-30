#include "baro_spa06.h"

#include <Arduino.h>

#include "i2c_bus.h"

namespace {

constexpr uint8_t kRegPressure = 0x00;   // 3 bytes, then 3 of temperature
constexpr uint8_t kRegTemp     = 0x03;
constexpr uint8_t kRegPrsCfg   = 0x06;
constexpr uint8_t kRegTmpCfg   = 0x07;
constexpr uint8_t kRegMeasCfg  = 0x08;
constexpr uint8_t kRegCfg      = 0x09;
constexpr uint8_t kRegReset    = 0x0C;
constexpr uint8_t kRegId       = 0x0D;
constexpr uint8_t kRegCoef     = 0x10;   // 21 bytes

constexpr uint8_t kChipId      = 0x11;
constexpr uint8_t kSoftReset   = 0x09;

constexpr uint8_t kCoefReady   = 0x80;   // MEAS_CFG
constexpr uint8_t kSensorReady = 0x40;
constexpr uint8_t kTempReady   = 0x20;
constexpr uint8_t kPresReady   = 0x10;
constexpr uint8_t kContinuous  = 0x07;   // pressure and temperature in the background

// Rate in bits 7:4, oversampling in bits 3:0.
constexpr uint8_t kPresOversampling = 3;                 // 8 times
constexpr uint8_t kPresConfig = (5 << 4) | kPresOversampling;   // 32 Hz
constexpr uint8_t kTempOversampling = 0;                 // once
constexpr uint8_t kTempConfig = (2 << 4) | kTempOversampling;   // 4 Hz

uint32_t be24(const uint8_t *b) { return (uint32_t(b[0]) << 16) | (uint32_t(b[1]) << 8) | b[2]; }

}  // namespace

bool Spa06::begin() {
  ok_ = false;
  uint8_t id = 0;
  if (!i2c::readReg(kAddress, kRegId, id) || id != kChipId) return false;

  i2c::writeReg(kAddress, kRegReset, kSoftReset);
  delay(10);

  // The coefficients are copied from the chip's own memory after a reset,
  // which takes up to 40 ms.
  uint8_t meas = 0;
  const uint32_t start = millis();
  do {
    delay(5);
    if (!i2c::readReg(kAddress, kRegMeasCfg, meas)) return false;
  } while ((meas & (kCoefReady | kSensorReady)) != (kCoefReady | kSensorReady) &&
           millis() - start < 200);
  if ((meas & (kCoefReady | kSensorReady)) != (kCoefReady | kSensorReady)) return false;

  uint8_t raw[21];
  if (!i2c::readRegs(kAddress, kRegCoef, raw, sizeof(raw))) return false;
  coef_ = sensors::spa06Parse(raw);

  // Neither oversampling is above eight, so neither result needs the shift
  // bits; no FIFO, no interrupt.
  if (!i2c::writeReg(kAddress, kRegPrsCfg, kPresConfig) ||
      !i2c::writeReg(kAddress, kRegTmpCfg, kTempConfig) ||
      !i2c::writeReg(kAddress, kRegCfg, 0x00) ||
      !i2c::writeReg(kAddress, kRegMeasCfg, kContinuous)) {
    return false;
  }
  haveTemp_ = false;
  ok_ = true;
  return true;
}

bool Spa06::poll(float &pressurePa, float &temperatureC) {
  if (!ok_) return false;
  uint8_t meas = 0;
  if (!i2c::readReg(kAddress, kRegMeasCfg, meas)) return false;

  if (meas & kTempReady) {
    uint8_t b[3];
    if (i2c::readRegs(kAddress, kRegTemp, b, 3)) {
      tempRaw_  = sensors::signExtend24(be24(b));
      haveTemp_ = true;
    }
  }
  // The pressure is compensated with the temperature, so it waits for one.
  if (!(meas & kPresReady) || !haveTemp_) return false;

  uint8_t b[3];
  if (!i2c::readRegs(kAddress, kRegPressure, b, 3)) return false;
  const int32_t presRaw = sensors::signExtend24(be24(b));

  const float kP = sensors::spa06Scale(kPresOversampling);
  const float kT = sensors::spa06Scale(kTempOversampling);
  pressurePa   = sensors::spa06PressurePa(coef_, presRaw, kP, tempRaw_, kT);
  temperatureC = sensors::spa06TemperatureC(coef_, tempRaw_, kT);
  return true;
}

void Spa06::sleep() {
  if (ok_) i2c::writeReg(kAddress, kRegMeasCfg, 0x00);
  ok_ = false;
}

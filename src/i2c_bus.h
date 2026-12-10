#pragma once
// ===========================================================================
//  Register access on the sensor bus
// ---------------------------------------------------------------------------
//  The sensors share one I2C bus, started in setup() on the pins of the board
//  that was detected. Every access reports failure instead of waiting, so a
//  sensor that is missing or stops answering is noticed and left alone.
// ===========================================================================

#include <stddef.h>
#include <stdint.h>

namespace i2c {

// Whether both lines are high, as they are between transfers. Every access
// below checks it first, see i2c_bus.cpp for why.
bool busFree();

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value);
bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len);
bool readReg(uint8_t addr, uint8_t reg, uint8_t &value);

// Whether anything acknowledges this address.
bool present(uint8_t addr);

}  // namespace i2c

#include "haptic.h"

#include <Arduino.h>

#include "board.h"
#include "i2c_bus.h"

namespace haptic {
namespace {

constexpr uint8_t kAddress = 0x5A;

// DRV2605L registers, from its data sheet.
constexpr uint8_t kStatus    = 0x00;
constexpr uint8_t kMode      = 0x01;   // 0x00 internal trigger, 0x40 standby
constexpr uint8_t kRtpInput  = 0x02;
constexpr uint8_t kLibrary   = 0x03;   // 6: the library for LRAs
constexpr uint8_t kSequence  = 0x04;   // eight entries, 0 ends the sequence
constexpr uint8_t kGo        = 0x0C;
constexpr uint8_t kOverdrive = 0x0D;
constexpr uint8_t kSustainP  = 0x0E;
constexpr uint8_t kSustainN  = 0x0F;
constexpr uint8_t kBrake     = 0x10;
constexpr uint8_t kAudioMax  = 0x13;
constexpr uint8_t kFeedback  = 0x1A;   // bit 7: LRA rather than ERM

constexpr uint8_t kModeTrigger = 0x00;
constexpr uint8_t kModeStandby = 0x40;

uint8_t s_enable  = kNoPin;
bool    s_present = false;

// Waveforms of the driver's library: 1 strong click, 10 double click, 14
// strong buzz. Up to eight in a row.
struct Sequence { uint8_t ids[4]; };
constexpr Sequence kOn      = {{14, 0, 0, 0}};
constexpr Sequence kOff     = {{10, 10, 0, 0}};
constexpr Sequence kConfirm = {{1, 0, 0, 0}};

}  // namespace

bool begin(uint8_t enablePin) {
  s_enable = enablePin;
  s_present = false;
  if (enablePin == kNoPin) return false;
  pinMode(enablePin, OUTPUT);
  digitalWrite(enablePin, HIGH);
  delay(2);                                 // the data sheet asks for 250 us
  uint8_t status = 0;
  if (!i2c::readReg(kAddress, kStatus, status)) {
    digitalWrite(enablePin, LOW);
    return false;
  }
  bool ok = i2c::writeReg(kAddress, kMode, kModeTrigger) &&
            i2c::writeReg(kAddress, kRtpInput, 0) &&
            i2c::writeReg(kAddress, kOverdrive, 0) &&
            i2c::writeReg(kAddress, kSustainP, 0) &&
            i2c::writeReg(kAddress, kSustainN, 0) &&
            i2c::writeReg(kAddress, kBrake, 0) &&
            i2c::writeReg(kAddress, kAudioMax, 0x64);
  uint8_t feedback = 0;
  ok = ok && i2c::readReg(kAddress, kFeedback, feedback) &&
       i2c::writeReg(kAddress, kFeedback, uint8_t(feedback | 0x80)) &&
       i2c::writeReg(kAddress, kLibrary, 6) &&
       i2c::writeReg(kAddress, kMode, kModeStandby);
  s_present = ok;
  if (!ok) digitalWrite(enablePin, LOW);
  return ok;
}

bool present() { return s_present; }

void play(Effect e) {
  if (!s_present) return;
  const Sequence& s = e == Effect::On ? kOn : e == Effect::Off ? kOff : kConfirm;
  if (!i2c::writeReg(kAddress, kMode, kModeTrigger)) return;
  for (uint8_t i = 0; i < 4; ++i) {
    if (!i2c::writeReg(kAddress, uint8_t(kSequence + i), s.ids[i])) return;
    if (!s.ids[i]) break;
  }
  if (s.ids[3]) i2c::writeReg(kAddress, uint8_t(kSequence + 4), 0);
  i2c::writeReg(kAddress, kGo, 1);
}

void end() {
  if (s_present) i2c::writeReg(kAddress, kMode, kModeStandby);
  if (s_enable != kNoPin) digitalWrite(s_enable, LOW);
  s_present = false;
}

}  // namespace haptic

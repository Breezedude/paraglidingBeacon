#include "buzzer.h"

#include <Arduino.h>

#include "board.h"
#include "config.h"

namespace {
constexpr uint32_t kBuzzerToken = 0xB0BB1E00;
}

void buzzerInit() {
  HwPWM2.takeOwnership(kBuzzerToken);
  HwPWM2.addPin(PIN_BUZZER);
}

void toneOn(uint16_t frequency, uint8_t volume) {
  if (frequency == 0) { toneOff(); return; }
  HwPWM2.stop();
  HwPWM2.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_16);   // 16 MHz / 16 = 1 MHz
  uint32_t top = 1000000UL / frequency;
  if (top > 32767) top = 32767;
  HwPWM2.setMaxValue(uint16_t(top));
  HwPWM2.writePin(PIN_BUZZER, uint16_t((top * volume) / 200));
  HwPWM2.begin();
}

void toneOff() {
  HwPWM2.stop();
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
}

void beepAt(uint16_t frequency, uint16_t ms, uint8_t volume) {
  if (frequency == 0 || volume == 0) { delay(ms); return; }
  toneOn(frequency, volume);
  delay(ms);
  toneOff();
  delay(20);
}

void beep(uint16_t frequency, uint16_t ms) { beepAt(frequency, ms, cfg.buzzerVol); }

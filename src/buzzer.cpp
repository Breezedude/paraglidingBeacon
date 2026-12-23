#include "buzzer.h"

#include <Arduino.h>

#include "board.h"
#include "config.h"

namespace {
constexpr uint32_t kBuzzerToken = 0xB0BB1E00;

constexpr uint16_t kNoteGapMs = 20;

const Note *s_notes   = nullptr;     // the melody being played, if any
uint8_t     s_count   = 0;
uint8_t     s_index   = 0;
uint8_t     s_volume  = 0;
bool        s_inGap   = false;
uint32_t    s_sinceMs = 0;

void startNote() {
  const Note &n = s_notes[s_index];
  if (n.frequency) toneOn(n.frequency, s_volume);
  else             toneOff();
  s_inGap   = false;
  s_sinceMs = millis();
}
}  // namespace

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

void tunePlay(const Note *notes, uint8_t count, uint8_t volume) {
  if (!notes || !count || volume == 0) return;
  s_notes  = notes;
  s_count  = count;
  s_index  = 0;
  s_volume = volume;
  startNote();
}

bool tunePlaying() { return s_notes != nullptr; }

void tuneTick() {
  if (!s_notes) return;
  const uint32_t elapsed = millis() - s_sinceMs;
  if (!s_inGap) {
    if (elapsed < s_notes[s_index].ms) return;
    if (s_notes[s_index].frequency) {         // a pause is followed by no gap
      toneOff();
      s_inGap   = true;
      s_sinceMs = millis();
      return;
    }
  } else if (elapsed < kNoteGapMs) {
    return;
  }
  if (++s_index >= s_count) {
    s_notes = nullptr;
    return;
  }
  startNote();
}

void tuneStop() {
  if (!s_notes) return;
  s_notes = nullptr;
  toneOff();
}

void tuneWait() {
  while (s_notes) {
    tuneTick();
    delay(1);
  }
}

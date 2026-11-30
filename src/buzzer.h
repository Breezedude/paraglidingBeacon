#pragma once
// ===========================================================================
//  Buzzer
// ---------------------------------------------------------------------------
//  tone() offers no duty cycle control, so the PWM peripheral is driven
//  directly. The piezo sits on a fixed pin, so this is not a true volume
//  control, but the duty cycle does grade the level usefully. Fifty percent is
//  loudest; the perceived scale is far from linear because the element is
//  resonant.
//
//  beep() and beepAt() block for their length, which is fine for the short
//  signals and melodies. The vario tones run alongside everything else and use
//  toneOn()/toneOff() directly, see vario_sound.h.
// ===========================================================================

#include <stdint.h>

void buzzerInit();
void toneOn(uint16_t frequency, uint8_t volume);
void toneOff();
void beepAt(uint16_t frequency, uint16_t ms, uint8_t volume);
void beep(uint16_t frequency, uint16_t ms);     // at the configured volume

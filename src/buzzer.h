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
//  A melody is a list of notes, played from tuneTick() on every pass of the
//  main loop without holding it up: a melody that blocked for its length, a
//  third of a second for the simplest, cost the FLARM and ADS-L frames of
//  that time. tuneWait() is for the places outside the loop, the start and
//  switching off. beep() and beepAt() block, and are kept for the click that
//  has to come at once. The vario tones use toneOn()/toneOff() directly, see
//  vario_sound.h, and give way while a melody plays.
// ===========================================================================

#include <stddef.h>
#include <stdint.h>

// One tone, or a pause where the frequency is 0. A tone is followed by a gap
// of 20 ms, which keeps two notes of the same pitch apart.
struct Note {
  uint16_t frequency;
  uint16_t ms;
};

void buzzerInit();
void toneOn(uint16_t frequency, uint8_t volume);
void toneOff();
void beepAt(uint16_t frequency, uint16_t ms, uint8_t volume);
void beep(uint16_t frequency, uint16_t ms);     // at the configured volume

// Starts a melody, in place of one that is still playing. `notes` has to stay
// valid until it is over. Nothing at volume 0.
void tunePlay(const Note *notes, uint8_t count, uint8_t volume);
bool tunePlaying();
void tuneTick();                                // once per pass of the loop
void tuneStop();
void tuneWait();                                // blocks until it is over

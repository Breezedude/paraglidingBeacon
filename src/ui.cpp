// ===========================================================================
//  What the pilot sees, hears and presses: LEDs, melodies, the button.
// ===========================================================================

#include "app.h"

namespace app {

bool shuttingDown = false;

// A fix that drops out for a second or two is normal and says nothing worth
// interrupting a pilot for. Only a loss that lasts is announced, and only such
// a loss makes the return worth announcing either.
constexpr uint32_t kFixLossGraceMs = 10000;

bool buttonPressed() {
#if BENCH_KEYS
  if (benchPressMs && millis() - benchPressMs < benchPressFor) return true;
#endif
  return digitalRead(PIN_BUTTON) == HIGH;
}

// ---------------------------------------------------------------------------
//  Green LED
// ---------------------------------------------------------------------------
//  Amber is red and green together. On a board whose green outshines its red
//  (board().amberGreen below 255, the X1) green is dimmed for it by a PWM unit
//  of its own; the buzzer has another. While that unit holds the pin,
//  digitalWrite() does nothing, so every other use of the green LED goes
//  through setGreen(), which hands the pin back first.
namespace {
constexpr uint32_t kLedPwmToken = 0x1ED0A3B0;
bool greenOnPwm = false;
}  // namespace

void setGreen(bool on) {
  if (greenOnPwm) {
    HwPWM1.removePin(board().ledGreen);
    HwPWM1.stop();
    greenOnPwm = false;
  }
  digitalWrite(board().ledGreen, on ? HIGH : LOW);
}

// Green as the part of amber: dimmed where the board needs it.
void setGreenAmber(bool on) {
  const uint8_t level = board().amberGreen;
  if (!on || level >= 255) { setGreen(on); return; }
  if (greenOnPwm) return;   // already lit at the amber level
  if (!HwPWM1.isOwner(kLedPwmToken) && !HwPWM1.takeOwnership(kLedPwmToken)) {
    setGreen(true);         // unit taken: amber at full rather than nothing
    return;
  }
  HwPWM1.addPin(board().ledGreen);
  HwPWM1.writePin(board().ledGreen, level);
  greenOnPwm = true;
}

// ---------------------------------------------------------------------------
//  LED effects
// ---------------------------------------------------------------------------
//  Software PWM at roughly 260 Hz, so that the LED stays a plain output
//  afterwards.
//  Returns false if `requireButton` is set and the button was released early.
bool fadeGreen(uint8_t from, uint8_t to, uint16_t ms, bool requireButton) {
  const uint32_t start = millis();
  for (;;) {
    const uint32_t elapsed = millis() - start;
    if (elapsed >= ms) break;
    if (requireButton && !buttonPressed()) return false;

    int duty = int(from) + (int(to) - int(from)) * int32_t(elapsed) / int32_t(ms);
    duty = constrain(duty, 0, 255);

    digitalWrite(board().ledRed, ((elapsed % 160) < 40) ? HIGH : LOW);
    if (duty)       { setGreen(true);  delayMicroseconds(duty * 15); }
    if (duty < 255) { setGreen(false); delayMicroseconds((255 - duty) * 15); }
  }
  digitalWrite(board().ledRed, LOW);
  return true;
}

// The melodies play without holding the main loop up, see buzzer.h. Outside
// the loop, at the start and on the way to switching off, the caller waits
// for them with tuneWait().
template <size_t N>
void play(const Note (&notes)[N]) { tunePlay(notes, uint8_t(N), cfg.buzzerVol); }

constexpr Note kTuneFix[]     = {{1175, 90}, {1568, 180}};
// The same two notes the other way round, so losing the fix is recognisable
// as the opposite of gaining it without having to be learned separately.
constexpr Note kTuneFixLost[] = {{1568, 90}, {1175, 220}};
// Deliberately unlike any of the others: a device asking for permission should
// not be mistaken for one reporting a fix.
constexpr Note kTuneAskPairing[] = {{1319, 70}, {0, 60}, {988, 70}, {0, 140},
                                    {1319, 70}, {0, 60}, {988, 70}, {0, 140}};
constexpr Note kTunePaired[]  = {{988, 70}, {1319, 70}, {1760, 160}};
constexpr Note kTuneOn[]      = {{880, 80}, {1175, 80}, {1568, 150}};
// A cable plugged into or pulled out of a device that is switched off. Short,
// because nothing else happens: up for in, down for out.
constexpr Note kTunePlugged[]   = {{1047, 60}, {1319, 90}};
constexpr Note kTuneUnplugged[] = {{1319, 60}, {1047, 90}};
constexpr Note kTuneRefuse[]  = {{300, 260}, {0, 70}, {240, 420}};
constexpr Note kTuneVarioOn[]  = {{1000, 60}, {1500, 60}, {2000, 90}};
constexpr Note kTuneVarioOff[] = {{2000, 60}, {1500, 60}, {1000, 90}};
constexpr Note kTuneStatus[]  = {{1500, 80}};

void melodyFix()         { play(kTuneFix); }
void melodyFixLost()     { play(kTuneFixLost); }
void melodyAskPairing()  { play(kTuneAskPairing); }
void melodyPaired()      { play(kTunePaired); }
void melodyRefuse()      { play(kTuneRefuse); }
// These three are for outside the main loop, and wait.
void melodyOn()          { play(kTuneOn); tuneWait(); }
void melodyPlugged()     { play(kTunePlugged); tuneWait(); }
void melodyUnplugged()   { play(kTuneUnplugged); tuneWait(); }

void feel(haptic::Effect e) { if (cfg.haptic) haptic::play(e); }

void melodyLowBattery() {
  tuneStop();
  const uint8_t v = cfg.buzzerVol;
  beep(587, 220);
  beep(523, 220);
  beep(466, 260);
  // A falling slide, which needs the tone to keep running while the frequency
  // changes rather than a sequence of separate beeps.
  for (uint16_t f = 440; f > 175; f -= 11) { toneOn(f, v); delay(24); }
  toneOff();
  delay(120);
  for (uint16_t f = 196; f > 147; f -= 4) { toneOn(f, v); delay(30); }
  toneOff();
}

void shutdownIndication() {
  shuttingDown = true;
  tuneStop();
  feel(haptic::Effect::Off);                 // runs on its own, along with the tones
  constexpr uint16_t notes[3] = {1568, 1175, 784};
  constexpr uint16_t spans[3] = {160, 160, 320};
  constexpr uint16_t total    = 640;

  uint16_t done = 0;
  for (int i = 0; i < 3; ++i) {
    toneOn(notes[i], cfg.buzzerVol);
    const uint8_t from = uint8_t(255 - uint32_t(done) * 255 / total);
    done = uint16_t(done + spans[i]);
    const uint8_t to = uint8_t(255 - uint32_t(done) * 255 / total);
    fadeGreen(from, to, spans[i], false);
  }
  toneOff();
  setGreen(false);
  digitalWrite(board().ledRed, LOW);
}

// ---------------------------------------------------------------------------
//  Status LED
// ---------------------------------------------------------------------------
//  No fix: amber, with red blinking out twice a second as a sign of life and
//  one short gap per satellite. With a fix: green flashes on transmission.
void updateMainLeds() {
  static uint32_t phaseMs       = 0;
  static uint8_t  step          = 0;
  static bool     everHadFix    = false;
  static bool     lossAnnounced = false;
  static uint32_t lostSinceMs   = 0;

  if (shuttingDown) {
    setGreen(false);
    digitalWrite(board().ledRed, LOW);
    return;
  }

  const uint32_t now = millis();

  // A client waiting for confirmation overrides the fix display: it is the
  // only thing the device needs from the user at that moment.
  if (bleAuthPending()) {
    const bool on = (now % 400) < 200;
    setGreen(on);
    digitalWrite(board().ledRed,   on ? LOW : HIGH);
    return;
  }

  const bool fix = haveFix();

  if (fix) {
    // Announced on the first fix, and again after a loss that was announced.
    // A short dropout stays silent in both directions.
    if (!everHadFix || lossAnnounced) {
      melodyFix();
      digitalWrite(board().ledRed, LOW);
    }
    everHadFix    = true;
    lossAnnounced = false;
    lostSinceMs   = 0;
  } else if (everHadFix) {
    if (!lostSinceMs) {
      lostSinceMs = now;
    } else if (!lossAnnounced && now - lostSinceMs >= kFixLossGraceMs) {
      // Transmission stopped the moment the fix went stale; the tone is what
      // tells the pilot, who is not looking at the device.
      melodyFixLost();
      // The next fix may be a long way from here, and holding this one as a
      // reference would have the filter reject it as a jump.
      gnssFilter.reset();
      // The state stands; what happened while there was no fix is unknown and
      // must not count towards a takeoff or a landing.
      flightState.reset();
      lossAnnounced = true;
    }
  }

  if (!fix) {
    const bool redBeat = (now % 500) >= 60;   // red blinks out twice a second
    digitalWrite(board().ledRed, redBeat ? HIGH : LOW);

    uint8_t satellites = satsInView();
    if (satellites > 12) satellites = 12;
    if (satellites == 0) { setGreenAmber(true); return; }

    // Against amber a green blink would be invisible, so the count shows as
    // short dark gaps instead. Both colours go out for a gap: with only the
    // green one off, each gap would read as a red flash.
    const uint8_t pulses = uint8_t(satellites * 2);
    if (step < pulses) {
      const bool gap = (step % 2) == 0;
      setGreenAmber(!gap);
      if (gap) digitalWrite(board().ledRed, LOW);
      if (now - phaseMs >= (gap ? 110u : 190u)) { phaseMs = now; ++step; }
    } else {
      setGreenAmber(true);
      if (now - phaseMs >= 1500u) { phaseMs = now; step = 0; }
    }
    return;
  }

  digitalWrite(board().ledRed, LOW);
  step = 0;
  // A real transmission is a longer flash; while the device lies still, a very
  // short blink every second keeps it visibly alive between the ten-second
  // idle transmissions.
  const bool txGlow   = txFlashMs && (now - txFlashMs) < 150;
  const bool idleBeat = !motionActive() && ((now % 1000) < 25);
  setGreen(txGlow || idleBeat);
}

// The X1's blue LED says what Bluetooth is doing: a client waiting for the
// button, quick blinks; a client connected, a blink once a second, half a
// second after the green one. The others go dark while it is on, so that it
// is never seen together with them.
void updateBlueLed() {
  const uint8_t pin = board().ledBlue;
  if (pin == kNoPin) return;
  bool on = false;
  if (!shuttingDown) {
    const uint32_t now = millis();
    if (bleAuthPending())   on = (now % 250) < 50;
    else if (bleConnected()) on = ((now + 500) % 1000) < 40;
  }
  if (on) {
    setGreen(false);
    digitalWrite(board().ledRed, LOW);
  }
  digitalWrite(pin, on ? HIGH : LOW);
}

void updateLeds() {
  updateMainLeds();
  updateBlueLed();
}

// ---------------------------------------------------------------------------
//  Button
// ---------------------------------------------------------------------------
//  Short press reports status, two short presses in quick succession switch
//  the vario tones on or off. Holding three seconds plays the shutdown melody;
//  releasing after it powers the device off. Holding on only postpones that.
//
//  A single press is answered once it is clear no second one follows, which
//  delays its beep by the double tap window. 500 ms was felt as sluggish; a
//  double tap leaves well under 300 ms between release and second press.
constexpr uint32_t kShutdownHoldMs = 3000;
constexpr uint32_t kShortPressMs   = 1000;
constexpr uint32_t kDoubleTapMs    = 300;

void announceVario(bool on) {
  if (on) play(kTuneVarioOn);
  else    play(kTuneVarioOff);
}

// The vario mode as last acted on, so a change arriving from the page is
// noticed in onConfigChanged().
bool varioApplied = false;

// The mode is a setting like any other: it is stored, and every configuration
// client is told, so the page never shows a stale switch.
void setVario(bool on) {
  if (cfg.vario == on) return;
  cfg.vario = on;
  varioApplied = on;
  cfgMarkDirty();
  bleSendConfig();
  if (on) varioSound.startTrial();
  else    varioSound.stop();
}

// The button's edges, taken by an interrupt with the time they happened. Read
// in the main loop instead, a press was seen late or not at all whenever the
// loop was held up: a transmission holds it for up to 46 ms, saving the
// settings for most of a second. And a contact that bounces turned one press
// into two, so that a double press became three and switched the vario on
// and off again (reported on an X1). Bounces within kDebounceMs of an edge
// are ignored; the level is checked once more when they are over.
constexpr uint32_t kDebounceMs = 25;
constexpr uint8_t  kEdgeSlots  = 16;

volatile uint32_t edgeMs[kEdgeSlots];
volatile bool     edgeDown[kEdgeSlots];
volatile uint8_t  edgeHead = 0, edgeTail = 0;
volatile bool     stableDown = false;
volatile uint32_t lastEdgeMs = 0;
bool              edgesAttached = false;

void pushEdge(bool down, uint32_t ms) {
  const uint8_t next = uint8_t((edgeHead + 1) % kEdgeSlots);
  if (next == edgeTail) return;              // full: the loop is far behind
  edgeMs[edgeHead]   = ms;
  edgeDown[edgeHead] = down;
  edgeHead = next;
}

void onButtonEdge() {
  const uint32_t ms = millis();
  const bool down = digitalRead(PIN_BUTTON) == HIGH;
  if (down == stableDown) return;
  if (ms - lastEdgeMs < kDebounceMs) return;
  stableDown = down;
  lastEdgeMs = ms;
  pushEdge(down, ms);
}

// True when the interrupt was attached by this call.
bool attachButton() {
  if (edgesAttached) return false;
  stableDown = digitalRead(PIN_BUTTON) == HIGH;
  lastEdgeMs = millis();
  edgeHead = edgeTail = 0;
  attachInterrupt(PIN_BUTTON, onButtonEdge, CHANGE);
  edgesAttached = true;
  return true;
}

void detachButton() {
  if (!edgesAttached) return;
  detachInterrupt(PIN_BUTTON);
  edgesAttached = false;
}

// The next edge, or false. A level that differs from the last edge once the
// bounces are over, an edge lost among them, becomes one now.
bool nextEdge(bool& down, uint32_t& ms) {
  noInterrupts();
  if (edgeTail == edgeHead) {
    const uint32_t now = millis();
    bool level = digitalRead(PIN_BUTTON) == HIGH;
#if BENCH_KEYS
    if (benchPressMs && now - benchPressMs < benchPressFor) level = true;
#endif
    if (level != stableDown && now - lastEdgeMs >= kDebounceMs) {
      stableDown = level;
      lastEdgeMs = now;
      pushEdge(level, now);
    }
  }
  const bool any = edgeTail != edgeHead;
  if (any) {
    down = edgeDown[edgeTail];
    ms   = edgeMs[edgeTail];
    edgeTail = uint8_t((edgeTail + 1) % kEdgeSlots);
  }
  interrupts();
  return any;
}

void handleButton() {
  static bool     isDown = false;
  static uint32_t pressedAt = 0;
  static bool     armed = false;
  static bool     released = false;
  static bool     usedForPairing = false;
  static uint32_t tapReleasedAt = 0;    // a short press waiting for a second one
  static bool     secondTap = false;

  // A start without the button, after an update or a restart, has no press to
  // wait out. Waited for all the same, the first press did nothing: not the
  // status, not letting a client in, not switching off.
  if (attachButton()) released = !stableDown;

  bool down; uint32_t at;
  while (nextEdge(down, at)) {
    // After a confirmed wake the button is still held, so ignore everything
    // until it has been released once.
    if (!released) {
      if (!down) released = true;
      isDown = down;
      continue;
    }

    if (down && !isDown) {
      pressedAt = at;
      armed = false;
      usedForPairing = false;
      secondTap = tapReleasedAt && at - tapReleasedAt < kDoubleTapMs;
      tapReleasedAt = 0;

      // The press squeezes the case, and the barometer sees that as a jump.
      varioSensors.holdBaro();

      if (bleAuthPending()) {
        // A client waiting for confirmation is answered on the press itself,
        // not on the release: the click says at once that the button was hit,
        // and the melody follows as soon as the client has its answer. The
        // whole point of the confirmation is that it happens here rather than
        // over the air, so while one is waiting the press means this and
        // nothing else.
        usedForPairing = true;
        secondTap = false;
        beep(2200, 25);
        if (bleAuthConfirm()) { feel(haptic::Effect::Confirm); melodyPaired(); }
        else                  melodyRefuse();
      }
    }

    if (!down && isDown) {
      if (armed) {
        enterSystemOff();
      } else if (!usedForPairing && at - pressedAt < kShortPressMs) {
        if (secondTap) {
          setVario(!cfg.vario);
          feel(haptic::Effect::Confirm);
          announceVario(cfg.vario);
        } else {
          tapReleasedAt = at | 1;   // never 0, which means none waiting
        }
      }
      secondTap = false;
    }
    isDown = down;
  }

  if (!released) return;

  // A press that let a client in does nothing else, however long it is held.
  // Letting it in takes a second or more, and holding the button until the
  // melody confirms it is the natural thing to do: that switched the beacon
  // off as soon as the button was let go.
  if (isDown && !armed && !usedForPairing && millis() - pressedAt >= kShutdownHoldMs) {
    armed = true;
    shutdownIndication();
  }

  if (!isDown && tapReleasedAt && millis() - tapReleasedAt >= kDoubleTapMs) {
    tapReleasedAt = 0;
    feel(haptic::Effect::Confirm);
    play(kTuneStatus);
    bleSendStatus();
  }
}

}  // namespace app

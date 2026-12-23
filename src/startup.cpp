// ===========================================================================
//  Where a start got stuck: each part of the start leaves its name, and a
//  timer restarts the device when one hangs.
// ===========================================================================

#include "app.h"

namespace app {

// ---------------------------------------------------------------------------
//  Where a start got stuck
// ---------------------------------------------------------------------------
//  A part that does not answer can hold the start up for good: the watchdog
//  resets the device after a minute, the start hangs at the same place again,
//  and from outside it looks dead. So each part of the start leaves its name
//  in a register, and a timer restarts the device when a part takes longer
//  than twenty seconds. The next start knows where the last one stopped, says
//  so on the USB port, and after two in a row does without that part: a beacon
//  without its sensors or without its radio can at least say what is wrong.

void watchdogFeed();   // defined further down, with the watchdog

const char *stageName(Stage s) {
  switch (s) {
    case Stage::Board:     return "board detection";
    case Stage::Config:    return "configuration";
    case Stage::Battery:   return "battery";
    case Stage::Gnss:      return "gnss";
    case Stage::Sensors:   return "sensors";
    case Stage::Radio:     return "radio";
    case Stage::Bluetooth: return "bluetooth";
    case Stage::Loop:      return "main loop";
    default:               return "nothing";
  }
}

Stage   hungStage  = Stage::None;   // where the last start stopped, if it did
uint8_t hungCount  = 0;             // watchdog resets in a row
Stage   skipStage  = Stage::None;   // the part this start does without
bool    stageCleared = false;
uint8_t stageKept    = 0;             // the register as this start found it

// The register survives a restart by software, but not one by the watchdog:
// tried on a T1000-E, it reads zero after that. So the parts of the start that
// can hang are timed by a timer of their own, which restarts the device with
// the register intact, and in a third of the time.
constexpr uint32_t kStageTimeoutS = 20;

void stageTimer(bool on) {
  NRF_TIMER4->TASKS_STOP  = 1;
  NRF_TIMER4->TASKS_CLEAR = 1;
  NRF_TIMER4->EVENTS_COMPARE[0] = 0;
  if (!on) {
    NRF_TIMER4->INTENCLR = TIMER_INTENCLR_COMPARE0_Msk;
    NVIC_DisableIRQ(TIMER4_IRQn);
    return;
  }
  NRF_TIMER4->MODE      = TIMER_MODE_MODE_Timer << TIMER_MODE_MODE_Pos;
  NRF_TIMER4->BITMODE   = TIMER_BITMODE_BITMODE_32Bit << TIMER_BITMODE_BITMODE_Pos;
  NRF_TIMER4->PRESCALER = 9;                                // 31250 a second
  NRF_TIMER4->CC[0]     = kStageTimeoutS * 31250UL;
  NRF_TIMER4->INTENSET  = TIMER_INTENSET_COMPARE0_Msk;
  NVIC_SetPriority(TIMER4_IRQn, 3);                         // above what may hang
  NVIC_ClearPendingIRQ(TIMER4_IRQn);
  NVIC_EnableIRQ(TIMER4_IRQn);
  NRF_TIMER4->TASKS_START = 1;
}

// The register is the SoftDevice's once that runs.
void retainedWrite(uint8_t value) {
  uint8_t sd = 0;
  (void)sd_softdevice_is_enabled(&sd);
  if (sd) {
    sd_power_gpregret_clr(1, 0xFF);
    sd_power_gpregret_set(1, value);
  } else {
    NRF_POWER->GPREGRET2 = value;
  }
}

// Low four bits the stage, the three above them the resets in a row.
void enterStage(Stage s) {
  retainedWrite(uint8_t(uint8_t(s) | (hungCount << 4)));
  // Not while waiting for the button or a cable, which may take for ever, and
  // not in the main loop, which the watchdog looks after.
  stageTimer(s == Stage::Board || s == Stage::Config || s == Stage::Sensors ||
             s == Stage::Radio || s == Stage::Bluetooth);
}

bool skipping(Stage s) { return skipStage == s; }

// First thing in setup(). The reset reason comes from the core, which has
// read and cleared the register by then.
void stageBegin() {
  const bool    watchdog = (readResetReason() & POWER_RESETREAS_DOG_Msk) != 0;
  const bool    software = (readResetReason() & POWER_RESETREAS_SREQ_Msk) != 0;
  const uint8_t kept     = uint8_t(NRF_POWER->GPREGRET2);
  const Stage   last     = Stage(kept & 0x0F);
  stageKept = kept;
  if (watchdog) {
    // The register is lost with this one. The start has its own timer, so it
    // was the main loop.
    hungStage = Stage::Loop;
    hungCount = 1;
  } else if (software && (last == Stage::Board || last == Stage::Config ||
                          last == Stage::Sensors || last == Stage::Radio ||
                          last == Stage::Bluetooth)) {
    // Nothing restarts the device on purpose in the middle of these.
    hungStage = last;
    hungCount = uint8_t(((kept >> 4) & 0x07) + 1);
    if (hungCount > 7) hungCount = 7;
    // Bluetooth is not among them: too much of the rest talks to it.
    const bool optional = hungStage == Stage::Sensors || hungStage == Stage::Radio;
    if (hungCount >= 2 && optional) skipStage = hungStage;
  }
  enterStage(Stage::Board);
}

// After a start that hung: a red flicker, and a line on the USB port for
// whoever opens it within a few seconds. Later than this the start may hang
// again before anything can be said.
void stageReport() {
  if (hungStage == Stage::None) return;
  const uint32_t start = millis();
  uint8_t said = 0;
  while (millis() - start < 6000 && said < 3) {
    watchdogFeed();
    digitalWrite(board().ledRed, ((millis() / 80) & 1) ? HIGH : LOW);
    if (Serial.dtr()) {
      Serial.printf("\r\nWatchdog : the last start hung in '%s', %u in a row%s%s\r\n",
                    stageName(hungStage), unsigned(hungCount),
                    skipStage != Stage::None ? "; starting without " : "",
                    skipStage != Stage::None ? stageName(skipStage) : "");
      Serial.flush();
      ++said;
      delay(700);
    }
    delay(20);
  }
  digitalWrite(board().ledRed, LOW);
}

// Half a minute of running clears the count: the next watchdog reset is a
// first one again.
void stageTick() {
  if (stageCleared || millis() < 30000) return;
  stageCleared = true;
  hungCount    = 0;
  enterStage(Stage::Loop);
}

}  // namespace app

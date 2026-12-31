// ===========================================================================
//  Pins, watchdog, battery, switching on and off, charging while off.
// ===========================================================================

#include "app.h"

namespace app {

bool wakeConfirmed = false;

// ---------------------------------------------------------------------------
//  Pins
// ---------------------------------------------------------------------------
//  The level is written before the pin becomes an output. The core sets every
//  output latch high on start-up, so the other way round a supply enable would
//  pulse on for a moment each time the device wakes.
void driveOutput(uint8_t pin, uint8_t level) {
  digitalWrite(pin, level);
  pinMode(pin, OUTPUT);
}

// Hands a line to one of the internal pull resistors. Used for everything that
// has to hold a level while the device is off: a pulled input stays as it is
// through the wake-up reset, where a driven output would be forced high by the
// core before setup() gets to it, and the resistor bounds what can flow into a
// chip that has no supply.
void holdWithPull(uint8_t pin, bool high) {
  if (pin >= PINS_COUNT) return;             // not on this board
  nrf_gpio_cfg_input(g_ADigitalPinMap[pin],
                     high ? NRF_GPIO_PIN_PULLUP : NRF_GPIO_PIN_PULLDOWN);
}

// Input buffer disconnected: draws nothing whatever the line does.
void releasePin(uint8_t pin) {
  if (pin < PINS_COUNT) nrf_gpio_cfg_default(g_ADigitalPinMap[pin]);
}

// Everything the board needs before any peripheral is started. The GNSS
// receiver is left exactly as it was while the device was off, with only its
// backup supply on, so that a press that does not lead to a start does not
// disturb it.
void boardInit() {
  const Board &b = board();
  driveOutput(b.batteryAdcEnable, LOW);
  driveOutput(b.flashPower, LOW);
  driveOutput(b.sensorPower, HIGH);
  driveOutput(b.buzzerEnable, HIGH);
  driveOutput(b.hapticEnable, LOW);
  driveOutput(b.rtcPower, LOW);
  driveOutput(PIN_BUZZER, LOW);
  driveOutput(b.ledGreen, LOW);
  driveOutput(b.ledRed, LOW);
  driveOutput(b.ledBlue, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLDOWN);         // the button is active high
  if (b.chargingPin != kNoPin) pinMode(b.chargingPin, INPUT_PULLUP);
  if (b.chargedPin != kNoPin) pinMode(b.chargedPin, INPUT_PULLUP);
  if (b.usbDetectPin != kNoPin) pinMode(b.usbDetectPin, INPUT);

  driveOutput(board().gnssEnable, LOW);
  driveOutput(board().gnssReset, LOW);
  driveOutput(board().gnssWakeInt, LOW);
  driveOutput(board().gnssSleepInt, HIGH);
  driveOutput(board().gnssBackup, HIGH);
}

// ---------------------------------------------------------------------------
//  Watchdog
// ---------------------------------------------------------------------------
//  Nothing else gets the device out of a hang. The button is read by the same
//  loop that would be stuck, and neither the button nor plugging in USB resets
//  the chip unless it is in system-off, so a stuck device looks dead while it
//  empties the battery.
//
//  The watchdog stops by itself in system-off and the bootloader feeds it, so
//  it gets in the way of neither. It cannot be stopped or reconfigured once it
//  runs and it survives a soft reset, which is why it is only set up when it
//  is not running yet.
constexpr uint32_t kWatchdogSeconds = 60;

void watchdogFeed() {
  // All eight reload registers, in case other firmware started it with a
  // different one enabled before this one was installed.
  for (uint8_t i = 0; i < 8; ++i) NRF_WDT->RR[i] = WDT_RR_RR_Reload;
}

void watchdogStart() {
  if (!(NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk)) {
    NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
                      (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
    NRF_WDT->CRV    = kWatchdogSeconds * 32768UL - 1UL;
    NRF_WDT->RREN   = WDT_RREN_RR0_Msk;
    NRF_WDT->TASKS_START = 1;
  }
  watchdogFeed();
}

// ---------------------------------------------------------------------------
//  Battery
// ---------------------------------------------------------------------------
//  The divider is fed from the sensor supply, which the board's own firmware
//  switches on for the duration of a measurement and off again. Left on it
//  also powers the thermistor and the light sensor, several hundred microamps
//  for nothing. The voltage is therefore sampled every few seconds and
//  everything else reads the stored value.
constexpr uint32_t kBatteryPeriodMs = 10000;
constexpr uint32_t kSensorSettleMs  = 30;

float    batteryVolts     = 0.0f;
bool     batteryValid     = false;
uint32_t batterySampledMs = 0;
uint32_t sensorOnSinceMs  = 0;      // non-zero while the supply is settling

// Requires the sensor supply to be on and settled.
float readBatteryPin() {
  analogReadResolution(12);
  analogReference(AR_INTERNAL_3_0);
  analogSampleTime(40);              // the divider is a high impedance source
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 4; ++i) sum += analogRead(PIN_BAT_ADC);
  return (float(sum) / 4.0f * 3.0f / 4096.0f) * 2.0f;      // 1:2 divider
}

// Blocking variant for start-up, where the answer decides what happens next.
float measureBattery() {
  digitalWrite(board().batteryAdcEnable, HIGH);
  delay(kSensorSettleMs);
  batteryVolts = readBatteryPin();
  digitalWrite(board().batteryAdcEnable, LOW);
  batterySampledMs = millis();
  batteryValid     = true;
  sensorOnSinceMs  = 0;
  return batteryVolts;
}

// Non-blocking variant for the main loop.
void batteryTick() {
  const uint32_t now = millis();
  if (sensorOnSinceMs) {
    if (now - sensorOnSinceMs < kSensorSettleMs) return;
    batteryVolts = readBatteryPin();
    digitalWrite(board().batteryAdcEnable, LOW);
    batterySampledMs = now;
    batteryValid     = true;
    sensorOnSinceMs  = 0;
  } else if (!batteryValid || now - batterySampledMs >= kBatteryPeriodMs) {
    digitalWrite(board().batteryAdcEnable, HIGH);
    sensorOnSinceMs = now ? now : 1;
  }
}

uint8_t batteryPercent(float volts) {
  return battery::percentFromMillivolts(uint16_t(volts * 1000.0f + 0.5f), board().batteryCurve);
}

// USB presence straight from the hardware register, which avoids guessing the
// polarity of the charger status pins.
bool usbPresent() {
  return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}

// The X1's charger: its two status lines are open drain, pulled to ground
// while the state holds. -1 where the board has none.
int8_t chargeState() {
  const Board& b = board();
  if (b.chargingPin == kNoPin || b.chargedPin == kNoPin) return -1;
  if (digitalRead(b.chargedPin) == LOW) return 2;
  if (digitalRead(b.chargingPin) == LOW) return 1;
  return 0;
}

bool batteryBelowCutoff() {
  if (cfg.lowVoltMv == 0 || !batteryValid) return false;
  if (usbPresent()) return false;            // charging, do not interfere
  return batteryVolts * 1000.0f < float(cfg.lowVoltMv);
}

// ---------------------------------------------------------------------------
//  Power off
// ---------------------------------------------------------------------------
//  True system-off draws a few microamps. It is left through the button, by the
//  GPIO detect logic, or by a cable being plugged in, which the chip detects
//  on its own. Either way waking is a reset, so setup() runs again.
//
//  What the rest of the board draws meanwhile depends entirely on the state
//  its lines are left in, and the processor being off does not help with that:
//  pin configuration is retained. Every line that reaches a part without
//  supply is a path into it through that part's protection diodes. The states
//  below follow the board manufacturer's own firmware and the other firmware
//  known to run on it.

//  Tells the bootloader to start the application without looking for a reason
//  to stay in update mode first.
constexpr uint32_t kBootloaderSkipMagic = 0x6D;

void gnssStop(bool keepBackup);              // defined with the rest of GNSS

bool i2cUp = false;

void i2cStart() {
  if (i2cUp) return;
  Wire.setPins(board().i2cSda, board().i2cScl);
  Wire.begin();
  i2cUp = true;
}

// The motor is started as soon as it is first needed: the wake tones play
// before the sensors are, and the vibration belongs to them.
void hapticStart() {
  if (haptic::present()) return;
  i2cStart();
  haptic::begin(board().hapticEnable);
}

void waitForButtonRelease() {
  const uint32_t start = millis();
  while (buttonPressed() && millis() - start < 15000) delay(10);
  delay(150);
  while (buttonPressed() && millis() - start < 15000) delay(10);
}

// Puts every part of the board into the state it should have while off.
void shutDownBoard() {
  gnssStop(cfg.gnssVrtc);
  // Putting the radio to sleep means starting it, which is what hung.
  if (!skipping(Stage::Radio)) radio.shutdown();

  // Sensors. Starting the bus enabled the pull-ups on both of its lines, and
  // with the sensors unpowered they would go on feeding them through their
  // inputs, so the lines are let go before the supply.
  varioSound.stop();
  if (i2cUp) varioSensors.sleep();
  if (i2cUp) Wire.end();
  i2cUp = false;
  releasePin(board().i2cSda);
  releasePin(board().i2cScl);
  holdWithPull(board().sensorPower, false);

  holdWithPull(board().batteryAdcEnable, false);
  holdWithPull(board().flashPower, false);

  HwPWM2.stop();
  holdWithPull(PIN_BUZZER, false);
  holdWithPull(board().buzzerEnable, false);
  setGreen(false);   // lets go of its PWM unit, if it holds one
  holdWithPull(board().ledGreen, false);
  holdWithPull(board().ledRed, false);
  holdWithPull(board().ledBlue, false);
  holdWithPull(board().hapticEnable, false);
  holdWithPull(board().rtcPower, false);
  releasePin(board().gnssPps);
}

void detachButton();

void armButtonWake() {
  detachButton();
  NRF_P0->LATCH = 0xFFFFFFFF;                // clear stale detect state
  NRF_P1->LATCH = 0xFFFFFFFF;
  nrf_gpio_cfg_sense_input(g_ADigitalPinMap[PIN_BUTTON],
                           NRF_GPIO_PIN_PULLDOWN, NRF_GPIO_PIN_SENSE_HIGH);
}

//  Powering off must not fail quietly. A device left in system-on with the CPU
//  parked cannot be reached by the button, because GPIO sense only resets the
//  chip out of system-off, nor by plugging in USB, because VBUS does the same.
//  It looks dead and only a forced reset brings it back. Every path here
//  therefore ends in system-off or in a reset.
void powerOffNow() {
  uint8_t sdEnabled = 0;
  (void)sd_softdevice_is_enabled(&sdEnabled);

  if (sdEnabled) {
    sd_power_gpregret_clr(0, 0xFF);
    sd_power_gpregret_set(0, kBootloaderSkipMagic);

    // Documented to return only when the chip did not power off.
    sd_power_system_off();

    // The POWER peripheral belongs to the SoftDevice while it runs, so writing
    // SYSTEMOFF straight into the register is ignored. Take it back first.
    sd_softdevice_disable();
  }

  NRF_POWER->GPREGRET  = kBootloaderSkipMagic;
  NRF_POWER->SYSTEMOFF = 1;
  __DSB();
  delay(50);

  // Still running. Ask the next start to power off before the SoftDevice comes
  // up, where the write cannot be refused, and reset into it. A device that
  // reboots is recoverable; one parked in system-on is not.
  NRF_POWER->GPREGRET = kPowerOffRetryMagic;
  NVIC_SystemReset();
}

void enterSystemOff() {
  watchdogFeed();
  tuneWait();                                // a melody that says why, to its end
  haptic::end();

  // The session ends here: persist whatever the client changed, so an
  // ungraceful disconnect cannot lose the configuration.
  cfgSaveIfDirty();

  // Off is a state to return to. Whatever restarts the chip next, a cable
  // going in or the supply dipping as one comes out, must not switch the
  // device on by itself.
  cfgSetPowerIntent(false);

  // Wait for release first. The wake condition is a level, not an edge: going
  // to sleep with the button still down satisfies it immediately and the
  // device wakes straight back up.
  waitForButtonRelease();

  shutDownBoard();

  // Shutting the receiver down properly takes over a second, long enough for
  // the button to have been pressed again.
  waitForButtonRelease();
  watchdogFeed();

  // With a cable in, the device does not go into system-off. Pulling the
  // cable out has to be noticed, to acknowledge it, and system-off does not
  // notice it. Restarting goes to the charging state instead, see
  // chargingIdle(), with every part already switched off.
  if (usbPresent()) NVIC_SystemReset();

  armButtonWake();
  powerOffNow();                             // never returns
}

// Second attempt for a power-off that did not take effect, run early in
// setup() while the SoftDevice is still down. If even this is refused, which
// in practice means a debugger is attached, starting up normally is the
// recoverable outcome and parking here is not.
void retryPowerOff() {
  waitForButtonRelease();
  shutDownBoard();
  waitForButtonRelease();
  armButtonWake();

  NRF_POWER->GPREGRET  = kBootloaderSkipMagic;
  NRF_POWER->SYSTEMOFF = 1;
  __DSB();
  delay(100);

  NRF_POWER->GPREGRET = 0;
  boardInit();
}

bool waitForButton(bool wantPressed, uint32_t timeoutMs) {
  const uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    if (buttonPressed() == wantPressed) return true;
    delay(10);
  }
  return false;
}

// Two stage wake, so the device cannot switch itself on in a pocket:
// the press that started it, a release, then a deliberate hold. Returns false,
// with buzzer and LEDs off again, when the gesture was not completed.
bool wakeGesture() {
  beep(1200, 100);

  if (!waitForButton(false, 2000)) return false;
  delay(50);
  // 800 ms here was reported as hard to hit on an X1.
  if (!waitForButton(true, 1500)) return false;

  constexpr uint16_t notes[3] = {880, 1175, 1568};
  constexpr uint16_t hold     = 510;

  if (cfg.haptic) { hapticStart(); feel(haptic::Effect::On); }

  for (int i = 0; i < 3; ++i) {
    toneOn(notes[i], cfg.buzzerVol);
    const uint8_t from = uint8_t(uint32_t(i) * 255 / 3);
    const uint8_t to   = uint8_t(uint32_t(i + 1) * 255 / 3);
    if (!fadeGreen(from, to, hold / 3, true)) {
      toneOff();
      setGreen(false);
      digitalWrite(board().ledRed, LOW);
      return false;
    }
  }
  toneOff();
  setGreen(true);
  wakeConfirmed = true;
  return true;
}

void confirmWake() {
  if (!wakeGesture()) enterSystemOff();
}

// ---------------------------------------------------------------------------
//  Charging while switched off
// ---------------------------------------------------------------------------
//  The battery charges by itself. The firmware stays out of the way and
//  watches for two things: the cable coming out, which ends in system-off,
//  and the wake gesture, which switches the device on as if it had not been
//  charging. Nothing else is started, no GNSS, radio or Bluetooth, and the
//  LEDs stay dark. The processor is awake for this, on USB power.
constexpr uint32_t kUnplugSettleMs = 300;

void chargingIdle(bool announce) {
  if (announce) melodyPlugged();

  bool     unplugged = false;
  uint32_t unpluggedMs = 0;
  for (;;) {
    watchdogFeed();

    if (usbPresent()) {
      unplugged = false;
    } else if (!unplugged) {
      unplugged   = true;
      unpluggedMs = millis();
    } else if (millis() - unpluggedMs >= kUnplugSettleMs) {
      melodyUnplugged();
      enterSystemOff();                      // never returns: the cable is out
    }

    if (buttonPressed()) {
      if (wakeGesture()) return;
      waitForButtonRelease();
    }
#if BENCH_KEYS
    while (Serial.available() > 0) {
      if (Serial.read() == 'o') return;      // switched on from the bench
    }
#endif
    delay(20);
  }
}

}  // namespace app

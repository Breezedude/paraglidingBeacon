#include "board.h"

#include <Arduino.h>
#include <SPI.h>

namespace {

// Open circuit voltage in millivolts at 100, 90, ... 0 percent.
// T1000-E: the 700 mAh cell of the board.
constexpr uint16_t kCurveT1000E[11] = {4190, 4042, 3957, 3885, 3820, 3776,
                                       3746, 3725, 3696, 3644, 3100};
// X1: a high voltage cell, charged to 4.37 V. The curve the maker's own
// firmware uses for it.
constexpr uint16_t kCurveX1[11] = {4290, 4118, 4002, 3889, 3798, 3728,
                                   3677, 3643, 3594, 3500, 3100};

const Board kT1000E = {
    BoardId::T1000E, "T1000-E", RadioChip::LR1110,
    /* gnssEnable   */ 43,   // P1.11
    /* gnssReset    */ 47,   // P1.15
    /* gnssBackup   */ 8,    // P0.08
    /* gnssSleepInt */ 44,   // P1.12
    /* gnssWakeInt  */ 15,   // P0.15
    /* gnssResetOut */ 46,   // P1.14
    /* gnssPps      */ kNoPin,
    /* i2cSda       */ 26,   // P0.26, QMA6100P
    /* i2cScl       */ 27,   // P0.27
    /* sensorPower  */ 39,   // P1.07, accelerometer supply
    /* batteryAdcEnable */ 38,   // P1.06, also the thermistor and light sensor
    /* buzzerEnable */ 37,   // P1.05, the buzzer is silent without it
    /* hapticEnable */ kNoPin,
    /* ledRed       */ 3,    // P0.03
    /* ledGreen     */ 24,   // P0.24
    /* ledBlue      */ kNoPin,
    /* amberGreen   */ 255,
    /* flashPower   */ 45,   // P1.13
    /* rtcPower     */ kNoPin,
    kCurveT1000E,
    /* gnssLatencyMs */ 45,
    /* chargingPin  */ kNoPin,
    /* chargedPin   */ kNoPin,
    /* usbDetectPin */ kNoPin,
};

const Board kX1 = {
    BoardId::X1, "X1", RadioChip::LR2021,
    /* gnssEnable   */ 43,   // P1.11
    /* gnssReset    */ 8,    // P0.08: the T1000-E's backup supply pin
    /* gnssBackup   */ 45,   // P1.13: the T1000-E's flash supply pin
    /* gnssSleepInt */ 30,   // P0.30
    /* gnssWakeInt  */ 29,   // P0.29
    /* gnssResetOut */ kNoPin,
    /* gnssPps      */ 4,    // P0.04
    /* i2cSda       */ 47,   // P1.15: the T1000-E's GNSS reset
    /* i2cScl       */ 46,   // P1.14
    /* sensorPower  */ 39,   // P1.07, barometer and later motion sensors
    /* batteryAdcEnable */ 38,   // P1.06
    /* buzzerEnable */ kNoPin,
    /* hapticEnable */ 37,   // P1.05: the T1000-E's buzzer enable
    /* ledRed       */ 3,
    /* ledGreen     */ 24,
    /* ledBlue      */ 28,   // P0.28
    // Its green LED outshines the red one: both at full read as plain green.
    // Set on a device by eye (issue 15): green at 10 % beside red reads
    // yellow, 3 % orange, 30 % and above green.
    /* amberGreen   */ 26,
    /* flashPower   */ 15,   // P0.15: the T1000-E's GNSS wake line
    /* rtcPower     */ 9,    // P0.09, an NFC pin unless the UICR says otherwise
    kCurveX1,
    // At one fix a second, the only rate its receiver takes, the sentence is
    // complete 72 to 100 ms after the second, 81 in the middle (0.6.3, one X1,
    // 120 s against NTP). The clock goes by the earliest of five reports.
    /* gnssLatencyMs */ 75,
    /* chargingPin  */ 35,   // P1.03
    /* chargedPin   */ 36,   // P1.04
    /* usbDetectPin */ 5,    // P0.05
};

const Board *s_board = &kT1000E;
uint32_t     s_flashBytes = 0;
uint8_t      s_radioReply[5] = {};

// LR11x0 and LR2021 share the SPI framing: a command in one transaction, its
// answer in the next, each started only once BUSY is low.
bool waitNotBusy(uint32_t timeoutMs) {
  const uint32_t start = millis();
  while (digitalRead(PIN_LR_BUSY) == HIGH) {
    if (millis() - start > timeoutMs) return false;
    delayMicroseconds(50);
  }
  return true;
}

void askRadio() {
  pinMode(PIN_LR_BUSY, INPUT);
  digitalWrite(PIN_LR_NSS, HIGH);
  pinMode(PIN_LR_NSS, OUTPUT);

  // A reset first: the chip may be asleep from the last switch-off, and a
  // sleeping chip does not answer. It starts in standby, which the radio
  // driver takes over from.
  digitalWrite(PIN_LR_RST, LOW);
  pinMode(PIN_LR_RST, OUTPUT);
  delay(2);
  digitalWrite(PIN_LR_RST, HIGH);
  delay(5);
  if (!waitNotBusy(500)) return;

  SPIClass spi(NRF_SPIM2, PIN_LR_MISO, PIN_LR_SCK, PIN_LR_MOSI);
  spi.begin();
  spi.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));

  digitalWrite(PIN_LR_NSS, LOW);
  spi.transfer(0x01);                        // GetVersion, 0x0101 on both
  spi.transfer(0x01);
  digitalWrite(PIN_LR_NSS, HIGH);

  if (waitNotBusy(50)) {
    digitalWrite(PIN_LR_NSS, LOW);
    for (uint8_t &b : s_radioReply) b = spi.transfer(0x00);
    digitalWrite(PIN_LR_NSS, HIGH);
  }

  spi.endTransaction();
  spi.end();
}

// The flash supply is switched on for the time it takes to read the ID, and
// the flash then left unpowered as before.
void askFlash(uint8_t powerPin) {
  if (powerPin == kNoPin) return;

  digitalWrite(PIN_FLASH_CS, HIGH);
  pinMode(PIN_FLASH_CS, OUTPUT);
  digitalWrite(PIN_FLASH_IO2, HIGH);         // not write protected
  pinMode(PIN_FLASH_IO2, OUTPUT);
  digitalWrite(PIN_FLASH_IO3, HIGH);         // not on hold
  pinMode(PIN_FLASH_IO3, OUTPUT);

  digitalWrite(powerPin, HIGH);
  pinMode(powerPin, OUTPUT);
  delay(5);

  SPIClass spi(NRF_SPIM3, PIN_FLASH_IO1, PIN_FLASH_SCK, PIN_FLASH_IO0);
  spi.begin();
  spi.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_FLASH_CS, LOW);
  spi.transfer(0x9F);                        // read JEDEC ID
  uint8_t id[3];
  for (uint8_t &b : id) b = spi.transfer(0x00);
  digitalWrite(PIN_FLASH_CS, HIGH);
  spi.endTransaction();
  spi.end();

  s_flashBytes = boards::flashBytesFromJedec(id);

  digitalWrite(powerPin, LOW);
  const uint8_t lines[] = {PIN_FLASH_CS, PIN_FLASH_IO2, PIN_FLASH_IO3, PIN_FLASH_SCK,
                           PIN_FLASH_IO0, PIN_FLASH_IO1};
  for (uint8_t pin : lines) pinMode(pin, INPUT);
}

}  // namespace

void boardDetect() {
  askRadio();
  switch (boards::classifyRadioReply(s_radioReply)) {
    case RadioChip::LR2021: s_board = &kX1;     break;
    default:                s_board = &kT1000E; break;
  }
  askFlash(s_board->flashPower);
}

const Board &board() { return *s_board; }
uint32_t boardFlashBytes() { return s_flashBytes; }
const uint8_t *boardRadioReply() { return s_radioReply; }

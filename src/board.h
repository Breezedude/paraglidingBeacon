#pragma once
// ===========================================================================
//  The boards this firmware runs on
// ---------------------------------------------------------------------------
//  One firmware for two devices from the same maker:
//
//    SenseCAP T1000-E     LR1110 radio, AG3335 GNSS, QMA6100P accelerometer
//    SenseCAP MeshTracker X1   LR2021 radio, AG3335M GNSS with a PPS line,
//                         SPA06-003 barometer; a later revision adds an
//                         LSM6DSO motion sensor and a BMM350 magnetometer
//
//  Both use the nRF52840 with SoftDevice S140 7.3.0, so the same image runs on
//  both. The radio, the button, the buzzer, the battery divider and the GNSS
//  serial port sit on the same pins; much of the rest does not, and several
//  pins mean different things on the two (see the table in DEVELOPMENT.md).
//
//  Which board it is has to be known before any of those pins is touched:
//  the T1000-E's GNSS backup supply is the X1's GNSS reset, for one. The radio
//  answers that question, because it is on the same pins on both and the two
//  chips report different versions: boardDetect() asks it before anything else
//  in setup().
//
//  Arduino pin number = 32 * port + bit; the board variant maps them 1:1.
// ===========================================================================

#include <stddef.h>
#include <stdint.h>

// A function this board does not have. The core ignores digitalWrite() and
// pinMode() for pin numbers beyond its table, and the helpers in main.cpp that
// go to the GPIO registers directly check for it.
constexpr uint8_t kNoPin = 0xFF;

enum class BoardId : uint8_t { T1000E, X1 };
enum class RadioChip : uint8_t { Unknown, LR1110, LR2021 };

// ---- the same on both boards ------------------------------------------------
constexpr uint8_t PIN_LR_NSS  = 12;   // P0.12
constexpr uint8_t PIN_LR_SCK  = 11;   // P0.11
constexpr uint8_t PIN_LR_MISO = 40;   // P1.08
constexpr uint8_t PIN_LR_MOSI = 41;   // P1.09
constexpr uint8_t PIN_LR_RST  = 42;   // P1.10
constexpr uint8_t PIN_LR_BUSY = 7;    // P0.07
constexpr uint8_t PIN_LR_IRQ  = 33;   // P1.01

constexpr uint8_t PIN_GNSS_MCU_RX = 14;   // P0.14, GNSS -> MCU
constexpr uint8_t PIN_GNSS_MCU_TX = 13;   // P0.13, MCU -> GNSS
constexpr uint32_t GNSS_BAUD = 115200;

constexpr uint8_t PIN_BUTTON  = 6;    // P0.06, active high
constexpr uint8_t PIN_BUZZER  = 25;   // P0.25
constexpr uint8_t PIN_BAT_ADC = 2;    // P0.02, AIN0, 1:2 divider

// External SPI flash: the same pins and the same pin order on both boards.
constexpr uint8_t PIN_FLASH_SCK = 19;   // P0.19
constexpr uint8_t PIN_FLASH_CS  = 20;   // P0.20
constexpr uint8_t PIN_FLASH_IO0 = 21;   // P0.21, MOSI
constexpr uint8_t PIN_FLASH_IO1 = 22;   // P0.22, MISO
constexpr uint8_t PIN_FLASH_IO2 = 23;   // P0.23, write protect
constexpr uint8_t PIN_FLASH_IO3 = 32;   // P1.00, hold

// ---- what differs -----------------------------------------------------------
struct Board {
  BoardId     id;
  const char *name;
  RadioChip   radio;

  // GNSS control. Reset is active high on both: driven high it holds the
  // receiver in reset, and it must stay low.
  uint8_t gnssEnable;
  uint8_t gnssReset;
  uint8_t gnssBackup;      // supply of the receiver's backup domain (VRTC)
  uint8_t gnssSleepInt;    // SINT, held high while running
  uint8_t gnssWakeInt;     // RINT, a high pulse brings it out of backup mode
  uint8_t gnssResetOut;    // driven by the receiver, needs a pull-up
  uint8_t gnssPps;

  // I2C for the motion, pressure and magnetic sensors, and their supply.
  uint8_t i2cSda;
  uint8_t i2cScl;
  uint8_t sensorPower;

  uint8_t batteryAdcEnable;   // supply of the battery divider
  uint8_t buzzerEnable;
  uint8_t hapticEnable;       // vibration driver, unused
  uint8_t ledRed;
  uint8_t ledGreen;
  uint8_t ledBlue;
  // Green level, 0 to 255, beside full red for amber. 255 drives both at full.
  uint8_t amberGreen;
  uint8_t flashPower;
  uint8_t rtcPower;           // separate RTC chip, unused

  // Open circuit voltage in millivolts at 100, 90, ... 0 percent.
  const uint16_t *batteryCurve;

  // How long after the start of a second its position sentence has arrived,
  // see timing::kSentenceLatencyMs. Measured per board against NTP.
  uint16_t gnssLatencyMs;

  // The charger's status lines and the USB detection, where the board has
  // them (X1: Seeed's block diagram, and Meshtastic's CHARGE_STA, CHARGE_DONE
  // and CHARGER_DET).
  uint8_t chargingPin;
  uint8_t chargedPin;
  uint8_t usbDetectPin;
};

// Asks the radio which board this is. Called first in setup(), before any
// other pin is configured. Falls back to the T1000-E, the board this firmware
// started on, when the radio does not answer.
void boardDetect();
const Board &board();

// Size of the external flash in bytes, read from its JEDEC ID during
// boardDetect(); 0 if it did not answer.
uint32_t boardFlashBytes();

// Raw answer of the radio to GetVersion, for the start-up log.
const uint8_t *boardRadioReply();

namespace boards {

// The reply to the radio's GetVersion command, status byte first. Kept free of
// hardware so it can be tested on the host.
//
//   LR11x0   status, hardware version (0x2X), chip type (1 = LR1110,
//            2 = LR1120, 3 = LR1121), firmware major, minor
//   LR2021   two status bytes, firmware major, minor; the only version
//            documented is 1.24 (0x01 0x18)
//
// Both read the same way: the command is written in one SPI transaction and
// the answer clocked out in the next, led by the status, one byte on the
// LR11x0 and two on the LR2021. Up to 0.5.2 one was assumed for both, which
// put the LR2021's version a byte further on than it was looked for: an X1
// was taken for a T1000-E and run with its pins.
RadioChip classifyRadioReply(const uint8_t reply[5]);

// Capacity from a JEDEC ID (manufacturer, memory type, capacity code), 0 if
// the code is not a plausible power of two.
uint32_t flashBytesFromJedec(const uint8_t id[3]);

}  // namespace boards

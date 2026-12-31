#pragma once
// ===========================================================================
//  What the parts of the application know of each other
// ---------------------------------------------------------------------------
//  The application is one program in several files: main.cpp schedules the
//  transmissions and holds setup() and loop(), the others each look after one
//  thing. They share a namespace and this header, which declares what crosses
//  from one file to another.
// ===========================================================================

#include <algorithm>
#include <cstdarg>
#include <Arduino.h>
#include <SPI.h>
#include <TinyGPSPlus.h>
#include <Wire.h>
#include <bluefruit.h>
#include <nrf_gpio.h>

#include "accel.h"
#include "battery.h"
#include "board.h"
#include "ble_link.h"
#include "buzzer.h"
#include "config.h"
#include "flight_state.h"
#include "gnss_filter.h"
#include "rx_cache.h"
#include "proto/ads_l.h"
#include "proto/bits.h"
#include "proto/fanet.h"
#include "proto/flarm.h"
#include "proto/nmea.h"
#include "proto/report.h"
#include "proto/sensor_nmea.h"
#include "radio.h"
#include "neighbours.h"
#include "haptic.h"
#include "sats_in_view.h"
#include "slot_clock.h"
#include "vario_sensors.h"
#include "vario_sound.h"

// Keys on the USB serial port that change what the device does, for testing
// on the bench: see debugCommands(). Not in a release build, where whatever
// arrives on that port is thrown away unread: anything may be plugged into a
// USB socket, and a stray character must not be able to make a beacon report
// a flight or invent traffic. Built in with -DBENCH_KEYS=1, which is what the
// environment t1000e-bench in platformio.ini does.
#ifndef BENCH_KEYS
#define BENCH_KEYS 0
#endif

namespace app {

// The protocol layer keeps its own namespace; these are the pieces the
// application works with directly.
namespace nmea = proto::nmea;
using proto::AircraftType;
using proto::Report;
using proto::ReportKind;
using proto::Source;
using proto::Traffic;
using proto::Weather;

// ---- debug.cpp ----------------------------------------
void debugLine(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
bool debugOpen();

// ---- startup.cpp ----------------------------------------
enum class Stage : uint8_t {
  None, Board, Config, Battery, Gnss, Sensors, Radio, Bluetooth, Loop
};
extern Stage hungStage;
extern uint8_t hungCount;
extern Stage skipStage;
extern uint8_t stageKept;
const char *stageName(Stage s);
void stageTimer(bool on);
void retainedWrite(uint8_t value);
void enterStage(Stage s);
bool skipping(Stage s);
void stageBegin();
void stageReport();
void stageTick();

// ---- power.cpp ----------------------------------------
//  Left in the retained register when a power-off did not take effect, so the
//  next start can do it again before the SoftDevice is up. Deliberately none
//  of the values the bootloader looks for, which it passes through untouched.
constexpr uint32_t kPowerOffRetryMagic = 0x5A;

extern float batteryVolts;
extern bool batteryValid;
extern uint32_t batterySampledMs;
extern bool wakeConfirmed;
void driveOutput(uint8_t pin, uint8_t level);
void holdWithPull(uint8_t pin, bool high);
void releasePin(uint8_t pin);
void boardInit();
void watchdogFeed();
void watchdogStart();
float readBatteryPin();
float measureBattery();
void batteryTick();
uint8_t batteryPercent(float volts);
bool usbPresent();
int8_t chargeState();
bool batteryBelowCutoff();
void i2cStart();
void hapticStart();
void waitForButtonRelease();
void shutDownBoard();
void armButtonWake();
void powerOffNow();
void enterSystemOff();
void retryPowerOff();
bool waitForButton(bool wantPressed, uint32_t timeoutMs);
bool wakeGesture();
void confirmWake();
void chargingIdle(bool announce);

// ---- ui.cpp ----------------------------------------
extern bool shuttingDown;
extern bool varioApplied;
bool buttonPressed();
void setGreen(bool on);
void setGreenAmber(bool on);
bool fadeGreen(uint8_t from, uint8_t to, uint16_t ms, bool requireButton);
void melodyFix();
void melodyFixLost();
void melodyAskPairing();
void melodyPaired();
void melodyRefuse();
void melodyOn();
void melodyPlugged();
void melodyUnplugged();
void feel(haptic::Effect e);
void melodyLowBattery();
void shutdownIndication();
void updateMainLeds();
void updateBlueLed();
void updateLeds();
void announceVario(bool on);
void setVario(bool on);
void pushEdge(bool down, uint32_t ms);
void onButtonEdge();
bool attachButton();
void detachButton();
bool nextEdge(bool& down, uint32_t& ms);
void handleButton();

// ---- gnss_control.cpp ----------------------------------------
enum class GnssPhase : uint8_t {
  Off, PowerUp, WakePulse, Settle, LockSleep, Query, Setup, Verify, Running, PowerDown
};
extern TinyGPSPlus gps;
extern gnss::Filter gnssFilter;
extern flight::Detector flightState;
extern float geoidM;
extern uint32_t lastFixMs;
extern uint32_t lastSubSecondFixMs;
extern SatsInView satsView;
extern GnssPhase gnssPhase;
extern bool gnssSearchSent;
void onPpsEdge();
void gnssSend(const char *sentence);
void formatGnssSetup(char *out, size_t cap);
void debugGnssSetup();
void gnssEnter(GnssPhase phase);
void gnssStart();
void gnssTick();
void gnssUartStop();
void gnssStop(bool keepBackup);
void pollPps();
void pollGnss();
bool haveFix();
uint8_t satsInView();
uint32_t gnssUnixTime();

// ---- traffic.cpp ----------------------------------------
uint8_t adslToNmeaAddressType(uint8_t table);
AircraftType adslToNmeaAircraft(uint8_t category);
bool countingNeighbours();
Radio::Mode wantedRxMode();
unsigned trackedCount();
nmea::Own ownPosition();
void emitSentence(const char* line, size_t len);
void reportTraffic(const Traffic& t);
void reportWeather(const Weather& w);
void replayReceptions();
void continueReplay();
void debugRx(Radio::Mode mode, bool upper, uint32_t heardMs, int16_t rssi);
void pollRadio();
void handleRxFrame(Radio::Mode mode, const uint8_t* frame, size_t len, int16_t rssi);
void sendRxStatus();

// ---- bench.cpp ----------------------------------------
#if BENCH_KEYS
extern int8_t flarmFormatOverride;
extern uint32_t benchPressMs;
extern uint32_t benchPressFor;
extern bool showGsv;
extern uint8_t fakeNeighbours;
#endif
void injectTestFrames();
void scanForPulses();
void debugCommands();
void debugCommands();

// ---- main.cpp ----------------------------------------
extern Radio radio;
extern neighbours::Listener fanetNeighbours;
extern timing::SecondClock utcClock;
extern uint32_t lastMotionMs;
extern uint32_t txFlashMs;
extern bool forceAir;
const char *resultName(Radio::Result r);
void debugTx(const char *what, Radio::Result r, uint32_t startMs);
bool sendAsAirborne();
bool motionSensing();
bool motionActive();
bool idleTrackingDue(uint32_t lastMs);
float reportedClimb();
bool reportedClimbValid();
void flashTx();
void sendFanet();
proto::flarm::Aircraft flarmAircraft(uint8_t fanetType);
bool slottedReady();
void sendFlarmIn(bool upper);
void sendFlarm();
proto::ads_l::Aircraft adslCategory(uint8_t fanetType);
uint8_t adslTimestamp(uint32_t utcSeconds, int centiseconds);
bool adslFixFresh();
void buildAdslFrame(uint8_t frame[proto::ads_l::kFrameBytes]);
bool adslDue(uint32_t lastIdleMs);
void sendAdsl();
void sendAdslLdr();
void checkAutoOff();
void sendSensorSentences();
void varioTick();
void fillStatus(LiveStatus& st);
void onAuthPrompt();
void onAuthExpired();
void onConfigChanged();
void onBeepRequest(uint8_t volume);
void onForceAir(bool on);
void printBanner();
void debugStatus();
void retryRadio();

}  // namespace app

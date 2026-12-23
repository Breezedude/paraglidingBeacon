// ===========================================================================
//  Breezedude Beacon for the SenseCAP T1000-E and the MeshTracker X1
// ---------------------------------------------------------------------------
//  Transmits FANET, FLARM and ADS-L position reports, streams NMEA over
//  Bluetooth LE, can sound vario tones, and is configured entirely from a
//  browser. One firmware for both boards, which it tells apart at start, see
//  board.h. The USB serial
//  port is diagnostic output only.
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
#include "app.h"

namespace app {

constexpr Note kTuneBeep[]    = {{1400, 180}};

Radio       radio;

uint32_t lastTrackingMs = 0;
uint32_t lastNameMs     = 0;
neighbours::Listener fanetNeighbours;
bool     nameSent       = false;   // since switching on
uint32_t lastStatusMs   = 0;
uint32_t lastMotionMs   = 0;
uint32_t txFlashMs      = 0;

// Where in the UTC second we are, estimated from the arrival of the GNSS
// report, and one timer per transmission that has to hit a slot.
timing::SecondClock utcClock;
timing::SlotTimer   fanetSlot;
timing::SlotTimer   flarmSlot;
timing::SlotTimer   flarmUpperSlot;
timing::SlotTimer   adslSlot;
timing::SlotTimer   ldrSlot;

// ADS-L alternates between its two channels from one frame to the next.
bool adslUpperChannel = false;

// Last idle (no-motion) tracking emission per protocol; see idleTrackingDue().
uint32_t lastIdleFlarmMs = 0;
uint32_t lastIdleFlarmUpperMs = 0;
uint32_t lastIdleAdslMs  = 0;
uint32_t lastIdleLdrMs   = 0;

const char *resultName(Radio::Result r) {
  switch (r) {
    case Radio::Result::Sent:     return "sent";
    case Radio::Result::NoBudget: return "nobudget";
    case Radio::Result::Busy:     return "busy";
    default:                      return "FAILED";
  }
}

// One line per transmission attempt: where in the second it started by this
// device's own clock, how long the radio was occupied, and what came of it.
void debugTx(const char *what, Radio::Result r, uint32_t startMs) {
  if (!debugOpen()) return;
  debugLine("tx %s %s at %lu took %lu radio %d setup %lu listen %lu air %lu", what,
            resultName(r), (unsigned long)utcClock.msIntoSecond(startMs),
            (unsigned long)(millis() - startMs), radio.lastStatus(),
            (unsigned long)radio.lastSetupUs(), (unsigned long)radio.lastListenUs(),
            (unsigned long)radio.lastTxUs());
}

// Debugging aid, switched from the page: transmit as if flying, so that
// receivers which hide aircraft on the ground can be tested on the ground. Not
// stored, so it ends with the next restart or when the device is switched off.
bool forceAir = false;

// What is transmitted, as opposed to what the detector found.
bool sendAsAirborne() { return forceAir || flightState.airborne(); }

uint8_t lowVoltageStrikes = 0;
bool    lastFrameWasV7    = false;

// How often a device that is lying still still transmits.
constexpr uint32_t kIdleTrackingMs = 10000;

// Whether anything can tell movement: the T1000-E's accelerometer, or on the
// X1 the IMU or, until that is fitted, the barometer.
bool motionSensing() { return accel.ok() || varioSensors.motionOk(); }

// Movement, as far as it can be told without a GNSS fix: either nothing can
// sense it, or something reported motion within the last fifteen seconds.
// Transmitting as if flying means at the full rate, too.
bool motionActive() {
  return forceAir || !motionSensing() || (millis() - lastMotionMs < 15000UL);
}

// While the device lies still it still reports, just rarely, so a pilot on the
// ground stays visible without occupying the band. Only asked here; the time
// is noted once the frame has actually been dealt with, so one that had to
// wait for the channel keeps its turn.
//
// The time noted is the start of that second, see timing::intervalStart(), and
// the question comes at the moment picked within a later one: half a second
// of margin, so that a clock corrected by a few milliseconds does not make
// the frame a second late.
bool idleTrackingDue(uint32_t lastMs) {
  return millis() - lastMs >= kIdleTrackingMs - 500;
}

// The climb rate to report and to play: the barometer's once it has settled,
// otherwise the one derived from the GNSS altitude.
float reportedClimb() {
  return varioSensors.climbValid() ? varioSensors.climbMs() : gnssFilter.position().climbRate;
}

bool reportedClimbValid() { return varioSensors.climbValid() || haveFix(); }

// ---------------------------------------------------------------------------
//  Transmission
// ---------------------------------------------------------------------------
void flashTx() { txFlashMs = millis(); }

void sendFanet() {
  // Without a live fix there is no position worth transmitting. Sending the
  // last known one would put the aircraft somewhere it is not, which is worse
  // than being absent from the network.
  if (!cfg.fanetOn || !radio.ready() || !haveFix()) return;

  const gnss::Position& fix = gnssFilter.position();

  const proto::fanet::Identity id{cfg.vendorId, cfg.deviceId};
  const uint32_t now = millis();

  // Full cadence while moving; one frame every ten seconds while lying still,
  // so a resting pilot stays visible without flooding the band. In a busy sky
  // the interval grows, as FANET asks, see airtime::fanetStretch().
  // From the neighbours counted where there is a count, and from the load
  // the slotted protocols find, whichever asks for more.
  const bool    counted = fanetNeighbours.known();
  const uint8_t nearby  = counted ? fanetNeighbours.count(now) : 0;
  const uint8_t stretch = std::max(airtime::fanetStretch(radio.loadPercent()),
                                   neighbours::stretch(nearby, airtime::kStretchMax));
  const uint32_t trackingMs = uint32_t(cfg.trackMs) * stretch;
  const bool trackingDue = (now - lastTrackingMs) >=
      (motionActive() ? trackingMs : std::max(trackingMs, kIdleTrackingMs));
  // The first one as soon as there is a position: counted from switching on,
  // a pilot with a long interval would stay nameless for that long.
  const bool nameDue = cfg.nameMs && cfg.pilot[0] &&
                       (!nameSent || (now - lastNameMs) >= cfg.nameMs);
  if (!trackingDue && !nameDue) return;

  // LoRa has no slots of its own, but the radio is shared: a frame started at
  // the wrong moment would still be on the air when a FLARM or ADS-L slot
  // comes up. One frame per second, in the stretch that is free of both.
  if (!fanetSlot.due(utcClock, timing::kFanetWindow, now, uint32_t(random(0x7FFFFFFF)))) return;

  // Large enough for any of the three frames below.
  constexpr size_t kFrameMax =
      std::max({proto::fanet::kNameMaxBytes, proto::fanet::kTrackingBytes,
                proto::fanet::kGroundBytes});
  uint8_t frame[kFrameMax];
  size_t  len = 0;

  if (nameDue) {
    len = proto::fanet::buildName(id, cfg.pilot, frame);
  } else if (sendAsAirborne()) {
    proto::fanet::State s;
    s.latitude       = fix.latitude;
    s.longitude      = fix.longitude;
    s.altitude       = fix.altitude;
    s.groundSpeed    = fix.groundSpeed * 3.6f;      // m/s to km/h
    s.climbRate      = reportedClimb();
    s.track          = fix.track;
    s.aircraft       = proto::fanet::Aircraft(cfg.acType);
    s.onlineTracking = cfg.online;
    len = proto::fanet::buildTracking(id, s, frame);
  } else {
    // On the ground there is no aircraft to report: no altitude, no
    // velocity, no category. Ground tracking says where we are and what we
    // are doing, and receivers show it as a walker rather than as traffic.
    len = proto::fanet::buildGround(id, fix.latitude, fix.longitude,
                                    proto::fanet::Ground::Walking, cfg.online, frame);
  }

  radio.setFanetCodingRate(neighbours::codingRate(counted, nearby));
  const uint32_t txStartMs = millis();
  const Radio::Result r = radio.sendFanet(frame, len);
  debugTx("fanet", r, txStartMs);
  if (r == Radio::Result::Busy) {
    fanetSlot.defer(utcClock, timing::kFanetWindow, millis(), radio.retryDelayMs());
    return;
  }
  // Over budget, the frame stays due and is tried again in a later second.
  if (r == Radio::Result::NoBudget) return;

  // Due again before the window opens, so the moment is picked from all of it.
  if (nameDue) { lastNameMs = timing::intervalStart(utcClock, now); nameSent = true; }
  else         lastTrackingMs = timing::intervalStart(utcClock, now);
  if (r == Radio::Result::Sent) flashTx();
}

proto::flarm::Aircraft flarmAircraft(uint8_t fanetType) {
  using A = proto::flarm::Aircraft;
  switch (fanetType) {
    case 1:  return A::Paraglider;
    case 2:  return A::HangGlider;
    case 3:  return A::Balloon;
    case 4:  return A::Glider;
    case 5:  return A::Powered;
    case 6:  return A::Helicopter;
    case 7:  return A::Uav;
    default: return A::Unknown;
  }
}

// What FLARM and ADS-L need before a frame: the radio, a live position, and
// the time, which keys the one and stamps the other. A wrong clock is as
// useless to a receiver as a wrong position.
bool slottedReady() {
  return radio.ready() && haveFix() && gps.date.isValid() && gps.time.isValid();
}

// What every slotted frame goes through after the attempt. False when it
// found the channel in use and waits for another try inside its window; true
// when the second is dealt with, whatever came of it.
bool slottedDone(const char* what, Radio::Result r, uint32_t startMs, timing::SlotTimer& slot,
                 const timing::Window& window, uint32_t& lastIdle) {
  debugTx(what, r, startMs);
  if (r == Radio::Result::Busy &&
      slot.defer(utcClock, window, millis(), radio.retryDelayMs())) return false;
  lastIdle = timing::intervalStart(utcClock, millis());
  if (r == Radio::Result::Sent) flashTx();
  return true;
}

// One FLARM frame, in the first slot on 868.2 MHz or the second on 868.4.
void sendFlarmIn(bool upper) {
  if (!cfg.flarmOn || !slottedReady()) return;

  // Once per second in each slot, at a random moment inside it. Receivers are
  // on each frequency only for that part of the second.
  const timing::Window& window = upper ? timing::kFlarmUpperWindow : timing::kFlarmWindow;
  timing::SlotTimer& slot = upper ? flarmUpperSlot : flarmSlot;
  uint32_t& lastIdle = upper ? lastIdleFlarmUpperMs : lastIdleFlarmMs;
  const uint32_t now = millis();
  if (!slot.due(utcClock, window, now, uint32_t(random(0x7FFFFFFF)))) return;

  // Full cadence while moving; one frame every ten seconds while lying still.
  if (!motionActive() && !idleTrackingDue(lastIdle)) return;

  // The frame is keyed with its second, which comes from the receiver's last
  // report: see timing::flarmKeySecond().
  uint32_t keySecond = 0;
  if (!timing::flarmKeySecond(gnssUnixTime(), int32_t(lastFixMs - utcClock.secondStart(now)),
                              upper, keySecond)) return;

  const gnss::Position& fix = gnssFilter.position();

  proto::flarm::State s;
  s.latitude    = fix.latitude;
  s.longitude   = fix.longitude;
  s.altitude    = fix.altitude + geoidM;
  s.groundSpeed = fix.groundSpeed;
  s.climbRate   = reportedClimb();
  s.track       = fix.track;
  s.airborne    = sendAsAirborne();
  s.address     = (uint32_t(cfg.flarmVendor) << 16) | cfg.flarmDevId;
  s.aircraft    = flarmAircraft(cfg.acType);
  s.utcSeconds  = keySecond;

  // Alternating keeps receivers that only understand the older format served,
  // see proto::flarm::alternateFormat().
#if BENCH_KEYS
  const uint8_t wanted = flarmFormatOverride >= 0 ? uint8_t(flarmFormatOverride) : cfg.flarmProto;
#else
  const uint8_t wanted = cfg.flarmProto;
#endif
  proto::flarm::Format fmt;
  if      (wanted == 6) fmt = proto::flarm::Format::V6;
  else if (wanted == 7) fmt = proto::flarm::Format::V7;
  else fmt = proto::flarm::alternateFormat(s.utcSeconds, upper);
  lastFrameWasV7 = (fmt == proto::flarm::Format::V7);

  uint8_t frame[proto::flarm::kFrameBytes];
  proto::flarm::buildFrame(s, fmt, frame);

  const uint32_t txStartMs = millis();
  const Radio::Result r = radio.sendFlarm(frame, sizeof(frame), upper);
  slottedDone(upper ? (lastFrameWasV7 ? "flarm7-upper" : "flarm6-upper")
                    : (lastFrameWasV7 ? "flarm7" : "flarm6"),
              r, txStartMs, slot, window, lastIdle);
}

void sendFlarm() {
  sendFlarmIn(false);
  sendFlarmIn(true);
}

// ADS-L category (spec G.1.3) for the FANET aircraft type from the config,
// following the same semantics as the OGN mapping in the reference impl.
proto::ads_l::Aircraft adslCategory(uint8_t fanetType) {
  using A = proto::ads_l::Aircraft;
  switch (fanetType) {
    case 1:  case 2: return A::HangGliderParaglider;
    case 3:           return A::LighterThanAir;
    case 4:           return A::Glider;
    case 5:           return A::LightFixedWing;
    case 6:           return A::Rotorcraft;
    case 7:           return A::UasOpen;
    default:          return A::None;
  }
}

// Quarter seconds since the full hour, modulo 60, of the position's fix
// (spec G.1.1). Values 60..63 are forbidden, so the count wraps at 60.
uint8_t adslTimestamp(uint32_t utcSeconds, int centiseconds) {
  return uint8_t(((utcSeconds % 3600UL) * 4UL + uint32_t(centiseconds) / 25U) % 60UL);
}

// A position may go out in ADS-L for this long after its fix (spec G.1.16).
// The sentence arrives some 45 ms after the fix, see slot_clock.h.
constexpr uint32_t kAdslMaxAgeMs = 500;

bool adslFixFresh() {
  // A receiver that ignores the request for four fixes a second only ever has
  // old positions in the slots. Sending them anyway is the lesser evil than
  // not appearing in ADS-L at all; the status field gHz says which it is.
  if (millis() - lastSubSecondFixMs > 5000) return true;
  return millis() - lastFixMs + utcClock.latencyMs() <= kAdslMaxAgeMs;
}

// The traffic frame for the position as it is now. The same 24 bytes go out
// on every ADS-L channel.
void buildAdslFrame(uint8_t frame[proto::ads_l::kFrameBytes]) {
  const gnss::Position& fix = gnssFilter.position();

  proto::ads_l::State s;
  s.latitude    = fix.latitude;
  s.longitude   = fix.longitude;
  s.altitude    = fix.altitude + geoidM;
  s.groundSpeed = fix.groundSpeed;
  s.climbRate   = reportedClimb();
  s.track       = fix.track;
  s.addressTable = cfg.adslTable;
  s.address      = cfg.adslAddr ? cfg.adslAddr
                                : (uint32_t(cfg.flarmVendor) << 16) | cfg.flarmDevId;
  s.aircraft    = uint8_t(adslCategory(cfg.acType));
  s.timestamp   = adslTimestamp(gnssUnixTime(), gps.time.centisecond());
  if (gps.hdop.isValid() && gps.hdop.value() > 0) {
    s.horizontalAccuracy = proto::ads_l::horizontalAccuracyCode(
        proto::ads_l::hfomFromHdop(float(gps.hdop.hdop())));
  }
  s.flightState = sendAsAirborne() ? 2 : 1;   // spec G.1.2

  proto::ads_l::buildFrame(s, frame);
}

// Full cadence while flying and moving; on the ground once every ten seconds,
// which the spec asks for (G.1.16) whether the pilot walks or not.
bool adslDue(uint32_t lastIdleMs) {
  if ((!motionActive() || !sendAsAirborne()) && !idleTrackingDue(lastIdleMs)) return false;
  return adslFixFresh();
}

void sendAdsl() {
  if (!cfg.adslOn || !slottedReady()) return;

  // The two channels take turns, and each belongs to a different slot: the
  // upper one to the first, the lower one to the second, which is the reverse
  // of FLARM and what receivers that hop between them expect. A clock that
  // runs from the pulse line can use more of the second slot.
  const uint32_t now = millis();
  const timing::Window& window =
      adslUpperChannel         ? timing::kAdslUpperWindow
      : utcClock.precise(now)  ? timing::kAdslLowerWindowPrecise
                               : timing::kAdslLowerWindow;
  if (!adslSlot.due(utcClock, window, now, uint32_t(random(0x7FFFFFFF)))) return;
  if (!adslDue(lastIdleAdslMs)) return;

  uint8_t frame[proto::ads_l::kFrameBytes];
  buildAdslFrame(frame);

  const Radio::Result r = radio.sendAdsl(frame, sizeof(frame), adslUpperChannel);
  if (slottedDone(adslUpperChannel ? "adsl-upper" : "adsl-lower", r, now, adslSlot, window,
                  lastIdleAdslMs)) {
    adslUpperChannel = !adslUpperChannel;
  }
}

// The same frame on the low data rate channel in the O-band. Independent of
// the two channels above: either can be switched on without the other.
void sendAdslLdr() {
  if (!cfg.adslLdrOn || !slottedReady()) return;

  if (!ldrSlot.due(utcClock, timing::kAdslLdrWindow, millis(),
                   uint32_t(random(0x7FFFFFFF)))) return;
  if (!adslDue(lastIdleLdrMs)) return;

  uint8_t frame[proto::ads_l::kFrameBytes];
  buildAdslFrame(frame);

  const uint32_t txStartMs = millis();
  const Radio::Result r = radio.sendAdslLdr(frame, sizeof(frame));
  slottedDone("adsl-ldr", r, txStartMs, ldrSlot, timing::kAdslLdrWindow, lastIdleLdrMs);
}

// ---------------------------------------------------------------------------
//  Automatic shutdown
// ---------------------------------------------------------------------------
void checkAutoOff() {
  // Debounced over three measurements: the supply dips briefly during
  // transmission and a single reading must not switch the device off.
  static uint32_t judgedSampleMs = 0;
  if (batteryValid && batterySampledMs != judgedSampleMs) {
    judgedSampleMs = batterySampledMs;
    if (batteryBelowCutoff()) {
      if (++lowVoltageStrikes >= 3) {
        feel(haptic::Effect::Off);
        melodyLowBattery();
        enterSystemOff();
      }
    } else {
      lowVoltageStrikes = 0;
    }
  }

  // Only active while a sensor actually answers. A silent sensor looks like
  // no movement and must never shut the device down by itself.
  //
  // Without an accelerometer or IMU the barometer stands in, and it cannot
  // see walking on level ground; there the GNSS speed does. Both are read
  // every pass so that neither holds its movement over to the next.
  bool moved = accel.ok() && accel.motionSince();
  if (varioSensors.motionSince()) moved = true;
  if (!accel.ok() && !varioSensors.hasImu() && haveFix() &&
      gnssFilter.position().groundSpeed > 1.0f) {
    moved = true;
  }
  if (moved) lastMotionMs = millis();

  if (cfg.autoOffMin && motionSensing()) {
    if (millis() - lastMotionMs >= uint32_t(cfg.autoOffMin) * 60000UL) {
      shutdownIndication();
      enterSystemOff();
    }
  }
}

// ---------------------------------------------------------------------------
//  Vario
// ---------------------------------------------------------------------------
//  Flight software takes pressure and climb from $LK8EX1, ten times a second,
//  which is what external varios send. Only with a barometer: without one
//  there is nothing the phone does not know already from the GNSS stream.
//  With an IMU, attitude and acceleration follow in $PCPROBE five times a
//  second. That sentence is LK8000's; XCTrack accepts it, but what it does
//  with it is not documented, so it is experimental here.
void sendSensorSentences() {
  static uint32_t lastBaroMs = 0, lastAttitudeMs = 0;
  const uint32_t now = millis();
  const int battery = batteryValid ? int(batteryPercent(batteryVolts)) : -1;
  char line[100];

  if (varioSensors.climbValid() && now - lastBaroMs >= 100) {
    lastBaroMs = now;
    nmea::Barometric b;
    b.pressureValid    = true;
    b.pressurePa       = varioSensors.pressurePa();
    b.altitudeM        = varioSensors.pressureAltitudeM();
    b.climbValid       = true;
    b.climbMs          = varioSensors.climbMs();
    b.temperatureValid = true;
    b.temperatureC     = varioSensors.temperatureC();
    b.batteryPercent   = battery;
    emitSentence(line, nmea::buildLk8ex1(line, sizeof(line), b));
  }

  if (varioSensors.attitudeValid() && now - lastAttitudeMs >= 200) {
    lastAttitudeMs = now;
    nmea::Attitude a;
    varioSensors.attitude(a.q);
    varioSensors.accelG(a.accelG);
    a.temperatureC   = varioSensors.temperatureC();
    a.batteryPercent = battery;
    emitSentence(line, nmea::buildPcprobe(line, sizeof(line), a));
  }
}

void varioTick() {
  // A melody has the buzzer. The vario tone starts afresh after it, since the
  // melody has left the buzzer in a state the vario did not set.
  static bool gaveWay = false;
  if (tunePlaying()) {
    gaveWay = true;
    return;
  }
  if (gaveWay) {
    gaveWay = false;
    varioSound.stop();
  }
  if (!cfg.vario) return;
  varioSound.tick(reportedClimb(), reportedClimbValid(), flightState.airborne(), cfg.buzzerVol);
}

// ---------------------------------------------------------------------------
//  Callbacks for the BLE layer
// ---------------------------------------------------------------------------
void fillStatus(LiveStatus& st) {
  st.fix        = haveFix();
  st.sats       = satsInView();
  st.satsUsed   = gps.satellites.isValid() ? uint8_t(gps.satellites.value()) : 0;
  st.neighbours      = fanetNeighbours.count(millis());
  st.listenLevel     = uint8_t(fanetNeighbours.level());
  st.neighboursKnown = fanetNeighbours.known();
  const gnss::Position& fix = gnssFilter.position();
  st.lat        = fix.latitude;
  st.lon        = fix.longitude;
  st.altM       = fix.altitude;
  st.speedKmh   = fix.groundSpeed * 3.6f;
  st.climbMs    = reportedClimb();
  st.headingDeg = fix.track;
  st.battV      = batteryVolts;
  st.battPct    = batteryPercent(st.battV);
  st.charging   = usbPresent();
  st.fanetTx    = radio.fanetCount();
  st.flarmTx    = radio.flarmCount();
  st.adslTx     = radio.adslCount();
  st.ldrTx      = radio.ldrCount();
  st.txSkipped  = radio.skippedCount();
  st.txBusy     = radio.busyCount();
  st.load       = radio.loadPercent();
  st.flarmState = radio.lastStatus();
  st.flarmV7    = lastFrameWasV7;
  st.motionOk   = motionSensing();
  st.noMotionS  = (millis() - lastMotionMs) / 1000UL;
  st.radioOk    = radio.ready();
  st.forceAir   = forceAir;
  st.utc        = gnssUnixTime();
  st.gnssHz     = (lastSubSecondFixMs && millis() - lastSubSecondFixMs < 5000) ? 4 : 1;
  st.geoidM     = geoidM;
  st.hasPps     = board().gnssPps != kNoPin;
  st.ppsState   = uint8_t(utcClock.pulseState(millis()));
  st.reportLagMs = utcClock.reportLagMs();
  st.board      = board().name;
  st.baro       = varioSensors.hasBaro();
  st.haptic      = haptic::present();
  st.chargeState = chargeState();
  st.imu        = varioSensors.hasImu();
  st.mag        = varioSensors.hasMag();
  st.flashBytes = boardFlashBytes();
}

// A client that has not been confirmed is asking to configure the device.
// This has to be noticeable without looking at the device, and it repeats: the
// prompt fires once per connection, so a pilot who missed it simply reconnects.
void onAuthPrompt() {
  // A client that keeps trying would otherwise have the device beeping
  // continuously. The prompt is rate limited; the LED keeps signalling for as
  // long as one is waiting.
  static uint32_t lastPromptMs = 0;
  const uint32_t now = millis();
  if (lastPromptMs && now - lastPromptMs < 10000) return;
  lastPromptMs = now;
  melodyAskPairing();
}

// Nobody pressed the button in time. The tone says that the request is gone
// and a press means what it usually means again.
void onAuthExpired() { melodyRefuse(); }

void onConfigChanged() {
  // Switched on from the page: the same trial as with the button.
  if (cfg.vario != varioApplied) {
    if (cfg.vario) varioSound.startTrial();
    else           varioSound.stop();
    varioApplied = cfg.vario;
  }
  radio.setTxPower(cfg.txPower);
  radio.setAccess(cfg.lbt, cfg.flarmOn, cfg.adslOn);
  radio.listen(wantedRxMode());
}
void onBeepRequest(uint8_t volume) { tunePlay(kTuneBeep, 1, volume); }
void onForceAir(bool on) { forceAir = on; }

// What the device is, for whoever opens the serial port. Printed at start, and
// again whenever a terminal opens the port, since nobody is listening yet at
// start.
void printBanner() {
  const uint8_t *reply = boardRadioReply();
  const bool motionOk = motionSensing();
  Serial.printf("\r\n=== Breezedude Beacon %s ===\r\n", FW_VERSION);
  Serial.printf("Board    : %s (radio reply %02X %02X %02X %02X %02X)\r\n", board().name,
                reply[0], reply[1], reply[2], reply[3], reply[4]);
  Serial.printf("Flash    : %lu bytes\r\n", (unsigned long)boardFlashBytes());
  Serial.printf("Sensors  : accel %s, baro %s, imu %s, mag %s\r\n", accel.ok() ? "yes" : "no",
                varioSensors.hasBaro() ? "yes" : "no", varioSensors.hasImu() ? "yes" : "no",
                varioSensors.hasMag() ? "yes" : "no");
  Serial.printf("BLE name : BreezedudeBeacon-%04X\r\n", cfg.deviceId);
  Serial.printf("Radio    : %s (status %d)\r\n",
                radio.ready() ? "ok" : "FAILED", radio.lastStatus());
  Serial.printf("Motion   : %s, auto-off %s, cutoff %u mV\r\n",
                motionOk ? "ok" : "NOT FOUND (motion auto-off disabled)",
                (cfg.autoOffMin && motionOk) ? "on" : "off", cfg.lowVoltMv);
  Serial.printf("Transmit : fanet %d, flarm %d, adsl %d, ldr %d, lbt %d, power %d dBm\r\n",
                cfg.fanetOn, cfg.flarmOn, cfg.adslOn, cfg.adslLdrOn, cfg.lbt, cfg.txPower);
  Serial.printf("Reset    : reason %08lX, stage %02X\r\n", (unsigned long)readResetReason(),
                stageKept);
  if (hungStage != Stage::None) {
    Serial.printf("Watchdog : the last start hung in '%s', %u in a row\r\n",
                  stageName(hungStage), unsigned(hungCount));
  }
  if (skipStage != Stage::None) {
    Serial.printf("Skipped  : %s, because the start hung there twice\r\n", stageName(skipStage));
  }
  Serial.printf("Receive  : %s\r\n", !cfg.rxOn ? "off" : cfg.rxProto == 1 ? "fanet"
                                    : cfg.rxProto == 2 ? "adsl" : "flarm");
  char setup[160];
  formatGnssSetup(setup, sizeof(setup));
  Serial.printf("GNSS     : %s, setup %s\r\n",
                gnssPhase == GnssPhase::Running ? "running" : "starting", setup);
  Serial.printf("In view  : %u", unsigned(satsInView()));
  for (uint8_t s = 0; s < SatsInView::kSystems; ++s) {
    const unsigned n = satsView.count(s, millis());
    if (n) Serial.printf(", %s %u", SatsInView::name(s), n);
  }
  Serial.printf("\r\n");
#if BENCH_KEYS
  Serial.printf("Bench    : keys enabled (? lists them), NOT A RELEASE BUILD\r\n");
#endif
}

// Once a second while a terminal is listening.
void debugStatus() {
  static bool wasOpen = false;
  const bool open = debugOpen();
  if (open && !wasOpen) printBanner();
  wasOpen = open;
  if (!open) return;

  const uint32_t now = millis();
  const gnss::Position& fix = gnssFilter.position();
  debugLine("st fix %d sat %u/%u hdop %.1f ghz %u sync %d pps %u air %d moving %d bat %.2f "
            "alt %.0f spd %.1f clb %.1f tx %lu/%lu/%lu/%lu skip %lu busy %lu rxerr %lu load %u nb %u lvl %u airtime %ld",
            haveFix(), gps.satellites.isValid() ? unsigned(gps.satellites.value()) : 0U,
            unsigned(satsInView()), gps.hdop.isValid() ? gps.hdop.hdop() : 0.0,
            (lastSubSecondFixMs && now - lastSubSecondFixMs < 5000) ? 4U : 1U,
            utcClock.synced(now), unsigned(utcClock.pulseState(now)), sendAsAirborne(),
            motionActive(), double(batteryVolts),
            double(fix.altitude), double(fix.groundSpeed), double(fix.climbRate),
            (unsigned long)radio.fanetCount(), (unsigned long)radio.flarmCount(),
            (unsigned long)radio.adslCount(), (unsigned long)radio.ldrCount(),
            (unsigned long)radio.skippedCount(), (unsigned long)radio.busyCount(),
            (unsigned long)radio.rxStartFailures(),
            unsigned(radio.loadPercent()), unsigned(fanetNeighbours.count(now)),
            unsigned(fanetNeighbours.level()),
            (long)radio.airtimeLeftMs());
}

// A radio that did not start is asked again every ten seconds. It used to be
// asked once: a chip that was slow at that one moment left the beacon silent
// until it was switched off and on, with nothing to show for it.
void retryRadio() {
  static uint32_t lastTryMs = 0;
  if (radio.ready() || skipping(Stage::Radio) || millis() - lastTryMs < 10000) return;
  lastTryMs = millis();
  const bool ok = radio.begin(cfg.txPower);
  radio.setAccess(cfg.lbt, cfg.flarmOn, cfg.adslOn);
  debugLine("radio start tried again: %s (status %d)", ok ? "ok" : "failed", radio.lastStatus());
}

}  // namespace app

using namespace app;

// The part of the start that runs has taken too long, see stageTimer().
extern "C" void TIMER4_IRQHandler(void) { NVIC_SystemReset(); }

// ===========================================================================
void setup() {
  // Before anything else: several pins mean different things on the two
  // boards, and the radio is the one part that can say which this is.
  stageBegin();
  boardDetect();
  boardInit();
  utcClock.setLatencyMs(board().gnssLatencyMs);
  watchdogStart();

  enterStage(Stage::Config);
  cfgSetDefaults();
  cfgLoad();

  // A power-off that did not take effect on the last run, before anything else
  // gets a chance to enable the SoftDevice again.
  if (NRF_POWER->GPREGRET == kPowerOffRetryMagic) {
    NRF_POWER->GPREGRET = 0;
    retryPowerOff();
  }

  Serial.begin(115200);
  buzzerInit();
  stageReport();

  // Devices whose clocks agree must not pick the same moment in a slot, so the
  // sequence starts somewhere else on every unit.
  randomSeed(NRF_FICR->DEVICEID[0] ^ NRF_FICR->DEVICEID[1] ^ micros());

  // Refuse to start on an empty battery, before asking for the wake gesture.
  enterStage(Stage::Battery);
  measureBattery();
  if (batteryBelowCutoff()) {
    melodyRefuse();
    enterSystemOff();
  }

  // Whatever restarted the chip, the device comes back in the state it was
  // in. Only the button switches it on.
  const uint32_t reason = readResetReason();
  if (reason & POWER_RESETREAS_OFF_Msk) {
    // The button woke it from system-off.
    confirmWake();
  } else if (reason & POWER_RESETREAS_VBUS_Msk) {
    // A cable was plugged into a device that was switched off.
    chargingIdle(true);
  } else if (!cfgPowerIntent()) {
    // Off before the restart. A reset with no reason recorded is a power-up,
    // which is how plugging in or pulling out a cable can arrive; any other
    // reason is the firmware's own, such as switching off while charging.
    if (usbPresent()) chargingIdle(reason == 0);
    else              enterSystemOff();
  }
  // On from here, until switched off.
  cfgSetPowerIntent(true);

  // The accelerometer is the T1000-E's. The X1 has none, and its bus is
  // better not asked for parts that are not there.
  enterStage(Stage::Sensors);
  if (!skipping(Stage::Sensors)) {
    i2cStart();
    if (board().id == BoardId::T1000E) accel.begin();
    varioSensors.begin();
    hapticStart();
  }
  varioSound.begin();
  // Already on at power-up: the trial says so, as switching it on would.
  varioApplied = cfg.vario;
  if (cfg.vario) varioSound.startTrial();
  lastMotionMs = millis();

  enterStage(Stage::Radio);
  if (!skipping(Stage::Radio)) radio.begin(cfg.txPower);
  radio.setAccess(cfg.lbt, cfg.flarmOn, cfg.adslOn);

  // The name lives in the scan response, which has its own 31 byte budget, so
  // 21 characters plus the two byte header fit comfortably.
  char name[32];
  snprintf(name, sizeof(name), "BreezedudeBeacon-%04X", cfg.deviceId);
  enterStage(Stage::Bluetooth);
  bleBegin(name);
  bleSetStatusProvider(fillStatus);
  bleSetConfigChangedCb(onConfigChanged);
  bleSetAuthPromptCb(onAuthPrompt);
  bleSetAuthExpiredCb(onAuthExpired);
  bleSetReplayCb(replayReceptions);
  bleSetBeepCb(onBeepRequest);
  bleSetForceAirCb(onForceAir);

  if (!wakeConfirmed) {
    digitalWrite(board().ledGreen, HIGH);
    feel(haptic::Effect::On);
    melodyOn();
  }
  digitalWrite(board().ledGreen, LOW);

  printBanner();

  // Last, because it has to be talked to at once: see GnssPhase.
  enterStage(Stage::Gnss);
  if (!skipping(Stage::Gnss)) gnssStart();

  enterStage(Stage::Loop);
}

// ---------------------------------------------------------------------------
void loop() {
  watchdogFeed();
  tuneTick();
  stageTick();
  pollGnss();
  gnssTick();
  batteryTick();
  blePoll();
  continueReplay();
  handleButton();
  debugCommands();
  // Before the senders: a frame that has come in is read out first, since
  // transmitting clears it.
  pollRadio();
  sendFanet();
  sendFlarm();
  sendAdsl();
  sendAdslLdr();
  sendRxStatus();
  varioSensors.poll();
  sendSensorSentences();
  varioTick();
  updateLeds();

  if (millis() - lastStatusMs >= 1000) {
    lastStatusMs = millis();
    bleSetBattery(batteryPercent(batteryVolts));
    bleSendStatus();
    debugStatus();
    checkAutoOff();
    retryRadio();

    // Changes are written once they have settled rather than only at the end
    // of the session, and the result is reported so a failure is visible in
    // the configuration page instead of being discovered at the next start.
    const CfgSaveResult saved = cfgSaveIfSettled();
    if (saved != CfgSaveResult::None) bleSendSaved(saved == CfgSaveResult::Ok);
  }

  // Let the processor sleep until the next tick. Without this the loop spins
  // flat out, which costs several milliamps for nothing: everything it polls
  // is either buffered or slower than a millisecond.
  delay(1);
}

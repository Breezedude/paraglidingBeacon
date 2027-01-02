// ===========================================================================
//  Receiving other aircraft and passing them on.
// ===========================================================================

#include "app.h"

namespace app {

// ADS-L uses its own category list, so map it onto the one the NMEA output
// expects. Several ADS-L categories have no counterpart and become unknown.
// The ADS-L address mapping table is wider than the three identifier types the
// data port sentence knows, so anything without a counterpart is reported as an
// unassigned address rather than claimed to be something it is not.
uint8_t adslToNmeaAddressType(uint8_t table) {
  switch (table) {
    case 5:  return 1;    // ICAO
    case 6:  return 2;    // FLARM
    default: return 0;    // OGN, FANET, manufacturer pages: no equivalent
  }
}

AircraftType adslToNmeaAircraft(uint8_t category) {
  switch (category) {
    case 1:  return AircraftType::Powered;        // light fixed wing
    case 2:  return AircraftType::Jet;            // small to heavy fixed wing
    case 3:  return AircraftType::Helicopter;
    case 4:  return AircraftType::Glider;
    case 5:  return AircraftType::Balloon;        // lighter than air
    case 6:  return AircraftType::Powered;        // ultralight
    case 7:  return AircraftType::Paraglider;     // hang glider or paraglider
    case 8:  return AircraftType::Parachute;
    case 10: return AircraftType::Helicopter;     // gyrocopter
    case 11:
    case 12:
    case 13: return AircraftType::Uav;
    // Added in Issue 2 of the specification.
    case 14: return AircraftType::Uav;            // model plane
    case 15: return AircraftType::Helicopter;     // heavy rotorcraft
    case 16: return AircraftType::HangGlider;
    case 17: return AircraftType::Powered;        // paramotor
    default: return AircraftType::Unknown;
  }
}

// ---------------------------------------------------------------------------
//  Receiving other aircraft
// ---------------------------------------------------------------------------
//  Only one protocol can be received at a time, because each uses a different
//  modem and there is one radio. Reception is off unless asked for: listening
//  keeps the receiver powered continuously and is the largest single draw on
//  this board.
//
//  Decoded aircraft are reported as the FLARM data port sentences, which is
//  what navigation applications understand regardless of how the frame
//  arrived. Weather stations have no standard sentence and use our own.

// An aircraft counts as in range for this long after its last position, for
// the status sentence.
constexpr uint32_t kTargetTimeoutMs = 20000;

// What was heard in the last minutes, so a client that connects a minute
// later starts with what is in the air rather than with an empty list. The
// count of aircraft in range comes from it as well.
rx::Cache rxCache;
uint32_t lastStatusSentenceMs = 0;
uint32_t rxFrameCount   = 0;
uint32_t rxDecodedCount = 0;

// Whether the neighbours can be counted at all: FANET is sent at its full
// rate, and the radio is not taken by listening for another protocol.
bool countingNeighbours() {
  if (!cfg.fanetOn || !radio.ready() || !motionActive()) return false;
  return cfg.rxOn ? cfg.rxProto == 1 : cfg.autoRx;
}

Radio::Mode wantedRxMode() {
  if (!cfg.rxOn) {
    return fanetNeighbours.listening() ? Radio::Mode::Fanet : Radio::Mode::None;
  }
  switch (cfg.rxProto) {
    case 1:  return Radio::Mode::Fanet;
    case 2:  return Radio::Mode::Adsl;
    default: return Radio::Mode::Flarm;
  }
}

unsigned trackedCount() { return rxCache.aircraftWithin(millis(), kTargetTimeoutMs); }

nmea::Own ownPosition() {
  nmea::Own own;
  own.valid = haveFix();
  if (own.valid) {
    const gnss::Position& fix = gnssFilter.position();
    own.latitude  = fix.latitude;
    own.longitude = fix.longitude;
    own.altitude  = fix.altitude;
    // The same answer every transmitted frame gives, not a guess from the
    // speed: soaring into wind is flying without ground speed.
    own.airborne  = sendAsAirborne();
  }
  return own;
}

void emitSentence(const char* line, size_t len) {
  if (len) bleWriteNmea(line, len);
}

void reportTraffic(const Traffic& t) {
  ++rxDecodedCount;
  rxCache.note(millis(), t);
  const unsigned tracked = trackedCount();

  char line[128];
  emitSentence(line, nmea::buildTraffic(line, sizeof(line), t, ownPosition()));
  bleSendTraffic(t, tracked);
}

void reportWeather(const Weather& w) {
  ++rxDecodedCount;
  rxCache.note(millis(), w);
  char line[160];
  emitSentence(line, nmea::buildWeather(line, sizeof(line), w));
  bleSendWeather(w);
}

// Everything heard in the last few minutes, sent to a client that has just
// arrived. Each report carries its real age, so nothing old is shown as if it
// had just come in.
//
// The cache holds more than the link takes in one go, so it is handed over a
// few entries at a time as the queue empties, see continueReplay().
unsigned replayNext      = rx::kMaxEntries;   // past the end: nothing to do
uint32_t replayStartedMs = 0;

void replayReceptions() {
  rxCache.expire(millis());
  replayNext      = 0;
  replayStartedMs = millis();
}

void continueReplay() {
  if (replayNext >= rxCache.capacity()) return;

  static uint32_t lastTryMs = 0;
  const uint32_t now = millis();
  if (now - lastTryMs < 20) return;
  lastTryMs = now;

  // A client that left in the middle has no queue to fill, which looks the
  // same as a full one. Given up on rather than retried forever.
  if (now - replayStartedMs > 5000) { replayNext = rxCache.capacity(); return; }

  // The most one entry produces: a position, a weather report and a name.
  constexpr size_t kEntryRoom = 512;
  // And room for an answer: the settings a client asks for while the replay
  // runs are some 450 bytes, and an answer that does not fit is dropped.
  constexpr size_t kReplyRoom = 640;
  const unsigned tracked = trackedCount();

  while (replayNext < rxCache.capacity() && bleEventRoom() >= kEntryRoom + kReplyRoom) {
    const rx::Entry& e = rxCache.at(replayNext++);
    if (!e.used) continue;
    const uint32_t age = (now - e.lastSeen) / 1000U;

    if (e.hasTraffic) bleSendTraffic(e.traffic, tracked, age);
    if (e.hasWeather) bleSendWeather(e.weather, age);
    // The name last: it is the one that means nothing on its own, and this way
    // it lands on an entry the client already has.
    if (e.hasName)    bleSendName(e.name, age);
  }
}

void handleRxFrame(Radio::Mode mode, const uint8_t* frame, size_t len, int16_t rssi);

// What handleRxFrame() made of the last frame, for the line on the USB port.
struct RxNote {
  const char* outcome = "";       // "ok", or why it was not used
  uint32_t    address = 0;        // the sender, where known
};
RxNote rxNote;

// One line per frame received for the pilot: protocol, frequency, when in the
// UTC second it was picked up (shortly after its end), sender, signal and
// whether it could be decoded.
void debugRx(Radio::Mode mode, bool upper, uint32_t heardMs, int16_t rssi) {
  if (!debugOpen()) return;
  const char* name = mode == Radio::Mode::Flarm ? "flarm"
                   : mode == Radio::Mode::Adsl  ? "adsl" : "fanet";
  const char* mhz  = (mode != Radio::Mode::Fanet && upper) ? "868.4" : "868.2";
  char at[12] = "-";
  if (utcClock.synced(heardMs)) {
    snprintf(at, sizeof(at), "%lu", (unsigned long)utcClock.msIntoSecond(heardMs));
  }
  char who[12] = "-";
  if (rxNote.address != 0) {
    snprintf(who, sizeof(who), "%06lX", (unsigned long)(rxNote.address & 0xFFFFFFUL));
  }
  debugLine("rx %s %s end %s ms %s %d dBm %s", name, mhz, at, who, int(rssi), rxNote.outcome);
}

void pollRadio() {
  fanetNeighbours.tick(millis(), countingNeighbours(), radio.loadPercent());
  // FLARM and ADS-L are received on the channel of the slot that is on. Without
  // the time there is nothing to decode a FLARM frame with anyway.
  if (utcClock.synced(millis())) {
    const uint32_t ms = utcClock.msIntoSecond(millis());
    radio.setRxUpper(radio.listening() == Radio::Mode::Adsl ? timing::adslRxUpper(ms)
                                                            : timing::flarmRxUpper(ms));
  }
#if BENCH_KEYS
  // Each pretended device sends every ten seconds, and is only heard while
  // the radio listens.
  static uint32_t lastFakeMs = 0;
  static uint8_t  nextFake   = 0;
  if (fakeNeighbours && millis() - lastFakeMs >= 10000u / fakeNeighbours) {
    lastFakeMs = millis();
    nextFake   = uint8_t((nextFake + 1) % fakeNeighbours);
    if (fanetNeighbours.listening()) fanetNeighbours.heard(0xFC0100u + nextFake, millis());
  }
#endif
  const Radio::Mode wanted = wantedRxMode();
  if (radio.listening() != wanted) {
    radio.listen(wanted);
    if (wanted == Radio::Mode::None) rxCache.clear();
  }
  if (wanted == Radio::Mode::None) return;

  // The longest LoRa frame: a FANET message can be that long, and whoever
  // sent it is a neighbour like any other.
  uint8_t frame[255];
  // The channel stays the same through poll(): a hop happens only above.
  const bool rxUpper = radio.rxUpper();
  const size_t len = radio.poll(frame, sizeof(frame));
  if (len == 0) return;
  const uint32_t heardMs = millis();

  // Every FANET frame begins with its type and the sender's address. Whoever
  // sent it is a neighbour, whatever the frame says.
  if (wanted == Radio::Mode::Fanet && len >= 4) {
    const bool own = frame[1] == cfg.vendorId &&
                     (uint16_t(frame[2]) | uint16_t(frame[3]) << 8) == cfg.deviceId;
    if (!own) {
      debugLine("fanet heard %02X:%02X%02X type %u, %d dBm", frame[1], frame[3], frame[2],
                unsigned(frame[0] & 0x3F), int(radio.lastRssi()));
      fanetNeighbours.heard(uint32_t(frame[1]) << 16 | uint32_t(frame[3]) << 8 | frame[2],
                            millis());
    }
  }
  // Listening to count is not the pilot asking for traffic.
  if (!cfg.rxOn) return;
  handleRxFrame(wanted, frame, len, radio.lastRssi());
  debugRx(wanted, rxUpper, heardMs, radio.lastRssi());
}

// A frame as the radio delivers it for the protocol it was listening for.
void handleRxFrame(Radio::Mode mode, const uint8_t* frame, size_t len, int16_t rssi) {
  ++rxFrameCount;
  rxNote = RxNote{"short", 0};

  switch (mode) {
    case Radio::Mode::Flarm: {
      if (len < proto::flarm::kFrameBytes) return;
      proto::flarm::Reference ref;
      ref.latitude   = gps.location.lat();
      ref.longitude  = gps.location.lng();
      ref.utcSeconds = gnssUnixTime();
      // Positions are sent relative to the receiver, and the clock keys the
      // cipher, so nothing can be decoded before we have a fix ourselves.
      rxNote.outcome = "nofix";
      if (!haveFix() || ref.utcSeconds == 0) return;

      Traffic t;
      rxNote.outcome = "undecoded";
      if (proto::flarm::decodeFrame(frame, ref, t)) {
        rxNote = RxNote{"ok", t.address};
        t.altitude -= geoidM;
        t.rssi = rssi;
        reportTraffic(t);
      }
      break;
    }

    case Radio::Mode::Fanet: {
      if (len >= 4) {
        rxNote.address = uint32_t(frame[1]) << 16 | uint32_t(frame[3]) << 8 | frame[2];
      }
      rxNote.outcome = "undecoded";
      Report r;
      if (!proto::fanet::decodeFrame(frame, len, r)) return;
      rxNote.outcome = "ok";
      if (r.kind == ReportKind::Traffic) {
        r.traffic.rssi = rssi;
        reportTraffic(r.traffic);
      } else if (r.kind == ReportKind::Weather) {
        r.weather.rssi = rssi;
        reportWeather(r.weather);
      } else if (r.kind == ReportKind::Name) {
        rxCache.note(millis(), r.name);
        char line[2 * proto::kNameTextBytes + 32];
        emitSentence(line, nmea::buildFanetName(line, sizeof(line), r.name));
        bleSendName(r.name);
      }
      break;
    }

    case Radio::Mode::Adsl: {
      // The frame is Manchester encoded on air and has to be halved first.
      uint8_t body[proto::ads_l::kFrameBytes];
      if (len < 2 * sizeof(body)) return;
      rxNote.outcome = "manchester";
      if (!proto::manchesterDecode(frame, sizeof(body), body)) return;

      proto::ads_l::Decoded d;
      rxNote.outcome = "undecoded";
      if (!proto::ads_l::decodeFrame(body, d)) return;
      rxNote = RxNote{"ok", d.address};

      Traffic t;
      t.source      = Source::Adsl;
      t.address     = d.address;
      t.addressType = adslToNmeaAddressType(d.addressTable);
      t.latitude    = d.latitude;
      t.longitude   = d.longitude;
      t.altitude    = d.altitude - geoidM;
      t.groundSpeed = d.groundSpeed;
      t.climbRate   = d.climbRate;
      t.track       = d.track;
      t.hasAltitude = d.altitudeValid;
      t.hasClimb    = d.climbValid;
      t.aircraft    = adslToNmeaAircraft(d.aircraft);
      t.hasPosition = true;
      t.hasVelocity = d.speedValid;
      t.rssi        = rssi;
      reportTraffic(t);
      break;
    }

    default:
      break;
  }
}

// The heartbeat sentence is what a consumer uses to detect that a compatible
// stream is present at all, so it goes out every second while receiving.
void sendRxStatus() {
  if (!cfg.rxOn) return;
  if (millis() - lastStatusSentenceMs < 1000) return;
  lastStatusSentenceMs = millis();

  const bool transmitting = cfg.fanetOn || cfg.flarmOn || cfg.adslOn || cfg.adslLdrOn;
  char line[96];
  emitSentence(line, nmea::buildStatus(line, sizeof(line), trackedCount(),
                                       transmitting, ownPosition()));
}

}  // namespace app

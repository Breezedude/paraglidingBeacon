// ===========================================================================
//  Keys on the USB serial port, for testing on the bench.
// ===========================================================================

#include "app.h"

namespace app {

#if BENCH_KEYS
// The FLARM format for this session, in place of the configured one. -1
// leaves the configuration in charge.
int8_t flarmFormatOverride = -1;
#endif

#if BENCH_KEYS
uint32_t benchPressMs  = 0;    // a press asked for over USB, 0 for none
uint32_t benchPressFor = 0;    // and how long it lasts
bool     showGsv       = false;
uint8_t  fakeNeighbours = 0;   // devices to pretend to hear, see debugCommands
#endif

#if BENCH_KEYS
// Test traffic for the receive path, from the USB port: one aircraft for each
// protocol and format, placed around our own position, and a weather station.
// The frames are built by the encoders and go through the code a received
// frame goes through, so what a navigation app is sent for them can be
// checked without a second transmitter. Whatever the receive setting is.
void injectTestFrames() {
  if (!haveFix() || gnssUnixTime() == 0) {
    debugLine("test frames need a fix");
    return;
  }
  const gnss::Position& own = gnssFilter.position();
  const double north = 1.0 / 111320.0;                               // degrees per metre
  const double east  = north / cos(own.latitude * 3.14159265358979 / 180.0);

  {
    // FANET: 500 m north, 300 m west, 120 m above; eastwards at 36 km/h,
    // climbing 1.5 m/s. Then its name, and a weather station.
    const proto::fanet::Identity id{0x11, 0x0001};
    proto::fanet::State s;
    s.latitude    = own.latitude + 500.0 * north;
    s.longitude   = own.longitude - 300.0 * east;
    s.altitude    = own.altitude + 120.0f;
    s.groundSpeed = 36.0f;
    s.climbRate   = 1.5f;
    s.track       = 90.0f;
    uint8_t tracking[proto::fanet::kTrackingBytes];
    handleRxFrame(Radio::Mode::Fanet, tracking, proto::fanet::buildTracking(id, s, tracking), -70);
    uint8_t name[proto::fanet::kNameMaxBytes];
    handleRxFrame(Radio::Mode::Fanet, name, proto::fanet::buildName(id, "Test Pilot", name), -70);
    static const uint8_t weather[] = {0x04, 0xBD, 0x0B, 0x08, 0x7A, 0x2B, 0x2C, 0x43, 0x9A, 0x1D,
                                      0x0B, 0x2A, 0x40, 0x32, 0x50, 0x7D, 0x86, 0x1C, 0x0F};
    handleRxFrame(Radio::Mode::Fanet, weather, sizeof(weather), -80);
  }

  for (int i = 0; i < 2; ++i) {
    // FLARM, once in each format: 1000 and 1500 m south, 200 m east, 50 m
    // below; northwards at 25 m/s, sinking 2 m/s. A glider.
    proto::flarm::State s;
    s.latitude    = own.latitude - (1000.0 + 500.0 * i) * north;
    s.longitude   = own.longitude + 200.0 * east;
    s.altitude    = own.altitude + geoidM - 50.0f;
    s.groundSpeed = 25.0f;
    s.climbRate   = -2.0f;
    s.track       = 0.0f;
    s.utcSeconds  = gnssUnixTime();
    s.address     = 0xDD0002u + uint32_t(i);
    s.airborne    = true;
    s.aircraft    = proto::flarm::Aircraft::Glider;
    uint8_t frame[proto::flarm::kFrameBytes];
    proto::flarm::buildFrame(s, i ? proto::flarm::Format::V6 : proto::flarm::Format::V7, frame);
    handleRxFrame(Radio::Mode::Flarm, frame, sizeof(frame), -85);
  }

  {
    // ADS-L: 2000 m east, 300 m above; westwards at 40 m/s, level. A light
    // aircraft with an ICAO address.
    proto::ads_l::State s;
    s.latitude     = own.latitude;
    s.longitude    = own.longitude + 2000.0 * east;
    s.altitude     = own.altitude + geoidM + 300.0f;
    s.groundSpeed  = 40.0f;
    s.climbRate    = 0.0f;
    s.track        = 270.0f;
    s.addressTable = 5;
    s.address      = 0x3F0004u;
    s.aircraft     = uint8_t(proto::ads_l::Aircraft::LightFixedWing);
    s.flightState  = 2;
    uint8_t body[proto::ads_l::kFrameBytes];
    proto::ads_l::buildFrame(s, body);
    uint8_t air[2 * proto::ads_l::kFrameBytes];
    proto::manchesterEncode(body, sizeof(body), air);
    handleRxFrame(Radio::Mode::Adsl, air, sizeof(air), -90);
  }
  debugLine("test frames: fanet 110001, flarm DD0002 DD0003, ads-l 3F0004, weather BD080B");
}

// Looks for a pulse-per-second line: every pin configured as an input gets
// its input buffer connected for three seconds, is sampled every millisecond,
// and is put back as it was. Outputs and the pins of peripherals are left
// alone. Prints the pins that changed, with how often and when they rose.
void scanForPulses() {
  NRF_GPIO_Type* ports[2] = {NRF_P0, NRF_P1};
  uint32_t saved[2][32];
  for (int p = 0; p < 2; ++p)
    for (int i = 0; i < 32; ++i) {
      saved[p][i] = ports[p]->PIN_CNF[i];
      const bool input = (saved[p][i] & GPIO_PIN_CNF_DIR_Msk) == 0;
      if (input) ports[p]->PIN_CNF[i] = saved[p][i] & ~GPIO_PIN_CNF_INPUT_Msk;
    }
  delay(2);
  uint16_t changes[64] = {};
  uint32_t rises[64][4] = {};
  uint32_t last[2] = {ports[0]->IN, ports[1]->IN};
  const uint32_t start = millis();
  while (millis() - start < 3000) {
    watchdogFeed();
    for (int p = 0; p < 2; ++p) {
      const uint32_t now = ports[p]->IN;
      uint32_t diff = now ^ last[p];
      while (diff) {
        const int i = __builtin_ctz(diff);
        diff &= diff - 1;
        const int k = p * 32 + i;
        if (changes[k] < 65535) ++changes[k];
        if ((now >> i) & 1) {
          for (int r = 0; r < 4; ++r) if (!rises[k][r]) { rises[k][r] = millis() - start; break; }
        }
      }
      last[p] = now;
    }
    delayMicroseconds(1000);
  }
  for (int p = 0; p < 2; ++p)
    for (int i = 0; i < 32; ++i) ports[p]->PIN_CNF[i] = saved[p][i];
  for (int k = 0; k < 64; ++k) {
    if (!changes[k]) continue;
    Serial.printf("pin P%d.%02d: %u changes, rising at %lu %lu %lu %lu ms\r\n", k / 32, k % 32,
                  unsigned(changes[k]), (unsigned long)rises[k][0], (unsigned long)rises[k][1],
                  (unsigned long)rises[k][2], (unsigned long)rises[k][3]);
  }
  Serial.printf("pin scan done\r\n");
}

// Single keys from the terminal, for testing on the bench.
void debugCommands() {
  while (Serial.available() > 0) {
    const int key = Serial.read();
    switch (key) {
      case 'a':
        forceAir = !forceAir;
        debugLine("force air %d", forceAir);
        break;
      case 'f':
        // configured -> V6 -> V7 -> alternating -> configured
        flarmFormatOverride = flarmFormatOverride < 0 ? 6 : flarmFormatOverride == 6 ? 7
                              : flarmFormatOverride == 7 ? 0 : -1;
        debugLine("flarm format %d (-1 as configured: %u, 0 alternating)", flarmFormatOverride,
                  cfg.flarmProto);
        break;
      case 't':
        injectTestFrames();
        break;
      case 'g':
        showGsv = !showGsv;
        break;
      case 'S':
        scanForPulses();
        break;
      case 'b': {
        int32_t e[4];
        bleServiceErrors(e);
        debugLine("ble setup: nmea %ld, config %ld, tx %ld, rx %ld; connected %d, open %d",
                  (long)e[0], (long)e[1], (long)e[2], (long)e[3], int(bleConnected()), int(bleLinkOpen()));
        debugLine("charger: charging line %d, charged line %d, usb line %d, vbus %d; haptic %d",
                  board().chargingPin != kNoPin ? digitalRead(board().chargingPin) : -1,
                  board().chargedPin != kNoPin ? digitalRead(board().chargedPin) : -1,
                  board().usbDetectPin != kNoPin ? digitalRead(board().usbDetectPin) : -1,
                  int(usbPresent()), int(haptic::present()));
        break;
      }
      case 'u': {
        // What P0.04 carries: its voltage, without pull, 200 times over two
        // seconds. A divider shows a steady fraction of the supply, a pulse
        // line low with highs, an open pin whatever it floats to.
        detachInterrupt(board().gnssPps);
        pinMode(board().gnssPps, INPUT);
        analogReadResolution(12);
        analogReference(AR_INTERNAL_3_0);
        int lo = 4096, hi = -1; long sum = 0;
        for (int i = 0; i < 200; ++i) {
          const int v = analogRead(PIN_A1);
          lo = v < lo ? v : lo; hi = v > hi ? v : hi; sum += v;
          watchdogFeed();
          delay(10);
        }
        debugLine("P0.04 analog: min %d max %d mean %ld of 4095, at 3.0 V full scale",
                  lo, hi, sum / 200);
        pinMode(board().gnssPps, INPUT);
        attachInterrupt(board().gnssPps, onPpsEdge, RISING);
        break;
      }
      case 'y':
        // The pulse whatever the fix, to see whether the line is wired at all.
        gnssSend("$PAIR752,4,200");
        debugLine("asked for a pulse whatever the fix");
        break;
      case 'i': {
        // Raw interrupt flags over two seconds of receiving, without clearing
        // them: what the chip detects, preamble, sync word, a whole frame.
        uint32_t seen = 0;
        const uint32_t start = millis();
        while (millis() - start < 2000) { seen |= radio.irqFlagsNow(); watchdogFeed(); delay(2); }
        debugLine("irq flags while %s: %08lX",
                  cfg.rxProto == 1 ? "fanet" : cfg.rxProto == 2 ? "adsl" : "flarm",
                  (unsigned long)seen);
        break;
      }
      case 'v':
        // what to receive for the pilot, until the restart: FANET, ADS-L, FLARM
        cfg.rxOn    = true;
        cfg.rxProto = uint8_t(cfg.rxProto == 1 ? 2 : cfg.rxProto == 2 ? 0 : 1);
        debugLine("receiving %s, %lu channel changes so far, %lu receive starts failed",
                  cfg.rxProto == 1 ? "fanet" : cfg.rxProto == 2 ? "adsl" : "flarm",
                  (unsigned long)radio.rxHops(), (unsigned long)radio.rxStartFailures());
        break;
      case 'R':
        cfg.rxOn = !cfg.rxOn;                  // until the restart, not saved
        fanetNeighbours.forget();
        debugLine("receiving for the pilot %d", int(cfg.rxOn));
        break;
      case 'n':
        fakeNeighbours = fakeNeighbours == 0 ? 4 : fakeNeighbours == 4 ? 25 : 0;
        debugLine("pretending %u FANET devices", unsigned(fakeNeighbours));
        break;
      case 'p':
      case 'P':
        benchPressFor = key == 'P' ? 5000 : 150;
        benchPressMs  = millis() | 1;
        debugLine("button pressed for %lu ms", (unsigned long)benchPressFor);
        break;
      case 'x':
        debugLine("switching off");
        enterSystemOff();                      // with a cable in: to charging
        break;
      case 'r':
        debugLine("restart");
        delay(50);
        NVIC_SystemReset();
        break;
      // Faults to recover from: the receiver at one fix a second, the receiver
      // searching for GPS alone, and a start that hangs at the sensors.
      case '1':
        gnssSend("$PAIR050,1000");
        debugLine("receiver set to one fix a second");
        break;
      case 'c':
        gnssSend("$PAIR066,1,0,0,0,0,0");
        debugLine("receiver set to GPS alone");
        break;
      case 'J':
        // The receiver's own jamming detection: $PAIRSPF,1 good, 2 and 3
        // jamming detected.
        gnssSend("$PAIR391,1");
        debugLine("receiver: jamming detection on");
        break;
      case 'K':
        // Full cold start: the receiver forgets time, position, orbits and
        // what it has stored of them, and searches the whole sky again.
        gnssSend("$PAIR007");
        debugLine("receiver: full cold start");
        break;
      case 'G':
        // The receiver without any supply for five seconds, its backup
        // domain included, and started again from scratch.
        debugLine("receiver: main and backup supply off for 5 s");
        digitalWrite(board().gnssEnable, LOW);
        if (board().gnssBackup != kNoPin) digitalWrite(board().gnssBackup, LOW);
        for (int i = 0; i < 50; ++i) { watchdogFeed(); delay(100); }
        if (board().gnssBackup != kNoPin) digitalWrite(board().gnssBackup, HIGH);
        delay(50);
        gnssStart();
        debugLine("receiver started again");
        break;
      case 'd':
        // Switched on and left alone for a second and a half.
        digitalWrite(board().gnssEnable, LOW);
        delay(500);
        digitalWrite(board().gnssEnable, HIGH);
        delay(1500);
        gnssSearchSent = false;
        gnssEnter(GnssPhase::LockSleep);
        debugLine("receiver left to fall asleep");
        break;
      case 'h':
        debugLine("hanging, as if in the sensors");
        enterStage(Stage::Sensors);
        for (;;) {}
      case '?':
        debugLine("keys: a = transmit as if flying, f = next FLARM format, t = test traffic, "
                  "R = receive on/off, v = receive FANET, ADS-L, FLARM, n = 4, 25, no FANET devices");
        debugLine("keys: p = press the button, P = hold it 5 s, x = off, r = restart, h = hang, "
                  "b = bluetooth, charger and motor, i = radio interrupt flags");
        debugLine("keys, receiver: g = GSV, 1 = 1 Hz, c = GPS alone, d = deaf, G = supply off 5 s, "
                  "K = cold start, J = jamming detection, y = pulse without fix, u = pulse line "
                  "voltage, S = scan the pins for a pulse");
        break;
      default:
        break;
    }
  }
}
#else
// A release build takes nothing from the port. It is read all the same, so
// that a host that keeps sending does not sit on a full buffer.
void debugCommands() {
  while (Serial.available() > 0) (void)Serial.read();
}
#endif

}  // namespace app

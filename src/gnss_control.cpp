// ===========================================================================
//  The GNSS receiver: bringing it up, keeping it running, reading it.
// ===========================================================================

#include "app.h"

namespace app {

TinyGPSPlus gps;

// The pulse-per-second line of the GNSS receiver, where the board has one.
// The interrupt only notes when the edge came; the main loop hands it to the
// clock, which decides whether it is to be believed (slot_clock.h).
volatile uint32_t ppsEdgeMs    = 0;
volatile uint32_t ppsEdgeCount = 0;
uint32_t          ppsEdgesSeen = 0;
bool              ppsAttached  = false;

void onPpsEdge() {
  ppsEdgeMs = millis();
  ppsEdgeCount = ppsEdgeCount + 1;
}

// Everything transmitted comes from the filter rather than straight from the
// parser, so a jump or an altitude spike never reaches the air. Its climb rate
// comes from the smoothed altitude and is what a board without a barometer
// reports; see reportedClimb().
gnss::Filter gnssFilter;

// Whether the device is walking or flying. FANET states this outright with two
// different frame types and ADS-L with a flag, so it has to be decided rather
// than guessed separately in each of them.
flight::Detector flightState;

// A fix older than this is stale. The receiver reports once a second, so this
// tolerates a few missed messages before the fix counts as lost.
constexpr uint32_t kFixMaxAgeMs = 4000;

// Sea level above the WGS84 ellipsoid, as the receiver reports it. FLARM and
// ADS-L altitudes are above the ellipsoid, everything else here is above sea
// level, a difference of 45 to 50 m around the Alps.
float geoidM = 0.0f;

// When the last position sentence arrived, and whether the receiver reports
// more often than once a second (it is asked to, see kGnssSetup).
uint32_t lastFixMs     = 0;
uint32_t lastSubSecondFixMs = 0;

// Assembles complete NMEA sentences so they can be forwarded intact.
char    nmeaLine[100];
uint8_t nmeaLen = 0;
bool    nmeaTooLong = false;   // the line being read did not fit and is dropped

SatsInView satsView;

// ---------------------------------------------------------------------------
//  GNSS
// ---------------------------------------------------------------------------
//  The AG3335 is an Airoha part and takes the $PAIR command set. It tolerates
//  some of the older MediaTek $PMTK sentences but not all of them, and a
//  command it does not understand is silently ignored.
//
//  The sequence follows the driver in the board manufacturer's own firmware:
//
//    start   main supply on, a short pulse on the RTC interrupt line to bring
//            the receiver out of its backup mode, then the command that stops
//            it from dozing between fixes, repeated for a second because the
//            first ones are lost while it is still asleep
//    stop    allow sleep again, send it into backup mode, and only then take
//            the main supply away
//
//  Backup mode is what makes the next fix quick: the receiver keeps its clock
//  and what it knows about the satellites on the backup supply. Cutting the
//  main supply without asking for it first leaves that to chance.

// Command with a NMEA checksum, so a corrupted line is rejected instead of
// half-executed.
void gnssSend(const char *sentence) {
  uint8_t sum = 0;
  for (const char *p = sentence + 1; *p; ++p) sum ^= uint8_t(*p);
  char buf[56];
  snprintf(buf, sizeof(buf), "%s*%02X\r\n", sentence, sum);
  Serial1.print(buf);
}

// Nothing here is saved to the receiver's own memory ($PAIR513): the settings
// are applied on every start, so the module is in a known state regardless of
// what any previous firmware left behind.
const char *const kGnssSetup[] = {
    // Four constellations rather than GPS alone. More satellites in view is
    // what makes the difference to time to first fix and to holding a fix
    // under a wing.     GPS GLO GAL BDS QZSS NAVIC
    //
    // The receiver restarts when it gets this command, and forgets what came
    // just before or after it, the lock against sleeping included. So it is
    // only sent when the receiver is not searching for all four already, see
    // GnssPhase::Query, and everything else is sent after the restart.
    "$PAIR066,1,1,1,1,0,0",

    // Four positions a second. ADS-L may carry a position at most 500 ms old
    // (spec G.1.16), and its slots begin 600 and 825 ms after the second:
    // with one fix a second, every frame would be too old. A place in the
    // list only: what is sent for it is kGnssRates, see GnssPhase::Setup.
    "$PAIR050,250",

    // Only the sentences that are actually read: position on every fix, and
    // the satellites in view, for the LED, once a second.
    "$PAIR062,0,1",   // GGA on
    "$PAIR062,1,0",   // GLL off
    "$PAIR062,2,0",   // GSA off
    "$PAIR062,3,4",   // GSV every fourth fix
    "$PAIR062,4,1",   // RMC on
    "$PAIR062,5,0",   // VTG off
    "$PAIR062,6,0",   // ZDA off
};
constexpr uint8_t kGnssSetupCount = sizeof(kGnssSetup) / sizeof(kGnssSetup[0]);

// For a board with a pulse-per-second line: a pulse of 100 ms while the
// receiver has a 3D fix, which is when its edge is aligned to UTC. Sent on
// every start, like the rest, so that the line does not depend on what the
// module was delivered with. The command is from the protocol specification
// of Quectel's modules on the same chip; an X1 takes it.
const char *const kGnssPpsSetup = "$PAIR752,2,100";

constexpr uint8_t  kGnssLockRepeats  = 25;
constexpr uint32_t kGnssCommandGapMs = 40;

// The receiver answers every command with $PAIR001,<command>,<result>. A
// setting only counts once that answer is in: sent blind, the whole list was
// seen to go unheard on some starts, leaving the receiver at one fix a second
// with its default sentences. A command without an answer is sent again.
constexpr uint32_t kGnssAckWaitMs     = 300;
// The constellations are answered after the restart they cause, some 300 ms
// later. Sent again before that answer is in, the command causes the next
// restart, and so on until the tries are used up.
constexpr uint32_t kGnssSearchWaitMs  = 2000;
constexpr uint8_t  kGnssSetupTries    = 10;
constexpr int8_t   kGnssNoAnswer      = -1;
constexpr int      kGnssAckProcessing = 1;   // result 1: wait for the next one

int8_t  gnssSetupResult[kGnssSetupCount + 1];   // 0 is success, see the banner
uint8_t gnssSetupSent[kGnssSetupCount + 1];     // how often each was sent
uint8_t gnssSetupTried  = 0;                    // times the current one was sent
int     gnssAckCommand  = -1;                   // the last answer seen
int     gnssAckResult   = -1;

// Bringing the receiver up takes about two seconds of mostly waiting, so it
// is stepped from the main loop instead of holding up the start.

// A receiver that is not told to stay awake ($PAIR382) within about a second
// of starting goes to sleep. It still reports once a second then, but hears
// nothing for some twelve seconds. Measured on a T1000-E: talked to from 0.1 s
// after power-up it heard every one of 10 starts, talked to from 1 s on, 3.
// Up to 0.5.2 the receiver was switched on early in setup(), which then went
// on for a second with the radio, Bluetooth and the melody. One start in four
// sent all settings to a receiver that did not hear them, and it stayed at
// one fix a second for the whole session.
//
// Hence: the receiver is started last, so that the loop can talk to it at
// once. It restarts on the command that sets the constellations, and has to
// be told again to stay awake as soon as it answers. It is asked what it
// searches for ($PAIR067) first, and the command only sent when needed. One
// that does not hear is switched off and on rather than talked to blindly.
// The fix rate is read back at the end ($PAIR051), and a receiver that is
// found at one fix a second later on is set up again.
constexpr uint8_t  kGnssDeafTries   = 3;       // times it is switched off and on
constexpr uint8_t  kGnssQueryTries  = 4;
// The fix intervals to ask for, best first. An X1 refuses both (result 2) and
// stays at one fix a second.
const char *const kGnssRates[]     = {"$PAIR050,250", "$PAIR050,500"};
constexpr uint16_t kGnssRateMsOf[] = {250, 500};
constexpr uint8_t  kGnssRateCount  = 2;
uint8_t gnssRateChoice = 0;
constexpr uint8_t  kGnssRateRounds  = 3;
constexpr uint32_t kGnssSlowAfterMs = 15000;   // a second apart for this long
constexpr uint8_t  kGnssRecoveries  = 3;       // per session, then it is left

int      gnssSearch[4]      = {-1, -1, -1, -1};   // GPS, GLONASS, Galileo, BeiDou
bool     gnssSearchSent     = false;   // the constellations were set this start
int      gnssRateMs         = -1;      // fix interval as the receiver states it
uint8_t  gnssQueryTried     = 0;
uint8_t  gnssDeaf           = 0;       // starts in a row in which it did not hear
uint8_t  gnssRateRound      = 0;
uint8_t  gnssRecovered      = 0;       // times it was set up again
uint32_t gnssRunningSinceMs = 0;

// A receiver that runs sends sentences all the time, with a fix or without.
// One that has sent nothing for this long has stopped, and nothing but taking
// its supply away brings it back. Without this the device sat there with a
// dead receiver until somebody switched it off and on.
constexpr uint32_t kGnssSilenceMs   = 10000;
constexpr uint32_t kGnssPowerDownMs = 500;
uint32_t lastGnssByteMs = 0;
uint16_t gnssRestarts   = 0;

GnssPhase gnssPhase   = GnssPhase::Off;
uint32_t  gnssPhaseMs = 0;
uint8_t   gnssStep    = 0;
bool      gnssUartUp  = false;

// What became of each setting: its command number and the receiver's result,
// 0 for done and -1 for no answer at all, and after an x how often it had to
// be sent when once was not enough.
void formatGnssSetup(char *out, size_t cap) {
  size_t n = 0;
  out[0] = '\0';
  const uint8_t steps = kGnssSetupCount + (board().gnssPps != kNoPin ? 1 : 0);
  for (uint8_t i = 0; i < steps && n + 14 < cap; ++i) {
    const char *command = i < kGnssSetupCount ? kGnssSetup[i] : kGnssPpsSetup;
    n += size_t(snprintf(out + n, cap - n, "%s%03d:%d", i ? " " : "", atoi(command + 5),
                         gnssSetupResult[i]));
    if (gnssSetupSent[i] > 1 && n + 5 < cap) {
      n += size_t(snprintf(out + n, cap - n, "x%u", gnssSetupSent[i]));
    }
  }
  // The fix interval the receiver states, -1 if it did not say, and how often
  // it had to be set up again while running.
  if (n + 24 < cap) {
    n += size_t(snprintf(out + n, cap - n, " rate:%d", gnssRateMs));
    if (gnssRecovered) n += size_t(snprintf(out + n, cap - n, " again:%u", gnssRecovered));
  }
}

void debugGnssSetup() {
  char text[160];
  formatGnssSetup(text, sizeof(text));
  debugLine("gnss setup %s", text);
}

void gnssEnter(GnssPhase phase) {
  gnssPhase   = phase;
  gnssPhaseMs = millis();
  gnssStep    = 0;
}

void gnssStart() {
  driveOutput(board().gnssBackup, HIGH);
  driveOutput(board().gnssReset, LOW);            // high holds the receiver in reset
  driveOutput(board().gnssSleepInt, HIGH);
  driveOutput(board().gnssWakeInt, LOW);
  // Driven by the receiver. Left floating it picks up noise.
  pinMode(board().gnssResetOut, INPUT_PULLUP);

  Serial1.setPins(PIN_GNSS_MCU_RX, PIN_GNSS_MCU_TX);
  Serial1.begin(GNSS_BAUD);
  gnssUartUp = true;
  for (int8_t &r : gnssSetupResult) r = kGnssNoAnswer;
  for (uint8_t &n : gnssSetupSent) n = 0;
  gnssSetupTried = 0;
  gnssSearchSent = false;
  gnssRateRound  = 0;
  gnssRecovered  = 0;
  gnssRateChoice = 0;
  gnssDeaf       = 0;
  gnssRateMs     = -1;

  // The pulse line is driven by the receiver, but weakly: measured on an X1, it
  // reaches the full level with the pin left without a pull, and stays below
  // the switching threshold against the internal pull-down, which is how the
  // line looked dead up to 0.6.3. Between pulses the receiver holds it low.
  if (board().gnssPps != kNoPin && !ppsAttached) {
    pinMode(board().gnssPps, INPUT);
    ppsAttached = attachInterrupt(board().gnssPps, onPpsEdge, RISING) != 0;
  }

  driveOutput(board().gnssEnable, HIGH);
  lastGnssByteMs = millis();
  gnssEnter(GnssPhase::PowerUp);
}

void gnssTick() {
  const uint32_t elapsed = millis() - gnssPhaseMs;

  switch (gnssPhase) {
    case GnssPhase::PowerUp:
      if (elapsed < 50) break;
      digitalWrite(board().gnssWakeInt, HIGH);     // leave backup mode
      gnssEnter(GnssPhase::WakePulse);
      break;

    case GnssPhase::WakePulse:
      if (elapsed < 3) break;
      digitalWrite(board().gnssWakeInt, LOW);
      gnssEnter(GnssPhase::Settle);
      break;

    case GnssPhase::Settle:
      if (elapsed >= 50) gnssEnter(GnssPhase::LockSleep);
      break;

    case GnssPhase::LockSleep:
      if (elapsed < kGnssCommandGapMs) break;
      gnssSend("$PAIR382,1");
      gnssPhaseMs = millis();
      if (++gnssStep >= kGnssLockRepeats) {
        gnssSearch[0]  = -1;
        gnssQueryTried = 0;
        gnssEnter(GnssPhase::Query);
      }
      break;

    // What the receiver searches for. No answer means that it does not hear.
    case GnssPhase::Query: {
      const bool answered = gnssSearch[0] >= 0;
      const bool givenUp  = gnssQueryTried >= kGnssQueryTries && elapsed >= kGnssAckWaitMs;
      if (answered) gnssDeaf = 0;
      if (!answered && givenUp && gnssDeaf < kGnssDeafTries) {
        ++gnssDeaf;
        debugLine("gnss does not hear, supply off and on (%u)", unsigned(gnssDeaf));
        digitalWrite(board().gnssEnable, LOW);
        gnssEnter(GnssPhase::PowerDown);
        break;
      }
      if (answered || givenUp) {
        const bool allFour = answered && gnssSearch[0] == 1 && gnssSearch[1] == 1 &&
                             gnssSearch[2] == 1 && gnssSearch[3] == 1;
        gnssEnter(GnssPhase::Setup);
        gnssSetupTried = 0;
        if (allFour || gnssSearchSent) {
          // Nothing to set, or set a moment ago: on with the rest.
          if (allFour && !gnssSearchSent) gnssSetupResult[0] = 0;
          gnssStep = 1;
        }
        break;
      }
      if (gnssQueryTried && elapsed < kGnssAckWaitMs) break;
      gnssSend("$PAIR067");
      ++gnssQueryTried;
      gnssPhaseMs = millis();
      break;
    }

    case GnssPhase::Setup: {
      const uint8_t steps = kGnssSetupCount + (board().gnssPps != kNoPin ? 1 : 0);
      const char *command = gnssStep < kGnssSetupCount ? kGnssSetup[gnssStep] : kGnssPpsSetup;
      const bool  isRate  = gnssStep == 1;
      if (isRate) command = kGnssRates[gnssRateChoice];
      const int   id      = atoi(command + 5);          // "$PAIR050,250" -> 50

      const uint32_t wait  = gnssStep == 0 ? kGnssSearchWaitMs : kGnssAckWaitMs;
      const uint8_t  tries = gnssStep == 0 ? 3 : kGnssSetupTries;

      const bool answered = gnssSetupTried && gnssAckCommand == id &&
                            gnssAckResult != kGnssAckProcessing;
      const bool givenUp  = gnssSetupTried >= tries && elapsed >= wait;
      if (answered && isRate && gnssAckResult != 0 && gnssRateChoice + 1 < kGnssRateCount) {
        ++gnssRateChoice;                       // refused: the next slower one
        gnssSetupTried = 0;
        break;
      }
      if (answered || givenUp) {
        if (answered) gnssSetupResult[gnssStep] = int8_t(gnssAckResult);
        gnssSetupSent[gnssStep] = gnssSetupTried;
        gnssSetupTried = 0;
        if (gnssStep == 0) {
          // The constellations. The answer comes after the restart they cause:
          // begin again at once, with the lock against sleeping, which the
          // receiver has lost.
          gnssSearchSent = true;
          gnssEnter(GnssPhase::LockSleep);
          break;
        }
        if (++gnssStep >= steps) {
          gnssRateMs     = -1;
          gnssQueryTried = 0;
          gnssEnter(GnssPhase::Verify);
        }
        break;
      }
      if (gnssSetupTried && elapsed < wait) break;
      gnssAckCommand = -1;
      gnssSend(command);
      ++gnssSetupTried;
      gnssPhaseMs = millis();
      break;
    }

    // The fix rate as the receiver states it. If it is not the one that was
    // set, the settings go out once more; after a few rounds it is left at
    // what it is, and the status says one fix a second.
    case GnssPhase::Verify: {
      const bool answered = gnssRateMs >= 0;
      const bool givenUp  = gnssQueryTried >= kGnssQueryTries && elapsed >= kGnssAckWaitMs;
      if (answered || givenUp) {
        if (answered && gnssSetupResult[1] == 0 && gnssRateMs != kGnssRateMsOf[gnssRateChoice] &&
            ++gnssRateRound < kGnssRateRounds) {
          gnssEnter(GnssPhase::Setup);
          gnssSetupTried = 0;
          gnssStep = 1;
          break;
        }
        gnssEnter(GnssPhase::Running);
        gnssRunningSinceMs = millis();
        debugGnssSetup();
        gnssSend("$PAIR021");     // its firmware, for whoever reads the log
        break;
      }
      if (gnssQueryTried && elapsed < kGnssAckWaitMs) break;
      gnssSend("$PAIR051");
      ++gnssQueryTried;
      gnssPhaseMs = millis();
      break;
    }

    case GnssPhase::Running: {
      const uint32_t now = millis();
      if (now - lastGnssByteMs >= kGnssSilenceMs) {
        ++gnssRestarts;
        debugLine("gnss silent, supply off and on (%u)", unsigned(gnssRestarts));
        digitalWrite(board().gnssEnable, LOW);
        gnssEnter(GnssPhase::PowerDown);
        break;
      }
      // Reports are coming in, but a second apart, and have been for a while:
      // the receiver has lost its settings, by a restart of its own or by
      // whatever else. Set it up again, a few times at most.
      const bool reporting = now - lastFixMs < 3000;
      const bool slow      = now - lastSubSecondFixMs > kGnssSlowAfterMs &&
                             now - gnssRunningSinceMs > kGnssSlowAfterMs;
      // Not a receiver that refused the rate: asking again changes nothing.
      if (reporting && slow && gnssSetupResult[1] == 0 && gnssRecovered < kGnssRecoveries) {
        ++gnssRecovered;
        gnssRateRound = 0;
        debugLine("gnss at one fix a second, set up again (%u)", unsigned(gnssRecovered));
        gnssEnter(GnssPhase::LockSleep);
      }
      break;
    }

    case GnssPhase::PowerDown:
      if (elapsed < kGnssPowerDownMs) break;
      for (int8_t &r : gnssSetupResult) r = kGnssNoAnswer;
      for (uint8_t &n : gnssSetupSent) n = 0;
      gnssSetupTried = 0;
      gnssSearchSent = false;
      gnssRateRound  = 0;
      digitalWrite(board().gnssEnable, HIGH);
      lastGnssByteMs = millis();
          gnssEnter(GnssPhase::PowerUp);
      break;

    default:
      break;
  }
}

// Stops the UART without any wait that could last forever. The core's own
// end() loops until the peripheral reports that it has stopped, and a loop
// with no way out has no place on the way to switching the device off.
void gnssUartStop() {
  NVIC_DisableIRQ(UARTE0_UART0_IRQn);
  NRF_UARTE0->INTENCLR         = 0xFFFFFFFF;
  NRF_UARTE0->EVENTS_RXTO      = 0;
  NRF_UARTE0->EVENTS_TXSTOPPED = 0;
  NRF_UARTE0->TASKS_STOPRX     = 1;
  NRF_UARTE0->TASKS_STOPTX     = 1;

  const uint32_t start = millis();
  while (!(NRF_UARTE0->EVENTS_TXSTOPPED && NRF_UARTE0->EVENTS_RXTO) &&
         millis() - start < 20) {
  }

  NRF_UARTE0->ENABLE   = UARTE_ENABLE_ENABLE_Disabled;
  NRF_UARTE0->PSEL.TXD = 0xFFFFFFFF;
  NRF_UARTE0->PSEL.RXD = 0xFFFFFFFF;
  releasePin(PIN_GNSS_MCU_RX);
  releasePin(PIN_GNSS_MCU_TX);
}

// Leaves the receiver in the state it should have while the device is off.
// With the backup supply kept it sits in its backup mode; without, it is
// simply unpowered. Either way no line is left driving into it.
void gnssStop(bool keepBackup) {
  if (gnssUartUp) {
    for (uint8_t i = 0; i < 4; ++i) {
      gnssSend("$PAIR382,0");                // allow sleep again
      delay(kGnssCommandGapMs);
    }
    if (keepBackup) {
      for (uint8_t i = 0; i < kGnssLockRepeats; ++i) {
        gnssSend("$PAIR650,0");              // backup mode until woken by pin
        delay(kGnssCommandGapMs);
      }
    }
    delay(50);
  }

  digitalWrite(board().gnssEnable, LOW);
  if (gnssUartUp) gnssUartStop();
  gnssUartUp = false;
  gnssPhase  = GnssPhase::Off;
  if (ppsAttached) {
    detachInterrupt(board().gnssPps);
    ppsAttached = false;
  }

  holdWithPull(board().gnssEnable, false);
  holdWithPull(board().gnssReset, false);
  holdWithPull(board().gnssWakeInt, false);        // a high level would wake it
  holdWithPull(board().gnssSleepInt, false);
  holdWithPull(board().gnssBackup, keepBackup);
  releasePin(board().gnssResetOut);
}

// Passes on edges of the pulse line that came in since the last pass. An edge
// arriving between the two reads is picked up by the next pass instead.
void pollPps() {
  const uint32_t count = ppsEdgeCount;
  if (count == ppsEdgesSeen) return;
  const uint32_t edgeMs = ppsEdgeMs;
  if (ppsEdgeCount != count) return;
  // More than one edge since the last pass is not a pulse a second apart; the
  // clock is told about the last one and finds the interval wrong by itself.
  ppsEdgesSeen = count;
  utcClock.onPulse(edgeMs);
}

void pollGnss() {
  pollPps();
  uint16_t budget = 512;
  if (Serial1.available()) lastGnssByteMs = millis();
  while (Serial1.available() && budget--) {
    const char c = char(Serial1.read());
    gps.encode(c);

    // A line that does not fit is dropped whole. Cut off, it would be passed
    // on without its line end, and the rest of it would be read as the start
    // of a sentence of its own.
    if (nmeaLen < sizeof(nmeaLine) - 3) nmeaLine[nmeaLen++] = c;
    else                                nmeaTooLong = true;
    if (c == '\n' && nmeaTooLong) {
      // The receiver's firmware version is such a line; its beginning is
      // all the log needs.
      if (!memcmp(nmeaLine, "$PAIR", 5) && debugOpen()) {
        debugLine("gnss says %.*s...", int(nmeaLen), nmeaLine);
      }
      nmeaTooLong = false;
      nmeaLen     = 0;
      continue;
    }
    if (c == '\n') {
      nmeaLine[nmeaLen] = '\0';
      satsView.sentence(nmeaLine, millis());
#if BENCH_KEYS
      if (showGsv && nmeaLen > 7 && !memcmp(nmeaLine + 3, "GSV", 3)) {
        debugLine("%.*s", int(nmeaLen - 2), nmeaLine);
      }
#endif
      // Whatever the receiver says besides its sentences, for the bench.
      if (nmeaLen > 7 && !memcmp(nmeaLine, "$PAIR", 5) && debugOpen()) {
        int n = 0;
        while (n < nmeaLen && nmeaLine[n] != '*') ++n;
        debugLine("gnss says %.*s", n, nmeaLine);
      }
      // $PAIR001,<command>,<result>: the answer to a command, see gnssTick().
      if (nmeaLen > 10 && !memcmp(nmeaLine, "$PAIR001,", 9)) {
        nmeaLine[nmeaLen] = '\0';
        int command = -1, result = -1;
        if (sscanf(nmeaLine + 9, "%d,%d", &command, &result) == 2) {
          gnssAckCommand = command;
          gnssAckResult  = result;
        }
      }
      // The answers to the two questions of the set-up: what the receiver
      // searches for, and its fix interval. The first is printed without a
      // comma after the name in the documentation, so either is read.
      if (nmeaLen > 9 && !memcmp(nmeaLine, "$PAIR067", 8)) {
        nmeaLine[nmeaLen] = 0;
        int v[4] = {-1, -1, -1, -1};
        const char *p = nmeaLine + 8;
        if (*p == ',') ++p;
        if (sscanf(p, "%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3]) == 4) {
          for (int i = 0; i < 4; ++i) gnssSearch[i] = v[i];
        }
      }
      if (nmeaLen > 10 && !memcmp(nmeaLine, "$PAIR051,", 9)) {
        nmeaLine[nmeaLen] = 0;
        int interval = -1;
        if (sscanf(nmeaLine + 9, "%d", &interval) == 1 && interval > 0) gnssRateMs = interval;
      }
      const bool gga = nmeaLen > 6 && !memcmp(nmeaLine + 3, "GGA", 3);
      const bool rmc = nmeaLen > 6 && !memcmp(nmeaLine + 3, "RMC", 3);
      const int  cs  = (gga || rmc) ? nmea::fixCentiseconds(nmeaLine, nmeaLen) : -1;
      const bool fullSecond = cs <= 0;
      // Before the receiver knows the time its fixes are not on the quarter
      // seconds (.012, .262, ...), and none of them is on the full second.
      const bool firstOfSecond = cs < 25;
      // The position sentence leads each report, which makes its arrival the
      // best available mark for where the UTC second started. Only the report
      // on the full second marks it; the three in between would not.
      if ((gga || rmc) && debugOpen()) {
        // The fix time as the receiver states it. The counter in front of the
        // line is when the sentence was complete: the difference to true UTC
        // is the latency the slot timing has to assume.
        int field = 0;
        while (field < 12 && 7 + field < nmeaLen && nmeaLine[7 + field] != ',') ++field;
        debugLine("%s %.*s", gga ? "gga" : "rmc", field, nmeaLine + 7);
      }
      if (gga) {
        lastFixMs = millis();
        // More than one fix a second shows in the fix times: two in a row
        // less than a second apart. Not in when they arrive, which bunches up
        // whenever the loop was held up, and not in the fraction alone, which
        // is odd on every fix until the receiver knows the time.
        if (cs >= 0) {
          static int lastStamp = -1;
          const int stamp = ((nmeaLine[11] - '0') * 10 + (nmeaLine[12] - '0')) * 100 + cs;
          const int step  = lastStamp < 0 ? 0 : (stamp - lastStamp + 6000) % 6000;
          if (step > 0 && step < 100) lastSubSecondFixMs = lastFixMs;
          lastStamp = stamp;
        }
        if (fullSecond) utcClock.onReport(lastFixMs);
        nmea::geoidSeparation(nmeaLine, nmeaLen, geoidM);
      }
      // Only the sentences cockpit applications need, once a second. The full
      // GNSS stream exceeds what the BLE link can carry and would starve the
      // responses.
      if ((gga || rmc) && firstOfSecond) bleWriteNmea(nmeaLine, nmeaLen);
      nmeaLen = 0;
    }
  }

  // One filter step per reported position. isUpdated() clears on read, so this
  // runs once per fix rather than on every pass through the loop.
  if (gps.location.isUpdated() && gps.location.isValid()) {
    gnss::Fix f;
    f.latitude    = gps.location.lat();
    f.longitude   = gps.location.lng();
    f.altitude    = gps.altitude.isValid() ? float(gps.altitude.meters()) : 0.0f;
    f.groundSpeed = gps.speed.isValid() ? float(gps.speed.mps()) : 0.0f;
    f.track       = gps.course.isValid() ? float(gps.course.deg()) : 0.0f;
    f.satellites  = gps.satellites.isValid() ? uint8_t(gps.satellites.value()) : 0;
    f.timeMs      = millis();
    // The detector reads the filtered values: raw speed and altitude jitter
    // would have it changing its mind on the ground.
    if (gnssFilter.update(f)) {
      const gnss::Position& pos = gnssFilter.position();
      flightState.update(f.timeMs, pos.groundSpeed, pos.climbRate, pos.altitude);
    }
  }
}

// TinyGPS++ marks a location valid from the first fix onwards and never takes
// it back, so age is what separates a live fix from the memory of one. The
// filter must have accepted a position as well: a reading it threw away is not
// something to transmit.
bool haveFix() {
  return gnssFilter.valid() &&
         gps.location.isValid() &&
         gps.location.age() < kFixMaxAgeMs &&
         gps.satellites.isValid() &&
         gps.satellites.value() >= gnss::kMinSatellites;
}

// Satellites in view (GSV), summed over all constellations. Falls back to the
// GGA count while no GSV has arrived yet.
uint8_t satsInView() {
  const uint32_t now = millis();
  if (satsView.known(now)) return satsView.total(now);
  return gps.satellites.isValid() ? uint8_t(gps.satellites.value()) : 0;
}

// UTC date and time to unix seconds.
//
// The timestamp feeds the key derivation of both FLARM frame formats, so it has
// to be exact UTC. That rules out mktime(), which interprets its input as local
// time: anywhere outside UTC the derived key would be wrong and every frame
// would be discarded by the receiver, with nothing to see on the transmitting
// side. Computed directly here, which also avoids depending on libc.
uint32_t toUnixTime(uint16_t year, uint8_t month, uint8_t day,
                    uint8_t hour, uint8_t minute, uint8_t second) {
  const int32_t  y   = int32_t(year) - (month <= 2 ? 1 : 0);
  const int32_t  era = (y >= 0 ? y : y - 399) / 400;
  const uint32_t yoe = uint32_t(y - era * 400);
  const uint32_t doy = uint32_t((153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1);
  const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  const int32_t  days = era * 146097 + int32_t(doe) - 719468;
  return uint32_t(days) * 86400UL + hour * 3600UL + minute * 60UL + second;
}

// Current UTC as unix seconds, or 0 while the receiver has no valid time.
uint32_t gnssUnixTime() {
  if (!gps.date.isValid() || !gps.time.isValid()) return 0;
  return toUnixTime(gps.date.year(), gps.date.month(), gps.date.day(),
                    gps.time.hour(), gps.time.minute(), gps.time.second());
}

}  // namespace app

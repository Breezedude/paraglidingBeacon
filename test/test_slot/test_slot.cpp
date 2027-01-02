// Host tests for the UTC second estimate and the transmit slot timing.

#include <unity.h>

#include "airtime.h"
#include "proto/fanet.h"
#include "slot_clock.h"

using timing::SecondClock;
using timing::SlotTimer;
using timing::Window;

namespace {

// Local time at which UTC seconds start in these tests, and the moment the
// report of second n is seen when nothing delays it.
constexpr uint32_t kOrigin = 100000;

uint32_t reportAt(uint32_t second, uint32_t delay = 0) {
  return kOrigin + second * 1000 + timing::kSentenceLatencyMs + delay;
}

}  // namespace

// ---------------------------------------------------------------------------
void test_unsynced_without_a_report() {
  SecondClock c;
  TEST_ASSERT_FALSE(c.synced(5000));
}

void test_phase_follows_the_report() {
  SecondClock c;
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(c.synced(reportAt(0)));
  TEST_ASSERT_EQUAL_UINT32(0,   c.msIntoSecond(kOrigin));
  TEST_ASSERT_EQUAL_UINT32(500, c.msIntoSecond(kOrigin + 500));
  TEST_ASSERT_EQUAL_UINT32(250, c.msIntoSecond(kOrigin + 3250));
  TEST_ASSERT_EQUAL_UINT32(kOrigin + 3000, c.secondStart(kOrigin + 3250));
}

void test_a_late_report_does_not_move_the_phase() {
  SecondClock c;
  c.onReport(reportAt(0));
  c.onReport(reportAt(1));
  // The loop was busy: this one is seen 300 ms after it arrived.
  c.onReport(reportAt(2, 300));
  TEST_ASSERT_EQUAL_UINT32(400, c.msIntoSecond(kOrigin + 2400));
}

void test_an_earlier_report_is_taken_at_once() {
  SecondClock c;
  // The first reports were all seen late, so the estimate starts out wrong.
  c.onReport(reportAt(0, 200));
  c.onReport(reportAt(1, 200));
  TEST_ASSERT_EQUAL_UINT32(200, c.msIntoSecond(kOrigin + 1400));
  // One undelayed report is enough to correct it.
  c.onReport(reportAt(2));
  TEST_ASSERT_EQUAL_UINT32(400, c.msIntoSecond(kOrigin + 2400));
}

void test_a_lasting_shift_later_is_followed() {
  SecondClock c;
  for (uint32_t s = 0; s < 5; ++s) c.onReport(reportAt(s));
  // The receiver moves its output by 150 ms and keeps it there, as happens
  // when it aligns to UTC after the first fix.
  for (uint32_t s = 5; s < 5 + timing::kReportHistory; ++s) c.onReport(reportAt(s, 150));
  const uint32_t now = kOrigin + (5 + timing::kReportHistory) * 1000 + 500;
  TEST_ASSERT_EQUAL_UINT32(350, c.msIntoSecond(now));
}

void test_sync_expires() {
  SecondClock c;
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(c.synced(reportAt(0) + timing::kSyncTimeoutMs - 1));
  TEST_ASSERT_FALSE(c.synced(reportAt(0) + timing::kSyncTimeoutMs));
}

void test_history_is_dropped_after_a_gap() {
  SecondClock c;
  c.onReport(reportAt(0));
  // Ten seconds of silence, then reports at a completely different phase.
  c.onReport(reportAt(10, 400));
  TEST_ASSERT_EQUAL_UINT32(100, c.msIntoSecond(kOrigin + 10500));
}

void test_survives_the_millisecond_counter_wrapping() {
  SecondClock c;
  const uint32_t nearEnd = 0xFFFFFFFFu - 1500;
  c.onReport(nearEnd + timing::kSentenceLatencyMs);
  c.onReport(nearEnd + 1000 + timing::kSentenceLatencyMs);
  c.onReport(nearEnd + 2000 + timing::kSentenceLatencyMs);     // wrapped
  TEST_ASSERT_EQUAL_UINT32(300, c.msIntoSecond(nearEnd + 2300));
}

// ---------------------------------------------------------------------------
//  Pulse per second
// ---------------------------------------------------------------------------
//  In these tests the reports arrive 50 ms later than the clock assumes, so
//  the estimate from the reports is 50 ms late and a pulse that is used shows
//  up as a phase 50 ms further on.
namespace {
constexpr uint32_t kRealLag = timing::kSentenceLatencyMs + 50;

// Seconds 0..n-1 with a pulse at the start of each and a report after it.
void runWithPulse(SecondClock& c, uint32_t seconds, uint32_t pulseOffset = 0) {
  for (uint32_t s = 0; s < seconds; ++s) {
    c.onPulse(kOrigin + s * 1000 + pulseOffset);
    c.onReport(kOrigin + s * 1000 + kRealLag);
  }
}
}  // namespace

void test_without_a_pulse_the_reports_are_used() {
  SecondClock c;
  for (uint32_t s = 0; s < 4; ++s) c.onReport(kOrigin + s * 1000 + kRealLag);
  const uint32_t now = kOrigin + 3500;
  TEST_ASSERT_TRUE(timing::PulseState::None == c.pulseState(now));
  TEST_ASSERT_FALSE(c.precise(now));
  TEST_ASSERT_EQUAL_UINT32(450, c.msIntoSecond(now));      // 50 ms late
  TEST_ASSERT_EQUAL_INT32(-1, c.reportLagMs());
}

void test_a_steady_pulse_sets_the_phase() {
  SecondClock c;
  runWithPulse(c, 2);
  // Two edges are one interval: not believed yet.
  TEST_ASSERT_TRUE(timing::PulseState::Rejected == c.pulseState(kOrigin + 1500));
  TEST_ASSERT_EQUAL_UINT32(450, c.msIntoSecond(kOrigin + 1500));

  c.onPulse(kOrigin + 2000);
  c.onReport(kOrigin + 2000 + kRealLag);
  const uint32_t now = kOrigin + 2500;
  TEST_ASSERT_TRUE(c.precise(now));
  TEST_ASSERT_EQUAL_UINT32(500, c.msIntoSecond(now));
  TEST_ASSERT_EQUAL_UINT32(kOrigin + 2000, c.secondStart(now));
  // And what the reports really take is now known.
  TEST_ASSERT_EQUAL_INT32(int32_t(kRealLag), c.reportLagMs());
}

void test_a_pulse_needs_reports_as_well() {
  SecondClock c;
  for (uint32_t s = 0; s < 4; ++s) c.onPulse(kOrigin + s * 1000);
  TEST_ASSERT_FALSE(c.synced(kOrigin + 3500));
  TEST_ASSERT_FALSE(c.precise(kOrigin + 3500));
}

void test_an_irregular_pulse_is_not_believed() {
  SecondClock c;
  runWithPulse(c, 4);
  TEST_ASSERT_TRUE(c.precise(kOrigin + 3500));

  // A stray edge in between, as noise on the line would give.
  c.onPulse(kOrigin + 3700);
  TEST_ASSERT_FALSE(c.precise(kOrigin + 3800));
  TEST_ASSERT_EQUAL_UINT32(750, c.msIntoSecond(kOrigin + 3800));   // reports again

  // Believed again after two clean intervals.
  for (uint32_t s = 4; s < 7; ++s) {
    c.onPulse(kOrigin + s * 1000);
    c.onReport(kOrigin + s * 1000 + kRealLag);
  }
  TEST_ASSERT_TRUE(c.precise(kOrigin + 6500));
}

void test_a_pulse_at_odds_with_the_reports_is_not_believed() {
  SecondClock c;
  // Steady, but 400 ms away from where the reports put the second: a line
  // that carries something else, or a receiver not yet aligned to UTC.
  runWithPulse(c, 5, 400);
  const uint32_t now = kOrigin + 4700;
  TEST_ASSERT_TRUE(timing::PulseState::Rejected == c.pulseState(now));
  TEST_ASSERT_EQUAL_UINT32(650, c.msIntoSecond(now));
}

void test_a_pulse_a_little_before_the_estimate_is_believed() {
  SecondClock c;
  // The reports are quicker than assumed, so the estimate is early and the
  // pulse comes after it.
  for (uint32_t s = 0; s < 4; ++s) {
    c.onPulse(kOrigin + s * 1000);
    c.onReport(kOrigin + s * 1000 + timing::kSentenceLatencyMs - 30);
  }
  const uint32_t now = kOrigin + 3500;
  TEST_ASSERT_TRUE(c.precise(now));
  TEST_ASSERT_EQUAL_UINT32(500, c.msIntoSecond(now));
}

void test_a_pulse_that_stops_gives_way_to_the_reports() {
  SecondClock c;
  runWithPulse(c, 4);
  // The reports carry on, the pulse does not.
  for (uint32_t s = 4; s < 8; ++s) c.onReport(kOrigin + s * 1000 + kRealLag);
  const uint32_t now = kOrigin + 7500;
  TEST_ASSERT_TRUE(timing::PulseState::None == c.pulseState(now));
  TEST_ASSERT_EQUAL_UINT32(450, c.msIntoSecond(now));
  TEST_ASSERT_EQUAL_INT32(-1, c.reportLagMs());
}

void test_the_pulse_survives_the_millisecond_counter_wrapping() {
  SecondClock c;
  const uint32_t nearEnd = 0xFFFFFFFFu - 2500;
  for (uint32_t s = 0; s < 5; ++s) {
    c.onPulse(nearEnd + s * 1000);
    c.onReport(nearEnd + s * 1000 + kRealLag);
  }
  // The last edges and reports lie past the wrap, the earlier ones before it.
  const uint32_t now = nearEnd + 4300;
  TEST_ASSERT_TRUE(c.precise(now));
  TEST_ASSERT_EQUAL_UINT32(300, c.msIntoSecond(now));
}

// ---------------------------------------------------------------------------
void test_slot_fires_once_per_second_inside_the_window() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};

  for (uint32_t s = 0; s < 20; ++s) {
    c.onReport(reportAt(s));
    unsigned fired = 0;
    uint32_t at = 0;
    for (uint32_t ms = 100; ms < 1000; ++ms) {
      if (t.due(c, w, kOrigin + s * 1000 + ms, s * 7919u)) { ++fired; at = ms; }
    }
    TEST_ASSERT_EQUAL_UINT32(1, fired);
    TEST_ASSERT_TRUE(at >= w.begin && at < w.end);
  }
}

void test_slot_moment_varies_between_seconds() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  uint32_t first = 0;
  bool differs = false;

  for (uint32_t s = 0; s < 10; ++s) {
    c.onReport(reportAt(s));
    for (uint32_t ms = 100; ms < 1000; ++ms) {
      if (t.due(c, w, kOrigin + s * 1000 + ms, s * 7919u + 13)) {
        if (s == 0) first = ms; else if (ms != first) differs = true;
      }
    }
  }
  TEST_ASSERT_TRUE(differs);
}

void test_slot_is_skipped_when_the_radio_was_busy_too_long() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  c.onReport(reportAt(0));

  // First asked after the deadline: nothing goes out in this second at all.
  bool fired = false;
  for (uint32_t ms = 650; ms < 1000; ++ms) fired |= t.due(c, w, kOrigin + ms, 5);
  TEST_ASSERT_FALSE(fired);

  // The next second is unaffected.
  c.onReport(reportAt(1));
  fired = false;
  for (uint32_t ms = 100; ms < 1000; ++ms) fired |= t.due(c, w, kOrigin + 1000 + ms, 5);
  TEST_ASSERT_TRUE(fired);
}

void test_slot_goes_out_late_but_before_the_deadline() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  c.onReport(reportAt(0));
  // Busy until 580 ms: still inside the slot, so it is sent rather than lost.
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 580, 0));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 590, 0));
}

void test_a_deferred_slot_fires_again_later() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 470, 0));
  // The channel was busy: try again 20 ms later, and only then.
  TEST_ASSERT_TRUE(t.defer(c, w, kOrigin + 470, 20));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 480, 0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 490, 0));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 495, 0));
}

void test_a_deferral_past_the_deadline_skips_the_second() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 590, 0));
  TEST_ASSERT_FALSE(t.defer(c, w, kOrigin + 590, 20));
  bool fired = false;
  for (uint32_t ms = 590; ms < 1000; ++ms) fired |= t.due(c, w, kOrigin + ms, 0);
  TEST_ASSERT_FALSE(fired);
  // The next second is unaffected.
  c.onReport(reportAt(1));
  fired = false;
  for (uint32_t ms = 100; ms < 1000; ++ms) fired |= t.due(c, w, kOrigin + 1000 + ms, 5);
  TEST_ASSERT_TRUE(fired);
}

void test_slot_never_fires_without_sync() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};
  bool fired = false;
  for (uint32_t ms = 0; ms < 3000; ++ms) fired |= t.due(c, w, ms, ms);
  TEST_ASSERT_FALSE(fired);
}

void test_slot_does_not_fire_twice_when_the_phase_is_corrected() {
  SecondClock c;
  SlotTimer t;
  const Window w{470, 540, 600};

  c.onReport(reportAt(0, 200));              // estimate 200 ms late
  unsigned fired = 0;
  // By the late estimate this is the window.
  for (uint32_t ms = 600; ms < 800; ++ms) fired += t.due(c, w, kOrigin + ms, 0);
  TEST_ASSERT_EQUAL_UINT32(1, fired);

  // Now the estimate snaps 200 ms earlier. The rest of this second must not
  // produce a second frame.
  c.onReport(kOrigin + 800 + 0);             // seen as early as it can be
  for (uint32_t ms = 800; ms < 1000; ++ms) fired += t.due(c, w, kOrigin + ms, 0);
  TEST_ASSERT_EQUAL_UINT32(1, fired);
}

void test_the_windows_stay_inside_their_slots() {
  // A frame due at `t` by this device's clock is on the air somewhere between
  // `first` and `last` of the true second: the clock may be off either way,
  // and the emission follows the moment it was due.
  using namespace timing;
  const auto first = [](const Window& w) {
    return int(w.begin) - kClockToleranceMs + kEmissionLeadMinMs;
  };
  const auto last = [](const Window& w) {
    return int(w.deadline) + kClockToleranceMs + kEmissionEndMaxMs;
  };

  // Slot 0, 400 to 800 ms.
  TEST_ASSERT_TRUE(first(kFlarmWindow) >= 400);
  TEST_ASSERT_TRUE(last(kFlarmWindow) <= 800);
  TEST_ASSERT_TRUE(first(kAdslUpperWindow) >= 400);
  TEST_ASSERT_TRUE(last(kAdslUpperWindow) <= 800);

  // Slot 1, 800 to 1200 ms.
  TEST_ASSERT_TRUE(first(kAdslLowerWindow) >= 800);
  TEST_ASSERT_TRUE(last(kAdslLowerWindow) <= 1200);
  // FLARM's slot 1 frame goes by the next second's clock.
  TEST_ASSERT_TRUE(1000 + first(kFlarmUpperWindow) >= 800);
  TEST_ASSERT_TRUE(1000 + last(kFlarmUpperWindow) <= 1200);
  // wide enough that two beacons side by side do not send at the same moment
  TEST_ASSERT_TRUE(kFlarmUpperWindow.end - kFlarmUpperWindow.begin >= 100);

  // Every ADS-L frame also has to lie inside the Direct slot, 450 to 1000 ms.
  // The low data rate channel has no other slot than that.
  TEST_ASSERT_TRUE(first(kAdslUpperWindow) >= 450);
  TEST_ASSERT_TRUE(last(kAdslLowerWindow) <= 1000);
  TEST_ASSERT_TRUE(first(kAdslLdrWindow) >= 450);
  TEST_ASSERT_TRUE(last(kAdslLdrWindow) <= 1000);

  // One radio: a frame that was due at the end of its window has let go of it
  // before the next window opens,
  TEST_ASSERT_TRUE(kFlarmWindow.end + kRadioBusyMaxMs <= kAdslUpperWindow.begin);
  TEST_ASSERT_TRUE(kAdslUpperWindow.end + kRadioBusyMaxMs <= kAdslLdrWindow.begin);
  TEST_ASSERT_TRUE(kAdslLdrWindow.end + kRadioBusyMaxMs <= kAdslLowerWindow.begin);
  // and one that had to wait for the channel until its deadline still leaves
  // the next one time before its own.
  TEST_ASSERT_TRUE(kFlarmWindow.deadline + kRadioBusyMaxMs <= kAdslUpperWindow.deadline);
  TEST_ASSERT_TRUE(kAdslUpperWindow.deadline + kRadioBusyMaxMs <= kAdslLdrWindow.deadline);
  TEST_ASSERT_TRUE(kAdslLdrWindow.deadline + kRadioBusyMaxMs <= kAdslLowerWindow.deadline);

  // With the second known exactly only the emission's own timing counts.
  TEST_ASSERT_TRUE(int(kAdslLowerWindowPrecise.begin) + kEmissionLeadMinMs >= 800);
  TEST_ASSERT_TRUE(int(kAdslLowerWindowPrecise.deadline) + kEmissionEndMaxMs <= 1000);
  TEST_ASSERT_TRUE(kAdslLdrWindow.deadline + kRadioBusyMaxMs <=
                   kAdslLowerWindowPrecise.deadline);
  // FLARM's second frame comes after the lower ADS-L frame, also with the
  // wider window of a pulse clock, and leaves the radio before FANET's window
  // of the next second opens.
  TEST_ASSERT_TRUE(kAdslLowerWindow.end + kRadioBusyMaxMs <= 1000 + kFlarmUpperWindow.begin);
  TEST_ASSERT_TRUE(kAdslLowerWindow.deadline + kRadioBusyMaxMs <=
                   1000 + kFlarmUpperWindow.deadline);
  TEST_ASSERT_TRUE(kAdslLowerWindowPrecise.deadline + kRadioBusyMaxMs <=
                   1000 + kFlarmUpperWindow.deadline);
  TEST_ASSERT_TRUE(kFlarmUpperWindow.end + kRadioBusyMaxMs <= kFanetWindow.begin);
  TEST_ASSERT_TRUE(kFlarmUpperWindow.deadline + kRadioBusyMaxMs <= kFanetWindow.begin);
  // And LoRa stays clear of all of them.
  TEST_ASSERT_TRUE(kFanetWindow.deadline + 60 <= kFlarmWindow.begin);
  // The 60 ms are FANET's longest frame, our name, at the slowest coding rate.
  TEST_ASSERT_TRUE(airtime::loraUs(proto::fanet::kNameMaxBytes, 7, 250000, 8, 12) <= 60000);

  // With listening before talk a frequency rests for 100 ms after each frame
  // (airtime.h). The next frame on the same one may then have to wait, but
  // has to fit before its own deadline even when the one before went out at
  // its latest. 868.2: FANET, FLARM in slot 0, the lower ADS-L frame, and
  // FANET of the next second; 868.4: the upper ADS-L frame, FLARM in slot 1.
  static constexpr int kRest = 100;
  const auto rested = [](const Window& before, const Window& after, int afterOffset) {
    return int(before.deadline) + kEmissionEndMaxMs + kRest <= int(after.deadline) + afterOffset;
  };
  TEST_ASSERT_TRUE(rested(kFanetWindow, kFlarmWindow, 0));
  TEST_ASSERT_TRUE(rested(kFlarmWindow, kAdslLowerWindow, 0));
  TEST_ASSERT_TRUE(rested(kAdslLowerWindowPrecise, kFanetWindow, 1000));
  TEST_ASSERT_TRUE(rested(kAdslUpperWindow, kFlarmUpperWindow, 1000));
  TEST_ASSERT_TRUE(rested(kFlarmUpperWindow, kAdslUpperWindow, 0));
}

// ---------------------------------------------------------------------------
extern "C" void test_flarm_is_received_on_the_channel_of_its_slot() {
  TEST_ASSERT_FALSE(timing::flarmRxUpper(400));      // slot 0, 868.2
  TEST_ASSERT_FALSE(timing::flarmRxUpper(789));
  TEST_ASSERT_TRUE(timing::flarmRxUpper(790));       // slot 1, 868.4
  TEST_ASSERT_TRUE(timing::flarmRxUpper(999));
  TEST_ASSERT_TRUE(timing::flarmRxUpper(320));       // a late one, 1320 ms
  TEST_ASSERT_FALSE(timing::flarmRxUpper(350));
}

void test_adsl_is_received_on_the_channel_of_its_slot() {
  TEST_ASSERT_FALSE(timing::adslRxUpper(100));
  TEST_ASSERT_TRUE(timing::adslRxUpper(600));        // first slot, 868.4
  TEST_ASSERT_FALSE(timing::adslRxUpper(850));       // second slot, 868.2
}

void test_latency_is_set_per_board() {
  timing::SecondClock c;
  c.setLatencyMs(75);
  for (uint32_t s = 0; s < 5; ++s) c.onReport(kOrigin + s * 1000 + 75);
  const uint32_t now = kOrigin + 4 * 1000 + 300;
  TEST_ASSERT_TRUE(c.synced(now));
  TEST_ASSERT_UINT32_WITHIN(1, 300, c.msIntoSecond(now));
}

// A frame sent every five seconds, as FANET is, scheduled the way the main
// loop does it: asked for once its interval has passed, then at the moment the
// timer picks. Every start has to lie inside the window, in both halves of it.
void test_an_interval_frame_is_spread_over_its_window() {
  timing::SecondClock c;
  timing::SlotTimer slot;
  const timing::Window w = timing::kFanetWindow;
  const uint32_t kInterval = 5000;
  uint32_t last = kOrigin, seed = 12345;
  unsigned sent = 0, firstHalf = 0, late = 0;

  for (uint32_t now = kOrigin; sent < 600; ++now) {
    const uint32_t ms = (now - kOrigin) % 1000;
    if (ms == 45) c.onReport(now);
    if (now - last < kInterval) continue;
    seed = seed * 1664525u + 1013904223u;
    if (!slot.due(c, w, now, seed >> 8)) continue;
    const uint32_t at = c.msIntoSecond(now);
    ++sent;
    if (at < uint32_t(w.begin + w.end) / 2) ++firstHalf;
    if (at >= w.end) ++late;
    last = timing::intervalStart(c, now);
  }
  TEST_ASSERT_EQUAL_UINT(0, late);
  TEST_ASSERT_UINT_WITHIN(60, 300, firstHalf);
}

// The second a FLARM frame is keyed with. A report on the full second comes
// in some 45 to 100 ms after it, the others of four a second in between.
void test_flarm_key_second() {
  uint32_t key = 0;
  // first slot: the report of this second is in
  TEST_ASSERT_TRUE(timing::flarmKeySecond(1000, 45, false, key));
  TEST_ASSERT_EQUAL_UINT32(1000, key);
  TEST_ASSERT_TRUE(timing::flarmKeySecond(1000, 295, false, key));     // its second of four
  TEST_ASSERT_EQUAL_UINT32(1000, key);
  // first slot, the last report is of the second before: no frame
  TEST_ASSERT_FALSE(timing::flarmKeySecond(999, -205, false, key));
  TEST_ASSERT_FALSE(timing::flarmKeySecond(999, -925, false, key));
  // second slot, due before the first report of the new second is in
  TEST_ASSERT_TRUE(timing::flarmKeySecond(999, -205, true, key));
  TEST_ASSERT_EQUAL_UINT32(999, key);
  TEST_ASSERT_TRUE(timing::flarmKeySecond(999, -925, true, key));      // at one fix a second
  TEST_ASSERT_EQUAL_UINT32(999, key);
  // second slot, due after it
  TEST_ASSERT_TRUE(timing::flarmKeySecond(1000, 45, true, key));
  TEST_ASSERT_EQUAL_UINT32(999, key);
  // nothing for more than a second
  TEST_ASSERT_FALSE(timing::flarmKeySecond(998, -1205, true, key));
}

void setUp() {}
extern "C" void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_unsynced_without_a_report);
  RUN_TEST(test_phase_follows_the_report);
  RUN_TEST(test_a_late_report_does_not_move_the_phase);
  RUN_TEST(test_an_earlier_report_is_taken_at_once);
  RUN_TEST(test_a_lasting_shift_later_is_followed);
  RUN_TEST(test_sync_expires);
  RUN_TEST(test_history_is_dropped_after_a_gap);
  RUN_TEST(test_survives_the_millisecond_counter_wrapping);
  RUN_TEST(test_without_a_pulse_the_reports_are_used);
  RUN_TEST(test_a_steady_pulse_sets_the_phase);
  RUN_TEST(test_a_pulse_needs_reports_as_well);
  RUN_TEST(test_an_irregular_pulse_is_not_believed);
  RUN_TEST(test_a_pulse_at_odds_with_the_reports_is_not_believed);
  RUN_TEST(test_a_pulse_a_little_before_the_estimate_is_believed);
  RUN_TEST(test_a_pulse_that_stops_gives_way_to_the_reports);
  RUN_TEST(test_the_pulse_survives_the_millisecond_counter_wrapping);
  RUN_TEST(test_slot_fires_once_per_second_inside_the_window);
  RUN_TEST(test_slot_moment_varies_between_seconds);
  RUN_TEST(test_slot_is_skipped_when_the_radio_was_busy_too_long);
  RUN_TEST(test_slot_goes_out_late_but_before_the_deadline);
  RUN_TEST(test_a_deferred_slot_fires_again_later);
  RUN_TEST(test_a_deferral_past_the_deadline_skips_the_second);
  RUN_TEST(test_slot_never_fires_without_sync);
  RUN_TEST(test_slot_does_not_fire_twice_when_the_phase_is_corrected);
  RUN_TEST(test_the_windows_stay_inside_their_slots);
  RUN_TEST(test_flarm_is_received_on_the_channel_of_its_slot);
  RUN_TEST(test_adsl_is_received_on_the_channel_of_its_slot);
  RUN_TEST(test_latency_is_set_per_board);
  RUN_TEST(test_an_interval_frame_is_spread_over_its_window);
  RUN_TEST(test_flarm_key_second);
  return UNITY_END();
}

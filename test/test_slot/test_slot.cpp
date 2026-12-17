// Host tests for the UTC second estimate and the transmit slot timing.

#include <unity.h>

#include "slot_clock.h"
#include <initializer_list>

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
  TEST_ASSERT_TRUE(first(kFlarmUpperWindow) >= 800);
  TEST_ASSERT_TRUE(last(kFlarmUpperWindow) <= 1200);
  // keyed with the slot's second, so it may be due past 1000 (slotUnixTime()).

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
  TEST_ASSERT_TRUE(kAdslLowerWindow.end + kRadioBusyMaxMs <= kFlarmUpperWindow.begin);
  TEST_ASSERT_TRUE(kAdslLowerWindow.deadline + kRadioBusyMaxMs <= kFlarmUpperWindow.deadline);
  TEST_ASSERT_TRUE(kAdslLowerWindowPrecise.deadline + kRadioBusyMaxMs <=
                   kFlarmUpperWindow.deadline);
  TEST_ASSERT_TRUE(int(kFlarmUpperWindow.end) + kRadioBusyMaxMs - 1000 <= int(kFanetWindow.begin));
  // And LoRa stays clear of all of them.
  TEST_ASSERT_TRUE(kFanetWindow.deadline + 60 <= kFlarmWindow.begin);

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
  TEST_ASSERT_TRUE(rested(kAdslUpperWindow, kFlarmUpperWindow, 0));
  TEST_ASSERT_TRUE(rested(kFlarmUpperWindow, kAdslUpperWindow, 1000));
}

void test_a_window_reaches_into_the_next_second() {
  SecondClock c;
  SlotTimer t;
  const Window w{972, 1060, 1100};
  unsigned fired = 0;
  uint32_t lastFire = 0;
  for (uint32_t s = 0; s < 20; ++s) {
    for (uint32_t ms = 0; ms < 1000; ++ms) {
      const uint32_t now = kOrigin + s * 1000 + ms;
      if (now == reportAt(s)) c.onReport(now);
      if (s == 0 && ms < timing::kSentenceLatencyMs) continue;     // not synced yet
      if (t.due(c, w, now, s * 7919u + 3)) {
        // Inside the window of the second before, or late in this one.
        TEST_ASSERT_TRUE(ms >= w.begin || ms < uint32_t(w.end - 1000));
        if (fired) TEST_ASSERT_TRUE(now - lastFire > 500);
        lastFire = now;
        ++fired;
      }
    }
  }
  TEST_ASSERT_TRUE(fired >= 19 && fired <= 20);
}

void test_a_deferral_crosses_the_second() {
  SecondClock c;
  SlotTimer t;
  const Window w{972, 1060, 1100};
  c.onReport(reportAt(0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 990, 0));
  TEST_ASSERT_TRUE(t.defer(c, w, kOrigin + 990, 30));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 1010, 0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 1020, 0));
  // Busy again, and the report of the next second comes in meanwhile.
  TEST_ASSERT_TRUE(t.defer(c, w, kOrigin + 1020, 40));
  c.onReport(reportAt(1));
  TEST_ASSERT_FALSE(t.due(c, w, kOrigin + 1055, 0));
  TEST_ASSERT_TRUE(t.due(c, w, kOrigin + 1060, 0));
  // Past the deadline no deferral is taken.
  TEST_ASSERT_FALSE(t.defer(c, w, kOrigin + 1090, 20));
  // And the next second picks its own moment as usual.
  bool fired = false;
  for (uint32_t ms = 1100; ms < 2100; ++ms) fired |= t.due(c, w, kOrigin + ms, 7);
  TEST_ASSERT_TRUE(fired);
}

void test_the_slot_keeps_its_second() {
  using timing::slotUnixTime;
  // Report of second 1000 began at local 5000.
  TEST_ASSERT_EQUAL_UINT32(1000, slotUnixTime(1000, 5000, 5000));
  TEST_ASSERT_EQUAL_UINT32(1001, slotUnixTime(1000, 5000, 6003));
  // Slot 1 of second 1000, sent when the report of 1001 is in.
  TEST_ASSERT_EQUAL_UINT32(1000, slotUnixTime(1001, 6000, 4998 + 2));
  TEST_ASSERT_EQUAL_UINT32(1000, slotUnixTime(1001, 6002, 5000));
  // Across the wrap of millis().
  TEST_ASSERT_EQUAL_UINT32(1000, slotUnixTime(1001, 0x00000100U, 0x00000100U - 1000U));
}

void test_flarm_takes_the_slot_adsl_leaves() {
  using namespace timing;
  const auto first = [](const Window& w) {
    return int(w.begin) - kClockToleranceMs + kEmissionLeadMinMs;
  };
  const auto last = [](const Window& w) {
    return int(w.deadline) + kClockToleranceMs + kEmissionEndMaxMs;
  };
  static constexpr int kRest = 100;
  const auto rested = [](const Window& before, const Window& after, int afterOffset) {
    return int(before.deadline) + kEmissionEndMaxMs + kRest <= int(after.deadline) + afterOffset;
  };

  // The plan: ADS-L in exactly one slot when it sends, in none otherwise.
  TEST_ASSERT_TRUE(planSecond(true, true).adslInSlot0 && !planSecond(true, true).adslInSlot1);
  TEST_ASSERT_TRUE(!planSecond(true, false).adslInSlot0 && planSecond(true, false).adslInSlot1);
  TEST_ASSERT_FALSE(planSecond(false, true).adsl());
  TEST_ASSERT_FALSE(planSecond(false, false).adsl());

  // The narrow windows only where ADS-L takes the slot.
  const SlotPlan upper = planSecond(true, true), lower = planSecond(true, false), none;
  TEST_ASSERT_TRUE(&flarmWindow(upper, false) == &kFlarmWindow);
  TEST_ASSERT_TRUE(&flarmWindow(lower, false) == &kFlarmWindowWide);
  TEST_ASSERT_TRUE(&flarmWindow(lower, true)  == &kFlarmWindowWideLdr);
  TEST_ASSERT_TRUE(&flarmWindow(none, false)  == &kFlarmWindowWide);
  TEST_ASSERT_TRUE(&flarmUpperWindow(lower) == &kFlarmUpperWindow);
  TEST_ASSERT_TRUE(&flarmUpperWindow(upper) == &kFlarmUpperWindowWide);
  TEST_ASSERT_TRUE(&flarmUpperWindow(none)  == &kFlarmUpperWindowWide);

  // Slot 0, wide: inside the slot, done with the radio before the lower ADS-L
  // frame and leaving 868.2 its rest before that one's deadline, with and
  // without the pulse; with LDR, done before the LDR window.
  for (const Window* w : {&kFlarmWindowWide, &kFlarmWindowWideLdr}) {
    TEST_ASSERT_TRUE(w->begin <= w->end && w->end <= w->deadline);
    TEST_ASSERT_TRUE(first(*w) >= 400);
    TEST_ASSERT_TRUE(last(*w) <= 800);
    TEST_ASSERT_TRUE(w->deadline + kRadioBusyMaxMs <= kAdslLowerWindow.begin);
    TEST_ASSERT_TRUE(w->deadline + kRadioBusyMaxMs <= kAdslLowerWindowPrecise.begin);
    TEST_ASSERT_TRUE(rested(*w, kAdslLowerWindow, 0));
    TEST_ASSERT_TRUE(rested(*w, kAdslLowerWindowPrecise, 0));
    TEST_ASSERT_TRUE(rested(kFanetWindow, *w, 0));
    TEST_ASSERT_TRUE(kFanetWindow.deadline + 60 <= w->begin);
  }
  TEST_ASSERT_TRUE(kFlarmWindowWideLdr.deadline + kRadioBusyMaxMs <= kAdslLdrWindow.begin);

  // Slot 1, wide: inside the slot and due within its second, after the upper
  // ADS-L frame has left 868.4 its rest, and leaving the radio to FANET of
  // the next second and 868.4 its rest before the next upper ADS-L frame.
  const Window& u = kFlarmUpperWindowWide;
  TEST_ASSERT_TRUE(u.begin <= u.end && u.end <= u.deadline);
  TEST_ASSERT_TRUE(first(u) >= 800);
  TEST_ASSERT_TRUE(last(u) <= 1200);
  TEST_ASSERT_TRUE(int(kAdslUpperWindow.deadline) + kEmissionEndMaxMs + kRest <= int(u.begin));
  TEST_ASSERT_TRUE(kAdslLdrWindow.end + kRadioBusyMaxMs <= u.begin);
  TEST_ASSERT_TRUE(kAdslLdrWindow.deadline + kRadioBusyMaxMs <= u.deadline);
  TEST_ASSERT_TRUE(int(u.end) + kRadioBusyMaxMs - 1000 <= int(kFanetWindow.begin));
  TEST_ASSERT_TRUE(rested(u, kAdslUpperWindow, 1000));

  // Wider is the point: at least three times the room of the narrow ones.
  TEST_ASSERT_TRUE(kFlarmWindowWide.end - kFlarmWindowWide.begin >=
                   3 * (kFlarmWindow.end - kFlarmWindow.begin));
  // In slot 1 even the window after the lower ADS-L frame has room now.
  TEST_ASSERT_TRUE(kFlarmUpperWindow.end - kFlarmUpperWindow.begin >= 80);
  TEST_ASSERT_TRUE(u.end - u.begin >= 200);
}

void test_a_second_is_marked_once() {
  timing::SecondMark m;
  TEST_ASSERT_TRUE(m.advance(1000));
  TEST_ASSERT_FALSE(m.advance(1000));
  TEST_ASSERT_FALSE(m.advance(1003));        // the estimate wobbles
  TEST_ASSERT_FALSE(m.advance(998));
  TEST_ASSERT_TRUE(m.advance(2001));
  timing::SecondMark w;                      // across the wrap of millis()
  TEST_ASSERT_TRUE(w.advance(0xFFFFFF00U));
  TEST_ASSERT_FALSE(w.advance(0xFFFFFF02U));
  TEST_ASSERT_TRUE(w.advance(0xFFFFFF00U + 1000U));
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
  RUN_TEST(test_flarm_takes_the_slot_adsl_leaves);
  RUN_TEST(test_a_second_is_marked_once);
  RUN_TEST(test_a_window_reaches_into_the_next_second);
  RUN_TEST(test_a_deferral_crosses_the_second);
  RUN_TEST(test_the_slot_keeps_its_second);
  RUN_TEST(test_flarm_is_received_on_the_channel_of_its_slot);
  RUN_TEST(test_adsl_is_received_on_the_channel_of_its_slot);
  return UNITY_END();
}

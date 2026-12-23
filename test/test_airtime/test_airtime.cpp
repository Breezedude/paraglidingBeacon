// Host tests for the airtime account. The point of the module is a limit that
// holds whatever the pattern of transmissions, so most of these try to break
// it: a sender that takes every chance, over hours, and the worst moment to
// look at the result.

#include <unity.h>

#include <cstdint>
#include <deque>

#include "airtime.h"

using namespace airtime;

namespace {

// The most time on air any one-hour window holds, for transmissions given as
// (start, duration) in milliseconds.
uint64_t worstHourUs(const std::deque<std::pair<uint64_t, uint32_t>>& sent) {
  uint64_t worst = 0, inWindow = 0;
  size_t   first = 0;
  for (size_t i = 0; i < sent.size(); ++i) {
    inWindow += sent[i].second;
    while (sent[i].first - sent[first].first >= kHourMs) {
      inWindow -= sent[first].second;
      ++first;
    }
    if (inWindow > worst) worst = inWindow;
  }
  return worst;
}

// Sends a frame of `costUs` whenever the budget allows, checking every
// `stepMs`, for `hours`. Returns the worst hour.
uint64_t greedy(const Rule& rule, uint32_t costUs, uint32_t stepMs, unsigned hours,
                uint32_t startMs = 0) {
  Budget budget;
  budget.setRule(rule, startMs);
  std::deque<std::pair<uint64_t, uint32_t>> sent;
  for (uint64_t t = 0; t < uint64_t(hours) * kHourMs; t += stepMs) {
    const uint32_t now = uint32_t(startMs + t);    // wraps like millis()
    if (budget.affordable(now, costUs)) {
      budget.charge(now, costUs);
      sent.emplace_back(t, costUs);
    }
  }
  return worstHourUs(sent);
}

}  // namespace

// ---- time on air -------------------------------------------------------------

void test_lora_time_on_air() {
  // SF7, 250 kHz, 4/5, preamble 12, 15 bytes: 16.25 preamble symbols and 33
  // payload symbols of 0.512 ms each.
  TEST_ASSERT_UINT32_WITHIN(2, 25216, loraUs(15, 7, 250000, 5, 12));
  // Longer payloads cost whole blocks of five symbols.
  TEST_ASSERT_TRUE(loraUs(16, 7, 250000, 5, 12) >= loraUs(15, 7, 250000, 5, 12));
  TEST_ASSERT_UINT32_WITHIN(2, 25216 + 5 * 512, loraUs(18, 7, 250000, 5, 12));
}

void test_fsk_time_on_air() {
  // 8 preamble bits, 8 sync bytes and 52 bytes at 100 kbit/s: 488 bits.
  TEST_ASSERT_EQUAL_UINT32(4880, fskUs(52, 8, 8, 100000));
  TEST_ASSERT_EQUAL_UINT32(4560, fskUs(48, 8, 8, 100000));
}

// ---- the account ---------------------------------------------------------------

void test_starts_full_and_empties() {
  Budget budget;
  budget.setRule(kDutyCycle, 1000);
  TEST_ASSERT_EQUAL_INT64(kDutyCycle.capacityUs, budget.levelUs(1000));
  TEST_ASSERT_TRUE(budget.affordable(1000, kDutyCycle.capacityUs));
  budget.charge(1000, kDutyCycle.capacityUs);
  TEST_ASSERT_FALSE(budget.affordable(1000, 1));
}

void test_refills_at_the_rate() {
  Budget budget;
  budget.setRule(kDutyCycle, 0);
  budget.charge(0, kDutyCycle.capacityUs);
  // One second refills 9 ms.
  TEST_ASSERT_EQUAL_INT64(9000, budget.levelUs(1000));
  TEST_ASSERT_TRUE(budget.affordable(1000, 9000));
  TEST_ASSERT_FALSE(budget.affordable(1000, 9001));
}

void test_never_exceeds_capacity() {
  Budget budget;
  budget.setRule(kPolite, 0);
  TEST_ASSERT_EQUAL_INT64(kPolite.capacityUs, budget.levelUs(10 * kHourMs));
}

void test_reserve_holds_back() {
  Budget budget;
  budget.setRule(kDutyCycle, 0);
  budget.charge(0, kDutyCycle.capacityUs - 30000);       // 30 ms left
  TEST_ASSERT_TRUE(budget.affordable(0, 25000));
  TEST_ASSERT_FALSE(budget.affordable(0, 25000, 10000));
  TEST_ASSERT_TRUE(budget.affordable(0, 20000, 10000));
}

void test_overrun_goes_negative_and_is_paid_back() {
  Budget budget;
  budget.setRule(kDutyCycle, 0);
  budget.charge(0, kDutyCycle.capacityUs + 18000);       // 18 ms over
  TEST_ASSERT_EQUAL_INT64(-18000, budget.levelUs(0));
  TEST_ASSERT_FALSE(budget.affordable(1000, 1));
  TEST_ASSERT_TRUE(budget.affordable(3000, 9000));
}

void test_duty_cycle_holds_for_any_hour() {
  // A FANET frame, tried every 10 ms for three hours.
  TEST_ASSERT_TRUE(greedy(kDutyCycle, 25216, 10, 3) <= 36000000ULL);
  // Short FSK frames, tried every millisecond.
  TEST_ASSERT_TRUE(greedy(kDutyCycle, 4880, 1, 3) <= 36000000ULL);
}

void test_polite_limit_holds_for_any_hour() {
  TEST_ASSERT_TRUE(greedy(kPolite, 25216, 10, 3) <= 100000000ULL);
  TEST_ASSERT_TRUE(greedy(kPolite, 4880, 1, 3) <= 100000000ULL);
}

void test_holds_across_the_millis_wrap() {
  const uint32_t nearWrap = 0xFFFFFFFFu - kHourMs / 2;
  TEST_ASSERT_TRUE(greedy(kDutyCycle, 25216, 10, 2, nearWrap) <= 36000000ULL);
}

void test_the_budget_is_used_not_just_respected() {
  // A limiter that never sends would pass the tests above. Over three hours a
  // greedy sender should get close to the refill rate.
  const uint64_t worst = greedy(kDutyCycle, 25216, 10, 3);
  TEST_ASSERT_TRUE(worst >= 32000000ULL);
}

void test_switching_to_the_stricter_rule_clips() {
  Budget budget;
  budget.setRule(kPolite, 0);
  budget.setRule(kDutyCycle, 0);
  TEST_ASSERT_EQUAL_INT64(kDutyCycle.capacityUs, budget.levelUs(0));
}

// ---- the pause per frequency ---------------------------------------------------

// ---------------------------------------------------------------------------
//  What a flight looks like to the account: FLARM and ADS-L once a second,
//  FANET giving way to two seconds' worth of them, as radio.cpp does it.
//  Returns how many of the FANET frames that were due went out.
// ---------------------------------------------------------------------------
namespace {

struct FlightResult { unsigned fanetDue, fanetSent, slottedSkipped; };

FlightResult fly(const Rule& rule, uint32_t fanetEveryMs, unsigned minutes,
                 uint32_t flarmBookedUs, uint32_t adslBookedUs, uint32_t fanetBookedUs) {
  const uint32_t flarmUs = fskUs(52, 8, 8, 100000);       // what is admitted on
  const uint32_t adslUs  = fskUs(48, 8, 8, 100000);
  const uint32_t fanetUs = loraUs(15, 7, 250000, 5, 12);
  const uint32_t reserve = 2 * (flarmUs + adslUs);

  Budget budget;
  budget.setRule(rule, 0);
  FlightResult r{};
  uint32_t fanetDueAt = 0;
  for (uint32_t s = 0; s < minutes * 60U; ++s) {
    const uint32_t t = s * 1000U;
    if (t >= fanetDueAt) {                      // stays due until it went out
      if (fanetDueAt == t) ++r.fanetDue;
      if (budget.affordable(t + 100, fanetUs, reserve)) {
        budget.charge(t + 100, fanetBookedUs);
        ++r.fanetSent;
        fanetDueAt = t + fanetEveryMs;
      }
    }
    if (budget.affordable(t + 500, flarmUs)) budget.charge(t + 500, flarmBookedUs);
    else ++r.slottedSkipped;
    if (budget.affordable(t + 650, adslUs)) budget.charge(t + 650, adslBookedUs);
    else ++r.slottedSkipped;
  }
  return r;
}

}  // namespace

// The default while flying, FANET every two seconds beside FLARM and ADS-L,
// fits the polite limit for as long as the flight lasts.
void test_three_protocols_fit_for_a_whole_flight() {
  const uint32_t flarmUs = fskUs(52, 8, 8, 100000);
  const uint32_t adslUs  = fskUs(48, 8, 8, 100000);
  const uint32_t fanetUs = loraUs(15, 7, 250000, 5, 12);

  const FlightResult r = fly(kPolite, 2000, 240, flarmUs, adslUs, fanetUs);
  TEST_ASSERT_EQUAL_UINT32(0, r.slottedSkipped);
  TEST_ASSERT_EQUAL_UINT32(240 * 30, r.fanetSent);
}

namespace {
// A flight as it is sent, with everything on: FLARM in both slots, ADS-L once
// a second, alternating its frequency, FANET every 5 s with the longer coding
// rate it uses among few neighbours, and FANET's reserve as Radio::setAccess()
// computes it.
struct AsSent { unsigned lost, slotted, fanetSent; };
AsSent flyAsSent(const Rule& rule, unsigned hours) {
  const uint32_t flarmUs = fskUs(52, 8, 8, 100000);
  const uint32_t adslUs  = fskUs(48, 8, 8, 100000);
  const uint32_t fanetUs = loraUs(15, 7, 250000, 8, 12);
  const uint32_t reserve = 2 * (2 * flarmUs + adslUs);
  Budget budget;
  budget.setRule(rule, 0);
  AsSent r{};
  uint32_t fanetDueAt = 0;
  for (uint32_t s = 0; s < hours * 3600U; ++s) {
    const uint32_t t = s * 1000U;
    if (t >= fanetDueAt && budget.affordable(t + 250, fanetUs, reserve)) {
      budget.charge(t + 250, fanetUs);
      ++r.fanetSent;
      fanetDueAt = t + 5000;
    }
    const uint32_t at[3]   = {520, 640, 1050};
    const uint32_t cost[3] = {flarmUs, adslUs, flarmUs};
    for (int i = 0; i < 3; ++i) {
      ++r.slotted;
      if (budget.affordable(t + at[i], cost[i])) budget.charge(t + at[i], cost[i]);
      else ++r.lost;
    }
  }
  return r;
}
}  // namespace

// Some 14 ms a second slotted, and 7 for FANET, against the 25 the account
// refills: four hours, nothing lost, FANET every 5 s as set.
void test_everything_as_sent_fits_for_four_hours() {
  const AsSent r = flyAsSent(kPolite, 4);
  TEST_ASSERT_EQUAL_UINT32(0, r.lost);
  TEST_ASSERT_EQUAL_UINT32(4 * 3600 / 5, r.fanetSent);
}

// Without listening before talk the 1 % rule applies, 9 ms a second, less
// than FLARM and ADS-L need on their own: about a third of their frames is
// lost, and FANET, which gives way, hardly goes out. This is why the switch
// is under Debug.
void test_without_listening_the_slotted_frames_do_not_fit() {
  const AsSent r = flyAsSent(kDutyCycle, 2);
  TEST_ASSERT_TRUE(r.lost * 100 > r.slotted * 30 && r.lost * 100 < r.slotted * 45);
  TEST_ASSERT_TRUE(r.fanetSent < 2 * 3600 / 5 / 10);
}

// Booked at how long the driver's transmit call takes, 13 ms for the short
// frames and 30 ms for FANET as measured on a T1000-E, the same flight does
// not fit: this is what the firmware did, and why FANET went quiet.
void test_booking_the_call_instead_of_the_frame_starves_fanet() {
  const FlightResult r = fly(kPolite, 2000, 60, 13000, 13000, 30000);
  // The first ten minutes go out from what the account starts with.
  TEST_ASSERT_TRUE(r.fanetSent < 400);
  TEST_ASSERT_TRUE(r.slottedSkipped > 100);
}

// FANET once a second beside the other two is more than the limit allows.
// FANET gives way: about two frames in three seconds, and nothing else lost.
void test_fanet_every_second_beside_the_others_is_thinned_out() {
  const uint32_t flarmUs = fskUs(52, 8, 8, 100000);
  const uint32_t adslUs  = fskUs(48, 8, 8, 100000);
  const uint32_t fanetUs = loraUs(15, 7, 250000, 5, 12);

  const FlightResult r = fly(kPolite, 1000, 120, flarmUs, adslUs, fanetUs);
  TEST_ASSERT_EQUAL_UINT32(0, r.slottedSkipped);
  // The second hour, when what the account started with is long gone.
  const FlightResult first = fly(kPolite, 1000, 60, flarmUs, adslUs, fanetUs);
  const unsigned secondHour = r.fanetSent - first.fanetSent;
  TEST_ASSERT_TRUE(secondHour > 2000 && secondHour < 2400);   // of 3600 wanted
}

void test_off_time() {
  OffTime off;
  TEST_ASSERT_EQUAL_UINT32(0, off.waitMs(500, 0));
  off.transmitted(1000, 0);
  TEST_ASSERT_EQUAL_UINT32(100, off.waitMs(1000, 0));
  TEST_ASSERT_EQUAL_UINT32(40, off.waitMs(1060, 0));
  TEST_ASSERT_EQUAL_UINT32(0, off.waitMs(1100, 0));
  // The other channel is not affected.
  TEST_ASSERT_EQUAL_UINT32(0, off.waitMs(1000, 1));
  // Out of range is never held back.
  TEST_ASSERT_EQUAL_UINT32(0, off.waitMs(1000, 7));
}

void test_off_time_across_the_wrap() {
  OffTime off;
  off.transmitted(0xFFFFFFF0u, 1);
  TEST_ASSERT_EQUAL_UINT32(100 - 0x20, off.waitMs(0x10, 1));
}

void test_load_says_nothing_before_it_knows() {
  Load load;
  for (int i = 0; i < 15; ++i) load.sample(true, 1000);
  TEST_ASSERT_EQUAL_UINT8(0, load.percent(1000));
  load.sample(true, 1000);
  TEST_ASSERT_EQUAL_UINT8(100, load.percent(1000));
}

void test_load_follows_the_channel() {
  Load load;
  for (int i = 0; i < 400; ++i) load.sample(i % 4 == 0, 1000);  // a quarter busy
  TEST_ASSERT_UINT8_WITHIN(4, 25, load.percent(1000));
  for (int i = 0; i < 400; ++i) load.sample(false, 1000);       // and empty again
  TEST_ASSERT_EQUAL_UINT8(0, load.percent(1000));
}

// Without attempts there is nothing to say about the band: the figure of a
// minute ago is dropped, and the next attempts start from nothing.
void test_load_expires_without_attempts() {
  Load load;
  for (int i = 0; i < 100; ++i) load.sample(true, 1000 + i * 300);
  const uint32_t last = 1000 + 99 * 300;
  TEST_ASSERT_EQUAL_UINT8(100, load.percent(last + Load::kStaleMs - 1));
  TEST_ASSERT_EQUAL_UINT8(0, load.percent(last + Load::kStaleMs));
  load.sample(false, last + Load::kStaleMs + 5000);
  TEST_ASSERT_EQUAL_UINT8(0, load.percent(last + Load::kStaleMs + 5000));
  // a frame every ten seconds, as on the ground, keeps it alive
  Load slow;
  for (int i = 0; i < 20; ++i) slow.sample(true, 1000 + i * 10000);
  TEST_ASSERT_EQUAL_UINT8(100, slow.percent(1000 + 19 * 10000 + 9000));
}

// The first rule set is the one the account starts full under.
void test_starts_full_under_the_rule_it_is_given() {
  Budget polite;
  polite.setRule(kPolite, 5000);
  TEST_ASSERT_EQUAL_INT64(kPolite.capacityUs, polite.levelUs(5000));
  Budget duty;
  duty.setRule(kDutyCycle, 5000);
  TEST_ASSERT_EQUAL_INT64(kDutyCycle.capacityUs, duty.levelUs(5000));
}

void test_fanet_interval_grows_with_the_load() {
  TEST_ASSERT_EQUAL_UINT8(1, fanetStretch(0));
  TEST_ASSERT_EQUAL_UINT8(1, fanetStretch(19));      // nine neighbours
  TEST_ASSERT_EQUAL_UINT8(2, fanetStretch(20));      // ten
  TEST_ASSERT_EQUAL_UINT8(3, fanetStretch(40));      // twenty
  TEST_ASSERT_EQUAL_UINT8(kStretchMax, fanetStretch(100));
  TEST_ASSERT_EQUAL_UINT8(10, neighboursFromLoad(20));
}

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_lora_time_on_air);
  RUN_TEST(test_fsk_time_on_air);
  RUN_TEST(test_starts_full_and_empties);
  RUN_TEST(test_refills_at_the_rate);
  RUN_TEST(test_never_exceeds_capacity);
  RUN_TEST(test_reserve_holds_back);
  RUN_TEST(test_overrun_goes_negative_and_is_paid_back);
  RUN_TEST(test_duty_cycle_holds_for_any_hour);
  RUN_TEST(test_polite_limit_holds_for_any_hour);
  RUN_TEST(test_holds_across_the_millis_wrap);
  RUN_TEST(test_the_budget_is_used_not_just_respected);
  RUN_TEST(test_switching_to_the_stricter_rule_clips);
  RUN_TEST(test_three_protocols_fit_for_a_whole_flight);
  RUN_TEST(test_everything_as_sent_fits_for_four_hours);
  RUN_TEST(test_without_listening_the_slotted_frames_do_not_fit);
  RUN_TEST(test_booking_the_call_instead_of_the_frame_starves_fanet);
  RUN_TEST(test_fanet_every_second_beside_the_others_is_thinned_out);
  RUN_TEST(test_load_says_nothing_before_it_knows);
  RUN_TEST(test_load_follows_the_channel);
  RUN_TEST(test_load_expires_without_attempts);
  RUN_TEST(test_starts_full_under_the_rule_it_is_given);
  RUN_TEST(test_fanet_interval_grows_with_the_load);
  RUN_TEST(test_off_time);
  RUN_TEST(test_off_time_across_the_wrap);
  return UNITY_END();
}

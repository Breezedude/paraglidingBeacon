#include <unity.h>

#include "neighbours.h"

using namespace neighbours;

namespace {
// Runs the listener for `ms`, with `senders` devices each sending every
// `everyMs`, heard only while the listener listens. Returns the time
// listened, in ms.
uint32_t fly(Listener& l, uint32_t& now, uint32_t ms, unsigned senders, uint32_t everyMs,
             uint8_t load = 0) {
  uint32_t listened = 0;
  for (uint32_t end = now + ms; now != end; now += 100) {
    l.tick(now, true, load);
    if (!l.listening()) continue;
    listened += 100;
    for (unsigned s = 0; s < senders; ++s) {
      // the senders spread evenly over the interval
      if ((now + s * (everyMs / senders)) % everyMs < 100) l.heard(0x110000 + s, now);
    }
  }
  return listened;
}
}  // namespace

void test_table_counts_each_address_once() {
  Table t;
  t.heard(1, 1000);
  t.heard(1, 2000);
  t.heard(2, 2000);
  TEST_ASSERT_EQUAL_UINT8(2, t.count(3000));
}

void test_table_forgets_after_four_minutes() {
  Table t;
  t.heard(1, 1000);
  t.heard(2, 100000);
  TEST_ASSERT_EQUAL_UINT8(2, t.count(250000));
  TEST_ASSERT_EQUAL_UINT8(1, t.count(251001));
  TEST_ASSERT_EQUAL_UINT8(0, t.count(350001));
}

void test_table_reuses_expired_slots_and_survives_being_full() {
  Table t;
  for (uint32_t i = 0; i < 100; ++i) t.heard(i, 1000);
  TEST_ASSERT_EQUAL_UINT8(Table::kCapacity, t.count(2000));
  for (uint32_t i = 200; i < 210; ++i) t.heard(i, 300000);      // the old ones are gone
  TEST_ASSERT_EQUAL_UINT8(10, t.count(300001));
}

void test_table_across_the_millis_wrap() {
  Table t;
  t.heard(1, 0xFFFFFF00u);
  TEST_ASSERT_EQUAL_UINT8(1, t.count(0x00000100u));
}

void test_off_while_not_sending() {
  Listener l;
  l.tick(1000, false, 0);
  TEST_ASSERT_TRUE(l.level() == Level::Off);
  TEST_ASSERT_FALSE(l.listening());
  TEST_ASSERT_FALSE(l.known());
}

void test_alone_it_listens_a_twelfth_of_the_time() {
  Listener l;
  uint32_t now = 5000;
  const uint32_t listened = fly(l, now, 3600000, 0, 5000);
  TEST_ASSERT_TRUE(l.level() == Level::Sniff);
  TEST_ASSERT_UINT32_WITHIN(2000, 300000, listened);            // 10 s of every 120
  TEST_ASSERT_TRUE(l.known());
  TEST_ASSERT_EQUAL_UINT8(0, l.count(now));
}

void test_listens_at_once_after_the_start() {
  Listener l;
  l.tick(1000, true, 0);
  TEST_ASSERT_TRUE(l.listening());
  TEST_ASSERT_FALSE(l.known());                 // not before a window is through
}

void test_two_neighbours_stay_a_sniff() {
  Listener l;
  uint32_t now = 0;
  fly(l, now, 600000, 2, 5000);
  TEST_ASSERT_TRUE(l.level() == Level::Sniff);
}

void test_a_few_neighbours_are_watched_and_counted() {
  Listener l;
  uint32_t now = 0;
  fly(l, now, 600000, 4, 5000);
  TEST_ASSERT_TRUE(l.level() == Level::Watch);
  TEST_ASSERT_EQUAL_UINT8(4, l.count(now));
}

void test_a_crowd_is_listened_to_fully_within_the_first_window() {
  Listener l;
  uint32_t now = 0;
  fly(l, now, 12000, 30, 20000);                // thirty, each every 20 s
  TEST_ASSERT_TRUE(l.level() == Level::Full);
  fly(l, now, 60000, 30, 20000);
  TEST_ASSERT_EQUAL_UINT8(30, l.count(now));
}

void test_eight_slow_senders_are_found_by_watching() {
  Listener l;
  uint32_t now = 0;
  fly(l, now, 900000, 9, 10000);
  TEST_ASSERT_TRUE(l.level() == Level::Full);
}

void test_comes_down_slowly_when_the_crowd_is_gone() {
  Listener l;
  uint32_t now = 0;
  fly(l, now, 120000, 30, 10000);
  TEST_ASSERT_TRUE(l.level() == Level::Full);
  fly(l, now, 240000, 0, 10000);                // the table still holds them
  TEST_ASSERT_TRUE(l.level() == Level::Full);
  fly(l, now, 400000, 0, 10000);                // forgotten, and five minutes on
  TEST_ASSERT_TRUE(l.level() == Level::Watch);
  fly(l, now, 400000, 0, 10000);
  TEST_ASSERT_TRUE(l.level() == Level::Sniff);
}

void test_a_busy_channel_alone_makes_it_watch_not_more() {
  Listener l;
  uint32_t now = 0;
  fly(l, now, 5000, 0, 5000, 30);
  TEST_ASSERT_TRUE(l.level() == Level::Watch);
  fly(l, now, 900000, 0, 5000, 30);
  TEST_ASSERT_TRUE(l.level() == Level::Watch);
}

void test_landing_stops_the_listening() {
  Listener l;
  uint32_t now = 0;
  fly(l, now, 60000, 30, 10000);
  l.tick(now, false, 0);
  TEST_ASSERT_FALSE(l.listening());
  TEST_ASSERT_FALSE(l.known());
}

// After a long rest the table is empty because nobody was listened to, not
// because nobody is there.
void test_a_long_rest_forgets_what_was_known() {
  Listener l;
  uint32_t now = 1000;
  fly(l, now, 60000, 4, 5000);
  TEST_ASSERT_TRUE(l.known());
  // a short rest: the table still holds them
  for (uint32_t end = now + 30000; now != end; now += 100) l.tick(now, false, 0);
  l.tick(now, true, 0);
  TEST_ASSERT_TRUE(l.known());
  for (uint32_t end = now + Table::kTimeoutMs + 1000; now != end; now += 100) l.tick(now, false, 0);
  l.tick(now, true, 0);
  TEST_ASSERT_FALSE(l.known());
  fly(l, now, 15000, 0, 5000);
  TEST_ASSERT_TRUE(l.known());           // listened once: nobody is a count again
}

void test_interval_and_coding_rate_follow_the_count() {
  TEST_ASSERT_EQUAL_UINT8(1, stretch(9, 6));
  TEST_ASSERT_EQUAL_UINT8(2, stretch(10, 6));
  TEST_ASSERT_EQUAL_UINT8(4, stretch(35, 6));
  TEST_ASSERT_EQUAL_UINT8(6, stretch(64, 6));
  TEST_ASSERT_EQUAL_UINT8(5, codingRate(false, 0));   // unknown: the short frame
  TEST_ASSERT_EQUAL_UINT8(8, codingRate(true, 7));
  TEST_ASSERT_EQUAL_UINT8(5, codingRate(true, 8));
}

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_table_counts_each_address_once);
  RUN_TEST(test_table_forgets_after_four_minutes);
  RUN_TEST(test_table_reuses_expired_slots_and_survives_being_full);
  RUN_TEST(test_table_across_the_millis_wrap);
  RUN_TEST(test_off_while_not_sending);
  RUN_TEST(test_alone_it_listens_a_twelfth_of_the_time);
  RUN_TEST(test_listens_at_once_after_the_start);
  RUN_TEST(test_two_neighbours_stay_a_sniff);
  RUN_TEST(test_a_few_neighbours_are_watched_and_counted);
  RUN_TEST(test_a_crowd_is_listened_to_fully_within_the_first_window);
  RUN_TEST(test_eight_slow_senders_are_found_by_watching);
  RUN_TEST(test_comes_down_slowly_when_the_crowd_is_gone);
  RUN_TEST(test_a_busy_channel_alone_makes_it_watch_not_more);
  RUN_TEST(test_landing_stops_the_listening);
  RUN_TEST(test_a_long_rest_forgets_what_was_known);
  RUN_TEST(test_interval_and_coding_rate_follow_the_count);
  return UNITY_END();
}

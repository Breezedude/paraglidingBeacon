#include <unity.h>

#include "sats_in_view.h"

void test_sums_the_constellations() {
  SatsInView v;
  v.sentence("$GPGSV,3,1,12,01,40,083,46,02,17,308,41*7A", 1000);
  v.sentence("$GLGSV,2,1,08,65,40,083,46*6A", 1010);
  v.sentence("$GAGSV,2,1,07,01,40,083,46*6A", 1020);
  v.sentence("$GBGSV,3,1,11,01,40,083,46*6A", 1030);
  TEST_ASSERT_EQUAL_UINT8(38, v.total(1100));
  TEST_ASSERT_EQUAL_UINT8(8, v.count(SatsInView::Glonass, 1100));
}

void test_counts_the_ones_left_out_before() {
  SatsInView v;
  v.sentence("$GQGSV,1,1,03,01,40,083,46*6A", 1000);
  v.sentence("$GIGSV,1,1,02,01,40,083,46*6A", 1000);
  v.sentence("$BDGSV,1,1,04,01,40,083,46*6A", 1000);
  v.sentence("$GXGSV,1,1,01,01,40,083,46*6A", 1000);
  TEST_ASSERT_EQUAL_UINT8(10, v.total(1100));
}

void test_second_band_does_not_replace_the_first() {
  SatsInView v;
  v.sentence("$GPGSV,3,1,12,01,40,083,46,1*6A", 1000);
  v.sentence("$GPGSV,1,1,04,01,40,083,40,8*6A", 1060);
  TEST_ASSERT_EQUAL_UINT8(12, v.total(1100));
  // the next round, with fewer: that one counts
  v.sentence("$GPGSV,3,1,10,01,40,083,46,1*6A", 2000);
  v.sentence("$GPGSV,1,1,05,01,40,083,40,8*6A", 2060);
  TEST_ASSERT_EQUAL_UINT8(10, v.total(2100));
}

void test_later_sentences_of_a_group_do_not_count_again() {
  SatsInView v;
  v.sentence("$GPGSV,3,1,12,01,40,083,46*6A", 1000);
  v.sentence("$GPGSV,3,2,12,05,40,083,46*6A", 1010);
  TEST_ASSERT_EQUAL_UINT8(12, v.total(1100));
}

void test_forgets_a_receiver_that_went_silent() {
  SatsInView v;
  TEST_ASSERT_FALSE(v.known(0));
  v.sentence("$GPGSV,1,1,04,01,40,083,46*6A", 0xFFFFF000u);
  TEST_ASSERT_TRUE(v.known(0x00000100u));              // across the wrap
  TEST_ASSERT_FALSE(v.known(0x00004000u));
  TEST_ASSERT_EQUAL_UINT8(0, v.total(0x00004000u));
}

void test_nonsense_is_ignored() {
  SatsInView v;
  v.sentence("", 0);
  v.sentence("$GP", 0);
  v.sentence("$GPGSV,", 0);
  v.sentence("$GPGSV,1,1,,*6A", 0);
  v.sentence("$GPGSV,1,1,-3*6A", 0);
  v.sentence("$GPGGA,1,1,12*6A", 0);
  TEST_ASSERT_FALSE(v.known(1));
}

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_sums_the_constellations);
  RUN_TEST(test_counts_the_ones_left_out_before);
  RUN_TEST(test_second_band_does_not_replace_the_first);
  RUN_TEST(test_later_sentences_of_a_group_do_not_count_again);
  RUN_TEST(test_forgets_a_receiver_that_went_silent);
  RUN_TEST(test_nonsense_is_ignored);
  return UNITY_END();
}

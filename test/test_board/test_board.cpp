// Host tests for telling the boards apart by their radio, and for reading the
// flash size from its JEDEC ID.

#include <unity.h>

#include <initializer_list>

#include "board.h"

using boards::classifyRadioReply;
using boards::flashBytesFromJedec;

void test_lr1110_as_seen_on_the_t1000e() {
  // Status, hardware 0x22, LR1110, firmware 3.7: what the T1000-E reports.
  const uint8_t reply[5] = {0x04, 0x22, 0x01, 0x03, 0x07};
  TEST_ASSERT_EQUAL(int(RadioChip::LR1110), int(classifyRadioReply(reply)));
}

void test_other_lr11x0_variants() {
  const uint8_t lr1120[5] = {0x04, 0x22, 0x02, 0x01, 0x01};
  const uint8_t lr1121[5] = {0x04, 0x21, 0x03, 0x01, 0x03};
  TEST_ASSERT_EQUAL(int(RadioChip::LR1110), int(classifyRadioReply(lr1120)));
  TEST_ASSERT_EQUAL(int(RadioChip::LR1110), int(classifyRadioReply(lr1121)));
}

// The LR2021 leads its answer with two status bytes, where the LR11x0 has
// one. Whatever they hold, the firmware version behind them decides.
void test_lr2021_behind_two_status_bytes() {
  for (unsigned s1 = 0; s1 < 256; s1 += 5) {
    for (unsigned s2 = 0; s2 < 256; ++s2) {
      const uint8_t reply[5] = {uint8_t(s1), uint8_t(s2), 0x01, 0x18, 0x00};
      TEST_ASSERT_EQUAL(int(RadioChip::LR2021), int(classifyRadioReply(reply)));
    }
  }
  // A second status byte that looks like an LR11x0 hardware version is the
  // case that went wrong.
  const uint8_t tricky[5] = {0x05, 0x22, 0x01, 0x18, 0x00};
  TEST_ASSERT_EQUAL(int(RadioChip::LR2021), int(classifyRadioReply(tricky)));
}

// Every LR11x0 firmware there is has a major below 0x10 in that place.
void test_lr1110_firmware_versions_stay_lr1110() {
  for (uint8_t major : {0x01, 0x03, 0x04, 0x0F}) {
    const uint8_t reply[5] = {0x07, 0x22, 0x01, major, 0x08};
    TEST_ASSERT_EQUAL(int(RadioChip::LR1110), int(classifyRadioReply(reply)));
  }
}

void test_lr2021_with_one_status_byte_or_none() {
  const uint8_t withStatus[5]    = {0x04, 0x01, 0x18, 0x00, 0x00};
  const uint8_t withoutStatus[5] = {0x01, 0x18, 0x00, 0x00, 0x00};
  TEST_ASSERT_EQUAL(int(RadioChip::LR2021), int(classifyRadioReply(withStatus)));
  TEST_ASSERT_EQUAL(int(RadioChip::LR2021), int(classifyRadioReply(withoutStatus)));
}

void test_silence_is_unknown() {
  const uint8_t ones[5]  = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  const uint8_t zeros[5] = {0, 0, 0, 0, 0};
  TEST_ASSERT_EQUAL(int(RadioChip::Unknown), int(classifyRadioReply(ones)));
  TEST_ASSERT_EQUAL(int(RadioChip::Unknown), int(classifyRadioReply(zeros)));
}

void test_flash_sizes() {
  const uint8_t gd25q64[3] = {0xC8, 0x40, 0x17};   // GigaDevice, 64 Mbit
  const uint8_t p25q16[3]  = {0x85, 0x60, 0x15};   // Puya, 16 Mbit
  TEST_ASSERT_EQUAL_UINT32(8UL * 1024 * 1024, flashBytesFromJedec(gd25q64));
  TEST_ASSERT_EQUAL_UINT32(2UL * 1024 * 1024, flashBytesFromJedec(p25q16));
}

void test_no_flash() {
  const uint8_t ones[3]  = {0xFF, 0xFF, 0xFF};
  const uint8_t zeros[3] = {0x00, 0x00, 0x00};
  const uint8_t odd[3]   = {0xC8, 0x40, 0x05};
  TEST_ASSERT_EQUAL_UINT32(0, flashBytesFromJedec(ones));
  TEST_ASSERT_EQUAL_UINT32(0, flashBytesFromJedec(zeros));
  TEST_ASSERT_EQUAL_UINT32(0, flashBytesFromJedec(odd));
}

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_lr1110_as_seen_on_the_t1000e);
  RUN_TEST(test_other_lr11x0_variants);
  RUN_TEST(test_lr2021_behind_two_status_bytes);
  RUN_TEST(test_lr1110_firmware_versions_stay_lr1110);
  RUN_TEST(test_lr2021_with_one_status_byte_or_none);
  RUN_TEST(test_silence_is_unknown);
  RUN_TEST(test_flash_sizes);
  RUN_TEST(test_no_flash);
  return UNITY_END();
}

// Host tests for the rules on which addresses the device may be given.

#include <unity.h>

#include <initializer_list>

#include "identity.h"

using identity::Fields;

namespace {

// A device as it comes: its own address everywhere, ADS-L following FLARM.
constexpr Fields kOwn{0xBD, 0x0B58, 0xBD, 0x0B58, 0, identity::kTableOgn};

// One that carries the address of another maker's instrument, from before the
// rules or with the wide ones switched on.
constexpr Fields kForeign{0x11, 0x2345, 0xDD, 0x2345, 0, identity::kTableFlarm};

}  // namespace

void test_own_and_unregistered_manufacturers_are_allowed() {
  TEST_ASSERT_TRUE(identity::vendorAllowed(0xBD));
  TEST_ASSERT_TRUE(identity::vendorAllowed(0xFC));
  TEST_ASSERT_TRUE(identity::vendorAllowed(0xFD));
}

void test_reserved_and_other_makers_manufacturers_are_refused() {
  // Reserved by the FANET specification.
  for (uint8_t v : {0x00, 0xFF, 0xFE, 0xDD, 0xDE, 0xDF, 0xF0}) {
    TEST_ASSERT_FALSE(identity::vendorAllowed(v));
  }
  // Assigned to somebody else.
  for (uint8_t v : {0x01, 0x07, 0x08, 0x11, 0x20, 0xBA, 0xCB, 0xE0, 0xFA, 0xFB}) {
    TEST_ASSERT_FALSE(identity::vendorAllowed(v));
  }
}

void test_reserved_device_numbers_are_refused() {
  TEST_ASSERT_FALSE(identity::deviceAllowed(0x0000));
  TEST_ASSERT_FALSE(identity::deviceAllowed(0xFFFF));
  TEST_ASSERT_TRUE(identity::deviceAllowed(0x0001));
  TEST_ASSERT_TRUE(identity::deviceAllowed(0xFFFE));
}

void test_the_factory_identity_passes_unchanged() {
  TEST_ASSERT_TRUE(identity::allowed(kOwn));
  TEST_ASSERT_TRUE(identity::sanitise(kOwn, kOwn, kOwn) == kOwn);
}

void test_a_refused_part_keeps_its_value_and_the_rest_is_taken() {
  Fields wanted = kOwn;
  wanted.vendor      = 0x11;      // another maker's: refused
  wanted.device      = 0x1234;    // fine
  wanted.flarmVendor = 0xFC;      // fine
  wanted.flarmDevice = 0xFFFF;    // reserved: refused

  const Fields got = identity::sanitise(wanted, kOwn, kOwn);
  TEST_ASSERT_EQUAL_HEX8(0xBD, got.vendor);
  TEST_ASSERT_EQUAL_HEX16(0x1234, got.device);
  TEST_ASSERT_EQUAL_HEX8(0xFC, got.flarmVendor);
  TEST_ASSERT_EQUAL_HEX16(0x0B58, got.flarmDevice);
}

void test_ads_l_tables() {
  TEST_ASSERT_TRUE(identity::tableAllowed(5));
  TEST_ASSERT_TRUE(identity::tableAllowed(7));
  TEST_ASSERT_TRUE(identity::tableAllowed(8));
  // Random, reserved, FLARM, and the manufacturer pages.
  for (uint8_t t : {0, 1, 4, 6, 9, 63}) TEST_ASSERT_FALSE(identity::tableAllowed(t));
}

void test_ads_l_address_follows_flarm_or_is_one_of_ours() {
  TEST_ASSERT_TRUE(identity::adslAllowed(0, identity::kTableOgn));
  TEST_ASSERT_TRUE(identity::adslAllowed(0xBD1234, identity::kTableOgn));
  TEST_ASSERT_TRUE(identity::adslAllowed(0xFD0001, identity::kTableFanet));
  TEST_ASSERT_FALSE(identity::adslAllowed(0x3F1234, identity::kTableOgn));
  TEST_ASSERT_FALSE(identity::adslAllowed(0xBD0000, identity::kTableOgn));
  TEST_ASSERT_FALSE(identity::adslAllowed(0x1BD1234, identity::kTableOgn));
}

void test_an_icao_address_has_to_be_given() {
  TEST_ASSERT_TRUE(identity::adslAllowed(0x3F1234, identity::kTableIcao));
  // "The same as FLARM" is no ICAO address.
  TEST_ASSERT_FALSE(identity::adslAllowed(0, identity::kTableIcao));
  TEST_ASSERT_FALSE(identity::adslAllowed(0xFFFFFF, identity::kTableIcao));
}

void test_a_refused_ads_l_pair_is_dropped_whole() {
  Fields wanted = kOwn;
  wanted.adslTable   = identity::kTableIcao;
  wanted.adslAddress = 0;                       // ICAO without an address
  Fields got = identity::sanitise(wanted, kOwn, kOwn);
  TEST_ASSERT_EQUAL_UINT8(identity::kTableOgn, got.adslTable);
  TEST_ASSERT_EQUAL_HEX32(0, got.adslAddress);

  // Leaving ICAO again with the ICAO address still in the field: the address
  // is not one of ours, so neither part is taken.
  Fields icao = kOwn;
  icao.adslTable   = identity::kTableIcao;
  icao.adslAddress = 0x3F1234;
  wanted = icao;
  wanted.adslTable = identity::kTableOgn;
  got = identity::sanitise(wanted, icao, kOwn);
  TEST_ASSERT_EQUAL_UINT8(identity::kTableIcao, got.adslTable);
  TEST_ASSERT_EQUAL_HEX32(0x3F1234, got.adslAddress);
}

// ---------------------------------------------------------------------------
//  The wide rules, for testing
// ---------------------------------------------------------------------------
void test_the_wide_rules_take_other_makers_addresses() {
  for (uint8_t v : {0x01, 0x11, 0x20, 0xDD, 0xDE, 0xDF, 0xE0, 0xF0}) {
    TEST_ASSERT_TRUE(identity::vendorAllowed(v, true));
  }
  TEST_ASSERT_TRUE(identity::tableAllowed(identity::kTableFlarm, true));
  TEST_ASSERT_FALSE(identity::allowed(kForeign));
  TEST_ASSERT_TRUE(identity::allowed(kForeign, true));
  TEST_ASSERT_TRUE(identity::sanitise(kForeign, kOwn, kOwn, true) == kForeign);
}

void test_the_wide_rules_still_refuse_what_is_no_address() {
  for (uint8_t v : {0x00, 0xFF, 0xFE}) TEST_ASSERT_FALSE(identity::vendorAllowed(v, true));
  TEST_ASSERT_FALSE(identity::addressAllowed(0x11FFFF, true));
  TEST_ASSERT_FALSE(identity::addressAllowed(0x110000, true));
  TEST_ASSERT_FALSE(identity::adslAllowed(0, identity::kTableIcao, true));
  // Random addresses and the manufacturer pages stay out.
  for (uint8_t t : {0, 1, 4, 9, 63}) TEST_ASSERT_FALSE(identity::tableAllowed(t, true));

  Fields wanted = kForeign;
  wanted.device = 0xFFFF;
  const Fields got = identity::sanitise(wanted, kForeign, kOwn, true);
  TEST_ASSERT_EQUAL_HEX16(0x2345, got.device);
}

// Switching the wide rules off under an address that needed them: there is no
// earlier value to go back to, so the device's own comes back.
void test_leaving_the_wide_rules_falls_back_to_the_own_address() {
  const Fields got = identity::sanitise(kForeign, kForeign, kOwn, false);
  TEST_ASSERT_TRUE(got == kOwn);

  // The address comes back whole: our manufacturer byte in front of the other
  // device's number would be an address nobody chose.
  Fields mixed = kOwn;
  mixed.vendor = 0x11;
  mixed.device = 0x4321;
  const Fields back = identity::sanitise(mixed, mixed, kOwn, false);
  TEST_ASSERT_EQUAL_HEX8(0xBD, back.vendor);
  TEST_ASSERT_EQUAL_HEX16(0x0B58, back.device);
  // FLARM was fine and is left alone.
  TEST_ASSERT_EQUAL_HEX16(0x0B58, back.flarmDevice);
}

extern "C" void setUp() {}
extern "C" void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_own_and_unregistered_manufacturers_are_allowed);
  RUN_TEST(test_reserved_and_other_makers_manufacturers_are_refused);
  RUN_TEST(test_reserved_device_numbers_are_refused);
  RUN_TEST(test_the_factory_identity_passes_unchanged);
  RUN_TEST(test_a_refused_part_keeps_its_value_and_the_rest_is_taken);
  RUN_TEST(test_ads_l_tables);
  RUN_TEST(test_ads_l_address_follows_flarm_or_is_one_of_ours);
  RUN_TEST(test_an_icao_address_has_to_be_given);
  RUN_TEST(test_a_refused_ads_l_pair_is_dropped_whole);
  RUN_TEST(test_the_wide_rules_take_other_makers_addresses);
  RUN_TEST(test_the_wide_rules_still_refuse_what_is_no_address);
  RUN_TEST(test_leaving_the_wide_rules_falls_back_to_the_own_address);
  return UNITY_END();
}

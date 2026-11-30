// Host tests for the sensor arithmetic and the sentences that carry the
// results to flight software.

#include <unity.h>

#include <math.h>
#include <string.h>

#include "proto/sensor_nmea.h"
#include "sensor_math.h"

using namespace sensors;

// ---- SPA06-003 ------------------------------------------------------------------

void test_coefficients_are_unpacked_and_sign_extended() {
  // c0 = -2 (0xFFE), c1 = 0x123, c00 = -1 (0xFFFFF), c10 = 0x12345, c01 = -2,
  // c11 = 0x0102, c20 = -32768, c21 = 0x7FFF, c30 = 0x0001, c31 = -1, c40 = 0x7FF
  const uint8_t raw[21] = {0xFF, 0xE1, 0x23, 0xFF, 0xFF, 0xF1, 0x23, 0x45,
                           0xFF, 0xFE, 0x01, 0x02, 0x80, 0x00, 0x7F, 0xFF,
                           0x00, 0x01, 0xFF, 0xF7, 0xFF};
  const Spa06Coefficients c = spa06Parse(raw);
  TEST_ASSERT_EQUAL_INT32(-2, c.c0);
  TEST_ASSERT_EQUAL_INT32(0x123, c.c1);
  TEST_ASSERT_EQUAL_INT32(-1, c.c00);
  TEST_ASSERT_EQUAL_INT32(0x12345, c.c10);
  TEST_ASSERT_EQUAL_INT32(-2, c.c01);
  TEST_ASSERT_EQUAL_INT32(0x0102, c.c11);
  TEST_ASSERT_EQUAL_INT32(-32768, c.c20);
  TEST_ASSERT_EQUAL_INT32(0x7FFF, c.c21);
  TEST_ASSERT_EQUAL_INT32(1, c.c30);
  TEST_ASSERT_EQUAL_INT32(-1, c.c31);
  TEST_ASSERT_EQUAL_INT32(0x7FF, c.c40);
}

void test_raw_values_are_sign_extended() {
  TEST_ASSERT_EQUAL_INT32(-1, signExtend24(0xFFFFFF));
  TEST_ASSERT_EQUAL_INT32(0x7FFFFF, signExtend24(0x7FFFFF));
  TEST_ASSERT_EQUAL_INT32(-8388608, signExtend24(0x800000));
}

void test_compensation_follows_the_formula() {
  Spa06Coefficients c = {};
  c.c0 = 200; c.c1 = -260;
  c.c00 = 80000; c.c10 = -50000; c.c01 = -3000; c.c11 = 1500;
  c.c20 = -10000; c.c21 = 100; c.c30 = -1000; c.c31 = 50; c.c40 = 20;
  const float kP = spa06Scale(3), kT = spa06Scale(0);
  const int32_t pr = -2000000, tr = 300000;
  const double p = double(pr) / kP, t = double(tr) / kT;
  const double expect = c.c00 + p * (c.c10 + p * (c.c20 + p * (c.c30 + p * c.c40))) + t * c.c01 +
                        t * p * (c.c11 + p * (c.c21 + p * c.c31));
  TEST_ASSERT_FLOAT_WITHIN(0.05f, float(expect), spa06PressurePa(c, pr, kP, tr, kT));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, float(c.c0 * 0.5 + c.c1 * t), spa06TemperatureC(c, tr, kT));
}

void test_scale_factors() {
  TEST_ASSERT_EQUAL_FLOAT(524288.0f, spa06Scale(0));
  TEST_ASSERT_EQUAL_FLOAT(7864320.0f, spa06Scale(3));
  TEST_ASSERT_EQUAL_FLOAT(253952.0f, spa06Scale(4));
}

// ---- altitude ---------------------------------------------------------------------

void test_pressure_altitude() {
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, pressureAltitudeM(101325.0f));
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 1000.0f, pressureAltitudeM(89874.6f));   // ISA at 1000 m
  // Near sea level one hectopascal is about eight metres.
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 8.3f, pressureAltitudeM(101225.0f));
}

// ---- heading -----------------------------------------------------------------------

void test_heading_when_level() {
  const float up[3] = {0, 0, 1};
  const float northX[3] = {20, 0, -40};   // field along +x, dipping down
  const float northY[3] = {0, 20, -40};   // field along +y: x points east
  const float southX[3] = {-20, 0, -40};
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, magneticHeadingDeg(up, northX));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f, magneticHeadingDeg(up, northY));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 180.0f, magneticHeadingDeg(up, southX));
}

void test_heading_does_not_change_with_tilt() {
  // World vectors seen from a device that is rolled or pitched by 30 degrees.
  // The field points along world +y, so a level device with x along +y would
  // read 0; with x along world +x it reads 90.
  const float c = cosf(0.5236f), s = sinf(0.5236f);

  // Rolled about x: x stays horizontal, along world +x.
  const float upRoll[3] = {0, s, c};
  const float fieldRoll[3] = {0, c * 20 + s * -40, -s * 20 + c * -40};
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 90.0f, magneticHeadingDeg(upRoll, fieldRoll));

  // Pitched about y: x tilts up, still above world +x.
  const float upPitch[3] = {-s, 0, c};
  const float fieldPitch[3] = {-s * -40, 20, c * -40};
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 90.0f, magneticHeadingDeg(upPitch, fieldPitch));
}

void test_no_heading_without_a_horizontal_field() {
  const float up[3] = {0, 0, 1};
  const float vertical[3] = {0, 0, -50};
  TEST_ASSERT_TRUE(isnan(magneticHeadingDeg(up, vertical)));
}

void test_alignment_sets_the_heading_and_keeps_the_tilt() {
  // Some attitude: yaw 34 degrees, then pitch 20 degrees (half angles below).
  const float cz = cosf(0.3f), sz = sinf(0.3f), cy = cosf(0.17f), sy = sinf(0.17f);
  const float q[4] = {cz * cy, -sz * sy, cz * sy, sz * cy};   // qz * qy
  float out[4];
  alignToNorth(q, 135.0f, out);

  // Heading of the sensor x axis in the world after the alignment.
  const float xw = 1.0f - 2.0f * (out[2] * out[2] + out[3] * out[3]);
  const float yw = 2.0f * (out[1] * out[2] + out[0] * out[3]);
  float h = atan2f(xw, yw) * 57.29578f;
  if (h < 0) h += 360.0f;
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 135.0f, h);

  // The vertical component of the x axis, the tilt, is unchanged.
  const float zBefore = 2.0f * (q[1] * q[3] - q[0] * q[2]);
  const float zAfter  = 2.0f * (out[1] * out[3] - out[0] * out[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, zBefore, zAfter);
}

// ---- sentences -------------------------------------------------------------------------

static void assertStartsWith(const char* expect, const char* actual) {
  TEST_ASSERT_EQUAL_STRING_LEN(expect, actual, strlen(expect));
}

void test_lk8ex1() {
  proto::nmea::Barometric b;
  b.pressureValid = true;  b.pressurePa = 101325.4f; b.altitudeM = -0.4f;
  b.climbValid = true;     b.climbMs = -1.234f;
  b.temperatureValid = true; b.temperatureC = 21.6f;
  b.batteryPercent = 71;
  char out[80];
  const size_t n = proto::nmea::buildLk8ex1(out, sizeof(out), b);
  TEST_ASSERT_TRUE(n > 0);
  assertStartsWith("$LK8EX1,101325,0,-123,22,1071,*", out);
  TEST_ASSERT_EQUAL_CHAR('\n', out[n - 1]);
}

void test_lk8ex1_without_a_barometer() {
  proto::nmea::Barometric b;
  char out[80];
  proto::nmea::buildLk8ex1(out, sizeof(out), b);
  assertStartsWith("$LK8EX1,999999,99999,9999,99,999,*", out);
}

void test_pcprobe() {
  proto::nmea::Attitude a = {{1.0f, 0.0f, -0.5f, 0.0f}, {0.0f, -1.0f, 0.25f}, -3.5f, 80};
  char out[120];
  const size_t n = proto::nmea::buildPcprobe(out, sizeof(out), a);
  TEST_ASSERT_TRUE(n > 0);
  assertStartsWith("$PCPROBE,T,03E8,0000,FE0C,0000,0000,FC18,00FA,FFDD,,0050,,*", out);
}

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_coefficients_are_unpacked_and_sign_extended);
  RUN_TEST(test_raw_values_are_sign_extended);
  RUN_TEST(test_compensation_follows_the_formula);
  RUN_TEST(test_scale_factors);
  RUN_TEST(test_pressure_altitude);
  RUN_TEST(test_heading_when_level);
  RUN_TEST(test_heading_does_not_change_with_tilt);
  RUN_TEST(test_no_heading_without_a_horizontal_field);
  RUN_TEST(test_alignment_sets_the_heading_and_keeps_the_tilt);
  RUN_TEST(test_lk8ex1);
  RUN_TEST(test_lk8ex1_without_a_barometer);
  RUN_TEST(test_pcprobe);
  return UNITY_END();
}

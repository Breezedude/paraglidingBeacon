#include "sensor_math.h"

#include <math.h>

namespace sensors {

namespace {

int32_t signExtend(uint32_t value, unsigned bits) {
  const uint32_t sign = uint32_t(1) << (bits - 1);
  return int32_t((value ^ sign) - sign);
}

constexpr float kPi = 3.14159265f;

}  // namespace

// ---- SPA06-003 ----------------------------------------------------------------

Spa06Coefficients spa06Parse(const uint8_t b[21]) {
  Spa06Coefficients c;
  c.c0  = signExtend((uint32_t(b[0]) << 4) | (b[1] >> 4), 12);
  c.c1  = signExtend((uint32_t(b[1] & 0x0F) << 8) | b[2], 12);
  c.c00 = signExtend((uint32_t(b[3]) << 12) | (uint32_t(b[4]) << 4) | (b[5] >> 4), 20);
  c.c10 = signExtend((uint32_t(b[5] & 0x0F) << 16) | (uint32_t(b[6]) << 8) | b[7], 20);
  c.c01 = signExtend((uint32_t(b[8]) << 8) | b[9], 16);
  c.c11 = signExtend((uint32_t(b[10]) << 8) | b[11], 16);
  c.c20 = signExtend((uint32_t(b[12]) << 8) | b[13], 16);
  c.c21 = signExtend((uint32_t(b[14]) << 8) | b[15], 16);
  c.c30 = signExtend((uint32_t(b[16]) << 8) | b[17], 16);
  c.c31 = signExtend((uint32_t(b[18]) << 4) | (b[19] >> 4), 12);
  c.c40 = signExtend((uint32_t(b[19] & 0x0F) << 8) | b[20], 12);
  return c;
}

float spa06Scale(uint8_t oversampling) {
  static const float kScale[8] = {524288.0f, 1572864.0f, 3670016.0f, 7864320.0f,
                                  253952.0f, 516096.0f,  1040384.0f, 2088960.0f};
  return kScale[oversampling & 7];
}

int32_t signExtend24(uint32_t raw) { return signExtend(raw & 0xFFFFFF, 24); }

float spa06TemperatureC(const Spa06Coefficients &c, int32_t tempRaw, float tempScale) {
  const float t = float(tempRaw) / tempScale;
  return float(c.c0) * 0.5f + float(c.c1) * t;
}

float spa06PressurePa(const Spa06Coefficients &c, int32_t presRaw, float presScale,
                      int32_t tempRaw, float tempScale) {
  const float p = float(presRaw) / presScale;
  const float t = float(tempRaw) / tempScale;
  return float(c.c00) + p * (float(c.c10) + p * (float(c.c20) + p * (float(c.c30) + p * float(c.c40)))) +
         t * float(c.c01) + t * p * (float(c.c11) + p * (float(c.c21) + p * float(c.c31)));
}

// ---- altitude -------------------------------------------------------------------

float pressureAltitudeM(float pressurePa) {
  return 44330.77f * (1.0f - powf(pressurePa / 101325.0f, 0.190263f));
}

// ---- heading --------------------------------------------------------------------

float magneticHeadingDeg(const float up[3], const float field[3]) {
  const float ul = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
  if (ul < 1e-3f) return NAN;
  const float u[3] = {up[0] / ul, up[1] / ul, up[2] / ul};

  // North: the field with its vertical part removed. East: north x up.
  const float mu = field[0] * u[0] + field[1] * u[1] + field[2] * u[2];
  const float n[3] = {field[0] - mu * u[0], field[1] - mu * u[1], field[2] - mu * u[2]};
  const float nl = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  if (nl < 1e-3f) return NAN;
  const float e[3] = {n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]};

  // The sensor's x axis, seen from above.
  const float fx = 1.0f - u[0] * u[0], fy = -u[0] * u[1], fz = -u[0] * u[2];
  const float north = fx * n[0] + fy * n[1] + fz * n[2];
  const float east  = fx * e[0] + fy * e[1] + fz * e[2];
  if (fabsf(north) < 1e-6f && fabsf(east) < 1e-6f) return NAN;   // x points straight up

  float h = atan2f(east, north) * 180.0f / kPi;
  if (h < 0.0f) h += 360.0f;
  return h;
}

void alignToNorth(const float q[4], float headingDeg, float out[4]) {
  // Where the sensor's x axis points in the world now, seen from above, as an
  // angle from the world's y axis, clockwise.
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  const float xw = 1.0f - 2.0f * (y * y + z * z);        // first column of the rotation
  const float yw = 2.0f * (x * y + w * z);
  const float now = atan2f(xw, yw) * 180.0f / kPi;

  // Turn the world about its vertical by the difference.
  const float delta = (now - headingDeg) * kPi / 180.0f;
  const float cw = cosf(delta * 0.5f), sw = sinf(delta * 0.5f);   // rotation about z
  out[0] = cw * w - sw * z;
  out[1] = cw * x - sw * y;
  out[2] = cw * y + sw * x;
  out[3] = cw * z + sw * w;
}

}  // namespace sensors

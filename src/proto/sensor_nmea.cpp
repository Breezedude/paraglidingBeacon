#include "sensor_nmea.h"

#include <cmath>
#include <cstdio>

#include "nmea.h"

namespace proto::nmea {

namespace {

long roundToLong(float v) { return long(v < 0.0f ? v - 0.5f : v + 0.5f); }

// A value as four hexadecimal digits of its 16 bit two's complement, clamped
// to what 16 bits can hold.
void hex16(char* out, float value) {
  long v = roundToLong(value);
  if (v > 32767) v = 32767;
  if (v < -32768) v = -32768;
  std::snprintf(out, 5, "%04X", unsigned(uint16_t(int16_t(v))));
}

}  // namespace

std::size_t buildLk8ex1(char* out, std::size_t cap, const Barometric& b) {
  const long pressure = b.pressureValid ? roundToLong(b.pressurePa) : 999999L;
  const long altitude = b.pressureValid ? roundToLong(b.altitudeM) : 99999L;
  const long vario    = b.climbValid ? roundToLong(b.climbMs * 100.0f) : 9999L;
  const long temp     = b.temperatureValid ? roundToLong(b.temperatureC) : 99L;
  const long battery  = b.batteryPercent >= 0 ? 1000L + b.batteryPercent : 999L;

  const int len = std::snprintf(out, cap, "$LK8EX1,%ld,%ld,%ld,%ld,%ld,", pressure, altitude,
                                vario, temp, battery);
  return (len > 0 && std::size_t(len) < cap) ? finish(out, cap, std::size_t(len)) : 0;
}

std::size_t buildPcprobe(char* out, std::size_t cap, const Attitude& a) {
  char q[4][5], acc[3][5], temp[5], batt[5] = "";
  for (int i = 0; i < 4; ++i) hex16(q[i], a.q[i] * 1000.0f);
  for (int i = 0; i < 3; ++i) hex16(acc[i], a.accelG[i] * 1000.0f);
  hex16(temp, a.temperatureC * 10.0f);
  if (a.batteryPercent >= 0) hex16(batt, float(a.batteryPercent));

  const int len = std::snprintf(out, cap, "$PCPROBE,T,%s,%s,%s,%s,%s,%s,%s,%s,,%s,,", q[0], q[1],
                                q[2], q[3], acc[0], acc[1], acc[2], temp, batt);
  return (len > 0 && std::size_t(len) < cap) ? finish(out, cap, std::size_t(len)) : 0;
}

}  // namespace proto::nmea

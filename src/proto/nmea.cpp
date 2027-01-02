#include "nmea.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>

namespace proto::nmea {
namespace {

constexpr double kPi          = 3.14159265358979323846;
constexpr double kMetresPerDeg = 111320.0;   // one degree of latitude

// Aircraft category as a single hexadecimal digit, per the data port document.
char aircraftDigit(AircraftType type) {
  const uint8_t v = uint8_t(type) & 0x0Fu;
  return char(v < 10 ? ('0' + v) : ('A' + (v - 10)));
}

}  // namespace

int fixCentiseconds(const char* line, std::size_t len) {
  // $xxGGA,hhmmss.ss,...  The time is the first field.
  if (len < 14 || line[0] != '$' || line[6] != ',') return -1;
  std::size_t i = 7;
  while (i < len && line[i] >= '0' && line[i] <= '9') ++i;
  if (i - 7 != 6) return -1;
  if (i >= len || line[i] != '.') return 0;        // whole seconds only
  int cs = 0, digits = 0;
  for (++i; i < len && line[i] >= '0' && line[i] <= '9'; ++i) {
    if (digits < 2) { cs = cs * 10 + (line[i] - '0'); ++digits; }
  }
  if (digits == 1) cs *= 10;
  return cs;
}

bool geoidSeparation(const char* line, std::size_t len, float& metres) {
  if (len < 12 || line[0] != '$' || std::strncmp(line + 3, "GGA,", 4) != 0) return false;

  uint8_t     sum  = 0;
  std::size_t star = 1;
  while (star < len && line[star] != '*') sum = uint8_t(sum ^ uint8_t(line[star++]));
  if (star + 2 >= len) return false;
  const char digits[3] = {line[star + 1], line[star + 2], '\0'};
  char* end = nullptr;
  if (std::strtoul(digits, &end, 16) != sum || end != digits + 2) return false;

  // The eleventh field after the sentence name, followed by its unit.
  std::size_t pos = 0;
  for (int commas = 0; pos < star && commas < 11; ++pos) {
    if (line[pos] == ',') ++commas;
  }
  if (pos >= star || line[pos] == ',') return false;

  char value[12] = {};
  for (std::size_t i = 0; i + 1 < sizeof(value) && pos < star && line[pos] != ','; ++i, ++pos) {
    value[i] = line[pos];
  }
  const double v = std::strtod(value, &end);
  // The geoid stays between -107 and +86 m everywhere on Earth.
  // Written so that "nan", which strtod reads as a number, fails as well.
  if (end == value || *end != '\0' || !(v >= -120.0 && v <= 100.0)) return false;
  metres = float(v);
  return true;
}

// ---------------------------------------------------------------------------
std::size_t finish(char* out, std::size_t cap, std::size_t len) {
  if (len == 0 || len + 5 >= cap) return 0;

  uint8_t sum = 0;
  for (std::size_t i = 1; i < len; ++i) sum = uint8_t(sum ^ uint8_t(out[i]));

  const int extra = std::snprintf(out + len, cap - len, "*%02X\r\n", sum);
  return (extra > 0) ? len + std::size_t(extra) : 0;
}

// ---------------------------------------------------------------------------
std::size_t buildStatus(char* out, std::size_t cap, unsigned tracked,
                        bool transmitting, const Own& own) {
  // <GPS>: 0 no reception, 1 fix on the ground, 2 fix airborne.
  const int gps = !own.valid ? 0 : (own.airborne ? 2 : 1);
  if (tracked > 99) tracked = 99;

  // No collision computation happens here, so the alarm fields stay empty and
  // the alarm level is zero. Consumers treat that as traffic information only.
  const int len = std::snprintf(out, cap, "$PFLAU,%u,%d,%d,1,0,,0,,",
                                tracked, transmitting ? 1 : 0, gps);
  return (len > 0) ? finish(out, cap, std::size_t(len)) : 0;
}

// ---------------------------------------------------------------------------
std::size_t buildTraffic(char* out, std::size_t cap, const Traffic& t,
                         const Own& own) {
  if (!own.valid || !t.hasPosition) return 0;

  // A local flat earth approximation is accurate well beyond the range of
  // these radios, and it is what the relative fields are defined against.
  const double north = (t.latitude - own.latitude) * kMetresPerDeg;
  const double east  = (t.longitude - own.longitude) * kMetresPerDeg *
                       std::cos(own.latitude * kPi / 180.0);
  const double up    = double(t.altitude) - double(own.altitude);

  char track[8]  = "";
  char speed[8]  = "";
  char climb[10] = "";
  if (t.hasVelocity && !t.stealth) {
    int heading = int(std::lround(t.track)) % 360;
    if (heading < 0) heading += 360;
    std::snprintf(track, sizeof(track), "%d", heading);
    std::snprintf(speed, sizeof(speed), "%d", int(std::lround(t.groundSpeed)));
    if (t.hasClimb) std::snprintf(climb, sizeof(climb), "%.1f", double(t.climbRate));
  }
  // Without an altitude the relative vertical is left empty, which the data
  // port allows, rather than placing the aircraft at sea level.
  char vertical[12] = "";
  if (t.hasAltitude) std::snprintf(vertical, sizeof(vertical), "%d", int(std::lround(up)));

  // <TurnRate> is specified as always empty.
  const int len = std::snprintf(
      out, cap, "$PFLAA,0,%d,%d,%s,%u,%06X,%s,,%s,%s,%c",
      int(std::lround(north)), int(std::lround(east)), vertical,
      unsigned(t.addressType), unsigned(t.address & 0xFFFFFFu),
      track, speed, climb, aircraftDigit(t.aircraft));
  return (len > 0) ? finish(out, cap, std::size_t(len)) : 0;
}

// ---------------------------------------------------------------------------
//  Field widths as GXAirCom prints them; the original module does not pad,
//  and a reader of hex numbers takes both.
std::size_t buildFanetName(char* out, std::size_t cap, const Name& n) {
  const std::size_t bytes = std::strlen(n.text);
  if (bytes == 0) return 0;

  const int head = std::snprintf(out, cap, "#FNF %02X,%04X,1,0,2,%02X,",
                                 unsigned((n.address >> 16) & 0xFFu),
                                 unsigned(n.address & 0xFFFFu), unsigned(bytes));
  if (head <= 0) return 0;
  std::size_t len = std::size_t(head);
  if (len + 2 * bytes + 3 > cap) return 0;

  static const char kHex[] = "0123456789ABCDEF";
  for (std::size_t i = 0; i < bytes; ++i) {
    const uint8_t b = uint8_t(n.text[i]);
    out[len++] = kHex[b >> 4];
    out[len++] = kHex[b & 0x0Fu];
  }
  out[len++] = '\r';
  out[len++] = '\n';
  out[len]   = '\0';
  return len;
}

// ---------------------------------------------------------------------------
//  No standard sentence exists for weather stations, so this one is our own.
//  Empty fields mean the station did not report that value.
//    $PBDWX,<id>,<lat>,<lon>,<temp C>,<dir deg>,<wind km/h>,<gust km/h>,
//           <humidity %>,<pressure hPa>,<battery %>
std::size_t buildWeather(char* out, std::size_t cap, const Weather& w) {
  char lat[16] = "", lon[16] = "", temp[10] = "", dir[8] = "";
  char wind[10] = "", gust[10] = "", hum[8] = "", press[10] = "", batt[8] = "";

  if (w.hasPosition) {
    std::snprintf(lat, sizeof(lat), "%.6f", w.latitude);
    std::snprintf(lon, sizeof(lon), "%.6f", w.longitude);
  }
  if (w.hasTemperature) std::snprintf(temp, sizeof(temp), "%.1f", double(w.temperature));
  if (w.hasWind) {
    std::snprintf(dir, sizeof(dir), "%d", int(std::lround(w.windDir)));
    std::snprintf(wind, sizeof(wind), "%.1f", double(w.windSpeed));
    std::snprintf(gust, sizeof(gust), "%.1f", double(w.windGust));
  }
  if (w.hasHumidity) std::snprintf(hum, sizeof(hum), "%.0f", double(w.humidity));
  if (w.hasPressure) std::snprintf(press, sizeof(press), "%.1f", double(w.pressure));
  if (w.hasBattery)  std::snprintf(batt, sizeof(batt), "%u", unsigned(w.battery));

  const int len = std::snprintf(out, cap, "$PBDWX,%06X,%s,%s,%s,%s,%s,%s,%s,%s,%s",
                                unsigned(w.address & 0xFFFFFFu), lat, lon, temp,
                                dir, wind, gust, hum, press, batt);
  return (len > 0) ? finish(out, cap, std::size_t(len)) : 0;
}

}  // namespace proto::nmea

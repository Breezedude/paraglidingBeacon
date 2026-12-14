#pragma once
// ===========================================================================
//  Satellites in view, from the receiver's GSV sentences
// ---------------------------------------------------------------------------
//  GGA only says how many satellites are used in the position, which is none
//  while the receiver searches. GSV lists those in view, one group of
//  sentences per constellation:
//
//    $GPGSV,<total>,<number>,<in view>,...
//
//  A receiver for two frequency bands sends a group per constellation and
//  band, right after one another, with the satellites it has on that band.
//  The second group must not replace the first: the largest of them is what
//  is in view. Plain text handling, no hardware.
// ===========================================================================

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

class SatsInView {
 public:
  enum System : uint8_t { Gps, Glonass, Galileo, BeiDou, Qzss, NavIC, Other, kSystems };

  static const char* name(uint8_t system) {
    static const char* const names[kSystems] = {"GPS",  "GLONASS", "Galileo", "BeiDou",
                                                "QZSS", "NavIC",   "other"};
    return system < kSystems ? names[system] : "";
  }

  // One sentence, without or with its line end. Anything but GSV is ignored.
  void sentence(const char* line, uint32_t nowMs) {
    if (line[0] != '$' || strlen(line) < 8 || strncmp(line + 3, "GSV,", 4) != 0) return;
    int number = 0, view = 0;
    if (sscanf(line + 7, "%*d,%d,%d", &number, &view) != 2) return;
    // The count is repeated in every sentence of a group.
    if (number != 1 || view < 0) return;
    if (view > 99) view = 99;

    const uint8_t s = system(line[1], line[2]);
    const bool sameBurst = heard_[s] && uint32_t(nowMs - heardMs_[s]) < kBurstMs;
    if (!sameBurst || uint8_t(view) > view_[s]) view_[s] = uint8_t(view);
    if (!sameBurst) heardMs_[s] = nowMs;
    heard_[s] = true;
  }

  // Whether there is anything recent to go by.
  bool known(uint32_t nowMs) const {
    for (uint8_t s = 0; s < kSystems; ++s) if (fresh(s, nowMs)) return true;
    return false;
  }

  uint8_t count(uint8_t system, uint32_t nowMs) const {
    return system < kSystems && fresh(system, nowMs) ? view_[system] : 0;
  }

  uint8_t total(uint32_t nowMs) const {
    unsigned n = 0;
    for (uint8_t s = 0; s < kSystems; ++s) n += count(s, nowMs);
    return uint8_t(n > 255 ? 255 : n);
  }

 private:
  // The groups of one round follow within a few hundred ms. Rounds are one
  // second apart at four fixes a second, four at one.
  static constexpr uint32_t kBurstMs = 600;
  static constexpr uint32_t kStaleMs = 10000;

  static uint8_t system(char a, char b) {
    if (a == 'G') {
      switch (b) {
        case 'P': return Gps;
        case 'L': return Glonass;
        case 'A': return Galileo;
        case 'B': return BeiDou;
        case 'Q': return Qzss;
        case 'I': return NavIC;
        default:  return Other;
      }
    }
    if (a == 'B' && b == 'D') return BeiDou;
    if (a == 'Q' && b == 'Z') return Qzss;
    return Other;
  }

  bool fresh(uint8_t s, uint32_t nowMs) const {
    return heard_[s] && uint32_t(nowMs - heardMs_[s]) < kStaleMs;
  }

  uint8_t  view_[kSystems]    = {};
  uint32_t heardMs_[kSystems] = {};
  bool     heard_[kSystems]   = {};
};

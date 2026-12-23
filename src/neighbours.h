#pragma once
// ===========================================================================
//  Who else is on FANET, and how much listening it takes to know
// ---------------------------------------------------------------------------
//  FANET asks a device to send less often the more neighbours it has, and to
//  use the more robust coding rate among few. Both need the number of
//  neighbours, and that needs a receiver. A receiver that runs all the time
//  costs about a quarter of the battery, on a day when there is nobody around
//  as much as in a crowd.
//
//  So the listening is matched to what it finds:
//
//    Sniff   10 s every two minutes. Every neighbour sends at least every
//            5 to 10 s, so this is enough to tell nobody from somebody.
//    Watch   15 s every minute, once somebody is there.
//    Full    all the time between the beacon's own frames, once the number
//            is near the ten from which FANET wants the interval to grow.
//
//  Up at once, down slowly. Plain arithmetic, no hardware.
// ===========================================================================

#include <cstddef>
#include <cstdint>

namespace neighbours {

// ---- the table -------------------------------------------------------------
// Addresses heard, each kept for as long as FANET's own implementation keeps
// them: four minutes and ten seconds.
class Table {
 public:
  static constexpr size_t   kCapacity  = 64;
  static constexpr uint32_t kTimeoutMs = 250000;

  void heard(uint32_t address, uint32_t nowMs) {
    size_t slot = kCapacity;
    for (size_t i = 0; i < kCapacity; ++i) {
      if (used_[i] && address_[i] == address) { slot = i; break; }
      if (slot == kCapacity && !alive(i, nowMs)) slot = i;
    }
    if (slot == kCapacity) return;            // full: more than enough to slow down
    used_[slot] = true;
    address_[slot] = address;
    seenMs_[slot] = nowMs;
  }

  uint8_t count(uint32_t nowMs) const {
    uint8_t n = 0;
    for (size_t i = 0; i < kCapacity; ++i) n += alive(i, nowMs) ? 1 : 0;
    return n;
  }

  void clear() { for (bool& u : used_) u = false; }

 private:
  bool alive(size_t i, uint32_t nowMs) const {
    return used_[i] && uint32_t(nowMs - seenMs_[i]) < kTimeoutMs;
  }
  uint32_t address_[kCapacity] = {};
  uint32_t seenMs_[kCapacity]  = {};
  bool     used_[kCapacity]    = {};
};

// ---- how much to listen ----------------------------------------------------
enum class Level : uint8_t { Off, Sniff, Watch, Full };

constexpr uint32_t kSniffEveryMs  = 120000;
constexpr uint32_t kSniffForMs    = 10000;
constexpr uint32_t kWatchEveryMs  = 60000;
constexpr uint32_t kWatchForMs    = 15000;
constexpr uint8_t  kSomebody      = 3;     // heard in one window: watch
constexpr uint8_t  kCrowdInWindow = 6;     // heard in one window: listen fully
constexpr uint8_t  kCrowd         = 8;     // in the table: listen fully
constexpr uint8_t  kFew           = 5;     // in the table: fully is not needed
constexpr uint32_t kCalmDownMs    = 300000;
constexpr uint8_t  kQuietWindows  = 5;     // quiet windows before watching ends
constexpr uint8_t  kLoadForWatch  = 20;    // percent, see airtime::Load

class Listener {
 public:
  // Once per pass of the main loop. `active` is whether the beacon is sending
  // FANET at its full rate at all; `loadPercent` is the busy channel as the
  // slotted protocols find it, which can call for a closer look by itself.
  void tick(uint32_t nowMs, bool active, uint8_t loadPercent) {
    if (!active) {
      if (level_ != Level::Off) offSinceMs_ = nowMs;
      level_ = Level::Off;
      return;
    }
    if (level_ == Level::Off) {
      // Off for longer than the table remembers: what was known is gone, and
      // an empty table must not pass for a count of nobody.
      if (uint32_t(nowMs - offSinceMs_) >= Table::kTimeoutMs) known_ = false;
      enter(Level::Sniff, nowMs);
    }
    if (loadPercent >= kLoadForWatch && level_ == Level::Sniff) enter(Level::Watch, nowMs);

    if (level_ == Level::Full) {
      if (table_.count(nowMs) >= kFew) lastCrowdMs_ = nowMs;
      if (uint32_t(nowMs - lastCrowdMs_) >= kCalmDownMs) enter(Level::Watch, nowMs);
      return;
    }

    const uint32_t every = level_ == Level::Sniff ? kSniffEveryMs : kWatchEveryMs;
    const uint32_t span  = level_ == Level::Sniff ? kSniffForMs : kWatchForMs;
    const uint32_t into  = uint32_t(nowMs - cycleMs_);
    if (windowOpen_ && into >= span) closeWindow(nowMs);
    if (into >= every) {
      cycleMs_    = nowMs;
      windowOpen_ = true;
      inWindow_   = 0;
    }
  }

  // A frame from `address` came in.
  void heard(uint32_t address, uint32_t nowMs) {
    table_.heard(address, nowMs);
    if (!windowOpen_) return;
    for (uint8_t i = 0; i < inWindow_; ++i) if (window_[i] == address) return;
    if (inWindow_ < kWindowCap) window_[inWindow_++] = address;
    // No need to wait for the end of the window to see a crowd.
    if (inWindow_ >= kCrowdInWindow && level_ != Level::Off) enter(Level::Full, nowMs);
  }

  // Whether the radio should be receiving FANET now.
  bool listening() const {
    return level_ == Level::Full || (level_ != Level::Off && windowOpen_);
  }

  Level   level() const { return level_; }
  uint8_t count(uint32_t nowMs) const { return table_.count(nowMs); }
  // Whether enough has been listened to for the count to mean something.
  bool    known() const { return known_ && level_ != Level::Off; }
  void    forget() { table_.clear(); known_ = false; }

 private:
  static constexpr uint8_t kWindowCap = 16;

  void enter(Level level, uint32_t nowMs) {
    level_       = level;
    cycleMs_     = nowMs;
    windowOpen_  = level != Level::Full;
    inWindow_    = 0;
    quiet_       = 0;
    lastCrowdMs_ = nowMs;
    if (level == Level::Full) known_ = true;
  }

  void closeWindow(uint32_t nowMs) {
    windowOpen_ = false;
    known_      = true;
    const uint8_t heardNow = inWindow_;
    if (heardNow >= kCrowdInWindow || table_.count(nowMs) >= kCrowd) {
      enter(Level::Full, nowMs);
    } else if (level_ == Level::Sniff) {
      if (heardNow >= kSomebody) { enter(Level::Watch, nowMs); windowOpen_ = false; }
    } else if (heardNow >= kSomebody) {
      quiet_ = 0;
    } else if (++quiet_ >= kQuietWindows) {
      enter(Level::Sniff, nowMs);
      windowOpen_ = false;
    }
  }

  Table    table_;
  Level    level_       = Level::Off;
  uint32_t cycleMs_     = 0;
  uint32_t lastCrowdMs_ = 0;
  uint32_t offSinceMs_  = 0;
  uint32_t window_[kWindowCap] = {};
  uint8_t  inWindow_    = 0;
  uint8_t  quiet_       = 0;
  bool     windowOpen_  = false;
  bool     known_       = false;
};

// ---- what follows from the number ------------------------------------------
// FANET: interval = (neighbours / 10 + 1) x the basic one. Capped like the
// estimate from the load, so that nobody disappears from the map.
constexpr uint8_t stretch(uint8_t count, uint8_t cap) {
  return uint8_t(count / 10 + 1) > cap ? cap : uint8_t(count / 10 + 1);
}

// FANET: coding rate 4/8 among fewer than eight neighbours, 4/5 from there.
constexpr uint8_t kRobustBelow = 8;
constexpr uint8_t codingRate(bool known, uint8_t count) {
  return known && count < kRobustBelow ? 8 : 5;
}

}  // namespace neighbours

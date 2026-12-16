#pragma once
// ===========================================================================
//  Where in the UTC second are we?
//
//  FLARM and ADS-L do not transmit whenever they like. Each second is divided
//  into two slots, 400 to 800 ms and 800 to 1200 ms after the second starts,
//  and in Europe each slot belongs to one of two frequencies:
//
//                 slot 0 (400..800)   slot 1 (800..1200)
//      FLARM         868.2 MHz           868.4 MHz
//      ADS-L, OGN    868.4 MHz           868.2 MHz
//
//  Receivers hop between the two in step with this, so a frame sent at the
//  right frequency but in the wrong slot is simply not heard. A ground station
//  listening on one frequency all the time does not show the problem, which is
//  how it goes unnoticed.
//
//  ADS-L has a third channel besides, in another band, see kAdslLdrWindow.
//
//  The start of the second is estimated from when the GNSS receiver's report
//  arrives. A board with a pulse-per-second line knows it exactly instead, as
//  long as the pulses are there and agree with the reports. Plain arithmetic,
//  no hardware, so it can be tested on a host.
// ===========================================================================

#include <cstdint>

namespace timing {

// How long after the start of a second the position sentence of the receiver's
// report has arrived in full. Measured on a T1000-E against NTP-corrected time
// (tools/measure_timing.py): with four reports a second, the sentence of the
// full second is complete 37 to 50 ms after it, 45 ms in the middle, and the
// earliest of five, which is what the clock goes by, about 44 ms. One device
// and one receiver firmware, so the windows below still allow for an error of
// kClockToleranceMs either way.
constexpr uint32_t kSentenceLatencyMs = 45;
constexpr int      kClockToleranceMs  = 35;

// A frame is not on the air the moment it is due. Measured on the same
// device: setting the modem up takes 9 ms, listening 10 ms, and the emission
// begins about 3 ms into the transmit call, so 22 ms after the frame was due
// with listening and 12 ms without. It is over at most 40 ms after it was due,
// and the radio is free again after at most 46 ms, which includes going back
// to receive where that is switched on.
constexpr int kEmissionLeadMinMs = 10;
constexpr int kEmissionEndMaxMs  = 40;
constexpr int kRadioBusyMaxMs    = 46;

// A report can only ever be seen late, never early: the loop may have been
// busy when it came in. The earliest of the last few reports is therefore the
// best estimate. Keeping only a few of them means a genuine shift, such as the
// receiver aligning its output to UTC once it has a fix, is followed within
// seconds rather than held against forever.
constexpr unsigned kReportHistory = 5;

// Without a report for this long the estimate is no longer trusted.
constexpr uint32_t kSyncTimeoutMs = 3000;

// ---- pulse per second -------------------------------------------------------
// The line is only believed while it behaves like one: edges one second apart,
// this many times in a row, the last one recent, and marking a second that
// lies within reach of the one the reports imply. A line that floats, a pin
// that turns out to carry something else, or a receiver that pulses before it
// has aligned itself to UTC all fail one of these, and the estimate from the
// reports is used as if there were no line.
constexpr uint32_t kPulseToleranceMs = 20;    // around the 1000 ms between edges
constexpr uint8_t  kPulsesToTrust    = 2;     // intervals, so three edges
constexpr uint32_t kPulseTimeoutMs   = 2500;
constexpr uint32_t kPulseAgreementMs = 250;

enum class PulseState : uint8_t {
  None,       // no edges, or none lately
  Rejected,   // edges, but irregular or at odds with the reports
  InUse,
};

class SecondClock {
 public:
  // Call when the position sentence of a report has been received in full.
  void onReport(uint32_t nowMs);

  // Call with the local time of each rising edge of the pulse-per-second line.
  void onPulse(uint32_t edgeMs);

  // Reports are needed either way: the pulse says where the second starts,
  // not that the receiver has a fix or which second it is.
  bool synced(uint32_t nowMs) const;

  // Whether the phase comes from the pulse rather than from the reports. The
  // transmit windows may then use the slot up to its edges.
  bool precise(uint32_t nowMs) const { return pulseState(nowMs) == PulseState::InUse; }
  PulseState pulseState(uint32_t nowMs) const;

  // How long after the pulse the last report was complete, which is what
  // kSentenceLatencyMs assumes without being able to measure it. -1 without
  // a steady pulse.
  int32_t reportLagMs() const { return reportLagMs_; }

  // Milliseconds since the start of the current UTC second, 0..999.
  uint32_t msIntoSecond(uint32_t nowMs) const;

  // Local time at which the current UTC second started.
  uint32_t secondStart(uint32_t nowMs) const { return nowMs - msIntoSecond(nowMs); }

  void reset() {
    count_ = 0;
    next_  = 0;
    pulseSeen_ = false;
    pulseSteady_ = 0;
    reportLagMs_ = -1;
  }

 private:
  uint32_t history_[kReportHistory] = {};   // estimated second starts
  unsigned count_  = 0;                     // how many of them are filled
  unsigned next_   = 0;
  uint32_t refMs_  = 0;                     // local time of a second boundary
  uint32_t lastMs_ = 0;                     // when the last report came in

  uint32_t pulseMs_     = 0;                // local time of the last edge
  bool     pulseSeen_   = false;
  uint8_t  pulseSteady_ = 0;                // intervals of one second in a row
  int32_t  reportLagMs_ = -1;
};

// A stretch of the second in which one transmission is allowed to start.
// A moment between `begin` and `end` is picked at random for each second, so
// that devices whose clocks agree do not transmit on top of each other. If the
// radio was busy at that moment the frame may still go out up to `deadline`;
// after that the second is skipped rather than sent in the wrong slot.
struct Window {
  uint16_t begin;
  uint16_t end;
  uint16_t deadline;
};

// When a frame is due, by this device's clock. The emission follows by
// kEmissionLeadMinMs to kEmissionEndMaxMs, and the clock may be off by
// kClockToleranceMs: with both, every emission has to lie inside its slot,
// and a host test holds the windows to that.
//
// FLARM and ADS-L never share a slot. Each second one of them takes slot 0
// and the other slot 1, so every slot carries at most one of their frames and
// its window can use most of the slot:
//
//                 slot 0 (400..800)      slot 1 (800..1000)
//      phase A    ADS-L 868.4 MHz        FLARM 868.4 MHz
//      phase B    FLARM 868.2 MHz        ADS-L 868.2 MHz
//      no ADS-L   FLARM 868.2 MHz        FLARM 868.4 MHz
//
// The phase changes with every ADS-L frame, as its channel does (main.cpp).
//
// Slot 1 is used up to 1000 ms only. The FLARM frame is keyed with the second
// of the receiver's last report, and past 1000 ms it would be unclear which
// second a receiver expects. ADS-L keeps to its "Direct" slot, 450 to 1000 ms,
// in both slots.

// The earliest moment in slot 0. The Direct slot and LoRa set it: 475 - 35 +
// 10 is 450, and a FANET frame due at its deadline has let go of the radio by
// then.
constexpr uint16_t kSlot0Begin = 475;

// Slot 0. How far it reaches depends on what follows in the same second:
//
//   `sameChannelFollows`  the frame in slot 1 is on the same frequency (both
//       protocols on, phases A and B). With polite spectrum access the
//       frequency has to rest for kMinOffMs after a frame (airtime.h), so this
//       one has to be over 100 ms before slot 1 opens: 685 + 40 + 100 = 825.
//   `ldrOn`  the low data rate frame goes out between the slots and needs the
//       radio from 690 ms.
//
// Otherwise only the slot itself limits it: 725 + 40 + 35 = 800.
constexpr Window slot0Window(bool sameChannelFollows, bool ldrOn) {
  return ldrOn              ? Window{kSlot0Begin, 620, 640}
         : sameChannelFollows ? Window{kSlot0Begin, 650, 685}
                              : Window{kSlot0Begin, 690, 725};
}

// Slot 1, for FLARM and ADS-L alike. With the second known from the pulse
// there is no clock error to keep clear of, and the window can use more of the
// slot. The margins that remain are for a radio whose timing has not been
// measured: the board with a pulse line is the X1.
constexpr Window kSlot1Window        {825, 900, 925};
constexpr Window kSlot1WindowPrecise {805, 920, 945};

constexpr Window slot1Window(bool precise) {
  return precise ? kSlot1WindowPrecise : kSlot1Window;
}

// ADS-L on its low data rate channel, 869.525 MHz. Nobody hops there, so the
// two slots mean nothing to it; what binds it is the Direct slot, and the gap
// the other frames leave. It is due once the radio is free of the frame in
// slot 0, which keeps to 640 ms while this one is switched on. One that had to
// wait until its deadline may hold up the frame in slot 1 by some 20 ms, which
// that one's window absorbs.
constexpr Window kAdslLdrWindow   {690, 755, 800};

// The slots FLARM has in a second: bit 0 is slot 0 on 868.2 MHz, bit 1 is
// slot 1 on 868.4 MHz. With ADS-L on, FLARM gets the slot ADS-L leaves.
// Without it, both while moving; lying still, one frame every ten seconds,
// and the slots take turns for it.
constexpr uint8_t flarmSlots(bool adslOn, bool phaseA, bool moving, bool idleUpper) {
  return adslOn ? (phaseA ? 2 : 1) : !moving ? (idleUpper ? 2 : 1) : 3;
}

// V7 or V6 for a frame in `slot`, when both formats are wanted.
// `flarmSeconds` counts the seconds in which FLARM went out. Alternating frame
// by frame would tie each format to one frequency, with two frames a second
// as with one that changes frequency every second. So the order turns every
// two seconds, and over four seconds each format goes out on each frequency.
constexpr bool flarmV7(uint32_t flarmSeconds, unsigned slot) {
  return ((flarmSeconds / 2 + slot) & 1U) != 0;
}

// LoRa frames are not slotted, but they occupy the radio for some tens of
// milliseconds, so they are kept clear of the windows above.
constexpr Window kFanetWindow     { 20, 300, 380};

// ---- receiving -----------------------------------------------------------------
// FLARM has two slots a second in Europe: 400 to 800 ms on 868.2 MHz and 800
// to 1200 ms on 868.4. Devices that send FANET as well send their FLARM only
// in the second, to keep it off FANET's frequency: Skytraxx 5, Oudie N and the
// current Maxx II were logged between 840 and 1320 ms on 868.4 (SoftRF-MB
// issue 13, October 2026). Listening on 868.2 alone, this beacon never heard
// them. So the receiver follows the slots, with the upper channel kept until
// 1350 ms for the late ones. ADS-L is the other way round: 868.4 in its first
// slot, 450 to 800 ms, and 868.2 in its second.
constexpr uint32_t kFlarmUpperFromMs  = 790;
constexpr uint32_t kFlarmUpperUntilMs = 350;     // of the next second
constexpr uint32_t kAdslUpperFromMs   = 420;
constexpr uint32_t kAdslUpperUntilMs  = 800;

constexpr bool flarmRxUpper(uint32_t msIntoSecond) {
  return msIntoSecond >= kFlarmUpperFromMs || msIntoSecond < kFlarmUpperUntilMs;
}
constexpr bool adslRxUpper(uint32_t msIntoSecond) {
  return msIntoSecond >= kAdslUpperFromMs && msIntoSecond < kAdslUpperUntilMs;
}

// Tells when a new UTC second has begun. The estimated start moves by a few
// milliseconds from report to report, so two readings belong to the same
// second when they are close, not when they are equal.
class SecondMark {
 public:
  // True at the first call in a second, false for the rest of it.
  bool advance(uint32_t secondStart) {
    const uint32_t apart = secondStart - start_;     // wraps either way
    if (seen_ && (apart < 500U || apart > 0xFFFFFFFFU - 500U)) return false;
    start_ = secondStart;
    seen_  = true;
    return true;
  }

 private:
  uint32_t start_ = 0;
  bool     seen_  = false;
};

// Decides, once per UTC second, when a transmission is due.
class SlotTimer {
 public:
  // True exactly once per second, at the moment picked for it. `entropy` is
  // any random number; it is only consumed when a new second begins.
  bool due(const SecondClock& clock, const Window& window, uint32_t nowMs,
           uint32_t entropy);

  // For a frame that was due but could not go out, because the channel was in
  // use or the frequency still had to rest: picks a new moment `delayMs` from
  // now, still in this second. Returns false, and leaves the second skipped,
  // when that moment would be past the deadline.
  bool defer(const SecondClock& clock, const Window& window, uint32_t nowMs,
             uint32_t delayMs);

 private:
  uint32_t second_ = 0;       // start of the second the state belongs to
  uint16_t offset_ = 0;       // chosen moment within it
  bool     armed_  = false;   // a moment was chosen and not yet used
  bool     seen_   = false;
};

}  // namespace timing

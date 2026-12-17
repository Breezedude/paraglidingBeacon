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
//  FLARM goes out in both, as dedicated FLARM devices do; ADS-L alternates
//  between the two frequencies with every frame (spec C.2.5), two a second.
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
// ADS-L has a slot of its own besides: its "Direct" slot lasts from 450 to
// 1000 ms (spec C.5), so of slot 1 only the first 200 ms are open to it.
constexpr Window kFlarmWindow     {470, 540, 600};   // slot 0, 868.2 MHz
constexpr Window kAdslUpperWindow {600, 660, 670};   // slot 0, 868.4 MHz
constexpr Window kAdslLowerWindow {825, 900, 925};   // slot 1, 868.2 MHz

// With the second known from the pulse there is no clock error to keep clear
// of, and the lower window can use most of what slot 1 and the Direct slot
// have in common. The margins that remain are for a radio whose timing has
// not been measured: the board with a pulse line is the X1.
constexpr Window kAdslLowerWindowPrecise {805, 920, 945};

// FLARM's second slot, on 868.4 MHz. Devices that also send FANET listen and
// send there only (SoftRF-MB issue 13), so a beacon in slot 0 alone may not be
// seen by them. The frame is keyed with the second, and receivers take slot 1
// as belonging to the second it began in. The key is therefore the slot's
// second (slotUnixTime()), not that of the last report, and the frame may be
// due past 1000 ms, after the lower ADS-L frame, up to where the slot ends:
// 1100 + 40 + 35 = 1175. FANET of the next second waits for it.
constexpr Window kFlarmUpperWindow{972, 1060, 1100};

// The UTC second, as Unix time, that a slot belongs to: the one it began in.
// From the last report, its second and where that second began by the local
// clock. Slot 1 runs into the next second, and by then the report of that one
// may have come in.
constexpr uint32_t slotUnixTime(uint32_t reportUnix, uint32_t reportSecondStartMs,
                                uint32_t slotSecondStartMs) {
  const int32_t apart = int32_t(slotSecondStartMs - reportSecondStartMs);
  return apart >= 0 ? reportUnix + uint32_t((apart + 500) / 1000)
                    : reportUnix - uint32_t((-apart + 500) / 1000);
}

// FLARM takes what ADS-L leaves. ADS-L sends in one slot a second, the
// upper channel in slot 0 and the lower one in slot 1 by turns, and not at
// all while it is off or not due. Which it will be is known when the second
// begins (SlotPlan below), so the FLARM frame in the slot ADS-L leaves free
// can be due anywhere in it. A narrow window makes beacons with this firmware
// deaf to each other: the radio is taken for 31 to 50 ms per frame, and two
// of them in the same 20 ms were measured to hear 3 % of each other's frames.
//
// Slot 0 without ADS-L: up to the end of the slot. The lower ADS-L frame that
// may follow on 868.2 then waits for its 100 ms of rest, inside its window.
// With LDR switched on, the slot ends where the LDR window begins.
constexpr Window kFlarmWindowWide      {470, 690, 725};
constexpr Window kFlarmWindowWideLdr   {470, 620, 660};
// Slot 1 without ADS-L: from the start of the slot to where it ends, as the
// narrow one. After the upper ADS-L frame on 868.4 the frequency has rested
// by then: 670 + 40 + 100 = 810.
constexpr Window kFlarmUpperWindowWide {825, 1060, 1100};

// What ADS-L does in a second, fixed when it begins.
struct SlotPlan {
  bool adslInSlot0 = false;     // the upper ADS-L frame, 868.4 MHz
  bool adslInSlot1 = false;     // the lower ADS-L frame, 868.2 MHz
  constexpr bool adsl() const { return adslInSlot0 || adslInSlot1; }
};

constexpr SlotPlan planSecond(bool adslWillSend, bool adslUpper) {
  return SlotPlan{adslWillSend && adslUpper, adslWillSend && !adslUpper};
}

constexpr const Window& flarmWindow(const SlotPlan& plan, bool ldrOn) {
  return plan.adslInSlot0 ? kFlarmWindow
         : ldrOn          ? kFlarmWindowWideLdr
                          : kFlarmWindowWide;
}

constexpr const Window& flarmUpperWindow(const SlotPlan& plan) {
  return plan.adslInSlot1 ? kFlarmUpperWindow : kFlarmUpperWindowWide;
}

// ADS-L on its low data rate channel, 869.525 MHz. Nobody hops there, so the
// two slots mean nothing to it; what binds it is the Direct slot, and the gap
// the other frames leave. It is due once the radio is free of the upper frame
// and is done before the lower window opens.
constexpr Window kAdslLdrWindow   {710, 775, 810};

// LoRa frames are not slotted, but they occupy the radio for some tens of
// milliseconds, so they are kept clear of the windows above. FANET begins
// once the FLARM frame of slot 1 has let go of the radio: 1060 + 46 - 1000.
constexpr Window kFanetWindow     {110, 300, 380};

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

  // Windows may reach past 1000 ms, into the next second, up to 1200 at most;
  // a frame due there belongs to the second it was picked in.

 private:
  uint32_t elapsed(const SecondClock& clock, uint32_t nowMs) const;

  uint32_t second_ = 0;       // start of the second the state belongs to
  uint16_t offset_ = 0;       // chosen moment within it
  bool     armed_  = false;   // a moment was chosen and not yet used
  bool     seen_   = false;
};

}  // namespace timing

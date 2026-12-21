#pragma once
// ===========================================================================
//  Vibration motor of the MeshTracker X1
// ---------------------------------------------------------------------------
//  A linear resonant actuator behind a DRV2605L haptic driver at 0x5A on the
//  sensor bus, with its enable line on P1.05 (Seeed's block diagram, and
//  Meshtastic, which drives it as an LRA). The driver plays waveforms from
//  its own library: one register write starts one, and it runs without the
//  processor, so nothing here waits for it.
// ===========================================================================

#include <stdint.h>

namespace haptic {

enum class Effect : uint8_t {
  On,        // switched on
  Off,       // switching off
  Confirm,   // something the button did was taken
};

// Powers the driver, looks for it and sets it up for an LRA. False when there
// is no enable line or nothing answers; everything below is then a no-op.
bool begin(uint8_t enablePin);
bool present();

// Starts an effect and returns at once.
void play(Effect e);

// Puts the driver into standby and takes its supply away.
void end();

}  // namespace haptic

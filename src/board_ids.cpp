// Board identification from the radio's and the flash's replies. No hardware
// access, so it can be tested on the host.

#include "board.h"

namespace boards {

RadioChip classifyRadioReply(const uint8_t reply[5]) {
  // LR2021: firmware 1.x after a status of two bytes, which is what the chip
  // sends. Looked for first: its second status byte can be anything, also
  // something that reads as an LR11x0 hardware version, but no LR11x0 has a
  // firmware 0x10 or above in the place where the LR2021 has its minor.
  if (reply[2] == 0x01 && reply[3] >= 0x10 && reply[3] <= 0x3F) return RadioChip::LR2021;

  // LR11x0: hardware version 0x2X and a known chip type, after one status
  // byte.
  if ((reply[1] & 0xF0) == 0x20 && reply[2] >= 0x01 && reply[2] <= 0x03) {
    return RadioChip::LR1110;
  }

  // LR2021 once more, should it ever answer with one status byte or none.
  if (reply[1] == 0x01 && reply[2] >= 0x10 && reply[2] <= 0x3F) return RadioChip::LR2021;
  if (reply[0] == 0x01 && reply[1] >= 0x10 && reply[1] <= 0x3F) return RadioChip::LR2021;
  return RadioChip::Unknown;
}

uint32_t flashBytesFromJedec(const uint8_t id[3]) {
  // Nothing on the bus reads as all ones or all zeros.
  if ((id[0] == 0xFF && id[1] == 0xFF) || (id[0] == 0x00 && id[1] == 0x00)) return 0;
  // The capacity code is the power of two of the size in bytes, from 128 KB
  // to 2 GB in the parts that matter here.
  const uint8_t code = id[2];
  if (code < 0x11 || code > 0x1F) return 0;
  return uint32_t(1) << code;
}

}  // namespace boards

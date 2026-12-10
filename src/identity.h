#pragma once
// ===========================================================================
//  Which addresses the device may be given
// ---------------------------------------------------------------------------
//  An address is 24 bits: a manufacturer byte and a 16 bit device number.
//  FANET keeps a list of manufacturer bytes, and FLARM's and other makers'
//  devices number themselves within theirs, so an address typed in by hand
//  must stay out of all of them. What is left:
//
//    BD      this project's own
//    FC, FD  set aside by the FANET specification for devices without a
//            manufacturer byte of their own, with a random device number
//
//  and of the device numbers everything but 0000 and FFFF, which FANET
//  reserves.
//
//  ADS-L sends the address together with a table that says where it comes
//  from (spec F.2). Offered: OGN (7) and FANET (8), both for an address as
//  above, and ICAO (5), for which the address is the one an authority assigned
//  to the aircraft and cannot be derived from anything.
//
//  For testing there is a second, wider set of rules (`any`, the setting
//  `anyAddr`): every manufacturer byte that is an address at all, and the
//  table FLARM (6) as well. What stays out even then is what no device can
//  have: the manufacturer bytes 00 and FF, FE, which is for group messages,
//  and the device numbers 0000 and FFFF. So do the random address of table 0,
//  which would have to change with every start, and the manufacturer pages 9
//  and up, which are assigned on application.
//
//  Plain arithmetic, no hardware, so it can be tested on a host.
// ===========================================================================

#include <cstdint>

namespace identity {

inline constexpr uint8_t kOwnVendor = 0xBD;

inline constexpr uint8_t kTableIcao  = 5;
inline constexpr uint8_t kTableFlarm = 6;
inline constexpr uint8_t kTableOgn   = 7;
inline constexpr uint8_t kTableFanet = 8;

constexpr bool vendorAllowed(uint8_t vendor, bool any = false) {
  if (any) return vendor != 0x00 && vendor != 0xFF && vendor != 0xFE;
  return vendor == kOwnVendor || vendor == 0xFC || vendor == 0xFD;
}

constexpr bool deviceAllowed(uint16_t device) {
  return device != 0x0000 && device != 0xFFFF;
}

// A 24 bit address that is not an ICAO one.
constexpr bool addressAllowed(uint32_t address, bool any = false) {
  return address <= 0xFFFFFFu && vendorAllowed(uint8_t(address >> 16), any) &&
         deviceAllowed(uint16_t(address & 0xFFFFu));
}

// An ICAO address cannot be checked against anything; only the two values
// that are no address at all are refused.
constexpr bool icaoAllowed(uint32_t address) {
  return address != 0 && address < 0xFFFFFFu;
}

constexpr bool tableAllowed(uint8_t table, bool any = false) {
  return table == kTableIcao || table == kTableOgn || table == kTableFanet ||
         (any && table == kTableFlarm);
}

// The ADS-L address and its table belong together. An address of 0 stands for
// "the same as FLARM", which an ICAO address can never be.
constexpr bool adslAllowed(uint32_t address, uint8_t table, bool any = false) {
  if (!tableAllowed(table, any)) return false;
  if (table == kTableIcao) return icaoAllowed(address);
  return address == 0 || addressAllowed(address, any);
}

struct Fields {
  uint8_t  vendor;        // FANET
  uint16_t device;
  uint8_t  flarmVendor;
  uint16_t flarmDevice;
  uint32_t adslAddress;   // 0 = as FLARM
  uint8_t  adslTable;

  constexpr bool operator==(const Fields& o) const {
    return vendor == o.vendor && device == o.device && flarmVendor == o.flarmVendor &&
           flarmDevice == o.flarmDevice && adslAddress == o.adslAddress &&
           adslTable == o.adslTable;
  }
};

// Whether a whole set of addresses passes, under the usual rules or the wide
// ones.
constexpr bool allowed(const Fields& f, bool any = false) {
  return vendorAllowed(f.vendor, any) && deviceAllowed(f.device) &&
         vendorAllowed(f.flarmVendor, any) && deviceAllowed(f.flarmDevice) &&
         adslAllowed(f.adslAddress, f.adslTable, any);
}

// One address of the two parts. A part that is not allowed keeps the value it
// had. Where the address it had is not allowed either, which is what happens
// when the wide rules are switched off under an address that needed them, the
// device's own comes back whole: its manufacturer byte in front of somebody
// else's device number would be a new address nobody chose.
constexpr void sanitisePair(uint8_t& vendor, uint16_t& device, uint8_t previousVendor,
                            uint16_t previousDevice, uint8_t ownVendor, uint16_t ownDevice,
                            bool any) {
  if (vendorAllowed(vendor, any) && deviceAllowed(device)) return;
  if (!vendorAllowed(previousVendor, any) || !deviceAllowed(previousDevice)) {
    vendor = ownVendor;
    device = ownDevice;
    return;
  }
  if (!vendorAllowed(vendor, any)) vendor = previousVendor;
  if (!deviceAllowed(device))      device = previousDevice;
}

// What becomes of a request, see sanitisePair(). `own` has to be allowed under
// the usual rules.
constexpr Fields sanitise(Fields wanted, const Fields& previous, const Fields& own,
                          bool any = false) {
  sanitisePair(wanted.vendor, wanted.device, previous.vendor, previous.device, own.vendor,
               own.device, any);
  sanitisePair(wanted.flarmVendor, wanted.flarmDevice, previous.flarmVendor,
               previous.flarmDevice, own.flarmVendor, own.flarmDevice, any);
  if (!adslAllowed(wanted.adslAddress, wanted.adslTable, any)) {
    const bool keep = adslAllowed(previous.adslAddress, previous.adslTable, any);
    wanted.adslAddress = keep ? previous.adslAddress : own.adslAddress;
    wanted.adslTable   = keep ? previous.adslTable : own.adslTable;
  }
  return wanted;
}

}  // namespace identity

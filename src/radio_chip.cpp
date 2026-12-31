#include "radio_chip.h"

namespace {

// ---------------------------------------------------------------------------
//  The library changes modem by restarting the chip, a third of a second each
//  time. Switching the packet type is a single command, but one the library
//  keeps to itself, so the two subclasses make it reachable.
// ---------------------------------------------------------------------------
class Lr1110Modem : public LR1110 {
 public:
  using LR1110::LR1110;
  int16_t usePacketType(uint8_t type) { return setPacketType(type); }
};

class Lr2021Modem : public LR2021 {
 public:
  using LR2021::LR2021;
  int16_t usePacketType(uint8_t type) {
    return SPIcommand(RADIOLIB_LR2021_CMD_SET_PACKET_TYPE, true, &type, 1);
  }
  // The library has this, but keeps it private.
  int16_t emptyRxFifo() {
    return SPIcommand(RADIOLIB_LR2021_CMD_CLEAR_RX_FIFO, true, nullptr, 0);
  }
  // GFSK packet parameters with the preamble detector off, which the library
  // does not offer. Fixed length, no address filter, no CRC, no whitening.
  int16_t fskFixedNoPreambleDetect(uint16_t preambleBits, uint8_t payloadBytes) {
    uint8_t buff[] = {
        uint8_t(preambleBits >> 8), uint8_t(preambleBits & 0xFF),
        0x00,                                                  // detector off
        uint8_t(RADIOLIB_LR2021_GFSK_OOK_PACKET_FORMAT_FIXED & 0x03),
        0x00, payloadBytes,
        0x00,
    };
    return SPIcommand(RADIOLIB_LR2021_CMD_SET_GFSK_PACKET_PARAMS, true, buff, sizeof(buff));
  }
};

// What differs between the two chips besides the class: the packet type
// values, the interrupt bits, and what the board needs once after start-up.
struct Lr1110Traits {
  using Modem = Lr1110Modem;
  static constexpr uint8_t  kLora   = RADIOLIB_LR11X0_PACKET_TYPE_LORA;
  static constexpr uint8_t  kGfsk   = RADIOLIB_LR11X0_PACKET_TYPE_GFSK;
  static constexpr uint32_t kRxDone = RADIOLIB_LR11X0_IRQ_RX_DONE;
  static constexpr uint32_t kIrqAll = RADIOLIB_LR11X0_IRQ_ALL;

  // The antenna switch is driven by four of the chip's own pins and has to be
  // told what to do in every mode. Left unconfigured the pins float, the switch
  // connects nothing in particular, and the radio transmits and receives
  // through whatever leaks across it: enough for a bench test next to a ground
  // station, and a fraction of the range everywhere else.
  static void beforeBegin(Modem &) {}

  // Each reception starts at the beginning of this chip's buffer.
  static void beforeReceive(Modem &) {}

  static int16_t afterFsk(Modem &, const FskSettings &) { return RADIOLIB_ERR_NONE; }

  static int16_t modulation(Modem &chip, const FskSettings &f) {
    int16_t s = chip.setBitRate(f.bitrateKbps);
    if (s == RADIOLIB_ERR_NONE) s = chip.setFrequencyDeviation(f.deviationKhz);
    if (s == RADIOLIB_ERR_NONE) s = chip.setRxBandwidth(f.rxBandwidthKhz);
    return s;
  }

  static int16_t boardSetup(Modem &chip) {
    static const uint32_t pins[Module::RFSWITCH_MAX_PINS] = {
        RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
        RADIOLIB_LR11X0_DIO7, RADIOLIB_LR11X0_DIO8, RADIOLIB_NC};
    static const Module::RfSwitchMode_t table[] = {
        // mode               DIO5  DIO6  DIO7  DIO8
        {LR11x0::MODE_STBY,  {LOW,  LOW,  LOW,  LOW}},
        {LR11x0::MODE_RX,    {HIGH, LOW,  LOW,  HIGH}},
        {LR11x0::MODE_TX,    {HIGH, HIGH, LOW,  HIGH}},   // low power amplifier
        {LR11x0::MODE_TX_HP, {LOW,  HIGH, LOW,  HIGH}},   // high power amplifier
        {LR11x0::MODE_TX_HF, {LOW,  LOW,  LOW,  LOW}},
        {LR11x0::MODE_GNSS,  {LOW,  LOW,  HIGH, LOW}},
        {LR11x0::MODE_WIFI,  {LOW,  LOW,  LOW,  LOW}},
        END_OF_MODE_TABLE,
    };
    chip.setRfSwitchTable(pins, table);
    // The board carries the inductor for the switching regulator. The library
    // selects the linear one, which roughly doubles the receive current.
    return chip.setRegulatorDCDC();
  }
};

struct Lr2021Traits {
  using Modem = Lr2021Modem;
  static constexpr uint8_t  kLora   = RADIOLIB_LR2021_PACKET_TYPE_LORA;
  static constexpr uint8_t  kGfsk   = RADIOLIB_LR2021_PACKET_TYPE_GFSK;
  static constexpr uint32_t kRxDone = RADIOLIB_LR2021_IRQ_RX_DONE;
  static constexpr uint32_t kIrqAll = RADIOLIB_LR2021_IRQ_ALL;

  // The X1 wires the chip's interrupt to DIO8, where the library assumes DIO5.
  static void beforeBegin(Modem &chip) { chip.irqDioNum = 8; }

  // Our FSK frames carry 8 bits of preamble, and the rest of it is part of the
  // sync word. With the library's preamble detector of 8 bits the LR2021 saw
  // the preamble of every FLARM frame and the sync word of none: an X1
  // received no FLARM or ADS-L at all, while its own frames were received
  // fine and the LR1110 of the T1000-E, with the same settings, received
  // everything. With the detector off it looks for the sync word straight
  // away. Sending is not affected: the preamble sent stays as it is.
  static int16_t afterFsk(Modem &chip, const FskSettings &f) {
    return chip.fskFixedNoPreambleDetect(f.preambleBits, f.airBytes);
  }

  // Bit rate, deviation and bandwidth go to this chip in one command, and the
  // library sends that command from each of the three setters, with whatever
  // it remembers for the other two. Started in LoRa, as here, it remembers
  // nothing: the first setter sends a deviation and a bandwidth of zero, the
  // chip answers "parameter error", and that was the end of every FLARM and
  // ADS-L frame on an X1 (error -706, reported from a device). So the first
  // two only serve to fill in what the library remembers, and the third is
  // the one that has to succeed.
  static int16_t modulation(Modem &chip, const FskSettings &f) {
    (void)chip.setRxBandwidth(f.rxBandwidthKhz);
    (void)chip.setFrequencyDeviation(f.deviationKhz);
    return chip.setBitRate(f.bitrateKbps);
  }

  // The X1 has no external antenna switch to drive. Whether it carries the
  // inductor for the switching regulator is not known, so the chip stays on
  // its linear one, as the maker's own firmware leaves it.
  static int16_t boardSetup(Modem &) { return RADIOLIB_ERR_NONE; }

  // This chip receives into a FIFO, and the library empties it only after a
  // frame was read. A reception that is cut short, because the beacon goes
  // on to send or changes channel, leaves its bytes there, and the next frame
  // is then read from the wrong place: the X1 lost every FLARM frame that
  // followed one it had interrupted, about one in ten while it was sending
  // itself (measured: 15 of 224, each with 54 to 102 bytes waiting where 52
  // were due).
  static void beforeReceive(Modem &chip) { (void)chip.emptyRxFifo(); }
};

template <class Traits>
class Driver : public ChipDriver {
 public:
  explicit Driver(Module *module) : chip_(module) {}

  int16_t begin(const LoraSettings &l, int8_t power, float tcxo) override {
    Traits::beforeBegin(chip_);
    int16_t s = chip_.begin(l.frequencyMhz, l.bandwidthKhz, l.spreadingFactor, l.codingRate,
                            l.syncWord, power, l.preamble, tcxo);
    if (s == RADIOLIB_ERR_NONE) s = Traits::boardSetup(chip_);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setCRC(1);
    return s;
  }

  int16_t applyLora(const LoraSettings &l, int8_t power) override {
    int16_t s = chip_.standby();
    if (s == RADIOLIB_ERR_NONE) s = chip_.usePacketType(Traits::kLora);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setBandwidth(l.bandwidthKhz);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setSpreadingFactor(l.spreadingFactor);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setCodingRate(l.codingRate);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setSyncWord(l.syncWord);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setPreambleLength(l.preamble);
    if (s == RADIOLIB_ERR_NONE) s = chip_.explicitHeader();
    if (s == RADIOLIB_ERR_NONE) s = chip_.setCRC(1);
    if (s == RADIOLIB_ERR_NONE) s = chip_.invertIQ(false);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setFrequency(l.frequencyMhz, true);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setOutputPower(power);
    return s;
  }

  int16_t applyFsk(const FskSettings &f, int8_t power) override {
    int16_t s = chip_.standby();
    if (s == RADIOLIB_ERR_NONE) s = chip_.usePacketType(Traits::kGfsk);
    if (s == RADIOLIB_ERR_NONE) s = Traits::modulation(chip_, f);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setPreambleLength(f.preambleBits);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setSyncWord(const_cast<uint8_t *>(f.syncWord), f.syncBytes);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setDataShaping(f.shaping);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setCRC(0);            // the checksum is part of the payload
    if (s == RADIOLIB_ERR_NONE) s = chip_.setWhitening(false);  // any line coding is applied in software
    if (s == RADIOLIB_ERR_NONE) s = chip_.disableAddressFiltering();

    // Fixed length framing is mandatory, and this is easy to get wrong: in
    // variable length mode the radio prepends a length byte, which shifts the
    // whole frame. The transmission is perfectly measurable on a spectrum
    // analyser, yet no receiver will accept it. Established by comparing
    // transmitted frames against recordings from a receiving ground station.
    if (s == RADIOLIB_ERR_NONE) s = chip_.fixedPacketLengthMode(f.airBytes);
    if (s == RADIOLIB_ERR_NONE) s = Traits::afterFsk(chip_, f);

    // Every channel lies well inside the band the image rejection was
    // calibrated for when the chip was started, so that step is skipped here.
    if (s == RADIOLIB_ERR_NONE) s = chip_.setFrequency(f.frequencyMhz, true);
    if (s == RADIOLIB_ERR_NONE) s = chip_.setOutputPower(power);
    return s;
  }

  int16_t standby() override { return chip_.standby(); }
  int16_t transmit(const uint8_t *data, size_t len) override {
    return chip_.transmit(const_cast<uint8_t *>(data), len);
  }
  int16_t startReceive() override {
    Traits::beforeReceive(chip_);
    return chip_.startReceive();
  }
  float instantRssi() override { return chip_.getRSSI(false, true); }

  bool frameReceived() override { return (chip_.getIrqFlags() & Traits::kRxDone) != 0; }
  size_t frameLength() override { return chip_.getPacketLength(); }
  int16_t readFrame(uint8_t *buf, size_t len) override { return chip_.readData(buf, len); }
  float frameRssi() override { return chip_.getRSSI(); }
  void clearIrq() override { chip_.clearIrqFlags(Traits::kIrqAll); }
  uint32_t irqFlags() override { return chip_.getIrqFlags(); }

  void sleep() override {
    chip_.standby();
    chip_.setTCXO(0);
    chip_.sleep(false, 0);
  }

 private:
  typename Traits::Modem chip_;
};

}  // namespace

ChipDriver *makeChipDriver(RadioChip chip, Module *module) {
  if (chip == RadioChip::LR2021) return new Driver<Lr2021Traits>(module);
  return new Driver<Lr1110Traits>(module);
}

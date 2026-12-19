#ifndef GIVENERGY_LV_MAPPING_H
#define GIVENERGY_LV_MAPPING_H

#include <stdint.h>

#include "../datalayer/datalayer.h"
#include "GIVENERGY-LV-POLLER.h"

// Turns what the poller has read from a GivEnergy LV battery into the datalayer's fields. The
// current limits come from the battery itself (HR26 and HR27), with two exceptions: both are 0 until
// every pack in the stack has been read and found on firmware 3022 (see StackCheck), and the charge
// limit is 0 during the top-up controller's pause after a top-up (TopUp::charge_paused). Nothing
// here adds a derating of its own.
namespace givenergy_lv {

// The only firmware the battery type runs with. Batteries on any other version must be updated.
constexpr uint16_t SUPPORTED_FIRMWARE = 3022;
// 45.0 V, the battery's own pack under-voltage alarm, just below its empty latch. At 48.0 V the
// inverter's cut-off acted first and chattered on and off under load; at 45.0 V the battery's own
// discharge limit ends the discharge.
constexpr uint16_t MIN_DESIGN_VOLTAGE_DV = 450;

// HR20 alarm bits.
constexpr uint16_t ALARM_OVER_CURRENT = 0x0001, ALARM_SHORT_CIRCUIT = 0x0002, ALARM_OVER_VOLTAGE = 0x0004,
                   ALARM_UNDER_VOLTAGE = 0x0008, ALARM_DISCHARGE_OVER_TEMP = 0x0010, ALARM_CHARGE_OVER_TEMP = 0x0020,
                   ALARM_DISCHARGE_UNDER_TEMP = 0x0040, ALARM_CHARGE_UNDER_TEMP = 0x0080;

// HR19 bits 6 and 7: the master's own discharge and charge switches are closed (firmware 3022).
constexpr uint16_t STATUS_DISCHARGE_SWITCH = 0x0040, STATUS_CHARGE_SWITCH = 0x0080;

// The state of charge reads no higher than this until the battery reports full (see FullRule).
// The inverter stops charging at 100 %, so without the cap a top-up could never reach full.
constexpr uint16_t SOC_CAP_UNTIL_FULL_PPTT = 9900;

// Bit 0 of block 2 byte 32, the high byte of the word there: the pack's own full latch.
constexpr uint8_t CAPACITY_LATCH_FULL = 0x01;
// A count at full counts only with the highest cell above this, as the battery's low current full
// path needs 3610 mV.
constexpr uint16_t FULL_CELL_MV = 3600;

// True for a pack present and fully read that is at the battery's own full point: its full latch
// bit is set, or its remaining capacity has reached its full capacity with its highest cell above
// FULL_CELL_MV.
bool pack_full(const PackState& pack);
// True when every present pack is fully read and at full, and there is at least one. In a stack
// the hold of a top-up then starts only once the last pack is full.
bool every_pack_full(const Poller& p);

// What the battery reports as full, and when HR20 bit 2 means a protection hold instead.
struct FullSignal {
  bool full = false;
  // HR20 bit 2 is set while the battery holds a switch open for its own protection, since no pack
  // then takes part. Raises EVENT_BATTERY_CAUTION.
  bool protection_hold = false;
};

// Tells a full battery from a protection hold. HR20 bit 2 is set both by the stack's over-voltage
// alarm and whenever no pack takes part, which a switch held open by protection causes, and in the
// first 16 s after the battery boots. So:
// - full: every pack at its full point (every_pack_full), or HR20 bit 2 with both switches
//   closed (HR19 bits 6 and 7) for FULL_HOLD_MS. In a stack, HR20 bit 2 already needs every pack.
// - a protection hold: HR20 bit 2 with either switch open, except while the master's own block 2
//   latch is set (device 1, whose switches HR19 reports): its full latch opens its own charge
//   switch with no protection at all.
// Neither counts until SETTLE_MS after the first good holding reply.
class FullRule {
 public:
  static constexpr uint32_t SETTLE_MS = 60000, FULL_HOLD_MS = 60000;

  // Call once a second with what the poller has read.
  void update(unsigned long now_ms, const Poller& p);
  const FullSignal& signal() const { return signal_; }
  bool full() const { return signal_.full; }

 private:
  bool first_good_seen_ = false;
  uint32_t first_good_ms_ = 0;
  bool settled_ = false;           // SETTLE_MS have passed since the first good holding reply
  bool held_ = false;              // HR20 bit 2 with both switches closed
  bool held_long_enough_ = false;  // ... for FULL_HOLD_MS
  uint32_t held_since_ms_ = 0;
  FullSignal signal_;
};

// True for firmware 3022, the only version supported.
bool firmware_supported(uint16_t firmware);

enum class FirmwareCheck : uint8_t {
  Unknown,      // not every pack has been read yet
  Unsupported,  // HR13 or a fully read pack is not on 3022 (see StackCheck::unsupported)
  Supported,    // every pack has been read, and HR13 and every pack are on 3022
};

// What has been read of the stack, and whether it may run.
struct StackCheck {
  // A scan of every device has finished (Poller::scan_done), at least one pack is present and
  // every present pack is fully read. Until then no pack figures are used.
  bool all_read = false;
  FirmwareCheck firmware = FirmwareCheck::Unknown;
  // The first firmware other than 3022, in the order HR13, then each fully read pack by device,
  // while firmware is Unsupported. 0 is a value like any other: it is not 3022.
  uint16_t unsupported = 0;

  // Charging and discharging are allowed only when this is true.
  bool ready() const { return all_read && firmware == FirmwareCheck::Supported; }
};

// Nothing is read and nothing is ready before the first good holding reply.
StackCheck check_stack(const Poller& p);

// Fills battery from the poller. charge_voltage_dV goes out as max_design_voltage_dV, which the
// inverter protocols send as the charge voltage; the battery itself reports none. charge_paused
// sets the charge current limit to 0 (see TopUp::charge_paused). Until check_stack(p).ready(), both
// current limits are 0 and full is not reported. Until every pack has
// been read (StackCheck::all_read), no pack figures are used: the state of charge is HR21, the
// current HR23 and the temperature HR24. After that the state of charge is the packs' remaining
// capacity over their full capacity (block 2). full comes from FullRule: it sets bms_reports_full
// and lifts the state of charge cap (SOC_CAP_UNTIL_FULL_PPTT) to 100 %, and its protection hold
// raises EVENT_BATTERY_CAUTION. EVENT_BATTERY_FIRMWARE_UNSUPPORTED is raised while the firmware is
// Unsupported and cleared once it is Supported. Returns the stack's full capacity in Wh, or 0 until
// every pack has been read; the battery class writes it to total_capacity_Wh.
uint32_t map_to_datalayer(const Poller& p, DATALAYER_BATTERY_TYPE& battery, uint16_t charge_voltage_dV,
                          bool charge_paused = false, const FullSignal& full = FullSignal());

}  // namespace givenergy_lv

#endif

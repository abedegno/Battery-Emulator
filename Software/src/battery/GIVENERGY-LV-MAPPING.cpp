#ifndef SMALL_FLASH_DEVICE  // As a new integration, left out of the small flash devices
#include "GIVENERGY-LV-MAPPING.h"

#include "../devboard/utils/events.h"

namespace givenergy_lv {

namespace {

constexpr int CELLS_PER_PACK = 16;

// HR20 bits that raise EVENT_BATTERY_CAUTION: the battery's own protection has acted.
constexpr uint16_t CAUTION_ALARMS =
    ALARM_OVER_CURRENT | ALARM_SHORT_CIRCUIT | ALARM_DISCHARGE_OVER_TEMP | ALARM_CHARGE_OVER_TEMP;
// HR20 bits that raise EVENT_BATTERY_COLD.
constexpr uint16_t COLD_ALARMS = ALARM_DISCHARGE_UNDER_TEMP | ALARM_CHARGE_UNDER_TEMP;

// The battery number the per-battery events need: 2 or 3 for those datalayer slots, otherwise 1.
uint8_t battery_number(const DATALAYER_BATTERY_TYPE& battery) {
  if (&battery == &datalayer.battery2) {
    return 2;
  }
  if (&battery == &datalayer.battery3) {
    return 3;
  }
  return 1;
}

// Raises the event while any of the bits is set, or while also is true, and clears it once they
// have all cleared. The event's data is the alarm bits.
void follow_alarms(EVENTS_ENUM_TYPE event, uint16_t alarms, uint16_t bits, uint8_t number, bool also = false) {
  if ((alarms & bits) != 0 || also) {
    set_event(event, static_cast<int16_t>(alarms & bits), number);
  } else {
    clear_event(event, number);
  }
}

void update_min_max(int16_t value, int16_t& lowest, int16_t& highest) {
  if (value < lowest) {
    lowest = value;
  }
  if (value > highest) {
    highest = value;
  }
}

}  // namespace

bool pack_full(const PackState& p) {
  if (!p.present || !p.complete() || p.snap.full_capacity_cAh == 0) {
    return false;
  }
  // Firmware 3022 reaches full in two ways. When a cell passes 3.65 V it sets bit 0 of block 2
  // byte 32, the pack's own full latch, and clears it once its count is down to 98 % with the high
  // cell at 3.35 V or less. When a cell stays above 3.61 V at low current it sets the count to full
  // without the bit. A count at full with the cells lower is the count at its limit, or the pack
  // relearning its capacity, when the full capacity follows the count up; neither is the pack full.
  const bool latch_bit = (p.snap.block2_word32 >> 8 & CAPACITY_LATCH_FULL) != 0;
  const bool count_full = p.snap.remaining_cAh >= p.snap.full_capacity_cAh && p.snap.cell_max_mV > FULL_CELL_MV;
  return latch_bit || count_full;
}

bool every_pack_full(const Poller& p) {
  uint8_t present = 0, full = 0;
  for (uint8_t device = 1; device <= LAST_DEVICE; device++) {
    const PackState& pack = p.pack(device);
    if (pack.present) {
      present++;
      full += pack_full(pack) ? 1 : 0;  // false until the pack is fully read
    }
  }
  return present > 0 && full == present;
}

void FullRule::update(unsigned long now_ms, const Poller& p) {
  // Differences are taken in 32 bits, as millis() is on the board, so they survive its wrap.
  const uint32_t now = static_cast<uint32_t>(now_ms);
  if (p.holding_good_ms() == 0) {
    signal_ = FullSignal();
    return;
  }
  if (!first_good_seen_) {
    first_good_seen_ = true;
    first_good_ms_ = static_cast<uint32_t>(p.holding_good_ms());
  }
  const Snapshot& hr = p.holding();
  const bool bit2 = (hr.alarms & ALARM_OVER_VOLTAGE) != 0;
  const uint16_t switches = STATUS_DISCHARGE_SWITCH | STATUS_CHARGE_SWITCH;
  const bool closed = (hr.status & switches) == switches;
  // Each minute is kept as a flag once it has passed, so a 32-bit difference that wraps after 49.7
  // days cannot start it again.
  if (bit2 && closed) {
    if (!held_) {
      held_ = true;
      held_long_enough_ = false;
      held_since_ms_ = now;
    } else if (!held_long_enough_ && now - held_since_ms_ >= FULL_HOLD_MS) {
      held_long_enough_ = true;
    }
  } else {
    held_ = false;
    held_long_enough_ = false;
  }
  if (!settled_ && now - first_good_ms_ >= SETTLE_MS) {
    settled_ = true;
  }
  if (!settled_) {
    signal_ = FullSignal();
    return;
  }
  signal_.full = every_pack_full(p) || held_long_enough_;
  signal_.protection_hold = bit2 && !closed && !pack_full(p.pack(PACK_DEVICE));
}

bool firmware_supported(uint16_t firmware) {
  return firmware == SUPPORTED_FIRMWARE;
}

StackCheck check_stack(const Poller& p) {
  StackCheck check;
  if (p.holding_good_ms() == 0) {
    return check;
  }
  bool unread = false;
  uint8_t present = 0;
  for (uint8_t device = 1; device <= LAST_DEVICE; device++) {
    const PackState& pack = p.pack(device);
    if (!pack.present) {
      continue;
    }
    present++;
    if (!pack.complete()) {
      unread = true;
    } else if (check.firmware != FirmwareCheck::Unsupported && !firmware_supported(pack.snap.firmware)) {
      check.firmware = FirmwareCheck::Unsupported;
      check.unsupported = pack.snap.firmware;
    }
  }
  // HR13 comes first, so it is the one reported when both are wrong.
  const uint16_t hr13 = p.holding().firmware;
  if (!firmware_supported(hr13)) {
    check.firmware = FirmwareCheck::Unsupported;
    check.unsupported = hr13;
  }
  check.all_read = p.scan_done() && present > 0 && !unread;
  if (check.all_read && check.firmware == FirmwareCheck::Unknown) {
    check.firmware = FirmwareCheck::Supported;
  }
  return check;
}

uint32_t map_to_datalayer(const Poller& p, DATALAYER_BATTERY_TYPE& battery, uint16_t charge_voltage_dV,
                          bool charge_paused, const FullSignal& full) {
  battery.info.chemistry = battery_chemistry_enum::LFP;
  if (p.holding_good_ms() == 0) {
    return 0;  // nothing read yet, so the datalayer keeps its defaults
  }

  // The holding registers belong to the stack: device 1 answers for every pack behind it.
  const Snapshot& hr = p.holding();
  battery.status.voltage_dV = hr.voltage_cV / 10;

  // Both directions stay blocked until every pack has been read and found on 3022.
  const StackCheck stack = check_stack(p);
  const bool ready = stack.ready();
  battery.status.max_charge_current_dA = ready && !charge_paused ? hr.charge_limit_cA / 10 : 0;
  battery.status.max_discharge_current_dA = ready ? hr.discharge_limit_cA / 10 : 0;
  // The safety layer zeroes the current limits whenever the power limits are 0, so set both.
  battery.status.max_charge_power_W =
      current_dA_to_power_W(battery.status.max_charge_current_dA, battery.status.voltage_dV);
  battery.status.max_discharge_power_W =
      current_dA_to_power_W(battery.status.max_discharge_current_dA, battery.status.voltage_dV);

  // The battery reports no charge voltage, so the caller supplies it.
  battery.info.max_design_voltage_dV = charge_voltage_dV;
  battery.info.min_design_voltage_dV = MIN_DESIGN_VOLTAGE_DV;

  // A stack not yet fully read is never full.
  const bool reports_full = ready && full.full;
  battery.status.bms_reports_full = reports_full;
  battery.status.bms_reports_empty = (hr.alarms & ALARM_UNDER_VOLTAGE) != 0;
  const uint8_t number = battery_number(battery);
  // A protection hold shows as HR20 bit 2 only, so that bit goes into the event's data with it.
  follow_alarms(EVENT_BATTERY_CAUTION, hr.alarms,
                full.protection_hold ? CAUTION_ALARMS | ALARM_OVER_VOLTAGE : CAUTION_ALARMS, number,
                full.protection_hold);
  follow_alarms(EVENT_BATTERY_COLD, hr.alarms, COLD_ALARMS, number);

  // Raised once, not on every pass, with the first firmware that is not 3022, and cleared once every
  // pack has been read on 3022, for example after the battery has been updated. While packs are
  // still being read it keeps its state.
  if (stack.firmware == FirmwareCheck::Supported) {
    clear_event(EVENT_BATTERY_FIRMWARE_UNSUPPORTED, number);
  } else if (stack.firmware == FirmwareCheck::Unsupported) {
    const EVENTS_STATE_TYPE state =
        get_event_pointer(static_cast<EVENTS_ENUM_TYPE>(EVENT_BATTERY_FIRMWARE_UNSUPPORTED + number - 1))->state;
    if (state != EVENT_STATE_ACTIVE && state != EVENT_STATE_ACTIVE_LATCHED) {
      set_event(EVENT_BATTERY_FIRMWARE_UNSUPPORTED, static_cast<int16_t>(stack.unsupported), number);
    }
  }

  if (!stack.all_read) {
    // Not every pack has been read: no pack figures are used, so a part of the stack is never
    // taken for the whole. HR21 is the state of charge, HR23 covers the first pack and HR24 is its
    // temperature. The cells, capacities, cycles and cell extremes keep their last values.
    battery.status.real_soc = static_cast<uint16_t>(hr.soc_pct) * 100 > SOC_CAP_UNTIL_FULL_PPTT
                                  ? SOC_CAP_UNTIL_FULL_PPTT
                                  : static_cast<uint16_t>(hr.soc_pct) * 100;
    battery.info.number_of_cells = 0;
    battery.status.current_dA = hr.current_cA / 10;
    battery.status.temperature_min_dC = hr.temperature_C * 10;
    battery.status.temperature_max_dC = hr.temperature_C * 10;
    return 0;
  }

  // Everything else comes from the input-register blocks of each pack, in device order.
  int32_t current_mA = 0;
  uint64_t full_cAh = 0, design_cAh = 0, remaining_cAh = 0;
  uint16_t cycles = 0, cell_max_mV = 0, cell_min_mV = 0xFFFF;
  int16_t temp_min_dC = INT16_MAX, temp_max_dC = INT16_MIN;
  int cells = 0;
  for (uint8_t device = 1; device <= LAST_DEVICE; device++) {
    const PackState& pack = p.pack(device);
    if (!pack.present) {
      continue;
    }
    const Snapshot& s = pack.snap;
    current_mA += s.current_mA;
    full_cAh += s.full_capacity_cAh;
    design_cAh += s.design_capacity_cAh;
    remaining_cAh += s.remaining_cAh;
    if (s.cycles > cycles) {
      cycles = s.cycles;
    }
    for (int i = 0; i < CELLS_PER_PACK && cells < MAX_AMOUNT_CELLS; i++) {
      battery.status.cell_voltages_mV[cells++] = s.cells_mV[i];
    }
    if (s.cell_max_mV > cell_max_mV) {
      cell_max_mV = s.cell_max_mV;
    }
    if (s.cell_min_mV < cell_min_mV) {
      cell_min_mV = s.cell_min_mV;
    }
    // Block 3's extremes cover the sensors the battery's own temperature checks use, 0 to 3 (3 is
    // on the MOSFETs). Block 1's sensor 4 is the board's ambient sensor, which the battery leaves
    // out of them, so it is not passed on.
    update_min_max(s.temp_min_dC, temp_min_dC, temp_max_dC);
    update_min_max(s.temp_max_dC, temp_min_dC, temp_max_dC);
  }

  // The state of charge is the stack's real charge: the packs' remaining capacity over their full
  // capacity, from block 2. HR21 is only the battery's display figure, stretched per model so that
  // part of the pack goes unused, and in a stack a plain mean of the packs. Should the packs report
  // no full capacity, HR21 stands in. Either way it is held below 100 % until the battery reports
  // full, so that the inverter goes on charging until it does.
  uint32_t soc_pptt = static_cast<uint32_t>(hr.soc_pct) * 100;
  if (full_cAh != 0) {
    soc_pptt = static_cast<uint32_t>((remaining_cAh > full_cAh ? full_cAh : remaining_cAh) * 10000 / full_cAh);
  }
  battery.status.real_soc = reports_full                         ? 10000
                            : soc_pptt > SOC_CAP_UNTIL_FULL_PPTT ? SOC_CAP_UNTIL_FULL_PPTT
                                                                 : static_cast<uint16_t>(soc_pptt);

  battery.info.number_of_cells = cells;

  // HR23 covers the first pack only, so the stack's current is the sum of the packs' own.
  battery.status.current_dA = static_cast<int16_t>(current_mA / 100);
  battery.status.temperature_min_dC = temp_min_dC;
  battery.status.temperature_max_dC = temp_max_dC;
  battery.status.cell_max_voltage_mV = cell_max_mV;
  battery.status.cell_min_voltage_mV = cell_min_mV;
  battery.status.cycle_count = cycles;

  battery.info.rated_capacity_cAh = static_cast<uint32_t>(design_cAh);
  // Wh = Ah x V: cAh x cV / 10000.
  battery.status.remaining_capacity_Wh = static_cast<uint32_t>(remaining_cAh * hr.voltage_cV / 10000);
  battery.status.soh_available = design_cAh != 0;
  if (design_cAh != 0) {
    const uint64_t soh = full_cAh * 10000 / design_cAh;
    battery.status.soh_pptt = static_cast<uint16_t>(soh > 10000 ? 10000 : soh);
  }
  return static_cast<uint32_t>(full_cAh * hr.voltage_cV / 10000);
}

}  // namespace givenergy_lv

#endif  // SMALL_FLASH_DEVICE

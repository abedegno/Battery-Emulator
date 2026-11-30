#include "GIVENERGY-LV-RS485.h"

#include <algorithm>
#include <cstring>

#include "../battery/BATTERIES.h"
#include "../communication/contactorcontrol/comm_contactorcontrol.h"
#include "../communication/rs485/comm_rs485.h"
#include "../datalayer/battery_aggregate.h"
#include "../datalayer/datalayer.h"
#include "../devboard/hal/hal.h"
#include "../devboard/safety/safety.h"
#include "../devboard/utils/events.h"
#include "../devboard/utils/logging.h"
#include "INVERTERS.h"

namespace {

// HR17/HR18 hash the battery's clock; any value ticking once a second will do.
constexpr uint32_t kClockSeed = 0x389D0000;

// Reported unless the user sets the serial of the battery this replaces (GIVSERIAL), so that
// GivTCP's Home Assistant entities carry over.
constexpr char kSerial[] = "EM2026G001";
constexpr uint16_t kFirmware = 3022;     // the current BMS release; 3011 or higher selects HR26/HR27 on a G3
constexpr uint16_t kLimitCap_cA = 9000;  // 90 A: the new circuit has a 100 A DC MCB
// The inverter accepts cell voltages strictly between 2200 and 3700 mV and silently drops
// anything outside that (docs/05), so clamp one step inside those bounds, not onto them.
constexpr uint16_t kCellMin_mV = 2201;
constexpr uint16_t kCellMax_mV = 3699;
constexpr int kCells = 16;

// HR20 alarm bits, as a real GivEnergy BMS (3020 and 3022) builds them. The inverter reads bit 2 as
// "full" (over-voltage) and bit 3 as "empty" (under-voltage). Bit 1 is a protection bit that has
// no name yet; the module never raises it. The G3 passes the low byte to the app as battery
// warnings.
constexpr uint16_t kAlarmDischargeOverCurrent = 0x0001;
constexpr uint16_t kAlarmFull = 0x0004;
constexpr uint16_t kAlarmEmpty = 0x0008;
constexpr uint16_t kAlarmDischargeOverTemperature = 0x0010;
constexpr uint16_t kAlarmChargeOverTemperature = 0x0020;
constexpr uint16_t kAlarmDischargeUnderTemperature = 0x0040;
constexpr uint16_t kAlarmChargeUnderTemperature = 0x0080;

// Whether a stop with no voltage cause also raises bit 2 (no charge) or bit 3 (no discharge): a
// fault, a temperature or over-current stop, or a battery side that stops for a reason it doesn't
// give. A real GivEnergy BMS doesn't: it raises bits 2 and 3 only for an over- or under-voltage,
// so a temperature stop goes out as HR26 = 0 with bit 5 or 7 alone, and the G3's DSP still lets
// about 1 A of charge through (2 A of discharge for HR27 = 0). With bit 2 raised the DSP's charge
// bound drops to a hard 0 instead, and bit 3 does the same for discharge. The module has always
// done that, so it still does; set this to false to match the real battery. The cause bits go out
// either way. The test HardStopBitsAlsoGoOutForStopsWithoutAVoltageCause flips with it, and so do
// the older tests that expect bit 2 or 3 for a fault or a zero limit. With false, a pack's own
// over- or under-voltage protection that reaches the module only as a zero limit raises no bit 2
// or 3 either: battery modules publish no voltage cause, so only the voltage causes listed in
// snapshot_from_datalayer() would raise them.
constexpr bool kVoltageBitsForEveryStop = true;

uint16_t clamp_cell(uint16_t mV) {
  return std::min(std::max(mV, kCellMin_mV), kCellMax_mV);
}

uint16_t limit_cA(uint16_t dA) {
  return static_cast<uint16_t>(std::min<uint32_t>(dA * 10u, kLimitCap_cA));
}

uint16_t saturate16(uint32_t value) {
  return static_cast<uint16_t>(std::min<uint32_t>(value, 0xFFFF));
}

// The Growatt battery module computes Wh = Ah x measured pack voltage, so converting back to Ah
// (and hence cAh) needs that same measured voltage, not a fixed nominal one: cAh = Wh / (V) *
// 100 = Wh / (voltage_dV / 10) * 100 = Wh * 1000 / voltage_dV. Falls back to 512 (51.2 V nominal,
// 16 LFP cells) when the aggregate voltage isn't known yet.
uint32_t wh_to_cAh(uint32_t wh, uint16_t voltage_dV) {
  const uint16_t dV = voltage_dV != 0 ? voltage_dV : 512;
  return static_cast<uint32_t>(static_cast<uint64_t>(wh) * 1000 / dV);
}

// The pack's cell voltages, or, if any is missing, a spread from the
// aggregate min and max so the inverter still sees plausible cells.
void fill_cells(givenergy_lv::Snapshot& s) {
  const uint16_t* cells = datalayer.battery.status.cell_voltages_mV;
  const bool complete = std::all_of(cells, cells + kCells, [](uint16_t mV) { return mV != 0; });
  uint32_t sum = 0;
  for (int i = 0; i < kCells; i++) {
    uint16_t mV = cells[i];
    if (!complete) {
      mV = i == 0 ? s.cell_max_mV : i == 1 ? s.cell_min_mV : (s.cell_max_mV + s.cell_min_mV) / 2;
    }
    s.cells_mV[i] = clamp_cell(mV);
    sum += s.cells_mV[i];
  }
  s.cell_sum_mV = saturate16(sum);
}

bool event_raised(EVENTS_ENUM_TYPE e) {
  const EVENTS_STATE_TYPE state = get_event_pointer(e)->state;
  return state == EVENT_STATE_ACTIVE || state == EVENT_STATE_ACTIVE_LATCHED;
}

// Pack 1, and packs 2 and 3 while they are on the DC link; nullptr for a pack that isn't.
struct JoinedPacks {
  const DATALAYER_BATTERY_TYPE* pack[3];
};

JoinedPacks joined_packs() {
  return {{&datalayer.battery,
           (battery2 && datalayer.system.status.battery2_allowed_contactor_closing) ? &datalayer.battery2 : nullptr,
           (battery3 && datalayer.system.status.battery3_allowed_contactor_closing) ? &datalayer.battery3 : nullptr}};
}

// A per-battery event raised for any joined pack. e is the pack 1 variant; packs 2 and 3 follow it.
static_assert(EVENT_BATTERY3_OVERVOLTAGE == EVENT_BATTERY_OVERVOLTAGE + 2 &&
                  EVENT_BATTERY3_UNDERVOLTAGE == EVENT_BATTERY_UNDERVOLTAGE + 2 &&
                  EVENT_CELL_OVER_VOLTAGE_BAT3 == EVENT_CELL_OVER_VOLTAGE + 2 &&
                  EVENT_CELL_UNDER_VOLTAGE_BAT3 == EVENT_CELL_UNDER_VOLTAGE + 2,
              "Per-battery event variants must stay contiguous");
bool event_raised_on_a_joined_pack(EVENTS_ENUM_TYPE e) {
  const JoinedPacks joined = joined_packs();
  for (int i = 0; i < 3; i++) {
    if (joined.pack[i] && event_raised(static_cast<EVENTS_ENUM_TYPE>(e + i))) {
      return true;
    }
  }
  return false;
}

// True when a zero charge limit comes only from Battery-Emulator's "battery full" rule (safety.cpp
// zeroes the charge limit at 100% SoC): HR21 reads 100, every joined pack's own BMS still allows
// charging, and the safety layer sees no pack or cell over-voltage on any of them. HR20 bit 2 isn't needed then. The G3 DSP
// stops charging 30 s after HR21 reads 100 (or HR26 reads 0) on its own (bms-analysis docs/05), and
// holding bit 2 for as long as the pack sits at 100% makes the inverter report a BMS over-voltage
// that isn't there. A real GivEnergy BMS (3020, 3022 and 4009 to 4011) sets bit 2 only for a pack
// or cell over-voltage alarm or protection, never from the SoC.
//
// bms_max_charge_power_W is the battery module's own limit, recorded before the safety layer
// rewrites the limits. With the Growatt LV reader it is 0 whenever the pack clears its charge
// enable, sends a zero charge limit (a Seplos BMS does once it latches full) or stops sending
// limits. bms_reports_full is set by few battery modules, and never by the Growatt LV reader; it
// is checked so that a module which does set it keeps bit 2.
bool only_full_soc_stops_charge(uint16_t soc_pct) {
  if (soc_pct != 100 || event_raised_on_a_joined_pack(EVENT_BATTERY_OVERVOLTAGE) ||
      event_raised_on_a_joined_pack(EVENT_CELL_OVER_VOLTAGE)) {
    return false;
  }
  for (const DATALAYER_BATTERY_TYPE* pack : joined_packs().pack) {
    if (pack && (pack->status.bms_max_charge_power_W == 0 || pack->status.bms_reports_full)) {
      return false;
    }
  }
  return true;
}

// HR20's cause bits from the protections the battery modules report (bms_protection in
// datalayer.h): pack 1's, and those of packs 2 and 3 while they are on the DC link, since any pack
// that stops a direction stops the installation. A module that doesn't decode causes leaves them
// clear, and then these bits stay clear too: they are never guessed from temperatures or current.
uint16_t cause_alarms() {
  uint16_t alarms = 0;
  for (const DATALAYER_BATTERY_TYPE* pack : joined_packs().pack) {
    if (!pack) {
      continue;
    }
    const DATALAYER_BMS_PROTECTION_TYPE& p = pack->status.bms_protection;
    alarms |= (p.discharge_over_current ? kAlarmDischargeOverCurrent : 0) |
              (p.discharge_over_temperature ? kAlarmDischargeOverTemperature : 0) |
              (p.charge_over_temperature ? kAlarmChargeOverTemperature : 0) |
              (p.discharge_under_temperature ? kAlarmDischargeUnderTemperature : 0) |
              (p.charge_under_temperature ? kAlarmChargeUnderTemperature : 0);
  }
  return alarms;
}

}  // namespace

GivEnergyLvRs485Inverter::GivEnergyLvRs485Inverter(HardwareSerial& port)
    : port_(port), snapshot_(snapshot_from_datalayer()), pack_voltage_seen_(datalayer.battery.status.voltage_dV != 0) {}

bool GivEnergyLvRs485Inverter::setup() {
  if (!rs485_begin(Name, port_, baud_rate(), SERIAL_8N1)) {
    logging.println("Failed to initialize RS485 pins!");
    return false;
  }
  return true;
}

void GivEnergyLvRs485Inverter::update_values() {
  // datalayer.battery.status.voltage_dV is 0 until the battery module has decoded a real pack
  // voltage; datalayer.aggregate keeps a 370 V placeholder meanwhile (see datalayer.h). I wait for
  // a second look in a row that finds one, so the battery's other frames have arrived too (see
  // ready_). Once the battery has reported, stay ready even if a later reading is 0 - the FAULT
  // path already zeroes the limits, so there's nothing unsafe left to hide.
  const bool pack_voltage_now = datalayer.battery.status.voltage_dV != 0;
  if (pack_voltage_now && pack_voltage_seen_) {
    ready_ = true;
  }
  pack_voltage_seen_ = pack_voltage_now;

  snapshot_ = snapshot_from_datalayer();
  apply_direction_latch(snapshot_);

  if (restart_pending_ && millis64() - restart_since_ms_ >= kRestartDelayMs) {
    restart_pending_ = false;
    restart_emulator();
  }

  if (incoming_message_counter_ > 0) {
    incoming_message_counter_--;
  }
  if (incoming_message_counter_ == 0) {
    set_event(EVENT_MODBUS_INVERTER_MISSING, 0);
  } else {
    clear_event(EVENT_MODBUS_INVERTER_MISSING);
  }
}

void GivEnergyLvRs485Inverter::receive() {
  const uint32_t now = millis();
  if (reply_len_ > 0) {
    if (now - request_ms_ < kTurnaroundMs) {
      return;
    }
    send_reply();
  }

  while (port_.available() > 0) {
    const int byte = port_.read();
    if (byte < 0) {
      break;
    }
    rx_[rx_len_++] = static_cast<uint8_t>(byte);
    if (rx_len_ < givenergy_lv::kRequestLen) {
      continue;
    }
    if (givenergy_lv::is_request(rx_)) {
      rx_len_ = 0;
      handle_request(now);
      return;  // the reply goes out on a later call, after the turnaround
    }
    // Not a request (noise, or the tail of a frame): slide the window on a byte.
    std::memmove(rx_, rx_ + 1, givenergy_lv::kRequestLen - 1);
    rx_len_ = givenergy_lv::kRequestLen - 1;
  }
}

void GivEnergyLvRs485Inverter::handle_request(uint32_t now_ms) {
  // A valid request means the inverter is alive on the bus even if we're not ready to answer it
  // yet: don't let a slow battery module get the inverter reported missing.
  incoming_message_counter_ = RS485_HEALTHY;
  if (!inverter_detected_) {
    inverter_detected_ = true;
    set_event(EVENT_MODBUS_INVERTER_DETECTED, 1);
  }
  if (rx_[1] == 6) {
    const uint16_t reg = static_cast<uint16_t>(rx_[2] << 8 | rx_[3]);
    const uint16_t value = static_cast<uint16_t>(rx_[4] << 8 | rx_[5]);
    logging.printf("GivEnergy: inverter wrote %u to register %u of device %u\n", static_cast<unsigned>(value),
                   static_cast<unsigned>(reg), static_cast<unsigned>(rx_[0]));
    // Acted on even before the module is ready: a restart then is harmless.
    if (rx_[0] <= kRestartMaxDevice && reg == kRestartRegister) {
      handle_restart_write(rx_[0], value);
    }
  }
  if (!ready_) {
    return;  // no real snapshot yet: stay silent rather than answer with placeholder values
  }
  snapshot_.clock_hash = kClockSeed + now_ms / 1000;
  reply_len_ = givenergy_lv::build_reply(rx_, snapshot_, reply_);
  request_ms_ = now_ms;
}

void GivEnergyLvRs485Inverter::send_reply() {
  // No flush(): a 61-byte reply takes ~64 ms at 9600 baud, and blocking core_loop for that
  // long on every poll starves the CAN receive and trips EVENT_TASK_OVERRUN.
  port_.write(reply_, reply_len_);
  reply_len_ = 0;
}

// A GivEnergy inverter writes HR4 = 1 when its own HR201 has been set from outside (the app, the
// cloud or its RS485 port). It sends about ten such writes over 2.4 s in place of its polls, then
// polls again. A real GivEnergy BMS (3020 and 3022) saves its state and, about 20 s later, does an
// ordinary reset: it keeps answering polls with its usual values until then, boots normally, and
// cancels the reset if HR4 = 0 arrives first. So the module restarts the emulator after the same
// delay if the user accepts restarts from the inverter, and otherwise only reports the request.
// Nothing in the replies changes before the restart itself, which pauses charge and discharge for
// its last few seconds like any other restart of the emulator.
void GivEnergyLvRs485Inverter::handle_restart_write(uint8_t device, uint16_t value) {
  if (value == 0) {
    if (restart_pending_) {
      logging.println("GivEnergy: inverter cancelled its restart request (HR4 = 0)");
      restart_pending_ = false;
      clear_event(EVENT_INVERTER_REBOOT_ACCEPTED);
    }
    return;
  }
  if (value != 1 || restart_pending_ || restarts_requested_ > 0) {
    return;  // the rest of a burst, or a restart already under way
  }
  const uint64_t now_ms = millis64();
  if (!user_selected_accept_inverter_reboot) {
    if (!declined_ || now_ms - last_declined_ms_ >= kRestartBurstGapMs) {
      // Raised as an event rather than only logged, as in BYD-MODBUS: the inverter believes it
      // asked for something that never happened.
      set_event(EVENT_INVERTER_REBOOT_DECLINED, device);
    }
    declined_ = true;
    last_declined_ms_ = now_ms;
    return;
  }
  logging.printf("GivEnergy: inverter asked the battery to restart (HR4 = 1); restarting in %u s\n",
                 static_cast<unsigned>(kRestartDelayMs / 1000));
  set_event(EVENT_INVERTER_REBOOT_ACCEPTED, device);
  restart_pending_ = true;
  restart_since_ms_ = now_ms;
}

void GivEnergyLvRs485Inverter::restart_emulator() {
  restarts_requested_++;
  LOG_SET_NEXT_SEVERITY(5);  // notice
  logging.println("The emulator is restarting as requested by the inverter");
#ifndef UNIT_TEST
  // Not in the host tests, which check that the restart was asked for without restarting.
  hold_pins_across_reset();
  graceful_restart();  // Pauses charge/discharge and opens contactors before the restart
#endif
}

// HR19's direction bits. In 43 days of one-second captures from a real GivEnergy battery
// (3,574,094 rows) they were never 0 or 1: only 2 (charging) or 3 (discharging), following the
// sign of the current with no deadband, and a reading of exactly 0.00 A still carried 2 or 3. So a
// non-zero current sets the direction, and a zero current keeps the last non-zero one. Holding it
// at zero, and starting at 3 before any non-zero current since start (the real battery's usual
// resting value, as a resting pack shows a small discharge), are my choice: the captures show
// zero readings with either value but not what decides between them. The G3's DSP only tests
// whether both bits are clear, so this is for fidelity, with no known effect on the inverter.
void GivEnergyLvRs485Inverter::apply_direction_latch(givenergy_lv::Snapshot& s) {
  if (s.current_cA > 0) {
    direction_ = kDirectionCharging;
  } else if (s.current_cA < 0) {
    direction_ = kDirectionDischarging;
  }
  s.status = static_cast<uint16_t>((s.status & ~kDirectionMask) | direction_);
}

givenergy_lv::Snapshot GivEnergyLvRs485Inverter::snapshot_from_datalayer() {
  const DATALAYER_AGGREGATE_TYPE& agg = datalayer.aggregate;
  givenergy_lv::Snapshot s{};
  // The settings page only saves a valid serial; checked again so nothing longer reaches s.serial.
  const char* serial = user_selected_givenergy_lv_serial.c_str();
  std::strcpy(s.serial, givenergy_lv::valid_serial(serial) ? serial : kSerial);
  s.firmware = kFirmware;

  const uint32_t scaled_cAh = wh_to_cAh(agg.reported_total_capacity_Wh, agg.voltage_dV);
  s.capacity_Ah = saturate16(scaled_cAh / 100);
  s.status = 0x00CC;  // bits 2, 3, 6 and 7, always set on a real battery in normal running
  // Bits 0 and 1 are the direction: 2 charging, 3 discharging, following the sign of the current
  // with no deadband. A snapshot has no memory, so exactly zero gives the start value 3 here;
  // apply_direction_latch() then keeps the last non-zero direction instead (see there).
  s.status |= agg.current_dA > 0 ? kDirectionCharging : kDirectionDischarging;
  s.soc_pct = agg.reported_soc / 100;
  s.voltage_cV = agg.voltage_dV * 10;
  s.current_cA = static_cast<int16_t>(std::min(std::max(agg.current_dA * 10, -32000), 32000));
  s.temperature_C = agg.temperature_max_dC / 10;
  // HR25 only matters to a G3 below firmware 3011 (which uses it instead of HR26/HR27); the real
  // battery still holds it at 90 A while it cuts HR26/HR27, so only fault zeroes it too.
  if (datalayer.system.status.system_status != FAULT) {
    s.limit_cA = kLimitCap_cA;
    s.charge_limit_cA = limit_cA(agg.max_charge_current_dA);
    s.discharge_limit_cA = limit_cA(agg.max_discharge_current_dA);
  }

  const int16_t t_max = agg.temperature_max_dC;
  const int16_t t_min = agg.temperature_min_dC;
  const int16_t sensors[5] = {t_max, t_min, t_min, t_max, static_cast<int16_t>((t_max + t_min) / 2)};
  std::copy(sensors, sensors + 5, s.sensor_temps_dC);

  const uint8_t cells = datalayer.battery.info.number_of_cells;
  s.cell_count = (cells >= 1 && cells <= kCells) ? cells : kCells;
  s.pack_voltage_mV = saturate16(agg.voltage_dV * 100u);
  s.current_mA = agg.current_dA * 100;
  // HR11 above always carries the Wh-derived figure. When one pack reports its rated capacity,
  // the design capacity is that rating, and the calibrated capacity is the rating times SOH (100%
  // with no reading) times the SOC window's span, which is 1 while SOC scaling is off. The span is
  // the one battery_aggregate.cpp scales the energy by, so the two agree, and there is no Wh round
  // trip to wobble with the voltage. The remaining capacity is the calibrated capacity times the
  // reported SOC, so the three figures agree. Worked in 0.01 Ah in 64 bits and truncated. Other
  // batteries and multi-pack installations send the Wh-derived figures.
  const uint32_t rated_cAh = datalayer.battery.info.rated_capacity_cAh;
  if (rated_cAh != 0 && datalayer.system.info.configured_batteries < 2) {
    s.design_capacity_cAh = rated_cAh;
    const uint64_t soh_pptt = datalayer.battery.status.soh_available ? datalayer.battery.status.soh_pptt : 10000u;
    const int32_t bottom = datalayer.battery_settings.min_percentage;
    const int32_t top = soc_window_top();
    // Like scale_into_soc_window(), a window with no width scales nothing
    const uint64_t span =
        (datalayer.battery_settings.soc_scaling_active && top > bottom) ? (uint32_t)(top - bottom) : 10000u;
    s.full_capacity_cAh = (uint32_t)(rated_cAh * soh_pptt * span / 100000000u);
    s.remaining_cAh = (uint32_t)((uint64_t)s.full_capacity_cAh * agg.reported_soc / 10000u);
  } else {
    s.design_capacity_cAh = scaled_cAh;
    s.full_capacity_cAh = scaled_cAh;
    s.remaining_cAh = wh_to_cAh(agg.reported_remaining_capacity_Wh, agg.voltage_dV);
  }
  s.cycles = datalayer.battery.status.cycle_count;
  s.block2_soc_pct = s.soc_pct;
  s.block2_word28 = 0x0E10;

  s.cell_max_mV = clamp_cell(agg.cell_max_voltage_mV);
  s.cell_min_mV = clamp_cell(agg.cell_min_voltage_mV);
  fill_cells(s);
  s.temp_max_dC = t_max;
  s.temp_min_dC = t_min;

  // HR20 alarm bits: emulating the DSP firmware showed bit 2 (over-voltage) drops its charge
  // bound to 0 outside a calibration, and to ~180 W during one, lower than the 8 A floor a zero
  // HR26 leaves; bit 3 (under-voltage) cuts discharge to 10%. Neither faults or latches. A real
  // GivEnergy battery raised bit 2 for 271 s straight after its last top-up to 57.5 V at the top of charge.
  // Bits 2 and 3 go out for a voltage cause: the user's charge-voltage ceiling (bit 2), and the
  // safety layer's pack and cell over- and under-voltage events. With kVoltageBitsForEveryStop they
  // also go out whenever the battery side allows no charge (its BMS disabled charging or stopped
  // sending limits, the safety layer applied a limit) or no discharge, whatever the cause, and on a
  // fault. The safety layer's events come with a zero limit, so that rule already covers them
  // (except in a forced recovery charge, which sets a charge limit over the safety layer's zero); I
  // check them here too so a real cell or pack over- or under-voltage still raises its bit if the
  // rule is ever switched off, as on a real GivEnergy battery.
  const bool fault = datalayer.system.status.system_status == FAULT;
  const bool user_ceiling_reached = datalayer.battery_settings.user_set_voltage_limits_active &&
                                    agg.voltage_dV >= datalayer.battery_settings.max_user_set_charge_voltage_dV;
  const bool over_voltage = user_ceiling_reached || event_raised_on_a_joined_pack(EVENT_BATTERY_OVERVOLTAGE) ||
                            event_raised_on_a_joined_pack(EVENT_CELL_OVER_VOLTAGE);
  const bool under_voltage = event_raised_on_a_joined_pack(EVENT_BATTERY_UNDERVOLTAGE) ||
                             event_raised_on_a_joined_pack(EVENT_CELL_UNDER_VOLTAGE);
  const bool battery_stops_charge = agg.max_charge_current_dA == 0 && !only_full_soc_stops_charge(s.soc_pct);
  const bool battery_stops_discharge = agg.max_discharge_current_dA == 0;
  if (over_voltage || (kVoltageBitsForEveryStop && (fault || battery_stops_charge))) {
    s.alarms |= kAlarmFull;
  }
  if (under_voltage || (kVoltageBitsForEveryStop && (fault || battery_stops_discharge))) {
    s.alarms |= kAlarmEmpty;
  }
  // The causes the battery side reports, whatever bits 2 and 3 do.
  s.alarms |= cause_alarms();
  return s;
}

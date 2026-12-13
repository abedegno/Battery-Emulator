#include <gtest/gtest.h>

#include <cstring>
#include <deque>
#include <functional>
#include <vector>

#include "../Software/src/battery/GIVENERGY-LV-MAPPING.h"
#include "../Software/src/datalayer/datalayer.h"
#include "../Software/src/devboard/utils/events.h"

// Tests for the mapping from a polled GivEnergy LV battery to the datalayer. The poller is filled
// the way it is on the real link: a fake battery built from build_reply answers its requests.

namespace {

using givenergy_lv::Poller;
using givenergy_lv::Snapshot;

void fix_crc(std::vector<uint8_t>& frame) {
  const uint16_t crc = givenergy_lv::crc16(frame.data(), frame.size() - 2);
  frame[frame.size() - 2] = crc & 0xFF;
  frame[frame.size() - 1] = crc >> 8;
}

// The holding registers of a stack: 3022 firmware, 56.17 V, 97 %, limits of 3.2 A and 80 A.
Snapshot holding_snapshot() {
  Snapshot s{};
  std::strcpy(s.serial, "pack000001");
  s.firmware = 3022;
  s.capacity_Ah = 160;
  s.status = 0x00CF;
  s.soc_pct = 97;
  s.voltage_cV = 5617;
  s.current_cA = -11;
  s.temperature_C = 26;
  s.limit_cA = 9000;
  s.charge_limit_cA = 320;
  s.discharge_limit_cA = 8000;
  return s;
}

// One pack's blocks 1 to 3. Every cell reads first_cell_mV + its index.
Snapshot pack_snapshot(int32_t current_mA, uint16_t first_cell_mV) {
  Snapshot s = holding_snapshot();
  const int16_t sensors[5] = {260, 253, 253, 260, 259};
  std::memcpy(s.sensor_temps_dC, sensors, sizeof(sensors));
  s.cell_count = 16;
  s.cycles = 740;
  s.pack_voltage_mV = 56224;
  s.cell_sum_mV = 56155;
  s.current_mA = current_mA;
  s.full_capacity_cAh = 14766;
  s.design_capacity_cAh = 16000;
  s.remaining_cAh = 14256;
  s.block2_soc_pct = 97;
  s.block2_word28 = 0x0610;
  for (int i = 0; i < 16; i++) {
    s.cells_mV[i] = first_cell_mV + i;
  }
  s.temp_max_dC = 260;
  s.temp_min_dC = 253;
  s.cell_max_mV = first_cell_mV + 15;
  s.cell_min_mV = first_cell_mV;
  return s;
}

// Runs a poller against a fake stack for ms milliseconds. Device 1 answers FC3 with holding and
// devices 1 to packs.size() answer FC4 with their pack; the other slots answer as empty. Stops
// early once stop returns true.
void run(Poller& p, const Snapshot& holding, const std::vector<Snapshot>& packs, unsigned long ms = 10000,
         const std::function<bool()>& stop = nullptr) {
  std::deque<std::pair<unsigned long, std::vector<uint8_t>>> line;
  for (unsigned long now = 1000; now < 1000 + ms; now++) {
    while (!line.empty() && line.front().first <= now) {
      p.on_bytes(line.front().second.data(), line.front().second.size(), now);
      line.pop_front();
    }
    if (stop && stop()) {
      return;
    }
    uint8_t out[givenergy_lv::REQUEST_LEN];
    if (p.next_request(now, out) == 0) {
      continue;
    }
    const uint8_t device = out[0];
    const bool holding_read = out[1] == 3;
    const bool is_pack = device >= 1 && device <= packs.size();
    std::vector<uint8_t> req(out, out + givenergy_lv::REQUEST_LEN);
    req[0] = holding_read || is_pack ? 1 : 2;
    fix_crc(req);
    const Snapshot& snap = holding_read || !is_pack ? holding : packs[device - 1];
    uint8_t reply[givenergy_lv::MAX_REPLY_LEN];
    const size_t len = givenergy_lv::build_reply(req.data(), snap, reply);
    if (len == 0) {
      continue;
    }
    std::vector<uint8_t> frame(reply, reply + len);
    frame[0] = device;
    fix_crc(frame);
    line.emplace_back(now + 60, frame);
  }
}

struct Mapped {
  Poller poller;
  DATALAYER_BATTERY_TYPE battery;

  Mapped(const Snapshot& holding, const std::vector<Snapshot>& packs, uint16_t charge_voltage_dV = 560) {
    run(poller, holding, packs);
    givenergy_lv::map_to_datalayer(poller, battery, charge_voltage_dV);
  }
};

}  // namespace

TEST(GivEnergyLvMapping, StackCurrentIsTheSumOfPacks) {
  Snapshot holding = holding_snapshot();
  holding.current_cA = 2000;
  Mapped m(holding, {pack_snapshot(20000, 3300), pack_snapshot(18500, 3310)});
  ASSERT_EQ(m.poller.pack_count(), 2);
  EXPECT_EQ(m.battery.status.current_dA, 385);
}

TEST(GivEnergyLvMapping, DischargeCurrentIsNegative) {
  Mapped m(holding_snapshot(), {pack_snapshot(-12345, 3300)});
  EXPECT_EQ(m.battery.status.current_dA, -123);
}

TEST(GivEnergyLvMapping, VoltageAndSocFromHoldingRegisters) {
  Mapped m(holding_snapshot(), {pack_snapshot(0, 3300)});
  EXPECT_EQ(m.battery.status.voltage_dV, 561);
  EXPECT_EQ(m.battery.status.real_soc, 9700);
  EXPECT_EQ(m.battery.info.chemistry, battery_chemistry_enum::LFP);
}

TEST(GivEnergyLvMapping, LimitsFromHr26Hr27) {
  Snapshot holding = holding_snapshot();
  holding.charge_limit_cA = 8000;
  holding.discharge_limit_cA = 8000;
  holding.limit_cA = 9000;
  Mapped m(holding, {pack_snapshot(0, 3300)});
  EXPECT_EQ(m.battery.status.max_charge_current_dA, 800);
  EXPECT_EQ(m.battery.status.max_discharge_current_dA, 800);
  // Power follows the current limits, or the safety layer zeroes them.
  EXPECT_EQ(m.battery.status.max_charge_power_W, 800u * 561 / 100);
  EXPECT_EQ(m.battery.status.max_discharge_power_W, 800u * 561 / 100);
}

TEST(GivEnergyLvMapping, ChargeAndDischargeLimitsAreSeparate) {
  Mapped m(holding_snapshot(), {pack_snapshot(0, 3300)});
  EXPECT_EQ(m.battery.status.max_charge_current_dA, 32);
  EXPECT_EQ(m.battery.status.max_discharge_current_dA, 800);
}

TEST(GivEnergyLvMapping, ChargePauseZeroesOnlyTheChargeLimit) {
  Poller p;
  run(p, holding_snapshot(), {pack_snapshot(0, 3300)});
  DATALAYER_BATTERY_TYPE battery;
  givenergy_lv::map_to_datalayer(p, battery, 565, true);
  EXPECT_EQ(battery.status.max_charge_current_dA, 0);
  EXPECT_EQ(battery.status.max_charge_power_W, 0u);
  EXPECT_EQ(battery.status.max_discharge_current_dA, 800);
  EXPECT_EQ(battery.info.max_design_voltage_dV, 565);
}

TEST(GivEnergyLvMapping, SohCappedAt100) {
  Snapshot pack = pack_snapshot(0, 3300);
  pack.full_capacity_cAh = 20000;
  pack.design_capacity_cAh = 18600;
  Mapped m(holding_snapshot(), {pack});
  EXPECT_EQ(m.battery.status.soh_pptt, 10000);
}

TEST(GivEnergyLvMapping, SohAndCapacityOverAllPacks) {
  Snapshot a = pack_snapshot(0, 3300);
  a.full_capacity_cAh = 15000;
  a.design_capacity_cAh = 16000;
  a.cycles = 700;
  Snapshot b = pack_snapshot(0, 3300);
  b.full_capacity_cAh = 14000;
  b.design_capacity_cAh = 16000;
  b.cycles = 812;
  Mapped m(holding_snapshot(), {a, b});
  EXPECT_EQ(m.battery.status.soh_pptt, 9062);  // 29000 / 32000
  EXPECT_TRUE(m.battery.status.soh_available);
  EXPECT_EQ(m.battery.info.rated_capacity_cAh, 32000u);
  EXPECT_EQ(m.battery.status.cycle_count, 812);
  EXPECT_EQ(m.battery.info.total_capacity_Wh, 29000u * 5617 / 10000);
  EXPECT_EQ(m.battery.status.remaining_capacity_Wh, 2u * 14256 * 5617 / 10000);
}

TEST(GivEnergyLvMapping, ChargeVoltageIsPassedOn) {
  Mapped m(holding_snapshot(), {pack_snapshot(0, 3300)}, 568);
  EXPECT_EQ(m.battery.info.max_design_voltage_dV, 568);
  EXPECT_EQ(m.battery.info.min_design_voltage_dV, 480);
}

TEST(GivEnergyLvMapping, FullAndEmptyFlags) {
  Snapshot holding = holding_snapshot();
  holding.alarms = 0x04;
  Mapped full(holding, {pack_snapshot(0, 3300)});
  EXPECT_TRUE(full.battery.status.bms_reports_full);
  EXPECT_FALSE(full.battery.status.bms_reports_empty);

  holding.alarms = 0x08;
  Mapped empty(holding, {pack_snapshot(0, 3300)});
  EXPECT_FALSE(empty.battery.status.bms_reports_full);
  EXPECT_TRUE(empty.battery.status.bms_reports_empty);
}

TEST(GivEnergyLvMapping, UnsupportedFirmwareBlocksWithAnErrorRaisedOnce) {
  init_events();  // sets the event levels
  reset_all_events();
  Snapshot holding = holding_snapshot();
  holding.firmware = 4009;
  Mapped m(holding, {pack_snapshot(0, 3300)});
  givenergy_lv::map_to_datalayer(m.poller, m.battery, 560);
  givenergy_lv::map_to_datalayer(m.poller, m.battery, 560);
  const EVENTS_STRUCT_TYPE* e = get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED);
  EXPECT_EQ(e->occurences, 1);
  EXPECT_EQ(e->data, 4009);
  EXPECT_EQ(e->level, EVENT_LEVEL_ERROR);
  EXPECT_EQ(m.battery.status.max_charge_current_dA, 0);
  EXPECT_EQ(m.battery.status.max_discharge_current_dA, 0);
  EXPECT_EQ(m.battery.status.max_charge_power_W, 0u);
  EXPECT_EQ(m.battery.status.max_discharge_power_W, 0u);
  EXPECT_EQ(m.battery.status.real_soc, 9700);  // still read
  EXPECT_EQ(m.battery.info.number_of_cells, 16);
}

TEST(GivEnergyLvMapping, UnsupportedFirmwareEventIsPerBattery) {
  Snapshot holding = holding_snapshot();
  holding.firmware = 4009;
  Poller p;
  run(p, holding, {pack_snapshot(0, 3300)});
  givenergy_lv::map_to_datalayer(p, datalayer.battery2, 560);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY2_FIRMWARE_UNSUPPORTED)->state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED)->state, EVENT_STATE_INACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY3_FIRMWARE_UNSUPPORTED)->state, EVENT_STATE_INACTIVE);
}

TEST(GivEnergyLvMapping, UnsupportedFirmwareEventClearsOn3022) {
  Snapshot holding = holding_snapshot();
  holding.firmware = 3020;
  Snapshot pack = pack_snapshot(0, 3300);
  pack.firmware = 3020;
  Mapped old(holding, {pack});
  ASSERT_EQ(get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED)->state, EVENT_STATE_ACTIVE);
  holding.firmware = 3022;  // the battery was updated
  pack.firmware = 3022;
  Mapped updated(holding, {pack});
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED)->state, EVENT_STATE_INACTIVE);
  EXPECT_EQ(updated.battery.status.max_discharge_current_dA, 800);
}

TEST(GivEnergyLvMapping, Firmware3022RaisesNoEvent) {
  Mapped m(holding_snapshot(), {pack_snapshot(0, 3300), pack_snapshot(0, 3300)});
  EXPECT_EQ(givenergy_lv::unsupported_firmware(m.poller), 0);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED)->occurences, 0);
}

TEST(GivEnergyLvMapping, OnlyFirmware3022IsSupported) {
  EXPECT_FALSE(givenergy_lv::firmware_supported(3017));
  EXPECT_FALSE(givenergy_lv::firmware_supported(3021));
  EXPECT_TRUE(givenergy_lv::firmware_supported(3022));
  EXPECT_FALSE(givenergy_lv::firmware_supported(3023));
  EXPECT_FALSE(givenergy_lv::firmware_supported(4009));
}

TEST(GivEnergyLvMapping, AnyPackOnOtherFirmwareIsUnsupported) {
  Snapshot older = pack_snapshot(0, 3300);
  older.firmware = 3020;
  Mapped m(holding_snapshot(), {pack_snapshot(0, 3300), older});
  ASSERT_TRUE(m.poller.pack(2).complete());
  EXPECT_EQ(givenergy_lv::unsupported_firmware(m.poller), 3020);
  EXPECT_EQ(m.battery.status.max_charge_current_dA, 0);
  EXPECT_EQ(m.battery.status.max_discharge_current_dA, 0);
}

TEST(GivEnergyLvMapping, NothingIsUnsupportedBeforeTheFirstHoldingReply) {
  Poller p;
  EXPECT_EQ(givenergy_lv::unsupported_firmware(p), 0);
}

TEST(GivEnergyLvMapping, ThirtyTwoCellsForTwoPacks) {
  Mapped m(holding_snapshot(), {pack_snapshot(0, 3300), pack_snapshot(0, 3400)});
  EXPECT_EQ(m.battery.info.number_of_cells, 32);
  EXPECT_EQ(m.battery.status.cell_voltages_mV[0], 3300);
  EXPECT_EQ(m.battery.status.cell_voltages_mV[15], 3315);
  EXPECT_EQ(m.battery.status.cell_voltages_mV[16], 3400);  // cell 17 is pack 2 cell 1
  EXPECT_EQ(m.battery.status.cell_voltages_mV[31], 3415);
  EXPECT_EQ(m.battery.status.cell_min_voltage_mV, 3300);
  EXPECT_EQ(m.battery.status.cell_max_voltage_mV, 3415);
}

TEST(GivEnergyLvMapping, TemperaturesFromBlocks1And3) {
  Snapshot a = pack_snapshot(0, 3300);
  a.sensor_temps_dC[2] = 312;  // a block 1 sensor above block 3's maximum
  Snapshot b = pack_snapshot(0, 3300);
  b.temp_min_dC = 41;
  Mapped m(holding_snapshot(), {a, b});
  EXPECT_EQ(m.battery.status.temperature_max_dC, 312);
  EXPECT_EQ(m.battery.status.temperature_min_dC, 41);
}

TEST(GivEnergyLvMapping, NoPackYetUsesHoldingRegisters) {
  Poller p;
  Snapshot holding = holding_snapshot();
  holding.current_cA = 2000;
  // Only the holding reply arrives: the pack scan has not answered yet.
  run(p, holding, {}, 500);
  ASSERT_NE(p.holding_good_ms(), 0u);
  ASSERT_EQ(p.pack_count(), 0);
  DATALAYER_BATTERY_TYPE b;
  givenergy_lv::map_to_datalayer(p, b, 560);
  EXPECT_EQ(b.status.current_dA, 200);
  EXPECT_EQ(b.status.voltage_dV, 561);
  EXPECT_EQ(b.status.real_soc, 9700);
  EXPECT_EQ(b.status.max_charge_current_dA, 32);
  EXPECT_EQ(b.status.max_discharge_current_dA, 800);
  EXPECT_EQ(b.info.number_of_cells, 0);
  EXPECT_EQ(b.status.temperature_max_dC, 260);
  EXPECT_EQ(b.status.temperature_min_dC, 260);
}

TEST(GivEnergyLvMapping, NothingMappedBeforeTheFirstReply) {
  Poller p;
  DATALAYER_BATTERY_TYPE b;
  givenergy_lv::map_to_datalayer(p, b, 560);
  EXPECT_EQ(b.status.voltage_dV, 0);
  EXPECT_EQ(b.status.max_charge_current_dA, 0);
  EXPECT_EQ(b.status.max_discharge_current_dA, 0);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED)->occurences, 0);
}

TEST(GivEnergyLvMapping, ProtectionBitsRaiseCautionAndClear) {
  Snapshot holding = holding_snapshot();
  holding.alarms = 0x01;  // over-current
  Mapped m(holding, {pack_snapshot(0, 3300)});
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->data, 0x01);

  holding.alarms = 0;
  Mapped cleared(holding, {pack_snapshot(0, 3300)});
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_INACTIVE);

  for (uint16_t bit : {0x02, 0x10, 0x20}) {  // short circuit, over-temperature in each direction
    holding.alarms = bit;
    Mapped again(holding, {pack_snapshot(0, 3300)});
    EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_ACTIVE) << bit;
  }
}

TEST(GivEnergyLvMapping, UnderTemperatureBitsRaiseColdAndClear) {
  Snapshot holding = holding_snapshot();
  for (uint16_t bit : {0x40, 0x80}) {
    holding.alarms = bit;
    Mapped m(holding, {pack_snapshot(0, 3300)});
    EXPECT_EQ(get_event_pointer(EVENT_BATTERY_COLD)->state, EVENT_STATE_ACTIVE) << bit;
    EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_INACTIVE) << bit;
  }
  holding.alarms = 0;
  Mapped cleared(holding, {pack_snapshot(0, 3300)});
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_COLD)->state, EVENT_STATE_INACTIVE);
}

TEST(GivEnergyLvMapping, FullAndEmptyBitsRaiseNoEvent) {
  Snapshot holding = holding_snapshot();
  holding.alarms = 0x0C;
  Mapped m(holding, {pack_snapshot(0, 3300)});
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_INACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_COLD)->state, EVENT_STATE_INACTIVE);
}

TEST(GivEnergyLvMapping, EventsGoToTheBatteryBeingMapped) {
  Snapshot holding = holding_snapshot();
  holding.alarms = 0x41;
  Poller p;
  run(p, holding, {pack_snapshot(0, 3300)});
  givenergy_lv::map_to_datalayer(p, datalayer.battery2, 560);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY2_CAUTION)->state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY2_COLD)->state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_INACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_COLD)->state, EVENT_STATE_INACTIVE);
}

TEST(GivEnergyLvMapping, HalfReadPackContributesNothing) {
  Snapshot holding = holding_snapshot();
  holding.current_cA = 2000;
  Poller p;
  // Stop as soon as block 1 has made the pack present, before blocks 2 and 3 are read.
  run(p, holding, {pack_snapshot(18500, 3300)}, 10000, [&p] { return p.pack(1).present; });
  ASSERT_TRUE(p.pack(1).present);
  ASSERT_FALSE(p.pack(1).complete());
  DATALAYER_BATTERY_TYPE b;
  const DATALAYER_BATTERY_TYPE defaults{};
  givenergy_lv::map_to_datalayer(p, b, 560);
  EXPECT_EQ(b.info.number_of_cells, 0);
  EXPECT_EQ(b.status.current_dA, 200);  // from HR23
  EXPECT_EQ(b.status.temperature_min_dC, 260);
  EXPECT_EQ(b.status.temperature_max_dC, 260);
  EXPECT_NE(b.status.cell_min_voltage_mV, 0);
  EXPECT_EQ(b.status.cell_min_voltage_mV, defaults.status.cell_min_voltage_mV);
  EXPECT_EQ(b.status.soh_pptt, defaults.status.soh_pptt);
  EXPECT_EQ(b.info.rated_capacity_cAh, defaults.info.rated_capacity_cAh);
}

TEST(GivEnergyLvMapping, OnlyCompletePacksCount) {
  Snapshot holding = holding_snapshot();
  Poller p;
  // Pack 1 is complete; stop once pack 2 is present but before its blocks 2 and 3.
  run(p, holding, {pack_snapshot(20000, 3300), pack_snapshot(18500, 3400)}, 10000,
      [&p] { return p.pack(1).complete() && p.pack(2).present; });
  ASSERT_TRUE(p.pack(1).complete());
  ASSERT_TRUE(p.pack(2).present);
  ASSERT_FALSE(p.pack(2).complete());
  DATALAYER_BATTERY_TYPE b;
  givenergy_lv::map_to_datalayer(p, b, 560);
  EXPECT_EQ(b.info.number_of_cells, 16);
  EXPECT_EQ(b.status.current_dA, 200);
  EXPECT_EQ(b.status.cell_min_voltage_mV, 3300);
  EXPECT_EQ(b.info.rated_capacity_cAh, 16000u);
}

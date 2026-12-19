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

TEST(GivEnergyLvMapping, VoltageFromHoldingRegisters) {
  Mapped m(holding_snapshot(), {pack_snapshot(0, 3300)});
  EXPECT_EQ(m.battery.status.voltage_dV, 561);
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
  EXPECT_EQ(givenergy_lv::map_to_datalayer(m.poller, m.battery, 560), 29000u * 5617 / 10000);
  EXPECT_EQ(m.battery.status.remaining_capacity_Wh, 2u * 14256 * 5617 / 10000);
}

TEST(GivEnergyLvMapping, ChargeVoltageIsPassedOn) {
  Mapped m(holding_snapshot(), {pack_snapshot(0, 3300)}, 568);
  EXPECT_EQ(m.battery.info.max_design_voltage_dV, 568);
  // 45.0 V: the battery's own pack under-voltage alarm, so its own discharge limit ends a discharge.
  EXPECT_EQ(m.battery.info.min_design_voltage_dV, 450);
  EXPECT_EQ(givenergy_lv::MIN_DESIGN_VOLTAGE_DV, 450);
}

TEST(GivEnergyLvMapping, FullComesFromTheFullRuleAndEmptyFromHr20Bit3) {
  Snapshot holding = holding_snapshot();
  holding.alarms = 0x04;  // HR20 bit 2 alone is not full: the full rule decides
  Mapped bit2(holding, {pack_snapshot(0, 3300)});
  EXPECT_FALSE(bit2.battery.status.bms_reports_full);
  givenergy_lv::FullSignal full;
  full.full = true;
  givenergy_lv::map_to_datalayer(bit2.poller, bit2.battery, 560, false, full);
  EXPECT_TRUE(bit2.battery.status.bms_reports_full);
  EXPECT_FALSE(bit2.battery.status.bms_reports_empty);

  holding.alarms = 0x08;
  Mapped empty(holding, {pack_snapshot(0, 3300)});
  EXPECT_FALSE(empty.battery.status.bms_reports_full);
  EXPECT_TRUE(empty.battery.status.bms_reports_empty);
}

// The state of charge is the packs' remaining capacity over their full capacity from block 2, not
// HR21. HR21 is set to 30 % in these tests to show it is not used.
static Snapshot pack_at(uint16_t full_cAh, uint16_t remaining_cAh) {
  Snapshot s = pack_snapshot(0, 3300);
  s.full_capacity_cAh = full_cAh;
  s.remaining_cAh = remaining_cAh;
  return s;
}

TEST(GivEnergyLvMapping, StateOfChargeIsTheRemainingCapacity) {
  Snapshot holding = holding_snapshot();
  holding.soc_pct = 30;
  Mapped m(holding, {pack_at(16000, 8000)});
  EXPECT_EQ(m.battery.status.real_soc, 5000);
}

// In a stack it is the sum of remaining over the sum of full, so a big pack counts for more. HR21
// would be the plain mean, 50 %.
TEST(GivEnergyLvMapping, StateOfChargeOfAMixedStackIsWeightedByCapacity) {
  Snapshot holding = holding_snapshot();
  holding.soc_pct = 50;
  Mapped m(holding, {pack_at(16000, 14400), pack_at(5000, 500)});
  ASSERT_EQ(m.poller.pack_count(), 2);
  // (144.00 + 5.00) / (160.00 + 50.00) = 70.95 %
  EXPECT_EQ(m.battery.status.real_soc, 7095);
}

// The state of charge is held at 99.00 % until the battery reports full, and is 100 % while it
// does, so that the inverter goes on charging until the battery's own full point.
TEST(GivEnergyLvMapping, StateOfChargeHeldAt99UntilFull) {
  Snapshot holding = holding_snapshot();
  holding.soc_pct = 100;
  Mapped m(holding, {pack_at(16000, 15990)});  // 99.93 %
  EXPECT_EQ(m.battery.status.real_soc, 9900);
  givenergy_lv::FullSignal full;
  full.full = true;
  givenergy_lv::map_to_datalayer(m.poller, m.battery, 560, false, full);
  EXPECT_EQ(m.battery.status.real_soc, 10000);
  givenergy_lv::map_to_datalayer(m.poller, m.battery, 560);
  EXPECT_EQ(m.battery.status.real_soc, 9900);

  Mapped at99(holding, {pack_at(16000, 15840)});  // exactly 99.00 %
  EXPECT_EQ(at99.battery.status.real_soc, 9900);
  Mapped at98(holding, {pack_at(16000, 15680)});  // 98.00 %: below the cap, full still gives 100 %
  EXPECT_EQ(at98.battery.status.real_soc, 9800);
  givenergy_lv::map_to_datalayer(at98.poller, at98.battery, 560, false, full);
  EXPECT_EQ(at98.battery.status.real_soc, 10000);
}

// A remaining capacity above the full capacity counts as full capacity, and still reads 99.00 %
// without the full signal.
TEST(GivEnergyLvMapping, StateOfChargeRemainingAboveFullIsClamped) {
  Snapshot holding = holding_snapshot();
  holding.soc_pct = 100;
  Mapped m(holding, {pack_at(16000, 16500)});
  EXPECT_EQ(m.battery.status.real_soc, 9900);
  givenergy_lv::FullSignal full;
  full.full = true;
  givenergy_lv::map_to_datalayer(m.poller, m.battery, 560, false, full);
  EXPECT_EQ(m.battery.status.real_soc, 10000);
}

// With no full capacity to divide by, HR21 stands in, capped the same way.
TEST(GivEnergyLvMapping, StateOfChargeFallsBackToHr21WithoutFullCapacity) {
  Snapshot holding = holding_snapshot();
  holding.soc_pct = 42;
  Mapped m(holding, {pack_at(0, 0)});
  ASSERT_EQ(m.battery.info.number_of_cells, 16);
  EXPECT_EQ(m.battery.status.real_soc, 4200);

  holding.soc_pct = 100;
  Mapped high(holding, {pack_at(0, 0)});
  EXPECT_EQ(high.battery.status.real_soc, 9900);
  givenergy_lv::FullSignal full;
  full.full = true;
  givenergy_lv::map_to_datalayer(high.poller, high.battery, 560, false, full);
  EXPECT_EQ(high.battery.status.real_soc, 10000);
}

TEST(GivEnergyLvMapping, ProtectionHoldRaisesCautionWithBit2) {
  init_events();
  reset_all_events();
  Snapshot holding = holding_snapshot();
  holding.alarms = 0x04;
  Mapped m(holding, {pack_snapshot(0, 3300)});
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_INACTIVE);
  givenergy_lv::FullSignal hold;
  hold.protection_hold = true;
  givenergy_lv::map_to_datalayer(m.poller, m.battery, 560, false, hold);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->data, 0x04);
  EXPECT_FALSE(m.battery.status.bms_reports_full);
  givenergy_lv::map_to_datalayer(m.poller, m.battery, 560);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_INACTIVE);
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
  EXPECT_EQ(m.battery.status.real_soc, 9654);  // still read: 142.56 Ah of 147.66 Ah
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
  const givenergy_lv::StackCheck check = givenergy_lv::check_stack(m.poller);
  EXPECT_TRUE(check.all_read);
  EXPECT_EQ(check.firmware, givenergy_lv::FirmwareCheck::Supported);
  EXPECT_TRUE(check.ready());
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED)->occurences, 0);
}

// 0 is not 3022, whether it is HR13 or a pack's block 2 that reads it.
TEST(GivEnergyLvMapping, FirmwareZeroBlocks) {
  for (bool in_pack : {false, true}) {
    init_events();
    reset_all_events();
    Snapshot holding = holding_snapshot();
    Snapshot pack = pack_snapshot(0, 3300);
    (in_pack ? pack.firmware : holding.firmware) = 0;
    Mapped m(holding, {pack_snapshot(0, 3300), pack});
    const givenergy_lv::StackCheck check = givenergy_lv::check_stack(m.poller);
    EXPECT_EQ(check.firmware, givenergy_lv::FirmwareCheck::Unsupported) << in_pack;
    EXPECT_EQ(check.unsupported, 0) << in_pack;
    EXPECT_FALSE(check.ready()) << in_pack;
    EXPECT_EQ(m.battery.status.max_charge_current_dA, 0) << in_pack;
    EXPECT_EQ(m.battery.status.max_discharge_current_dA, 0) << in_pack;
    EXPECT_EQ(get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED)->state, EVENT_STATE_ACTIVE) << in_pack;
    EXPECT_EQ(get_event_pointer(EVENT_BATTERY_FIRMWARE_UNSUPPORTED)->data, 0) << in_pack;
  }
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
  const givenergy_lv::StackCheck check = givenergy_lv::check_stack(m.poller);
  EXPECT_EQ(check.firmware, givenergy_lv::FirmwareCheck::Unsupported);
  EXPECT_EQ(check.unsupported, 3020);
  EXPECT_EQ(m.battery.status.max_charge_current_dA, 0);
  EXPECT_EQ(m.battery.status.max_discharge_current_dA, 0);
}

TEST(GivEnergyLvMapping, NothingIsKnownBeforeTheFirstHoldingReply) {
  Poller p;
  const givenergy_lv::StackCheck check = givenergy_lv::check_stack(p);
  EXPECT_FALSE(check.all_read);
  EXPECT_EQ(check.firmware, givenergy_lv::FirmwareCheck::Unknown);
  EXPECT_FALSE(check.ready());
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

// Block 3's extremes cover sensors 0 to 3, which the battery's own temperature checks use. Block 1's
// sensor 4 is the board's ambient sensor: at 51.0 degrees C it would have stopped both directions.
TEST(GivEnergyLvMapping, TemperaturesFromBlock3Only) {
  Snapshot a = pack_snapshot(0, 3300);
  a.sensor_temps_dC[4] = 510;  // the ambient sensor
  a.sensor_temps_dC[2] = 312;  // block 1 is not used at all
  a.temp_max_dC = 300;
  Snapshot b = pack_snapshot(0, 3300);
  b.temp_min_dC = 41;
  b.sensor_temps_dC[0] = -50;
  Mapped m(holding_snapshot(), {a, b});
  EXPECT_EQ(m.battery.status.temperature_max_dC, 300);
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
  EXPECT_EQ(b.status.real_soc, 9700);  // HR21, as no pack's capacities are known yet
  // No pack has been read, so neither direction is allowed yet.
  EXPECT_EQ(b.status.max_charge_current_dA, 0);
  EXPECT_EQ(b.status.max_discharge_current_dA, 0);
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
  EXPECT_EQ(b.status.max_charge_current_dA, 0);
  EXPECT_EQ(b.status.max_discharge_current_dA, 0);
}

TEST(GivEnergyLvMapping, PartlyReadStackUsesNoPackFigures) {
  Snapshot holding = holding_snapshot();
  Poller p;
  // Pack 1 is complete; stop once pack 2 is present but before its blocks 2 and 3.
  run(p, holding, {pack_snapshot(20000, 3300), pack_snapshot(18500, 3400)}, 10000,
      [&p] { return p.pack(1).complete() && p.pack(2).present; });
  ASSERT_TRUE(p.pack(1).complete());
  ASSERT_TRUE(p.pack(2).present);
  ASSERT_FALSE(p.pack(2).complete());
  DATALAYER_BATTERY_TYPE b;
  const DATALAYER_BATTERY_TYPE defaults{};
  EXPECT_EQ(givenergy_lv::map_to_datalayer(p, b, 560), 0u);
  EXPECT_EQ(b.info.number_of_cells, 0);
  EXPECT_EQ(b.status.current_dA, holding.current_cA / 10);  // HR23, not pack 1 alone
  EXPECT_EQ(b.status.cell_min_voltage_mV, defaults.status.cell_min_voltage_mV);
  EXPECT_EQ(b.info.rated_capacity_cAh, defaults.info.rated_capacity_cAh);
  EXPECT_EQ(b.status.max_charge_current_dA, 0);
  EXPECT_EQ(b.status.max_discharge_current_dA, 0);
}

// Pack 1 is full and pack 2 is still being read: the stack is not full, whatever the rule says.
TEST(GivEnergyLvMapping, PartlyReadStackIsNeverFull) {
  Snapshot full_pack = pack_snapshot(0, 3600);
  full_pack.block2_word32 = 0x0100;  // the pack's own full latch
  Poller p;
  run(p, holding_snapshot(), {full_pack, full_pack}, 10000, [&p] { return p.pack(1).complete() && p.pack(2).present; });
  ASSERT_FALSE(p.pack(2).complete());
  EXPECT_FALSE(givenergy_lv::every_pack_full(p));
  givenergy_lv::FullSignal full;
  full.full = true;
  DATALAYER_BATTERY_TYPE b;
  givenergy_lv::map_to_datalayer(p, b, 560, false, full);
  EXPECT_FALSE(b.status.bms_reports_full);
  EXPECT_LE(b.status.real_soc, givenergy_lv::SOC_CAP_UNTIL_FULL_PPTT);
}

namespace {

// A fake stack on a line whose clock runs on between calls, with the full rule updated once a
// second as the battery class does. The snapshots can be changed between calls.
struct RuleStack {
  Poller poller;
  givenergy_lv::FullRule rule;
  Snapshot holding = holding_snapshot();
  std::vector<Snapshot> packs;
  unsigned long now = 1000;
  std::deque<std::pair<unsigned long, std::vector<uint8_t>>> line;

  explicit RuleStack(size_t count) : packs(count, pack_snapshot(0, 3300)) {}

  void run_ms(unsigned long ms) {
    const unsigned long end = now + ms;
    for (; now < end; now++) {
      while (!line.empty() && line.front().first <= now) {
        poller.on_bytes(line.front().second.data(), line.front().second.size(), now);
        line.pop_front();
      }
      if (now % 1000 == 0) {
        rule.update(now, poller);
      }
      uint8_t out[givenergy_lv::REQUEST_LEN];
      if (poller.next_request(now, out) == 0) {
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

  // Runs until the first good holding reply, then for ms more.
  unsigned long run_from_first_reply(unsigned long ms) {
    while (poller.holding_good_ms() == 0) {
      run_ms(1);
    }
    const unsigned long first = poller.holding_good_ms();
    run_ms(first + ms - now);
    return first;
  }

  // The battery's own full latch: the count at full and bit 0 of block 2 byte 32 set.
  void latch(size_t index) {
    packs[index].remaining_cAh = packs[index].full_capacity_cAh;
    packs[index].block2_word32 |= 0x0100;
  }
  // The latch bit clears once the pack has discharged to 98 % with its cells at 3350 mV or less.
  void unlatch(size_t index) {
    packs[index].remaining_cAh = packs[index].full_capacity_cAh * 98 / 100;
    packs[index].block2_word32 &= 0x00FF;
  }
  bool full() const { return rule.signal().full; }
  bool hold() const { return rule.signal().protection_hold; }
};

}  // namespace

TEST(GivEnergyLvFullRule, NothingBeforeTheFirstHoldingReply) {
  RuleStack stack(1);
  stack.rule.update(5000, stack.poller);
  EXPECT_FALSE(stack.full());
  EXPECT_FALSE(stack.hold());
}

// At boot HR20 bit 2 comes with both switches open for about 16 s. Nothing counts in the
// first minute after the first good holding reply, neither full nor a protection hold.
TEST(GivEnergyLvFullRule, BootBit2IsNotFull) {
  RuleStack stack(1);
  stack.holding.alarms = 0x04;
  stack.holding.status = 0x000F;  // both switch bits clear
  stack.run_from_first_reply(16000);
  EXPECT_FALSE(stack.full());
  EXPECT_FALSE(stack.hold());
  stack.holding.alarms = 0;
  stack.holding.status = 0x00CF;
  stack.run_ms(50000);
  EXPECT_FALSE(stack.full());
  EXPECT_FALSE(stack.hold());
}

TEST(GivEnergyLvFullRule, NoFullInTheFirstMinuteEvenFromTheLatch) {
  RuleStack stack(1);
  stack.latch(0);
  stack.run_from_first_reply(59000);
  ASSERT_TRUE(stack.poller.pack(1).complete());
  EXPECT_FALSE(stack.full());
  stack.run_ms(2000);
  EXPECT_TRUE(stack.full());
}

TEST(GivEnergyLvFullRule, Block2LatchIsFullAtOnce) {
  RuleStack stack(1);
  stack.run_from_first_reply(70000);
  EXPECT_FALSE(stack.full());
  stack.latch(0);
  stack.run_ms(5000);
  EXPECT_TRUE(stack.full());
  // The count settling a step below full does not end it while the latch bit is set.
  stack.packs[0].remaining_cAh = stack.packs[0].full_capacity_cAh - 1;
  stack.run_ms(5000);
  EXPECT_TRUE(stack.full());
  stack.unlatch(0);
  stack.run_ms(5000);
  EXPECT_FALSE(stack.full());
}

// The latch bit alone is full, with the count below full.
TEST(GivEnergyLvFullRule, LatchBitIsFullWithTheCountBelow) {
  RuleStack stack(1);
  stack.packs[0].block2_word32 = 0x0100;
  stack.packs[0].remaining_cAh = stack.packs[0].full_capacity_cAh - 200;
  stack.run_from_first_reply(70000);
  EXPECT_TRUE(givenergy_lv::pack_full(stack.poller.pack(1)));
  EXPECT_TRUE(stack.full());
}

// Capacity learning: the full capacity follows the count up, so the count reads full with the
// cells far below the full point. That is not full, and the state of charge stays at 99 %.
TEST(GivEnergyLvFullRule, CountAtFullWithLowCellsIsNotFull) {
  init_events();
  reset_all_events();
  RuleStack stack(1);
  stack.packs[0].remaining_cAh = stack.packs[0].full_capacity_cAh;
  stack.packs[0].cell_max_mV = 3450;
  stack.run_from_first_reply(70000);
  EXPECT_FALSE(givenergy_lv::pack_full(stack.poller.pack(1)));
  EXPECT_FALSE(stack.full());
  DATALAYER_BATTERY_TYPE battery;
  givenergy_lv::map_to_datalayer(stack.poller, battery, 576, false, stack.rule.signal());
  EXPECT_EQ(battery.status.real_soc, 9900);
  EXPECT_FALSE(battery.status.bms_reports_full);
}

// The battery's low current full path sets the count to full above 3610 mV without the latch bit.
TEST(GivEnergyLvFullRule, CountAtFullWithAHighCellIsFull) {
  RuleStack stack(1);
  stack.packs[0].remaining_cAh = stack.packs[0].full_capacity_cAh;
  stack.packs[0].cell_max_mV = 3610;
  stack.run_from_first_reply(70000);
  EXPECT_TRUE(givenergy_lv::pack_full(stack.poller.pack(1)));
  EXPECT_TRUE(stack.full());
}

// In a stack, one pack in learning (count at full, cells low) keeps the stack from full even with
// the other pack latched.
TEST(GivEnergyLvFullRule, OnePackLearningKeepsTheStackFromFull) {
  RuleStack stack(2);
  stack.packs[1].remaining_cAh = stack.packs[1].full_capacity_cAh;
  stack.packs[1].cell_max_mV = 3450;
  stack.run_from_first_reply(70000);
  ASSERT_TRUE(stack.poller.pack(2).complete());
  stack.latch(0);
  stack.run_ms(10000);
  EXPECT_TRUE(givenergy_lv::pack_full(stack.poller.pack(1)));
  EXPECT_FALSE(givenergy_lv::pack_full(stack.poller.pack(2)));
  EXPECT_FALSE(stack.full());
}

// The other way in: HR20 bit 2, the pack over-voltage alarm, with both switches closed (HR19 bits 6
// and 7) for a minute. With a switch bit clear it is a protection hold instead, and the minute
// starts again once both are closed.
TEST(GivEnergyLvFullRule, Hr20Bit2WithBothSwitchesClosedForAMinuteIsFull) {
  RuleStack stack(1);
  stack.run_from_first_reply(90000);
  stack.holding.alarms = 0x04;
  stack.run_ms(57000);
  EXPECT_FALSE(stack.full());
  EXPECT_FALSE(stack.hold());
  stack.run_ms(7000);  // a holding reply every 2 s and an update every second: within 3 s of the change
  EXPECT_TRUE(stack.full());
  EXPECT_FALSE(stack.hold());

  for (uint16_t status : {0x004F, 0x008F}) {  // the charge switch open, then the discharge switch
    stack.holding.status = status;
    stack.run_ms(5000);
    EXPECT_FALSE(stack.full()) << status;
    EXPECT_TRUE(stack.hold()) << status;
    stack.holding.status = 0x00CF;
    stack.run_ms(30000);
    EXPECT_FALSE(stack.full()) << status;
    EXPECT_FALSE(stack.hold()) << status;
    stack.run_ms(35000);
    EXPECT_TRUE(stack.full()) << status;
  }

  stack.holding.alarms = 0;
  stack.run_ms(5000);
  EXPECT_FALSE(stack.full());
}

// In a stack full needs every pack present and read to be at full, so a top-up's hold starts at
// the last pack's latch.
TEST(GivEnergyLvFullRule, EveryPackMustBeFull) {
  RuleStack stack(2);
  stack.run_from_first_reply(70000);  // past the first scan, so both packs are read
  ASSERT_TRUE(stack.poller.pack(2).complete());
  stack.latch(0);
  stack.run_ms(10000);
  EXPECT_TRUE(givenergy_lv::pack_full(stack.poller.pack(1)));
  EXPECT_FALSE(givenergy_lv::every_pack_full(stack.poller));
  EXPECT_FALSE(stack.full());
  stack.latch(1);
  stack.run_ms(10000);
  EXPECT_TRUE(givenergy_lv::every_pack_full(stack.poller));
  EXPECT_TRUE(stack.full());
}

TEST(GivEnergyLvFullRule, PackFullNeedsAFullyReadPackWithCapacity) {
  givenergy_lv::PackState pack{};
  pack.present = true;
  pack.blocks_read = givenergy_lv::BLOCKS_2_AND_3;
  pack.snap.full_capacity_cAh = 14766;
  pack.snap.remaining_cAh = 14765;
  pack.snap.cell_max_mV = 3601;
  EXPECT_FALSE(givenergy_lv::pack_full(pack));
  pack.snap.remaining_cAh = 14766;
  EXPECT_TRUE(givenergy_lv::pack_full(pack));
  pack.snap.cell_max_mV = 3600;  // the count at full needs a cell above 3600 mV
  EXPECT_FALSE(givenergy_lv::pack_full(pack));
  pack.snap.block2_word32 = 0x0004;  // a limit flag in the low byte is not the latch
  EXPECT_FALSE(givenergy_lv::pack_full(pack));
  pack.snap.block2_word32 = 0x0100;
  EXPECT_TRUE(givenergy_lv::pack_full(pack));
  pack.blocks_read = givenergy_lv::block_bit(1) | givenergy_lv::block_bit(2);
  EXPECT_FALSE(givenergy_lv::pack_full(pack));
  pack.blocks_read = givenergy_lv::BLOCKS_2_AND_3;
  pack.present = false;
  EXPECT_FALSE(givenergy_lv::pack_full(pack));
  pack.present = true;
  pack.snap.full_capacity_cAh = 0;
  pack.snap.remaining_cAh = 0;
  EXPECT_FALSE(givenergy_lv::pack_full(pack));            // no capacity, even with the bit
  EXPECT_FALSE(givenergy_lv::every_pack_full(Poller()));  // no pack read
}

// HR19's switch bits are the master's own, and the master's full latch opens its own charge switch
// with no protection at all. So no protection hold while device 1's block 2 latch is set, even when
// another pack has not latched and the stack is not full.
TEST(GivEnergyLvFullRule, NoProtectionHoldWhileTheMastersOwnLatchIsSet) {
  RuleStack stack(2);
  stack.run_from_first_reply(70000);
  ASSERT_TRUE(stack.poller.pack(2).complete());
  stack.holding.alarms = 0x04;
  stack.holding.status = 0x004F;  // the master's charge switch open
  stack.latch(0);
  stack.run_ms(10000);
  EXPECT_FALSE(stack.hold());
  EXPECT_FALSE(stack.full());

  // The other pack's latch does not stand in for the master's.
  stack.unlatch(0);
  stack.latch(1);
  stack.run_ms(10000);
  EXPECT_TRUE(stack.hold());
  EXPECT_FALSE(stack.full());
}

// The battery class's use of the rule: the state of charge, bms_reports_full and the caution follow
// it through map_to_datalayer.
TEST(GivEnergyLvFullRule, MappingFollowsTheRule) {
  init_events();
  reset_all_events();
  RuleStack stack(1);
  stack.packs[0].remaining_cAh = stack.packs[0].full_capacity_cAh - 10;  // 99.93 %
  stack.run_from_first_reply(70000);
  DATALAYER_BATTERY_TYPE battery;
  givenergy_lv::map_to_datalayer(stack.poller, battery, 576, false, stack.rule.signal());
  EXPECT_EQ(battery.status.real_soc, 9900);
  EXPECT_FALSE(battery.status.bms_reports_full);
  stack.holding.alarms = 0x04;
  stack.run_ms(65000);
  givenergy_lv::map_to_datalayer(stack.poller, battery, 576, false, stack.rule.signal());
  EXPECT_EQ(battery.status.real_soc, 10000);
  EXPECT_TRUE(battery.status.bms_reports_full);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_INACTIVE);
  stack.holding.status = 0x008F;  // the discharge switch held open
  stack.run_ms(3000);
  givenergy_lv::map_to_datalayer(stack.poller, battery, 576, false, stack.rule.signal());
  EXPECT_EQ(battery.status.real_soc, 9900);
  EXPECT_FALSE(battery.status.bms_reports_full);
  EXPECT_EQ(get_event_pointer(EVENT_BATTERY_CAUTION)->state, EVENT_STATE_ACTIVE);
}

// millis() is 32 bits on the board and wraps every 49.7 days. Neither minute may start again then:
// a battery that is full through HR20 bit 2 stays full across the wrap.
TEST(GivEnergyLvFullRule, MinutesSurviveTheMillisWrap) {
  RuleStack stack(0);
  stack.holding.alarms = 0x04;
  const unsigned long first = stack.run_from_first_reply(70000);
  ASSERT_TRUE(stack.full());
  // One update a minute for the next 50 days, with HR20 bit 2 held throughout.
  constexpr unsigned long WRAP_MS = 1UL << 32;
  for (unsigned long t = first + 120000; t <= first + WRAP_MS + 3600000; t += 60000) {
    stack.rule.update(t, stack.poller);
    ASSERT_TRUE(stack.full()) << "at " << t - first << " ms";
  }
}

#include <gtest/gtest.h>

#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "../Software/src/battery/BATTERIES.h"
#include "../Software/src/battery/TEST-FAKE-BATTERY.h"
#include "../Software/src/datalayer/datalayer.h"
#include "../Software/src/devboard/utils/events.h"
#include "../Software/src/devboard/utils/types.h"
#include "../Software/src/inverter/GIVENERGY-LV-FRAMES.h"
#include "../Software/src/inverter/GIVENERGY-LV-RS485.h"
#include "../Software/src/inverter/INVERTERS.h"

// Tests for the GivEnergy LV inverter module: how it frames requests out of
// the serial stream and when it replies. The wire format itself is covered by
// givenergy_lv_frames_tests.cpp.

namespace {

// A serial port the test feeds and reads back.
class FakeSerial : public HardwareSerial {
 public:
  std::deque<uint8_t> rx;
  std::vector<uint8_t> tx;

  int available() override { return static_cast<int>(rx.size()); }
  int read() override {
    if (rx.empty()) {
      return -1;
    }
    const uint8_t byte = rx.front();
    rx.pop_front();
    return byte;
  }
  size_t write(uint8_t byte) override {
    tx.push_back(byte);
    return 1;
  }
  size_t write(const uint8_t* buffer, size_t size) override {
    tx.insert(tx.end(), buffer, buffer + size);
    return size;
  }
  void feed(const std::vector<uint8_t>& bytes) { rx.insert(rx.end(), bytes.begin(), bytes.end()); }
};

std::vector<uint8_t> with_crc(std::vector<uint8_t> frame) {
  const uint16_t crc = givenergy_lv::crc16(frame.data(), frame.size());
  frame.push_back(crc & 0xFF);
  frame.push_back(crc >> 8);
  return frame;
}

const std::vector<uint8_t> kHrPoll = {0x01, 0x03, 0x00, 0x00, 0x00, 0x1C, 0x44, 0x03};

class GivEnergyLvInverter : public ::testing::Test {
 protected:
  void SetUp() override {
    datalayer = DataLayer();
    set_millis64(1000);
    // A real pack voltage, so update_values() marks the module ready to reply. Tests that care
    // about the not-ready state override this back to 0 before constructing the inverter.
    datalayer.battery.status.voltage_dV = 520;
    // A normal mid-charge cell voltage: DataLayer's cell_max_voltage_mV default of 3700 mV is just
    // outside what the inverter accepts (strictly between 2200 and 3700 mV), so the module clamps it
    // to 3699 mV, and no pack shows it in normal running.
    // cell_min_voltage_mV also defaults to 3700 mV, which is above cell_max here and would leave
    // every test with an unrealistic inverted pack, so give it a matching normal value too.
    datalayer.aggregate.cell_max_voltage_mV = 3300;
    datalayer.aggregate.cell_min_voltage_mV = 3280;
    // The battery allows 80 A each way: a zero limit means the battery side has stopped that
    // direction, which HR20 reports (see *WhenTheBatteryAllowsNo* below).
    datalayer.aggregate.max_charge_current_dA = 800;
    datalayer.aggregate.max_discharge_current_dA = 800;
    user_selected_givenergy_lv_serial.clear();
  }
  void TearDown() override { user_selected_givenergy_lv_serial.clear(); }
};

}  // namespace

TEST_F(GivEnergyLvInverter, RepliesAfterTheTurnaround) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  port.feed(kHrPoll);
  inverter.receive();
  EXPECT_TRUE(port.tx.empty()) << "replied before the 75 ms turnaround the G3 needs";
  set_millis64(1075);
  inverter.receive();
  ASSERT_EQ(port.tx.size(), 61u);
  EXPECT_EQ(port.tx[0], 0x01);
  EXPECT_EQ(port.tx[1], 0x03);
  EXPECT_EQ(port.tx[2], 0x38);
}

TEST_F(GivEnergyLvInverter, FindsAPollAfterLineNoise) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  port.feed({0x00, 0xFF, 0x13, 0x01});
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  EXPECT_EQ(port.tx.size(), 61u);
}

TEST_F(GivEnergyLvInverter, StillWithholdsTheReply74MillisecondsIn) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1074);
  inverter.receive();
  EXPECT_TRUE(port.tx.empty()) << "replied before the 75 ms turnaround the G3 needs";
  set_millis64(1075);
  inverter.receive();
  EXPECT_EQ(port.tx.size(), 61u);
}

TEST_F(GivEnergyLvInverter, AssemblesARequestSplitAcrossTwoReceiveCalls) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  port.feed({kHrPoll.begin(), kHrPoll.begin() + 3});
  inverter.receive();
  port.feed({kHrPoll.begin() + 3, kHrPoll.end()});
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  EXPECT_EQ(port.tx.size(), 61u);
}

// A write gets the battery's 5-byte reply, not an echo. Hearing that reply back can't look like a
// request, so the same write arriving again, however soon, is answered again.
TEST_F(GivEnergyLvInverter, AnswersAWriteAndARepeatOfItWithTheFiveByteReply) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  const std::vector<uint8_t> write = with_crc({0x01, 0x06, 0x00, 0x02, 0x00, 0x01});
  const std::vector<uint8_t> reply = {0x01, 0x06, 0x00, 0x23, 0xA0};
  port.feed(write);
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  ASSERT_EQ(port.tx, reply);

  port.feed(reply);  // the transceiver hearing our own reply
  set_millis64(1081);
  inverter.receive();
  set_millis64(1160);
  inverter.receive();
  EXPECT_EQ(port.tx.size(), 5u) << "answered its own reply";

  port.feed(write);  // the inverter writing again straight away
  set_millis64(1161);
  inverter.receive();
  set_millis64(1236);
  inverter.receive();
  EXPECT_EQ(port.tx.size(), 10u);
}

TEST_F(GivEnergyLvInverter, FindsTheNextPollAfterHearingItsOwnWriteReply) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  port.feed(with_crc({0x01, 0x06, 0x00, 0x02, 0x00, 0x01}));
  inverter.receive();

  set_millis64(1075);
  port.feed({0x01, 0x06, 0x00, 0x23, 0xA0});  // already on the wire before we send our reply this call
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1150);
  inverter.receive();
  ASSERT_EQ(port.tx.size(), 5u + 61u);
  EXPECT_EQ(port.tx[5], 0x01);
  EXPECT_EQ(port.tx[6], 0x03);
}

TEST_F(GivEnergyLvInverter, ReplyUsesTheDatalayerFromTheLastUpdate) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  datalayer.aggregate.max_charge_current_dA = 500;  // 50.0 A
  inverter.update_values();
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  ASSERT_EQ(port.tx.size(), 61u);
  EXPECT_EQ(port.tx[3 + 52], 0x13);  // HR26 = 5000 (50.00 A)
  EXPECT_EQ(port.tx[3 + 53], 0x88);
}

TEST_F(GivEnergyLvInverter, StaysSilentUntilTheBatteryHasReported) {
  FakeSerial port;
  datalayer.battery.status.voltage_dV = 0;  // the battery hasn't decoded a pack voltage yet
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  EXPECT_TRUE(port.tx.empty()) << "replied before the battery had reported a real voltage";

  datalayer.battery.status.voltage_dV = 520;
  datalayer.aggregate.voltage_dV = 520;
  inverter.update_values();  // the first look at the voltage: not ready yet
  port.feed(kHrPoll);
  set_millis64(1100);
  inverter.receive();
  set_millis64(1175);
  inverter.receive();
  EXPECT_TRUE(port.tx.empty()) << "replied on the first update that saw a pack voltage";

  inverter.update_values();  // the second look: ready
  port.feed(kHrPoll);
  set_millis64(1200);
  inverter.receive();
  set_millis64(1275);
  inverter.receive();
  ASSERT_EQ(port.tx.size(), 61u);
  EXPECT_EQ(port.tx[3 + 44], 0x14);  // HR22 = 5200 (52.00 V)
  EXPECT_EQ(port.tx[3 + 45], 0x50);
}

TEST_F(GivEnergyLvInverter, DiscardsRequestsHeardBeforeReady) {
  FakeSerial port;
  datalayer.battery.status.voltage_dV = 0;  // the battery hasn't decoded a pack voltage yet
  GivEnergyLvRs485Inverter inverter(port);
  port.feed(kHrPoll);
  inverter.receive();  // parsed and discarded while not ready: never queued as a pending reply

  datalayer.battery.status.voltage_dV = 520;
  inverter.update_values();  // the first look at the voltage
  inverter.update_values();  // the second: ready
  set_millis64(1075);
  inverter.receive();
  set_millis64(1081);
  inverter.receive();
  EXPECT_TRUE(port.tx.empty()) << "answered a request that arrived before the battery was ready";
}

namespace {
// Feeds a holding-register poll at `start_ms` and returns after the turnaround has passed.
void poll(GivEnergyLvRs485Inverter& inverter, FakeSerial& port, uint64_t start_ms) {
  port.feed(kHrPoll);
  set_millis64(start_ms);
  inverter.receive();
  set_millis64(start_ms + 75);
  inverter.receive();
}
}  // namespace

TEST_F(GivEnergyLvInverter, WaitsOneMoreUpdateAfterTheFirstPackVoltage) {
  FakeSerial port;
  datalayer.battery.status.voltage_dV = 0;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();

  // The battery module's pack voltage frame has landed, but its cell frames haven't: the cells
  // still hold DataLayer's 3700 mV defaults, and the safety layer has blocked charge on them.
  datalayer.battery.status.voltage_dV = 520;
  datalayer.aggregate.voltage_dV = 520;
  datalayer.aggregate.cell_max_voltage_mV = 3700;
  datalayer.aggregate.cell_min_voltage_mV = 3700;
  datalayer.aggregate.max_charge_current_dA = 0;
  inverter.update_values();
  poll(inverter, port, 1100);
  EXPECT_TRUE(port.tx.empty()) << "replied on the first update that saw a pack voltage";

  // One update later the cells are real and the safety layer has let charge through again.
  datalayer.aggregate.cell_max_voltage_mV = 3300;
  datalayer.aggregate.cell_min_voltage_mV = 3280;
  datalayer.aggregate.max_charge_current_dA = 800;
  inverter.update_values();
  poll(inverter, port, 1200);
  ASSERT_EQ(port.tx.size(), 61u);
  EXPECT_EQ(port.tx[3 + 40], 0x00);  // HR20: no alarms
  EXPECT_EQ(port.tx[3 + 41], 0x00);
  EXPECT_EQ(port.tx[3 + 52], 0x1F);  // HR26 = 8000 (80.00 A)
  EXPECT_EQ(port.tx[3 + 53], 0x40);
}

TEST_F(GivEnergyLvInverter, AVoltageAlreadyThereAtConstructionCountsAsTheFirstLook) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);  // the fixture's 520 is already in the datalayer
  inverter.update_values();
  poll(inverter, port, 1100);
  EXPECT_EQ(port.tx.size(), 61u);
}

TEST_F(GivEnergyLvInverter, AVoltageThatDropsBackToZeroStartsTheWaitAgain) {
  FakeSerial port;
  datalayer.battery.status.voltage_dV = 0;
  GivEnergyLvRs485Inverter inverter(port);
  datalayer.battery.status.voltage_dV = 520;
  inverter.update_values();
  datalayer.battery.status.voltage_dV = 0;
  inverter.update_values();
  datalayer.battery.status.voltage_dV = 520;
  inverter.update_values();
  poll(inverter, port, 1100);
  EXPECT_TRUE(port.tx.empty()) << "a voltage that went back to 0 still counted as the first look";
  inverter.update_values();
  poll(inverter, port, 1200);
  EXPECT_EQ(port.tx.size(), 61u);
}

TEST(GivEnergyLvRegistration, IsListedByName) {
  EXPECT_STREQ(name_for_inverter_type(InverterProtocolType::GivEnergyLV485), GivEnergyLvRs485Inverter::Name);
}

TEST_F(GivEnergyLvInverter, LimitsGoToHr26ForChargeAndHr27ForDischarge) {
  datalayer.aggregate.max_charge_current_dA = 300;
  datalayer.aggregate.max_discharge_current_dA = 800;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.charge_limit_cA, 3000);
  EXPECT_EQ(s.discharge_limit_cA, 8000);
  EXPECT_EQ(s.limit_cA, 9000);
}

TEST_F(GivEnergyLvInverter, LimitsAreCappedAt90A) {
  datalayer.aggregate.max_charge_current_dA = 2000;  // a Seplos offering 200 A
  datalayer.aggregate.max_discharge_current_dA = 1500;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.charge_limit_cA, 9000);
  EXPECT_EQ(s.discharge_limit_cA, 9000);
}

TEST_F(GivEnergyLvInverter, TheHighestCellAloneNeitherLimitsChargeNorRaisesBit2) {
  datalayer.aggregate.max_charge_current_dA = 700;
  datalayer.aggregate.cell_max_voltage_mV = 3650;
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.charge_limit_cA, 7000);
  EXPECT_EQ(s.alarms, 0u);
}

TEST_F(GivEnergyLvInverter, TheLowestCellAloneRaisesNoBit3) {
  datalayer.aggregate.cell_min_voltage_mV = 2500;
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.discharge_limit_cA, 8000);
  EXPECT_EQ(s.alarms & 0x0008, 0u);
}

TEST_F(GivEnergyLvInverter, CycleCountGoesOutInBlock2) {
  datalayer.battery.status.cycle_count = 2;
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.cycles, 2);
  uint8_t out[givenergy_lv::kMaxReplyLen];
  givenergy_lv::build_reply(with_crc({0x01, 0x04, 0x00, 0x15, 0x00, 0x13}).data(), s, out);
  EXPECT_EQ(out[5], 0x00);
  EXPECT_EQ(out[6], 0x02);
}

TEST_F(GivEnergyLvInverter, NoCycleCountSendsZero) {
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().cycles, 0);
}

TEST_F(GivEnergyLvInverter, FaultStopsChargeAndDischarge) {
  datalayer.aggregate.max_charge_current_dA = 500;
  datalayer.aggregate.max_discharge_current_dA = 500;
  datalayer.system.status.system_status = FAULT;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.charge_limit_cA, 0);
  EXPECT_EQ(s.discharge_limit_cA, 0);
  EXPECT_EQ(s.limit_cA, 0);
}

TEST_F(GivEnergyLvInverter, OverVoltageAlarmOnFault) {
  datalayer.system.status.system_status = FAULT;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.alarms, 0x000C);
}

TEST_F(GivEnergyLvInverter, OverVoltageAlarmAtTheUserCeiling) {
  datalayer.battery_settings.user_set_voltage_limits_active = true;
  datalayer.battery_settings.max_user_set_charge_voltage_dV = 564;
  datalayer.aggregate.voltage_dV = 563;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms & 0x0004, 0u);
  datalayer.aggregate.voltage_dV = 564;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms & 0x0004, 0x0004u);

  datalayer.battery_settings.user_set_voltage_limits_active = false;
  datalayer.aggregate.voltage_dV = 570;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms & 0x0004, 0u);
}

// The battery's own BMS (or Battery-Emulator's safety layer acting on its voltage limit or the user
// ceiling) stops charging by zeroing the charge limit. HR26 = 0 alone leaves the DSP a ~1 A charge
// bound until its 30 s "battery full" block, so report it as full (HR20 bit 2) too. 100% SoC alone
// is the exception, see GivEnergyLvFullSoc below.
TEST_F(GivEnergyLvInverter, FullAlarmWhenTheBatteryAllowsNoCharge) {
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0u);
  datalayer.aggregate.max_charge_current_dA = 0;
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.charge_limit_cA, 0);
  EXPECT_EQ(s.alarms, 0x0004u);
}

// Likewise a zero discharge limit from the battery side is reported as empty (HR20 bit 3).
TEST_F(GivEnergyLvInverter, EmptyAlarmWhenTheBatteryAllowsNoDischarge) {
  datalayer.aggregate.max_discharge_current_dA = 0;
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.discharge_limit_cA, 0);
  EXPECT_EQ(s.alarms, 0x0008u);
}

// A limit that is low but not zero (the battery tapering, not stopping) raises nothing.
TEST_F(GivEnergyLvInverter, NoAlarmWhileTheBatteryOnlyReducesItsLimits) {
  datalayer.aggregate.max_charge_current_dA = 30;  // 3 A
  datalayer.aggregate.max_discharge_current_dA = 30;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0u);
}

TEST_F(GivEnergyLvInverter, NoAlarmsInNormalRunning) {
  datalayer.aggregate.cell_max_voltage_mV = 3300;
  datalayer.aggregate.cell_min_voltage_mV = 3280;
  datalayer.aggregate.voltage_dV = 530;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0u);
}

// ---- Cause bits ----
//
// A real GivEnergy BMS (3020 and 3022) raises HR20 bit 0 for a discharge over-current protection
// and bits 4 to 7 for over- and under-temperature protections in each direction. The module takes
// them from the protections the battery module reports (bms_protection in the datalayer). Bits 2
// and 3 keep going out for every stop as before (kVoltageBitsForEveryStop).

namespace {

class GivEnergyLvCauses : public GivEnergyLvInverter {
 protected:
  void SetUp() override {
    GivEnergyLvInverter::SetUp();
    init_events();
    reset_all_events();
  }
  void TearDown() override {
    reset_all_events();
    delete battery2;
    battery2 = nullptr;
  }
  static DATALAYER_BMS_PROTECTION_TYPE& causes() { return datalayer.battery.status.bms_protection; }
  static uint16_t alarms() { return GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms; }
};

}  // namespace

// One bit per cause, with the limits still open (a cause the BMS reports before its limit follows).
TEST_F(GivEnergyLvCauses, DischargeOverCurrentRaisesBit0) {
  causes().discharge_over_current = true;
  EXPECT_EQ(alarms(), 0x0001u);
}

TEST_F(GivEnergyLvCauses, DischargeOverTemperatureRaisesBit4) {
  causes().discharge_over_temperature = true;
  EXPECT_EQ(alarms(), 0x0010u);
}

TEST_F(GivEnergyLvCauses, ChargeOverTemperatureRaisesBit5) {
  causes().charge_over_temperature = true;
  EXPECT_EQ(alarms(), 0x0020u);
}

TEST_F(GivEnergyLvCauses, DischargeUnderTemperatureRaisesBit6) {
  causes().discharge_under_temperature = true;
  EXPECT_EQ(alarms(), 0x0040u);
}

TEST_F(GivEnergyLvCauses, ChargeUnderTemperatureRaisesBit7) {
  causes().charge_under_temperature = true;
  EXPECT_EQ(alarms(), 0x0080u);
}

TEST_F(GivEnergyLvCauses, EveryCauseTogether) {
  causes().discharge_over_current = true;
  causes().discharge_over_temperature = true;
  causes().charge_over_temperature = true;
  causes().discharge_under_temperature = true;
  causes().charge_under_temperature = true;
  EXPECT_EQ(alarms(), 0x00F1u) << "bit 1 has no cause behind it and must stay clear";
}

// A battery module that doesn't decode causes leaves them clear, and no cause bit is guessed from
// the temperatures.
TEST_F(GivEnergyLvCauses, NoCauseBitsWithoutAReportedCause) {
  datalayer.aggregate.temperature_min_dC = -150;
  datalayer.aggregate.temperature_max_dC = 650;
  EXPECT_EQ(alarms(), 0u);
  datalayer.aggregate.max_charge_current_dA = 0;
  datalayer.aggregate.max_discharge_current_dA = 0;
  EXPECT_EQ(alarms() & 0x00F3, 0u);
}

// The stopping behaviour stays as it was: a stop with no voltage cause zeroes the limit and still
// raises bit 2 (or 3), so the DSP's bound drops to a hard 0, not the 1 A that HR26 = 0 alone
// leaves. A real GivEnergy BMS would send the cause bit alone (0x0010, 0x0020, ... and 0x00C0 for
// the cold pack). This is the test that flips with kVoltageBitsForEveryStop.
TEST_F(GivEnergyLvCauses, HardStopBitsAlsoGoOutForStopsWithoutAVoltageCause) {
  struct Case {
    bool DATALAYER_BMS_PROTECTION_TYPE::* cause;
    bool DATALAYER_BMS_PROTECTION_TYPE::* second_cause;
    bool stops_charge;
    bool stops_discharge;
    uint16_t expected;
  };
  using P = DATALAYER_BMS_PROTECTION_TYPE;
  const Case cases[] = {
      {&P::discharge_over_current, nullptr, false, true, 0x0009},
      {&P::discharge_over_temperature, nullptr, false, true, 0x0018},
      {&P::charge_over_temperature, nullptr, true, false, 0x0024},
      {&P::discharge_under_temperature, nullptr, false, true, 0x0048},
      {&P::charge_under_temperature, nullptr, true, false, 0x0084},
      {&P::charge_under_temperature, &P::discharge_under_temperature, true, true, 0x00CC},  // a cold pack
      {nullptr, nullptr, true, false, 0x0004},  // a BMS that doesn't say why: as before
      {nullptr, nullptr, false, true, 0x0008},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.expected);
    causes() = P{};
    if (c.cause) {
      causes().*c.cause = true;
    }
    if (c.second_cause) {
      causes().*c.second_cause = true;
    }
    datalayer.aggregate.max_charge_current_dA = c.stops_charge ? 0 : 800;
    datalayer.aggregate.max_discharge_current_dA = c.stops_discharge ? 0 : 800;
    EXPECT_EQ(alarms(), c.expected);
  }
}

TEST_F(GivEnergyLvCauses, CausesGoOutBesideTheVoltageBits) {
  causes().charge_over_temperature = true;
  datalayer.aggregate.max_charge_current_dA = 0;
  EXPECT_EQ(alarms(), 0x0024u);
  datalayer.aggregate.max_charge_current_dA = 800;
  datalayer.aggregate.max_discharge_current_dA = 0;
  EXPECT_EQ(alarms(), 0x0028u);
}

TEST_F(GivEnergyLvCauses, CausesGoOutOnAFault) {
  causes().discharge_over_current = true;
  set_event(EVENT_DUMMY_ERROR, 0);
  ASSERT_EQ(datalayer.system.status.system_status, FAULT);
  EXPECT_EQ(alarms() & 0x00F3, 0x0001u);
}

// At 100% SoC with the BMS still allowing charge, bit 2 stays clear, and a cause still goes out.
TEST_F(GivEnergyLvCauses, FullSocKeepsBit2ClearButNotTheCause) {
  datalayer.aggregate.reported_soc = 10000;
  datalayer.aggregate.max_charge_current_dA = 0;
  datalayer.battery.status.bms_max_charge_power_W = 13650;
  causes().discharge_under_temperature = true;
  EXPECT_EQ(alarms(), 0x0040u);
}

// The safety layer's pack voltage checks are voltage causes for bits 2 and 3. They zero the limit
// in the same pass, so before this change they already raised the bits through the zero limit.
TEST_F(GivEnergyLvCauses, PackVoltageEventsAreVoltageCauses) {
  set_event(EVENT_BATTERY_OVERVOLTAGE, 600);
  EXPECT_EQ(alarms(), 0x0004u);
  clear_event(EVENT_BATTERY_OVERVOLTAGE);
  set_event(EVENT_BATTERY_UNDERVOLTAGE, 450);
  EXPECT_EQ(alarms(), 0x0008u);
  clear_event(EVENT_BATTERY_UNDERVOLTAGE);
  EXPECT_EQ(alarms(), 0u);
}

// The safety layer's cell voltage events raise bits 2 and 3 themselves. They too come with a zero
// limit, so the "any stop" rule already covers them; here the limits stay open, so only the event
// itself can raise the bit.
TEST_F(GivEnergyLvCauses, CellOverVoltageEventRaisesBit2Directly) {
  set_event(EVENT_CELL_OVER_VOLTAGE, 0);
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.alarms, 0x0004u);
  EXPECT_EQ(s.charge_limit_cA, 8000);
  clear_event(EVENT_CELL_OVER_VOLTAGE);
  EXPECT_EQ(alarms(), 0u);
}

TEST_F(GivEnergyLvCauses, CellUnderVoltageEventRaisesBit3Directly) {
  set_event(EVENT_CELL_UNDER_VOLTAGE, 0);
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.alarms, 0x0008u);
  EXPECT_EQ(s.discharge_limit_cA, 8000);
  clear_event(EVENT_CELL_UNDER_VOLTAGE);
  EXPECT_EQ(alarms(), 0u);
}

// A second pack on the DC link reports its own causes; one held off the link doesn't count.
TEST_F(GivEnergyLvCauses, AJoinedSecondPackReportsItsCausesToo) {
  battery2 = new TestFakeBattery(&datalayer.battery2, CAN_Interface::CAN_NATIVE);
  datalayer.battery2.status.bms_protection.charge_over_temperature = true;
  datalayer.system.status.battery2_allowed_contactor_closing = true;
  EXPECT_EQ(alarms(), 0x0020u);
  datalayer.system.status.battery2_allowed_contactor_closing = false;
  EXPECT_EQ(alarms(), 0u);
}

TEST_F(GivEnergyLvCauses, AJoinedSecondPacksUnderVoltageRaisesBit3) {
  battery2 = new TestFakeBattery(&datalayer.battery2, CAN_Interface::CAN_NATIVE);
  datalayer.system.status.battery2_allowed_contactor_closing = true;
  set_event(EVENT_BATTERY_UNDERVOLTAGE, 450, 2);
  EXPECT_EQ(alarms(), 0x0008u);
}

TEST_F(GivEnergyLvCauses, CauseBitsAppearOnTheWire) {
  causes().charge_over_temperature = true;
  causes().discharge_over_current = true;
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  ASSERT_EQ(port.tx.size(), 61u);
  EXPECT_EQ(port.tx[3 + 40], 0x00);  // HR20 = 0x0021
  EXPECT_EQ(port.tx[3 + 41], 0x21);
}

// ---- 100% SoC ----
//
// At 100% SoC the safety layer zeroes the charge limit (EVENT_BATTERY_FULL). The G3 stops charging
// 30 s after HR21 reads 100 on its own, so that alone sends HR26 = 0 without HR20 bit 2. Bit 2
// still goes out for a fault, the user's ceiling, an over-voltage the safety layer sees, and a BMS
// that stops charging itself.

namespace {

class GivEnergyLvFullSoc : public GivEnergyLvInverter {
 protected:
  void SetUp() override {
    GivEnergyLvInverter::SetUp();
    init_events();
    reset_all_events();
    datalayer.aggregate.voltage_dV = 546;
    datalayer.aggregate.reported_soc = 10000;                 // HR21 = 100
    datalayer.aggregate.max_charge_current_dA = 0;            // the safety layer's "battery full" rule
    datalayer.aggregate.cell_max_voltage_mV = 3445;           // a full LFP pack at rest
    datalayer.battery.status.bms_max_charge_power_W = 13650;  // the BMS itself still allows 25 A
  }
  void TearDown() override {
    reset_all_events();
    delete battery2;
    battery2 = nullptr;
  }
  // A second pack on the DC link whose own BMS still allows charge.
  static void join_second_pack() {
    battery2 = new TestFakeBattery(&datalayer.battery2, CAN_Interface::CAN_NATIVE);
    datalayer.system.status.battery2_allowed_contactor_closing = true;
    datalayer.battery2.status.bms_max_charge_power_W = 13650;
  }

  static uint16_t hr(const std::vector<uint8_t>& reply, int index) {
    return static_cast<uint16_t>(reply[3 + 2 * index] << 8 | reply[3 + 2 * index + 1]);
  }
};

}  // namespace

TEST_F(GivEnergyLvFullSoc, AFullSocAloneStopsChargeWithoutTheAlarm) {
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.soc_pct, 100);
  EXPECT_EQ(s.charge_limit_cA, 0);
  EXPECT_EQ(s.discharge_limit_cA, 8000);
  EXPECT_EQ(s.alarms, 0u);
}

TEST_F(GivEnergyLvFullSoc, TheAlarmStillComesAtTheUserCeiling) {
  datalayer.battery_settings.user_set_voltage_limits_active = true;
  datalayer.battery_settings.max_user_set_charge_voltage_dV = 547;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0u);
  datalayer.battery_settings.max_user_set_charge_voltage_dV = 546;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0x0004u);
}

TEST_F(GivEnergyLvFullSoc, TheAlarmStillComesWhenTheBmsStopsCharging) {
  datalayer.battery.status.bms_max_charge_power_W = 0;  // charge disabled, or its limits went stale
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0x0004u);
}

TEST_F(GivEnergyLvFullSoc, TheAlarmStillComesWhenTheBmsReportsFull) {
  datalayer.battery.status.bms_reports_full = true;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0x0004u);
}

TEST_F(GivEnergyLvFullSoc, TheAlarmStillComesForAPackOverVoltage) {
  set_event(EVENT_BATTERY_OVERVOLTAGE, 600);
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0x0004u);
  clear_event(EVENT_BATTERY_OVERVOLTAGE);
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0u);
}

TEST_F(GivEnergyLvFullSoc, TheAlarmStillComesForACellOverVoltage) {
  set_event(EVENT_CELL_OVER_VOLTAGE, 0);
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0x0004u);
}

TEST_F(GivEnergyLvFullSoc, TheAlarmStillComesForACellOverVoltageOnAJoinedSecondPack) {
  join_second_pack();
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0u);
  set_event(EVENT_CELL_OVER_VOLTAGE, 0, 2);
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0x0004u);
}

TEST_F(GivEnergyLvFullSoc, TheAlarmStillComesWhenAJoinedSecondPacksBmsStopsCharging) {
  join_second_pack();
  datalayer.battery2.status.bms_max_charge_power_W = 0;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0x0004u);
}

TEST_F(GivEnergyLvFullSoc, ASecondPackOffTheLinkIsIgnored) {
  join_second_pack();
  datalayer.system.status.battery2_allowed_contactor_closing = false;
  datalayer.battery2.status.bms_max_charge_power_W = 0;
  set_event(EVENT_CELL_OVER_VOLTAGE, 0, 2);
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0u);
}

TEST_F(GivEnergyLvFullSoc, TheAlarmStillComesOnAFault) {
  set_event(EVENT_DUMMY_ERROR, 0);
  ASSERT_EQ(datalayer.system.status.system_status, FAULT);
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().alarms, 0x000Cu);
}

// The test goes by HR21, the SoC the inverter sees: 99.99% sends 99, and a zero charge limit there
// is not the "battery full" rule, so it raises bit 2 as before.
TEST_F(GivEnergyLvFullSoc, BelowAFullHr21AZeroChargeLimitStillRaisesTheAlarm) {
  datalayer.aggregate.reported_soc = 9999;
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.soc_pct, 99);
  EXPECT_EQ(s.alarms, 0x0004u);
}

// A full pack that the BMS lets charge but the inverter isn't charging: nothing changes.
TEST_F(GivEnergyLvFullSoc, AChargeLimitAtFullSocRaisesNothing) {
  datalayer.aggregate.max_charge_current_dA = 250;
  const auto s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.charge_limit_cA, 2500);
  EXPECT_EQ(s.alarms, 0u);
}

// The DSP skips its full block and its BMS power limits if HR19 bits 0 and 1 are both clear, and
// HR15 bit 0 cancels the block. Without bit 2 at 100% the module relies on both.
TEST_F(GivEnergyLvFullSoc, Hr15StaysClearAndHr19KeepsBit0Or1OnTheWire) {
  for (int16_t current_dA : {-50, 0, 1, 157}) {
    SCOPED_TRACE(current_dA);
    datalayer.aggregate.current_dA = current_dA;
    FakeSerial port;
    GivEnergyLvRs485Inverter inverter(port);
    inverter.update_values();
    port.feed(kHrPoll);
    inverter.receive();
    set_millis64(millis64() + 75);
    inverter.receive();
    ASSERT_EQ(port.tx.size(), 61u);
    EXPECT_EQ(hr(port.tx, 15), 0u);
    EXPECT_NE(hr(port.tx, 19) & 0x0003, 0u);
    EXPECT_EQ(hr(port.tx, 20), 0u);
    EXPECT_EQ(hr(port.tx, 21), 100u);
    EXPECT_EQ(hr(port.tx, 26), 0u);
  }
}

TEST_F(GivEnergyLvInverter, FaultAlarmBitsAppearOnTheWire) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  datalayer.system.status.system_status = FAULT;
  inverter.update_values();
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  ASSERT_EQ(port.tx.size(), 61u);
  EXPECT_EQ(port.tx[3 + 40], 0x00);  // HR20 = 0x000C: over- and under-voltage alarms
  EXPECT_EQ(port.tx[3 + 41], 0x0C);
}

// The snapshot alone has no memory, so exactly zero gives the start value, direction 3. A real
// GivEnergy battery never sends direction 1 (idle) or 0.
TEST_F(GivEnergyLvInverter, StatusBitsFollowTheCurrent) {
  datalayer.aggregate.current_dA = -1;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().status, 0x00CF);
  datalayer.aggregate.current_dA = 50;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().status, 0x00CE);
  datalayer.aggregate.current_dA = 0;
  EXPECT_EQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().status, 0x00CF);
}

// HR19's direction bits as update_values() sends them: 2 charging, 3 discharging, and at exactly
// zero the last non-zero direction, or 3 before any non-zero current since start.
TEST_F(GivEnergyLvInverter, ZeroCurrentAtStartReportsDischarging) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  datalayer.aggregate.current_dA = 0;
  inverter.update_values();
  EXPECT_EQ(inverter.snapshot().status, 0x00CF);
}

TEST_F(GivEnergyLvInverter, ZeroCurrentAfterChargingKeepsCharging) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  datalayer.aggregate.current_dA = 1;  // 0.1 A: no deadband
  inverter.update_values();
  EXPECT_EQ(inverter.snapshot().status, 0x00CE);
  datalayer.aggregate.current_dA = 0;
  inverter.update_values();
  EXPECT_EQ(inverter.snapshot().status, 0x00CE);
  inverter.update_values();
  EXPECT_EQ(inverter.snapshot().status, 0x00CE);
}

TEST_F(GivEnergyLvInverter, ZeroCurrentAfterDischargingKeepsDischarging) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  datalayer.aggregate.current_dA = 50;
  inverter.update_values();
  ASSERT_EQ(inverter.snapshot().status, 0x00CE);
  datalayer.aggregate.current_dA = -1;
  inverter.update_values();
  EXPECT_EQ(inverter.snapshot().status, 0x00CF);
  datalayer.aggregate.current_dA = 0;
  inverter.update_values();
  EXPECT_EQ(inverter.snapshot().status, 0x00CF);
}

// The held direction reaches the wire, and every other HR19 bit stays as it was.
TEST_F(GivEnergyLvInverter, HeldDirectionGoesOutInHr19) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  datalayer.aggregate.current_dA = 80;
  inverter.update_values();
  datalayer.aggregate.current_dA = 0;
  inverter.update_values();
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  ASSERT_EQ(port.tx.size(), 61u);
  EXPECT_EQ(port.tx[3 + 38], 0x00);  // HR19 = 0x00CE
  EXPECT_EQ(port.tx[3 + 39], 0xCE);
}

TEST_F(GivEnergyLvInverter, UnitsMatchTheWire) {
  datalayer.aggregate.voltage_dV = 562;
  datalayer.aggregate.current_dA = -123;
  datalayer.aggregate.reported_soc = 9700;
  datalayer.aggregate.reported_total_capacity_Wh = 32000;  // the Fogstar
  datalayer.aggregate.reported_remaining_capacity_Wh = 16000;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.voltage_cV, 5620);
  EXPECT_EQ(s.pack_voltage_mV, 56200);
  EXPECT_EQ(s.current_cA, -1230);
  EXPECT_EQ(s.current_mA, -12300);
  EXPECT_EQ(s.soc_pct, 97);
  EXPECT_EQ(s.block2_soc_pct, 97);
  // The Growatt battery module computes Wh = Ah x measured pack voltage, so converting back
  // uses that same measured voltage (562 dV = 56.2 V), not a fixed nominal one: 32000 Wh * 1000
  // / 562 dV = 56939 cAh.
  EXPECT_EQ(s.capacity_Ah, 569);
  EXPECT_EQ(s.full_capacity_cAh, 56939);
  EXPECT_EQ(s.design_capacity_cAh, 56939);
  EXPECT_EQ(s.remaining_cAh, 28469);
  EXPECT_EQ(s.firmware, 3022);
  EXPECT_STREQ(s.serial, "EM2026G001");

  // A round-numbers pack (33750 Wh at 54.0 V) so the expected cAh is exact.
  datalayer.aggregate.voltage_dV = 540;
  datalayer.aggregate.reported_total_capacity_Wh = 33750;
  const givenergy_lv::Snapshot s2 = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s2.full_capacity_cAh, 62500);
  EXPECT_EQ(s2.capacity_Ah, 625);
}

TEST_F(GivEnergyLvInverter, ReportsTheSerialFromTheSettings) {
  // Someone replacing a real GivEnergy battery keeps its serial, so GivTCP's entities carry over.
  user_selected_givenergy_lv_serial = "DX2319G000";
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  EXPECT_STREQ(inverter.snapshot().serial, "DX2319G000");
  port.feed(kHrPoll);
  inverter.receive();
  set_millis64(1075);
  inverter.receive();
  ASSERT_EQ(port.tx.size(), 61u);
  // HR5 to HR9, two characters each, as they are.
  const std::string hr5_to_hr9(port.tx.begin() + 3 + 10, port.tx.begin() + 3 + 20);
  EXPECT_EQ(hr5_to_hr9, "DX2319G000");
}

TEST_F(GivEnergyLvInverter, AnEmptySerialSettingReportsTheDefault) {
  user_selected_givenergy_lv_serial = "";
  EXPECT_STREQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().serial, "EM2026G001");
}

TEST_F(GivEnergyLvInverter, AnInvalidSerialSettingReportsTheDefault) {
  // The settings page refuses these; a value that got into NVM anyway mustn't reach the wire.
  for (const char* serial : {"DX2319G00", "DX2319G0001", "DX2319 000"}) {
    user_selected_givenergy_lv_serial = serial;
    EXPECT_STREQ(GivEnergyLvRs485Inverter::snapshot_from_datalayer().serial, "EM2026G001") << serial;
  }
}

TEST_F(GivEnergyLvInverter, FullCapacityNoLongerClampsAt16Bits) {
  datalayer.aggregate.voltage_dV = 512;
  datalayer.aggregate.reported_total_capacity_Wh = 64000;  // 625 Ah at 51.2 V: two Fogstar packs
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.capacity_Ah, 1250);
  EXPECT_EQ(s.full_capacity_cAh, 125000u);
}

// A Fogstar ECO: 314 Ah rated, 16780 Wh reported, at 95% health, in a 10 to 95% SOC window.
class GivEnergyLvCapacity : public GivEnergyLvInverter {
 protected:
  void SetUp() override {
    GivEnergyLvInverter::SetUp();
    datalayer.battery.info.rated_capacity_cAh = 31400;
    datalayer.aggregate.reported_total_capacity_Wh = 16780;
    datalayer.aggregate.voltage_dV = 534;
    datalayer.battery.status.soh_pptt = 9500;
    datalayer.battery.status.soh_available = true;
    datalayer.battery_settings.min_percentage = 1000;
    datalayer.battery_settings.max_percentage = 9500;
  }
};

TEST_F(GivEnergyLvCapacity, DesignAndCalibratedCapacityStayPutAsTheVoltageMoves) {
  datalayer.battery_settings.soc_scaling_active = true;
  datalayer.battery_settings.min_percentage = 0;
  datalayer.battery_settings.max_percentage = 10000;
  datalayer.battery.status.soh_pptt = 10000;
  givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.design_capacity_cAh, 31400u);
  EXPECT_EQ(s.full_capacity_cAh, 31400u);  // a 0 to 100% window is the same as scaling off
  EXPECT_EQ(s.capacity_Ah, 314);           // 16780 Wh * 1000 / 534 dV
  datalayer.aggregate.voltage_dV = 548;
  s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.design_capacity_cAh, 31400u);
  EXPECT_EQ(s.full_capacity_cAh, 31400u);
  EXPECT_EQ(s.capacity_Ah, 306);  // 16780 Wh * 1000 / 548 dV
}

TEST_F(GivEnergyLvCapacity, CalibratedCapacityIsRatedTimesHealthWithScalingOff) {
  datalayer.battery_settings.soc_scaling_active = false;
  givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.full_capacity_cAh, 29830u);  // 31400 * 95%
  EXPECT_EQ(s.design_capacity_cAh, 31400u);
  EXPECT_EQ(s.capacity_Ah, 314);
  datalayer.battery.status.soh_pptt = 10000;
  s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.full_capacity_cAh, 31400u);
  EXPECT_EQ(s.design_capacity_cAh, 31400u);
  EXPECT_EQ(s.capacity_Ah, 314);
}

TEST_F(GivEnergyLvCapacity, CalibratedCapacityIsRatedTimesHealthTimesTheWindowWithScalingOn) {
  datalayer.battery_settings.soc_scaling_active = true;
  givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.full_capacity_cAh, 25355u);  // 31400 * 95% * 85%
  EXPECT_EQ(s.design_capacity_cAh, 31400u);
  EXPECT_EQ(s.capacity_Ah, 314);
  datalayer.battery.status.soh_pptt = 10000;
  s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.full_capacity_cAh, 26690u);  // 31400 * 85%
  EXPECT_EQ(s.design_capacity_cAh, 31400u);
  EXPECT_EQ(s.capacity_Ah, 314);
}

TEST_F(GivEnergyLvCapacity, NoHealthReadingSendsCalibratedEqualToDesign) {
  datalayer.battery_settings.soc_scaling_active = false;
  datalayer.battery.status.soh_available = false;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.full_capacity_cAh, 31400u);
}

TEST_F(GivEnergyLvCapacity, SwitchingScalingAtRuntimeMovesOnlyTheCalibratedCapacity) {
  datalayer.battery_settings.soc_scaling_active = true;
  const givenergy_lv::Snapshot on = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  datalayer.battery_settings.soc_scaling_active = false;
  const givenergy_lv::Snapshot off = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(on.design_capacity_cAh, 31400u);
  EXPECT_EQ(off.design_capacity_cAh, 31400u);
  EXPECT_EQ(on.full_capacity_cAh, 25355u);
  EXPECT_EQ(off.full_capacity_cAh, 29830u);
  EXPECT_EQ(on.capacity_Ah, 314);
  EXPECT_EQ(off.capacity_Ah, 314);
}

TEST_F(GivEnergyLvCapacity, ABatteryWithoutARatedCapacityKeepsTheOldFigures) {
  datalayer.battery.info.rated_capacity_cAh = 0;
  datalayer.battery_settings.soc_scaling_active = false;
  datalayer.aggregate.reported_soc = 3000;
  datalayer.aggregate.reported_remaining_capacity_Wh = 8000;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.design_capacity_cAh, 31423u);
  EXPECT_EQ(s.full_capacity_cAh, 31423u);
  EXPECT_EQ(s.remaining_cAh, 14981u);  // 8000 Wh * 1000 / 534 dV
}

TEST_F(GivEnergyLvCapacity, ASecondPackKeepsTheOldFigures) {
  datalayer.system.info.configured_batteries = 2;
  datalayer.battery_settings.soc_scaling_active = false;
  datalayer.aggregate.reported_soc = 3000;
  datalayer.aggregate.reported_remaining_capacity_Wh = 8000;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.design_capacity_cAh, 31423u);
  EXPECT_EQ(s.full_capacity_cAh, 31423u);
  EXPECT_EQ(s.remaining_cAh, 14981u);
}

TEST_F(GivEnergyLvCapacity, RemainingCapacityIsCalibratedTimesTheSocWithScalingOff) {
  datalayer.battery_settings.soc_scaling_active = false;
  datalayer.battery.status.soh_pptt = 10000;
  datalayer.aggregate.reported_remaining_capacity_Wh = 8000;
  datalayer.aggregate.reported_soc = 3000;
  givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.remaining_cAh, 9420u);  // 31400 * 30%
  EXPECT_EQ(s.capacity_Ah, 314);
  datalayer.aggregate.reported_soc = 10000;
  s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.remaining_cAh, 31400u);
  EXPECT_EQ(s.remaining_cAh, s.full_capacity_cAh);
  EXPECT_EQ(s.capacity_Ah, 314);
}

TEST_F(GivEnergyLvCapacity, RemainingCapacityIsCalibratedTimesTheSocWithScalingOn) {
  datalayer.battery_settings.soc_scaling_active = true;
  datalayer.battery.status.soh_pptt = 10000;
  datalayer.aggregate.reported_remaining_capacity_Wh = 8000;
  datalayer.aggregate.reported_soc = 5000;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.remaining_cAh, 13345u);  // 31400 * 85% * 50%
  EXPECT_EQ(s.capacity_Ah, 314);
}

TEST_F(GivEnergyLvInverter, SubZeroTemperaturesStayNegative) {
  datalayer.aggregate.temperature_max_dC = -30;
  datalayer.aggregate.temperature_min_dC = -52;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.temperature_C, -3);
  const int16_t expected[5] = {-30, -52, -52, -30, -41};
  for (int i = 0; i < 5; i++) {
    EXPECT_EQ(s.sensor_temps_dC[i], expected[i]) << "sensor " << i;
  }
  EXPECT_EQ(s.temp_max_dC, -30);
  EXPECT_EQ(s.temp_min_dC, -52);
}

TEST_F(GivEnergyLvInverter, ReportedCellsPassThrough) {
  for (int i = 0; i < 16; i++) {
    datalayer.battery.status.cell_voltages_mV[i] = 3300 + i;
  }
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.cells_mV[0], 3300);
  EXPECT_EQ(s.cells_mV[15], 3315);
  EXPECT_EQ(s.cell_sum_mV, 16 * 3300 + 120);
}

TEST_F(GivEnergyLvInverter, MissingCellsAreFilledFromMinAndMax) {
  datalayer.aggregate.cell_max_voltage_mV = 3400;
  datalayer.aggregate.cell_min_voltage_mV = 3300;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  EXPECT_EQ(s.cells_mV[0], 3400);
  EXPECT_EQ(s.cells_mV[1], 3300);
  for (int i = 2; i < 16; i++) {
    EXPECT_EQ(s.cells_mV[i], 3350) << "cell " << i;
  }
  EXPECT_EQ(s.cell_sum_mV, 3400 + 3300 + 14 * 3350);
}

TEST_F(GivEnergyLvInverter, NoBatteryYetStillGivesInRangeValues) {
  datalayer.aggregate.cell_max_voltage_mV = 0;
  datalayer.aggregate.cell_min_voltage_mV = 0;
  datalayer.aggregate.max_charge_current_dA = 0;  // no battery limits yet either
  datalayer.aggregate.max_discharge_current_dA = 0;
  const givenergy_lv::Snapshot s = GivEnergyLvRs485Inverter::snapshot_from_datalayer();
  for (int i = 0; i < 16; i++) {
    EXPECT_GT(s.cells_mV[i], 2200) << "cell " << i;
    EXPECT_LT(s.cells_mV[i], 3700) << "cell " << i;
  }
  EXPECT_EQ(s.charge_limit_cA, 0);
  EXPECT_EQ(s.discharge_limit_cA, 0);
  EXPECT_EQ(s.cell_count, 16);
}

// ---- Restart request (HR4 = 1) ----
//
// A real GivEnergy BMS resets about 20 s after the inverter writes HR4 = 1, answering polls as
// usual until then, and an HR4 = 0 write cancels it. A G3 sends about ten such writes over 2.4 s.
// The module restarts the emulator after the same delay if the user accepts restarts from the
// inverter, and otherwise raises the declined event. Nothing in the replies changes before that.

namespace {

class GivEnergyLvRestart : public GivEnergyLvInverter {
 protected:
  void SetUp() override {
    GivEnergyLvInverter::SetUp();
    init_events();
    reset_all_events();
    user_selected_accept_inverter_reboot = false;
    datalayer.aggregate.voltage_dV = 520;
    datalayer.aggregate.reported_soc = 5000;
  }
  void TearDown() override {
    user_selected_accept_inverter_reboot = false;
    reset_all_events();
  }

  static std::vector<uint8_t> write(uint8_t device, uint16_t reg, uint16_t value) {
    return with_crc({device, 0x06, static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg & 0xFF),
                     static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value & 0xFF)});
  }

  // Feeds a request and returns whatever goes out after the turnaround. Takes 240 ms, a G3's
  // poll cycle.
  static std::vector<uint8_t> exchange(GivEnergyLvRs485Inverter& inverter, FakeSerial& port,
                                       const std::vector<uint8_t>& request) {
    port.tx.clear();
    port.feed(request);
    inverter.receive();
    set_millis64(millis64() + 75);
    inverter.receive();
    set_millis64(millis64() + 165);
    return port.tx;
  }

  // A G3's restart request: ten HR4 = 1 writes over 2.4 s, with the module's 1 s update running.
  static void burst(GivEnergyLvRs485Inverter& inverter, FakeSerial& port, uint8_t device = 1) {
    for (int i = 0; i < 10; i++) {
      exchange(inverter, port, write(device, 4, 1));
      if (i % 4 == 3) {
        inverter.update_values();
      }
    }
  }

  // Polls and updates once a second for the given number of seconds.
  static void run_s(GivEnergyLvRs485Inverter& inverter, FakeSerial& port, int seconds) {
    for (int s = 0; s < seconds; s++) {
      exchange(inverter, port, kHrPoll);
      set_millis64(millis64() + 760);
      inverter.update_values();
    }
  }

  static uint16_t hr(const std::vector<uint8_t>& reply, int index) {
    return static_cast<uint16_t>(reply[3 + 2 * index] << 8 | reply[3 + 2 * index + 1]);
  }

  // The limits and alarms of a normal mid-charge pack, in the snapshot and on the wire.
  static void expect_unchanged(GivEnergyLvRs485Inverter& inverter, FakeSerial& port) {
    EXPECT_EQ(inverter.snapshot().limit_cA, 9000);
    EXPECT_EQ(inverter.snapshot().charge_limit_cA, 8000);
    EXPECT_EQ(inverter.snapshot().discharge_limit_cA, 8000);
    EXPECT_EQ(inverter.snapshot().alarms, 0u);
    const auto reply = exchange(inverter, port, kHrPoll);
    ASSERT_EQ(reply.size(), 61u);
    EXPECT_EQ(hr(reply, 20), 0u);
    EXPECT_EQ(hr(reply, 25), 9000u);
    EXPECT_EQ(hr(reply, 26), 8000u);
    EXPECT_EQ(hr(reply, 27), 8000u);
    EXPECT_EQ(datalayer.system.status.system_status, ACTIVE);
  }

  static const EVENTS_STRUCT_TYPE& event(EVENTS_ENUM_TYPE e) { return *get_event_pointer(e); }
};

}  // namespace

TEST_F(GivEnergyLvRestart, OtherWritesChangeNothing) {
  user_selected_accept_inverter_reboot = true;
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  for (const auto& w : {write(1, 4, 0), write(1, 4, 2), write(1, 4, 0xFFFF), write(1, 1, 1), write(1, 2, 1),
                        write(1, 3, 1), write(1, 5, 1), write(7, 4, 1)}) {
    exchange(inverter, port, w);
    inverter.update_values();
  }
  run_s(inverter, port, 30);
  EXPECT_FALSE(inverter.restart_pending());
  EXPECT_EQ(inverter.restarts_requested(), 0u);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).state, EVENT_STATE_INACTIVE);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).state, EVENT_STATE_INACTIVE);
  expect_unchanged(inverter, port);
}

TEST_F(GivEnergyLvRestart, DeclinedRaisesTheEventOncePerBurstAndChangesNothing) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  burst(inverter, port);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).occurences, 1u);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).data, 1);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).state, EVENT_STATE_INACTIVE);
  EXPECT_FALSE(inverter.restart_pending());
  expect_unchanged(inverter, port);

  run_s(inverter, port, 60);
  EXPECT_EQ(inverter.restarts_requested(), 0u);
  expect_unchanged(inverter, port);
}

TEST_F(GivEnergyLvRestart, DeclinedIsRaisedAgainOnlyAfterAMinuteWithoutARequest) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  burst(inverter, port);
  run_s(inverter, port, 30);
  burst(inverter, port);  // within a minute of the last write: still the same request
  run_s(inverter, port, 57);
  burst(inverter, port);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).occurences, 1u);

  run_s(inverter, port, 61);
  burst(inverter, port);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).occurences, 2u);
  EXPECT_EQ(inverter.restarts_requested(), 0u);
}

TEST_F(GivEnergyLvRestart, AcceptedRestartsTwentySecondsAfterTheFirstWrite) {
  user_selected_accept_inverter_reboot = true;
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  const uint64_t first_write_ms = millis64();
  burst(inverter, port);
  EXPECT_TRUE(inverter.restart_pending());
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).occurences, 1u);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).data, 1);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).state, EVENT_STATE_INACTIVE);

  // Polls are answered as normal until the restart.
  while (millis64() + 1240 < first_write_ms + 20000) {
    run_s(inverter, port, 1);
    ASSERT_EQ(inverter.restarts_requested(), 0u) << "restarted " << (millis64() - first_write_ms) << " ms in";
    expect_unchanged(inverter, port);
  }
  set_millis64(first_write_ms + 19999);
  inverter.update_values();
  EXPECT_EQ(inverter.restarts_requested(), 0u);
  // Twenty seconds after the first write of the burst, not the last.
  set_millis64(first_write_ms + 20000);
  inverter.update_values();
  EXPECT_EQ(inverter.restarts_requested(), 1u);
  EXPECT_FALSE(inverter.restart_pending());

  // The restart takes a few seconds; nothing in the meantime asks for another.
  burst(inverter, port);
  run_s(inverter, port, 60);
  EXPECT_EQ(inverter.restarts_requested(), 1u);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).occurences, 1u);
}

TEST_F(GivEnergyLvRestart, Hr4ZeroCancelsAPendingRestart) {
  user_selected_accept_inverter_reboot = true;
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  burst(inverter, port);
  run_s(inverter, port, 10);
  ASSERT_TRUE(inverter.restart_pending());
  exchange(inverter, port, write(1, 4, 0));
  EXPECT_FALSE(inverter.restart_pending());
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).state, EVENT_STATE_INACTIVE);
  run_s(inverter, port, 60);
  EXPECT_EQ(inverter.restarts_requested(), 0u);
  expect_unchanged(inverter, port);

  // A later request starts afresh.
  const uint64_t first_write_ms = millis64();
  burst(inverter, port);
  set_millis64(first_write_ms + 19999);
  inverter.update_values();
  EXPECT_EQ(inverter.restarts_requested(), 0u);
  set_millis64(first_write_ms + 20000);
  inverter.update_values();
  EXPECT_EQ(inverter.restarts_requested(), 1u);
}

TEST_F(GivEnergyLvRestart, AWriteToAnySlotUpToSixAsksForIt) {
  user_selected_accept_inverter_reboot = true;
  for (uint8_t device = 0; device <= 6; device++) {
    reset_all_events();
    FakeSerial port;
    GivEnergyLvRs485Inverter inverter(port);
    inverter.update_values();
    exchange(inverter, port, write(device, 4, 1));
    EXPECT_TRUE(inverter.restart_pending()) << "device " << static_cast<int>(device);
    EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).data, device);
  }

  reset_all_events();
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  exchange(inverter, port, write(7, 4, 1));
  EXPECT_FALSE(inverter.restart_pending());
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_ACCEPTED).state, EVENT_STATE_INACTIVE);
}

TEST_F(GivEnergyLvRestart, AWriteToAnotherSlotIsDeclinedToo) {
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  exchange(inverter, port, write(6, 4, 1));
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).state, EVENT_STATE_ACTIVE);
  EXPECT_EQ(event(EVENT_INVERTER_REBOOT_DECLINED).data, 6);
}

TEST_F(GivEnergyLvRestart, ActsBeforeTheBatteryHasReported) {
  user_selected_accept_inverter_reboot = true;
  datalayer.battery.status.voltage_dV = 0;
  FakeSerial port;
  GivEnergyLvRs485Inverter inverter(port);
  inverter.update_values();
  const uint64_t first_write_ms = millis64();
  EXPECT_TRUE(exchange(inverter, port, write(1, 4, 1)).empty()) << "replied before the battery had reported";
  EXPECT_TRUE(inverter.restart_pending());
  set_millis64(first_write_ms + 20000);
  inverter.update_values();
  EXPECT_EQ(inverter.restarts_requested(), 1u);
}

TEST(GivEnergyLvEvents, AnAcceptedRestartIsInfo) {
  init_events();
  reset_all_events();
  EXPECT_STREQ(get_event_level_string(EVENT_INVERTER_REBOOT_ACCEPTED), "INFO");
  EXPECT_STREQ(get_event_level_string(EVENT_INVERTER_REBOOT_DECLINED), "WARNING");
}

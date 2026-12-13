#include <HardwareSerial.h>
#include <gtest/gtest.h>

#include <cstring>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "../Software/src/battery/BATTERIES.h"
#include "../Software/src/battery/GIVENERGY-LV-BATTERY.h"
#include "../Software/src/datalayer/datalayer.h"
#include "../Software/src/devboard/hal/hal.h"
#include "../Software/src/devboard/safety/safety.h"
#include "../Software/src/devboard/utils/events.h"
#include "../Software/src/devboard/utils/types.h"
#include "../Software/src/inverter/GIVENERGY-LV-FRAMES.h"

// Tests for the GivEnergy LV battery type: the class that runs the poller on Serial2. A fake
// battery built from build_reply answers what the class writes to the harness's Serial2.

namespace {

using givenergy_lv::Snapshot;

void fix_crc(std::vector<uint8_t>& frame) {
  const uint16_t crc = givenergy_lv::crc16(frame.data(), frame.size() - 2);
  frame[frame.size() - 2] = crc & 0xFF;
  frame[frame.size() - 1] = crc >> 8;
}

// The holding registers of a one pack stack: 3020 firmware, 52.48 V, 63 %, limits of 50 A and 80 A.
Snapshot holding_snapshot() {
  Snapshot s{};
  std::strcpy(s.serial, "pack000001");
  s.firmware = 3020;
  s.capacity_Ah = 100;
  s.status = 0x00CF;
  s.soc_pct = 63;
  s.voltage_cV = 5248;
  s.current_cA = 1500;
  s.temperature_C = 21;
  s.limit_cA = 9000;
  s.charge_limit_cA = 5000;
  s.discharge_limit_cA = 8000;
  return s;
}

// The pack's blocks 1 to 3. Every cell reads 3280 mV plus its index.
Snapshot pack_snapshot() {
  Snapshot s = holding_snapshot();
  const int16_t sensors[5] = {210, 205, 207, 211, 209};
  std::memcpy(s.sensor_temps_dC, sensors, sizeof(sensors));
  s.cell_count = 16;
  s.cycles = 120;
  s.pack_voltage_mV = 52480;
  s.cell_sum_mV = 52600;
  s.current_mA = 15000;
  s.full_capacity_cAh = 9800;
  s.design_capacity_cAh = 10000;
  s.remaining_cAh = 6174;
  s.block2_soc_pct = 63;
  for (int i = 0; i < 16; i++) {
    s.cells_mV[i] = 3280 + i;
  }
  s.temp_max_dC = 211;
  s.temp_min_dC = 205;
  s.cell_max_mV = 3295;
  s.cell_min_mV = 3280;
  return s;
}

// A fake battery on the far end of Serial2. Device 1 answers holding reads with the stack and
// block reads with its pack; devices 2 to 5 answer as empty slots. Each reply arrives 60 ms after
// the request.
class FakeBattery {
 public:
  bool answering = true;
  // HR15 as the battery sends it. The encoder always sends 0 there, so it is patched in.
  uint16_t hr15 = 0;
  Snapshot holding = holding_snapshot();
  Snapshot pack = pack_snapshot();

  void step(unsigned long now) {
    while (!line_.empty() && line_.front().first <= now) {
      Serial2.rx_buffer += line_.front().second;
      line_.pop_front();
    }
    const std::string& tx = Serial2.tx_buffer;
    while (tx.size() - read_ >= givenergy_lv::REQUEST_LEN) {
      std::vector<uint8_t> req(tx.begin() + read_, tx.begin() + read_ + givenergy_lv::REQUEST_LEN);
      read_ += givenergy_lv::REQUEST_LEN;
      if (!answering) {
        continue;
      }
      const uint8_t device = req[0];
      const bool holding_read = req[1] == 3;
      const bool is_pack = device == 1;
      req[0] = holding_read || is_pack ? 1 : 2;
      fix_crc(req);
      uint8_t reply[givenergy_lv::MAX_REPLY_LEN];
      const size_t len = givenergy_lv::build_reply(req.data(), holding_read || !is_pack ? holding : pack, reply);
      if (len == 0) {
        continue;
      }
      std::vector<uint8_t> frame(reply, reply + len);
      frame[0] = device;
      const uint16_t start = (req[2] << 8) | req[3];
      if (holding_read && start <= 15 && 3 + (15 - start) * 2 + 1 < len - 2) {
        frame[3 + (15 - start) * 2] = hr15 >> 8;
        frame[3 + (15 - start) * 2 + 1] = hr15 & 0xFF;
      }
      fix_crc(frame);
      line_.emplace_back(now + 60, std::string(frame.begin(), frame.end()));
    }
  }

 private:
  std::deque<std::pair<unsigned long, std::string>> line_;
  size_t read_ = 0;
};

class GivEnergyLvBatteryTest : public ::testing::Test {
 protected:
  void SetUp() override {
    datalayer = DataLayer();
    reset_all_events();
    init_hal();  // a new HAL, so no pin is left allocated by an earlier test
    Serial2.rx_buffer.clear();
    Serial2.tx_buffer.clear();
    now_ = 1000;
    set_millis64(now_);
    user_selected_givenergy_lv_topup = givenergy_lv::TopUpSettings();
  }
  void TearDown() override {
    Serial2.rx_buffer.clear();
    Serial2.tx_buffer.clear();
    user_selected_givenergy_lv_topup = givenergy_lv::TopUpSettings();
  }

  // Runs the battery and the fake battery for ms milliseconds, as the main loop would: transmit and
  // receive every millisecond, update_values once a second. still_alive counts down once a second,
  // as the safety layer does it.
  void run(GivEnergyLvBattery& battery, FakeBattery& fake, unsigned long ms) {
    const unsigned long end = now_ + ms;
    for (; now_ < end; now_++) {
      set_millis64(now_);
      battery.transmit_rs485(now_);
      fake.step(now_);
      battery.receive();
      if (now_ % 1000 == 0) {
        battery.update_values();
        if (datalayer.battery.status.CAN_battery_still_alive > 0) {
          datalayer.battery.status.CAN_battery_still_alive--;
        }
      }
    }
  }

  unsigned long now_ = 1000;
};

}  // namespace

TEST(GivEnergyLvBattery, AppearsInTheFactoryAndUsesRs485) {
  EXPECT_TRUE(battery_type_uses_rs485(BatteryType::GivEnergyLv));
  EXPECT_STREQ(name_for_battery_type(BatteryType::GivEnergyLv), GivEnergyLvBattery::Name);
  EXPECT_FALSE(battery_supports_chemistry_selection(BatteryType::GivEnergyLv));
  EXPECT_TRUE(battery_detects_capacity(BatteryType::GivEnergyLv));
  Battery* created = create_battery(BatteryType::GivEnergyLv);
  ASSERT_NE(created, nullptr);
  EXPECT_NE(dynamic_cast<GivEnergyLvBattery*>(created), nullptr);
}

TEST_F(GivEnergyLvBatteryTest, SetupSetsLfpAndTheBatterysOwnCellLimits) {
  GivEnergyLvBattery battery;
  battery.setup();
  EXPECT_EQ(datalayer.battery.info.chemistry, battery_chemistry_enum::LFP);
  EXPECT_EQ(datalayer.battery.info.max_cell_voltage_mV, 3701);
  EXPECT_EQ(datalayer.battery.info.min_cell_voltage_mV, 2199);
  EXPECT_EQ(datalayer.battery.info.max_cell_voltage_deviation_mV, 500);
  EXPECT_STREQ(datalayer.system.info.battery_protocol, GivEnergyLvBattery::Name);
  EXPECT_FALSE(datalayer.system.status.battery_allows_contactor_closing);
}

TEST_F(GivEnergyLvBatteryTest, NoCellEventBeforeTheFirstPackIsRead) {
  // The datalayer starts both cell values at 3700 mV. The safety layer checks battery 1's cells
  // from boot, so those starting values must sit inside the limits setup sets.
  datalayer.system.info.CPU_free_heap = 200000;  // keeps the low-heap check quiet
  GivEnergyLvBattery battery_under_test;
  battery_under_test.setup();
  Battery* const saved = battery;
  battery = &battery_under_test;
  FakeBattery fake;
  fake.answering = false;
  for (int second = 0; second < 5; second++) {
    run(battery_under_test, fake, 1000);
    update_machineryprotection(now_);
  }
  battery = saved;
  EXPECT_EQ(datalayer.battery.status.cell_max_voltage_mV, 3700);
  EXPECT_EQ(datalayer.battery.status.cell_min_voltage_mV, 3700);
  EXPECT_NE(get_event_pointer(EVENT_CELL_OVER_VOLTAGE)->state, EVENT_STATE_ACTIVE);
  EXPECT_NE(get_event_pointer(EVENT_CELL_UNDER_VOLTAGE)->state, EVENT_STATE_ACTIVE);
}

TEST_F(GivEnergyLvBatteryTest, PollsAndFillsTheDatalayer) {
  GivEnergyLvBattery battery;
  battery.setup();
  FakeBattery fake;
  run(battery, fake, 10000);

  EXPECT_TRUE(datalayer.system.status.battery_allows_contactor_closing);
  EXPECT_EQ(datalayer.battery.status.voltage_dV, 524);
  EXPECT_EQ(datalayer.battery.status.real_soc, 6300);
  EXPECT_EQ(datalayer.battery.status.max_charge_current_dA, 500);
  EXPECT_EQ(datalayer.battery.status.max_discharge_current_dA, 800);
  EXPECT_EQ(datalayer.battery.status.current_dA, 150);
  EXPECT_EQ(datalayer.battery.info.number_of_cells, 16);
  EXPECT_EQ(datalayer.battery.status.cell_max_voltage_mV, 3295);
  EXPECT_EQ(datalayer.battery.status.cell_min_voltage_mV, 3280);
  EXPECT_EQ(datalayer.battery.info.max_design_voltage_dV, givenergy_lv::PROVISIONAL_DAILY_DV);
  EXPECT_EQ(datalayer.battery.info.min_design_voltage_dV, givenergy_lv::MIN_DESIGN_VOLTAGE_DV);
  EXPECT_EQ(datalayer.battery.status.CAN_battery_still_alive, CAN_STILL_ALIVE);
}

TEST_F(GivEnergyLvBatteryTest, NoContactorClosingBeforeTheFirstHoldingReply) {
  GivEnergyLvBattery battery;
  battery.setup();
  FakeBattery fake;
  fake.answering = false;
  run(battery, fake, 10000);
  EXPECT_FALSE(datalayer.system.status.battery_allows_contactor_closing);
  // Never refreshed: the datalayer's starting value less one a second for 10 s.
  EXPECT_EQ(datalayer.battery.status.CAN_battery_still_alive, CAN_STILL_ALIVE - 1 - 10);
}

TEST_F(GivEnergyLvBatteryTest, AliveCounterFollowsReplies) {
  GivEnergyLvBattery battery;
  battery.setup();
  FakeBattery fake;
  run(battery, fake, 5000);
  ASSERT_EQ(datalayer.battery.status.CAN_battery_still_alive, CAN_STILL_ALIVE);

  fake.answering = false;
  run(battery, fake, 10000);
  const uint8_t after_silence = datalayer.battery.status.CAN_battery_still_alive;
  EXPECT_LT(after_silence, CAN_STILL_ALIVE - 8);
  EXPECT_GT(after_silence, CAN_STILL_ALIVE - 12);

  fake.answering = true;
  run(battery, fake, 3000);
  EXPECT_GE(datalayer.battery.status.CAN_battery_still_alive, CAN_STILL_ALIVE - 1);
}

TEST_F(GivEnergyLvBatteryTest, NothingButReadsOnTheWire) {
  GivEnergyLvBattery battery;
  battery.setup();
  FakeBattery fake;
  run(battery, fake, 10 * 60 * 1000);

  const std::string& tx = Serial2.tx_buffer;
  ASSERT_GT(tx.size(), 0u);
  ASSERT_EQ(tx.size() % givenergy_lv::REQUEST_LEN, 0u);
  for (size_t i = 0; i < tx.size(); i += givenergy_lv::REQUEST_LEN) {
    const uint8_t fc = static_cast<uint8_t>(tx[i + 1]);
    ASSERT_TRUE(fc == 3 || fc == 4) << "frame at byte " << i << " has function code " << int(fc);
  }
}

TEST_F(GivEnergyLvBatteryTest, FailedRs485BeginLeavesSerial2Alone) {
  // Something else already holds the RS485 receive pin, so rs485_begin fails.
  ASSERT_TRUE(esp32hal->alloc_pins("Other", esp32hal->RS485_RX_PIN()));
  GivEnergyLvBattery battery;
  battery.setup();
  EXPECT_EQ(get_event_pointer(EVENT_GPIO_CONFLICT)->state, EVENT_STATE_ACTIVE);

  FakeBattery fake;
  run(battery, fake, 10000);
  EXPECT_TRUE(Serial2.tx_buffer.empty());
  EXPECT_FALSE(datalayer.system.status.battery_allows_contactor_closing);
}

TEST_F(GivEnergyLvBatteryTest, ChargeVoltageComesFromTheTopUp) {
  GivEnergyLvBattery battery;
  battery.setup();
  FakeBattery fake;
  run(battery, fake, 10000);
  EXPECT_EQ(datalayer.battery.info.max_design_voltage_dV, 560);
  EXPECT_EQ(battery.topup_state(), givenergy_lv::TopUpState::Idle);
  EXPECT_FALSE(battery.topup_requested());
  EXPECT_EQ(battery.topup_hours_until_due(), 7u * 24u);

  // The battery asks for a full charge (HR15 bit 0).
  fake.hr15 = 0x0001;
  run(battery, fake, 5000);
  EXPECT_TRUE(battery.topup_requested());
  EXPECT_EQ(battery.topup_state(), givenergy_lv::TopUpState::Charging);
  EXPECT_EQ(battery.topup_reason(), givenergy_lv::TopUpReason::BatteryRequest);
  EXPECT_EQ(datalayer.battery.info.max_design_voltage_dV, 568);
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_START)->occurences, 1);

  // The pack's remaining capacity reaches its full capacity: the latch counts as full.
  fake.pack.remaining_cAh = fake.pack.full_capacity_cAh;
  run(battery, fake, 5000);
  EXPECT_EQ(battery.topup_state(), givenergy_lv::TopUpState::Holding);
  EXPECT_EQ(battery.topup_hours_since_full(), 0u);
}

TEST_F(GivEnergyLvBatteryTest, ChargeVoltageFollowsTheUserSettings) {
  user_selected_givenergy_lv_topup.daily_dV = 552;
  user_selected_givenergy_lv_topup.topup_dV = 565;
  user_selected_givenergy_lv_topup.every_days = 3;
  GivEnergyLvBattery battery;
  battery.setup();
  FakeBattery fake;
  run(battery, fake, 10000);
  EXPECT_EQ(datalayer.battery.info.max_design_voltage_dV, 552);
  EXPECT_EQ(battery.topup_hours_until_due(), 3u * 24u);

  fake.hr15 = 0x0001;
  run(battery, fake, 5000);
  ASSERT_EQ(battery.topup_state(), givenergy_lv::TopUpState::Charging);
  EXPECT_EQ(datalayer.battery.info.max_design_voltage_dV, 565);
}

TEST_F(GivEnergyLvBatteryTest, OverVoltageAlarmCountsAsFull) {
  GivEnergyLvBattery battery;
  battery.setup();
  FakeBattery fake;
  fake.hr15 = 0x0001;
  run(battery, fake, 5000);
  ASSERT_EQ(battery.topup_state(), givenergy_lv::TopUpState::Charging);
  fake.holding.alarms = 0x0004;
  run(battery, fake, 5000);
  EXPECT_EQ(battery.topup_state(), givenergy_lv::TopUpState::Holding);
}

TEST_F(GivEnergyLvBatteryTest, NoTopUpWithoutBatteryData) {
  GivEnergyLvBattery battery;
  battery.setup();
  // The battery never answers: 8 days of update_values, once a minute.
  for (unsigned long minute = 1; minute <= 8UL * 24 * 60; minute++) {
    set_millis64(now_ + minute * 60000UL);
    battery.update_values();
  }
  EXPECT_EQ(battery.topup_state(), givenergy_lv::TopUpState::Idle);
  EXPECT_EQ(battery.topup_hours_since_full(), 0u);
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_START)->occurences, 0);
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_TIMEOUT)->occurences, 0);
  EXPECT_NE(get_event_pointer(EVENT_TOPUP_TIMEOUT)->state, EVENT_STATE_ACTIVE);
}

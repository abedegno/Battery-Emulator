#ifndef GIVENERGY_LV_BATTERY_H
#define GIVENERGY_LV_BATTERY_H

#include <stdint.h>

#include "GIVENERGY-LV-HTML.h"
#include "GIVENERGY-LV-MAPPING.h"
#include "GIVENERGY-LV-POLLER.h"
#include "GIVENERGY-LV-SETTINGS.h"
#include "GIVENERGY-LV-TOPUP.h"
#include "RS485Battery.h"

// A GivEnergy LV battery, or a stack of up to five packs, read over its RS485 link on Serial2. The
// packs are read at device addresses 1 to 5, so a sixth pack is not seen. It only ever sends read
// requests, so it never changes anything in the battery. The current limits it reports come from
// the battery itself, except that both are 0 until every pack has been read and found on firmware
// 3022, which is required, and the charge limit is 0 after a top-up until the charge voltage has
// stepped back down to the daily voltage or for an hour. The battery switches its own MOSFETs.
//
// The 60 second pack scan, and the 56.0 V daily charge voltage the defaults started from, were taken
// from givbridge (open-giv/givbridge, MIT licence), with thanks.
class GivEnergyLvBattery : public RS485Battery {
 public:
  GivEnergyLvBattery() = default;
  // The status page renderer holds a reference to its battery, so a copy would point at the wrong one.
  GivEnergyLvBattery(const GivEnergyLvBattery&) = delete;
  GivEnergyLvBattery& operator=(const GivEnergyLvBattery&) = delete;

  void setup() override;
  void update_values() override;
  void transmit_rs485(unsigned long now_ms) override;
  void receive() override;
  // Not "via RS485": that is the name of inverter type 27, which makes the emulator act as one.
  static constexpr const char* Name = "GivEnergy LV battery polled over RS485";
  BatteryHtmlRenderer& get_status_renderer() override { return renderer; }

  // The top-up controller's state, for the status page.
  givenergy_lv::TopUpState topup_state() const { return topup.state(); }
  givenergy_lv::TopUpReason topup_reason() const { return topup.reason(); }
  uint32_t topup_hours_since_full() const { return topup.hours_since_full(); }
  uint32_t topup_hours_until_due() const { return topup.hours_until_due(user_selected_givenergy_lv_topup); }
  // True while the battery asks for a full charge (HR15 bit 0, from firmware 3018).
  bool topup_requested() const { return topup_request; }
  // False when every_days is 0, so the schedule never starts a top-up.
  bool topup_schedule_on() const { return user_selected_givenergy_lv_topup.every_days != 0; }
  // True while the battery reports full (see givenergy_lv::FullRule).
  bool reports_full() const { return full_rule.full(); }
  // True while charging is paused after a top-up (see TopUp::charge_paused).
  bool topup_charge_paused() const { return topup.charge_paused(); }
  // The charge voltage sent now, in dV.
  uint16_t charge_voltage_dV() const { return charge_voltage; }
  // What the poller has read, for the status page.
  const givenergy_lv::Poller& poller_state() const { return poller; }

 private:
  // The battery protects a cell above 3700 mV and below 2200 mV. These limits sit one step beyond
  // that, so Battery-Emulator's checks (cell max >= limit, cell min <= limit) never act before the
  // battery does. They also keep the datalayer's 3700 mV starting values from raising a cell event
  // before the first pack has been read. No cell imbalance protection is known for the battery,
  // so the deviation allowed is wide enough not to act first.
  static constexpr uint16_t MAX_CELL_VOLTAGE_MV = 3701;
  static constexpr uint16_t MIN_CELL_VOLTAGE_MV = 2199;
  static constexpr uint16_t MAX_CELL_DEVIATION_MV = 500;

  givenergy_lv::Poller poller;
  // The charge voltage comes from the top-up controller, with the settings in
  // user_selected_givenergy_lv_topup, read each second.
  givenergy_lv::TopUp topup;
  // The one full signal for the top-up, bms_reports_full and the state of charge cap.
  givenergy_lv::FullRule full_rule;
  bool topup_request = false;
  // False when rs485_begin failed: the module then never reads or writes Serial2.
  bool port_ready = false;
  uint16_t charge_voltage = givenergy_lv::DEFAULT_DAILY_DV;
  // The alive counter is refreshed only by a new good holding reply, so the state of charge,
  // voltage and limits cannot freeze while block reads alone still succeed.
  unsigned long holding_good_seen_ms = 0;
  GivEnergyLvHtmlRenderer renderer{*this};
};

#endif

#ifndef GIVENERGY_LV_BATTERY_H
#define GIVENERGY_LV_BATTERY_H

#include <stdint.h>

#include "GIVENERGY-LV-HTML.h"
#include "GIVENERGY-LV-MAPPING.h"
#include "GIVENERGY-LV-POLLER.h"
#include "GIVENERGY-LV-SETTINGS.h"
#include "GIVENERGY-LV-TOPUP.h"
#include "RS485Battery.h"

// A GivEnergy LV battery, or a stack of up to five, read over its RS485 link on Serial2. It only
// ever sends read requests, so it never changes anything in the battery, and every limit it
// reports comes from the battery itself. The battery switches its own MOSFETs.
class GivEnergyLvBattery : public RS485Battery {
 public:
  void setup();
  void update_values();
  void transmit_rs485(unsigned long now_ms);
  void receive();
  static constexpr const char* Name = "GivEnergy LV battery via RS485";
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
  bool topup_request = false;
  // False when rs485_begin failed: the module then never reads or writes Serial2.
  bool port_ready = false;
  uint32_t good_replies_seen = 0;
  GivEnergyLvHtmlRenderer renderer{*this};
};

#endif

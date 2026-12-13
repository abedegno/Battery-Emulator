#ifndef GIVENERGY_LV_BATTERY_H
#define GIVENERGY_LV_BATTERY_H

#include <stdint.h>

#include "GIVENERGY-LV-MAPPING.h"
#include "GIVENERGY-LV-POLLER.h"
#include "RS485Battery.h"

namespace givenergy_lv {

// The charge voltage sent to the inverter, 56.0 V. Provisional: plan 3 sets it, and Task 5
// replaces this with the top-up controller's charge voltage.
constexpr uint16_t PROVISIONAL_DAILY_DV = 560;

}  // namespace givenergy_lv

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

 private:
  // The battery's own cell protection, so that Battery-Emulator's checks never act before it does.
  // Over-voltage protection is at 3700 mV (givenergy-design research/battery-full-behaviour.md),
  // and the inverter accepts cells between 2200 and 3700 mV (bms-analysis
  // docs/07-emulator-implications.md). The firmware notes give no cell imbalance protection, so
  // the deviation allowed is wide enough not to act first.
  static constexpr uint16_t MAX_CELL_VOLTAGE_MV = 3700;
  static constexpr uint16_t MIN_CELL_VOLTAGE_MV = 2200;
  static constexpr uint16_t MAX_CELL_DEVIATION_MV = 500;

  givenergy_lv::Poller poller;
  // False when rs485_begin failed: Serial2 is then never touched again.
  bool port_ready = false;
  uint32_t good_replies_seen = 0;
};

#endif

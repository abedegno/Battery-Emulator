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
  // The battery protects a cell above 3700 mV and below 2200 mV. These limits sit one step beyond
  // that, so Battery-Emulator's checks (cell max >= limit, cell min <= limit) never act before the
  // battery does. They also keep the datalayer's 3700 mV starting values from raising a cell event
  // before the first pack has been read. No cell imbalance protection is known for the battery,
  // so the deviation allowed is wide enough not to act first.
  static constexpr uint16_t MAX_CELL_VOLTAGE_MV = 3701;
  static constexpr uint16_t MIN_CELL_VOLTAGE_MV = 2199;
  static constexpr uint16_t MAX_CELL_DEVIATION_MV = 500;

  givenergy_lv::Poller poller;
  // False when rs485_begin failed: the module then never reads or writes Serial2.
  bool port_ready = false;
  uint32_t good_replies_seen = 0;
};

#endif

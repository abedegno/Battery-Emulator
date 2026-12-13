#ifndef GIVENERGY_LV_MAPPING_H
#define GIVENERGY_LV_MAPPING_H

#include <stdint.h>

#include "../datalayer/datalayer.h"
#include "GIVENERGY-LV-POLLER.h"

// Turns what the poller has read from a GivEnergy LV battery into the datalayer's fields. Every
// limit comes from the battery itself; nothing here adds a limit or a derating of its own.
namespace givenergy_lv {

constexpr uint16_t FIRST_TESTED_FIRMWARE = 3017, LAST_TESTED_FIRMWARE = 3022;
// From this firmware the battery has separate charge and discharge limits in HR26 and HR27.
// Below it, HR25 is the limit for both directions, as the G3 inverter reads it.
constexpr uint16_t FIRST_SPLIT_LIMIT_FIRMWARE = 3011;
// Provisional: plan 3 sets this from the simulator results.
constexpr uint16_t MIN_DESIGN_VOLTAGE_DV = 480;

// HR20 alarm bits.
constexpr uint16_t ALARM_OVER_CURRENT = 0x0001, ALARM_SHORT_CIRCUIT = 0x0002, ALARM_OVER_VOLTAGE = 0x0004,
                   ALARM_UNDER_VOLTAGE = 0x0008, ALARM_DISCHARGE_OVER_TEMP = 0x0010, ALARM_CHARGE_OVER_TEMP = 0x0020,
                   ALARM_DISCHARGE_UNDER_TEMP = 0x0040, ALARM_CHARGE_UNDER_TEMP = 0x0080;

// True for the firmware versions the module has been tested against (3017 to 3022).
bool firmware_is_tested(uint16_t hr13);

// Fills battery from the poller. charge_voltage_dV goes out as max_design_voltage_dV, which the
// inverter protocols send as the charge voltage; the battery itself reports none.
void map_to_datalayer(const Poller& p, DATALAYER_BATTERY_TYPE& battery, uint16_t charge_voltage_dV);

}  // namespace givenergy_lv

#endif

#ifndef GIVENERGY_LV_MAPPING_H
#define GIVENERGY_LV_MAPPING_H

#include <stdint.h>

#include "../datalayer/datalayer.h"
#include "GIVENERGY-LV-POLLER.h"

// Turns what the poller has read from a GivEnergy LV battery into the datalayer's fields. The
// current limits come from the battery itself (HR26 and HR27), with two exceptions: both are 0 while
// the stack runs firmware other than 3022, and the charge limit is 0 during the top-up controller's
// pause after a top-up (TopUp::charge_paused). Nothing here adds a derating of its own.
namespace givenergy_lv {

// The only firmware the battery type runs with. Batteries on any other version must be updated.
constexpr uint16_t SUPPORTED_FIRMWARE = 3022;
// Provisional: plan 3 sets this from the simulator results.
constexpr uint16_t MIN_DESIGN_VOLTAGE_DV = 480;

// HR20 alarm bits.
constexpr uint16_t ALARM_OVER_CURRENT = 0x0001, ALARM_SHORT_CIRCUIT = 0x0002, ALARM_OVER_VOLTAGE = 0x0004,
                   ALARM_UNDER_VOLTAGE = 0x0008, ALARM_DISCHARGE_OVER_TEMP = 0x0010, ALARM_CHARGE_OVER_TEMP = 0x0020,
                   ALARM_DISCHARGE_UNDER_TEMP = 0x0040, ALARM_CHARGE_UNDER_TEMP = 0x0080;

// True for firmware 3022, the only version supported.
bool firmware_supported(uint16_t firmware);

// The first firmware in the stack that is not supported: HR13, then the block 2 firmware of each
// present and fully read pack in device order. 0 when every one is supported, and 0 before the
// first holding reply. Until a pack is fully read, HR13 alone decides.
uint16_t unsupported_firmware(const Poller& p);

// Fills battery from the poller. charge_voltage_dV goes out as max_design_voltage_dV, which the
// inverter protocols send as the charge voltage; the battery itself reports none. charge_paused
// sets the charge current limit to 0 (see TopUp::charge_paused). While unsupported_firmware is not
// 0, both current limits are 0 and EVENT_BATTERY_FIRMWARE_UNSUPPORTED is raised; it clears once
// every firmware reads 3022.
void map_to_datalayer(const Poller& p, DATALAYER_BATTERY_TYPE& battery, uint16_t charge_voltage_dV,
                      bool charge_paused = false);

}  // namespace givenergy_lv

#endif

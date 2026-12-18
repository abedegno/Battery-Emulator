#ifndef SMALL_FLASH_DEVICE  // As a new integration, left out of the small flash devices
#include "GIVENERGY-LV-SETTINGS.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>

#include "../inverter/InverterProtocol.h"
#include "Battery.h"

namespace givenergy_lv {

namespace {

// The core range check, on wide values so that nothing wraps before it is checked.
const char* range_error(long daily_dV, long topup_dV, long every_days, long hold_min, long limit_h) {
  if (daily_dV < DAILY_MIN_DV || daily_dV > DAILY_MAX_DV) {
    return "GivEnergy LV battery: the daily charge voltage must be from 50.0 V to 56.9 V.";
  }
  if (topup_dV < daily_dV || topup_dV > TOPUP_MAX_DV) {
    return "GivEnergy LV battery: the top-up charge voltage must be from the daily charge voltage to 57.6 V.";
  }
  if (every_days < 0 || every_days > EVERY_DAYS_MAX) {
    return "GivEnergy LV battery: the days between top-ups must be from 0 (off) to 60.";
  }
  if (hold_min < 0 || hold_min > HOLD_MAX_MIN) {
    return "GivEnergy LV battery: the hold at full must be from 0 to 240 minutes.";
  }
  if (limit_h < LIMIT_MIN_H || limit_h > LIMIT_MAX_H) {
    return "GivEnergy LV battery: the time limit of a top-up must be from 1 to 24 hours.";
  }
  return nullptr;
}

// A whole number with nothing after it.
bool parse_whole(const char* text, long& out) {
  if (text == nullptr || *text == '\0') {
    return false;
  }
  char* end = nullptr;
  errno = 0;
  const long value = strtol(text, &end, 10);
  if (errno != 0 || *end != '\0') {
    return false;
  }
  out = value;
  return true;
}

// Volts with nothing after them, as tenths of a volt rounded to the nearest.
bool parse_volts_dV(const char* text, long& out) {
  if (text == nullptr || *text == '\0') {
    return false;
  }
  char* end = nullptr;
  errno = 0;
  const double volts = strtod(text, &end);
  if (errno != 0 || *end != '\0' || !(volts > -1000.0 && volts < 1000.0)) {
    return false;
  }
  out = lround(volts * 10.0);
  return true;
}

}  // namespace

const char* topup_settings_error(const TopUpSettings& s) {
  return range_error(s.daily_dV, s.topup_dV, s.every_days, s.hold_min, s.limit_h);
}

const char* parse_topup_settings(const char* daily_V, const char* topup_V, const char* every_days, const char* hold_min,
                                 const char* limit_h, TopUpSettings& out) {
  long daily, topup, days, hold, limit;
  if (!parse_volts_dV(daily_V, daily) || !parse_volts_dV(topup_V, topup)) {
    return "GivEnergy LV battery: enter the charge voltages in volts, such as 56.0.";
  }
  if (!parse_whole(every_days, days) || !parse_whole(hold_min, hold) || !parse_whole(limit_h, limit)) {
    return "GivEnergy LV battery: enter the days, minutes and hours as whole numbers.";
  }
  const char* error = range_error(daily, topup, days, hold, limit);
  if (error != nullptr) {
    return error;
  }
  out.daily_dV = (uint16_t)daily;
  out.topup_dV = (uint16_t)topup;
  out.every_days = (uint8_t)days;
  out.hold_min = (uint16_t)hold;
  out.limit_h = (uint16_t)limit;
  return nullptr;
}

const char* rs485_pairing_error(BatteryType battery, InverterProtocolType inverter) {
  if (battery == BatteryType::GivEnergyLv && inverter_type_uses_rs485(inverter)) {
    return "The GivEnergy LV battery uses the RS485 port, so it cannot be used with an RS485 or Modbus "
           "inverter. Choose a CAN inverter protocol.";
  }
  return nullptr;
}

}  // namespace givenergy_lv

#endif  // SMALL_FLASH_DEVICE

#ifndef GIVENERGY_LV_SETTINGS_H
#define GIVENERGY_LV_SETTINGS_H

#include <stdint.h>

#include "GIVENERGY-LV-TOPUP.h"

enum class BatteryType;
enum class InverterProtocolType;

// The settings of the GivEnergy LV battery's top-up, as the settings page saves them. The battery
// reads them each second from user_selected_givenergy_lv_topup, loaded at boot.
namespace givenergy_lv {

// Settings store keys, each within the store's limit of 15 characters.
constexpr const char* KEY_DAILY_DV = "GELVCVL";       // daily charge voltage, dV
constexpr const char* KEY_TOPUP_DV = "GELVTOPV";      // top-up charge voltage, dV
constexpr const char* KEY_EVERY_DAYS = "GELVFCDAYS";  // days without a full charge before a top-up, 0 off
constexpr const char* KEY_HOLD_MIN = "GELVHOLDM";     // minutes held at the top-up voltage once full
constexpr const char* KEY_LIMIT_H = "GELVLIMH";       // hours after which any top-up ends

// The ranges a save must keep to. The top-up voltage starts at the daily voltage and ends at
// TOPUP_CAP_DV, 57.6 V, just above the pack over-voltage alarm of firmware 3022 and below its pack
// protection.
constexpr uint16_t DAILY_MIN_DV = 500;
constexpr uint16_t DAILY_MAX_DV = 569;
constexpr uint16_t TOPUP_MAX_DV = TOPUP_CAP_DV;
constexpr uint16_t EVERY_DAYS_MAX = 60;
constexpr uint16_t HOLD_MAX_MIN = 240;
constexpr uint16_t LIMIT_MIN_H = 1;
constexpr uint16_t LIMIT_MAX_H = 24;

// nullptr when the settings are within their ranges, otherwise the reason in plain English for the
// settings page to show.
const char* topup_settings_error(const TopUpSettings& s);
inline bool validate_topup_settings(const TopUpSettings& s) {
  return topup_settings_error(s) == nullptr;
}

// Parses the settings page's form values: volts with up to one decimal, and whole days, minutes
// and hours. Returns nullptr and fills out when every value is a number within its range;
// otherwise returns the reason and leaves out unchanged.
const char* parse_topup_settings(const char* daily_V, const char* topup_V, const char* every_days, const char* hold_min,
                                 const char* limit_h, TopUpSettings& out);

// Loads the settings from a store with getUInt(key, default), such as BatteryEmulatorSettingsStore.
// A key not yet saved takes its default. Should the stored values together be out of range, all
// of them take their defaults.
template <class Store>
TopUpSettings load_topup_settings(Store& store) {
  const TopUpSettings d;
  const uint32_t daily = store.getUInt(KEY_DAILY_DV, d.daily_dV);
  const uint32_t topup = store.getUInt(KEY_TOPUP_DV, d.topup_dV);
  const uint32_t days = store.getUInt(KEY_EVERY_DAYS, d.every_days);
  const uint32_t hold = store.getUInt(KEY_HOLD_MIN, d.hold_min);
  const uint32_t limit = store.getUInt(KEY_LIMIT_H, d.limit_h);
  // Checked before narrowing, so a large stored value cannot wrap into the range.
  if (daily > 0xFFFF || topup > 0xFFFF || days > EVERY_DAYS_MAX || hold > 0xFFFF || limit > 0xFFFF) {
    return d;
  }
  TopUpSettings s;
  s.daily_dV = (uint16_t)daily;
  s.topup_dV = (uint16_t)topup;
  s.every_days = (uint8_t)days;
  s.hold_min = (uint16_t)hold;
  s.limit_h = (uint16_t)limit;
  return validate_topup_settings(s) ? s : d;
}

// The battery and an RS485 inverter would both need the one RS485 port. nullptr when the pair can
// be saved, otherwise the reason in plain English.
const char* rs485_pairing_error(BatteryType battery, InverterProtocolType inverter);

}  // namespace givenergy_lv

// Loaded at boot from the settings store; the GivEnergy LV battery reads it each second.
extern givenergy_lv::TopUpSettings user_selected_givenergy_lv_topup;

#endif

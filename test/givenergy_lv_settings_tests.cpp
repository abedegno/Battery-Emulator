#include <gtest/gtest.h>

#include <cstdint>
#include <map>
#include <string>

#include "../Software/src/battery/Battery.h"
#include "../Software/src/battery/GIVENERGY-LV-SETTINGS.h"
#include "../Software/src/inverter/InverterProtocol.h"

// Tests for the GivEnergy LV battery settings: loading them from the settings store, the ranges a
// save must keep to, and the refusal to pair the battery with an RS485 inverter.

namespace {

using givenergy_lv::TopUpSettings;

// Stands in for the settings store: only the keys put here exist.
struct FakeStore {
  std::map<std::string, uint32_t> values;
  uint32_t getUInt(const char* name, uint32_t defaultValue) {
    auto it = values.find(name);
    return it == values.end() ? defaultValue : it->second;
  }
};

void expect_defaults(const TopUpSettings& s) {
  const TopUpSettings d;
  EXPECT_EQ(s.daily_dV, d.daily_dV);
  EXPECT_EQ(s.topup_dV, d.topup_dV);
  EXPECT_EQ(s.every_days, d.every_days);
  EXPECT_EQ(s.hold_min, d.hold_min);
  EXPECT_EQ(s.limit_h, d.limit_h);
}

TEST(GivEnergyLvSettingsTest, KeysFitTheStore) {
  for (const char* key : {givenergy_lv::KEY_DAILY_DV, givenergy_lv::KEY_TOPUP_DV, givenergy_lv::KEY_EVERY_DAYS,
                          givenergy_lv::KEY_HOLD_MIN, givenergy_lv::KEY_LIMIT_H}) {
    EXPECT_LE(std::string(key).size(), 15u) << key;  // the store's limit
  }
  EXPECT_STREQ(givenergy_lv::KEY_DAILY_DV, "GELVCVL");
  EXPECT_STREQ(givenergy_lv::KEY_TOPUP_DV, "GELVTOPV");
  EXPECT_STREQ(givenergy_lv::KEY_EVERY_DAYS, "GELVFCDAYS");
  EXPECT_STREQ(givenergy_lv::KEY_HOLD_MIN, "GELVHOLDM");
  EXPECT_STREQ(givenergy_lv::KEY_LIMIT_H, "GELVLIMH");
}

TEST(GivEnergyLvSettingsTest, BlankStoreGivesDefaults) {
  FakeStore store;
  expect_defaults(givenergy_lv::load_topup_settings(store));
}

TEST(GivEnergyLvSettingsTest, StoredValuesLoad) {
  FakeStore store;
  store.values = {{"GELVCVL", 552}, {"GELVTOPV", 571}, {"GELVFCDAYS", 0}, {"GELVHOLDM", 90}, {"GELVLIMH", 12}};
  const TopUpSettings s = givenergy_lv::load_topup_settings(store);
  EXPECT_EQ(s.daily_dV, 552);
  EXPECT_EQ(s.topup_dV, 571);
  EXPECT_EQ(s.every_days, 0);
  EXPECT_EQ(s.hold_min, 90);
  EXPECT_EQ(s.limit_h, 12);
}

TEST(GivEnergyLvSettingsTest, StoredValuesOutOfRangeGiveDefaults) {
  FakeStore store;
  store.values = {{"GELVCVL", 552}, {"GELVTOPV", 571}, {"GELVFCDAYS", 300}, {"GELVHOLDM", 90}, {"GELVLIMH", 12}};
  expect_defaults(givenergy_lv::load_topup_settings(store));
}

TEST(GivEnergyLvSettingsTest, DefaultsAreValid) {
  EXPECT_TRUE(givenergy_lv::validate_topup_settings(TopUpSettings{}));
}

// The defaults chosen from runs of the battery's own firmware: 55.2 V daily, 57.6 V top-ups, a
// top-up after 14 days without a full charge, a 30 minute hold and a 6 hour limit.
TEST(GivEnergyLvSettingsTest, DefaultsFromTheFirmwareRuns) {
  const TopUpSettings d;
  EXPECT_EQ(d.daily_dV, 552);
  EXPECT_EQ(givenergy_lv::DEFAULT_DAILY_DV, 552);
  EXPECT_EQ(d.topup_dV, 576);
  EXPECT_EQ(d.every_days, 14);
  EXPECT_EQ(d.hold_min, 30);
  EXPECT_EQ(d.limit_h, 6);
  // The top-up cap, and so the settings page's maximum, is 57.6 V.
  EXPECT_EQ(givenergy_lv::TOPUP_CAP_DV, 576);
  EXPECT_EQ(givenergy_lv::TOPUP_MAX_DV, 576);
  TopUpSettings out;
  EXPECT_EQ(givenergy_lv::parse_topup_settings("55.2", "57.6", "14", "30", "6", out), nullptr);
  EXPECT_EQ(out.topup_dV, 576);
}

TEST(GivEnergyLvSettingsTest, RangeEdgesAreAccepted) {
  TopUpSettings s;
  s.daily_dV = 500;
  s.topup_dV = 500;
  s.every_days = 0;
  s.hold_min = 0;
  s.limit_h = 1;
  EXPECT_TRUE(givenergy_lv::validate_topup_settings(s));
  s.daily_dV = 569;
  s.topup_dV = 576;
  s.every_days = 60;
  s.hold_min = 240;
  s.limit_h = 24;
  EXPECT_TRUE(givenergy_lv::validate_topup_settings(s));
}

TEST(GivEnergyLvSettingsTest, EachRangeIsRefused) {
  auto refused = [](void (*change)(TopUpSettings&)) {
    TopUpSettings s;
    change(s);
    return !givenergy_lv::validate_topup_settings(s) && givenergy_lv::topup_settings_error(s) != nullptr;
  };
  EXPECT_TRUE(refused([](TopUpSettings& s) { s.daily_dV = 499; }));
  EXPECT_TRUE(refused([](TopUpSettings& s) {
    s.daily_dV = 570;
    s.topup_dV = 574;
  }));
  EXPECT_TRUE(refused([](TopUpSettings& s) {
    s.daily_dV = 560;
    s.topup_dV = 559;
  }));
  EXPECT_TRUE(refused([](TopUpSettings& s) { s.topup_dV = 577; }));
  EXPECT_TRUE(refused([](TopUpSettings& s) { s.every_days = 61; }));
  EXPECT_TRUE(refused([](TopUpSettings& s) { s.hold_min = 241; }));
  EXPECT_TRUE(refused([](TopUpSettings& s) { s.limit_h = 0; }));
  EXPECT_TRUE(refused([](TopUpSettings& s) { s.limit_h = 25; }));
}

TEST(GivEnergyLvSettingsTest, FormValuesParse) {
  TopUpSettings out;
  EXPECT_EQ(givenergy_lv::parse_topup_settings("55.2", "57.1", "14", "60", "8", out), nullptr);
  EXPECT_EQ(out.daily_dV, 552);
  EXPECT_EQ(out.topup_dV, 571);
  EXPECT_EQ(out.every_days, 14);
  EXPECT_EQ(out.hold_min, 60);
  EXPECT_EQ(out.limit_h, 8);
  // Whole volts and values a float cannot hold exactly still round to the nearest dV.
  EXPECT_EQ(givenergy_lv::parse_topup_settings("56", "57.4", "0", "0", "24", out), nullptr);
  EXPECT_EQ(out.daily_dV, 560);
  EXPECT_EQ(out.topup_dV, 574);
}

TEST(GivEnergyLvSettingsTest, BadFormValuesAreRefusedAndKeepTheOldOnes) {
  const TopUpSettings old;
  auto refused = [&](const char* daily, const char* topup, const char* days, const char* hold, const char* limit) {
    TopUpSettings out = old;
    const char* error = givenergy_lv::parse_topup_settings(daily, topup, days, hold, limit, out);
    EXPECT_EQ(out.daily_dV, old.daily_dV);
    EXPECT_EQ(out.topup_dV, old.topup_dV);
    EXPECT_EQ(out.every_days, old.every_days);
    EXPECT_EQ(out.hold_min, old.hold_min);
    EXPECT_EQ(out.limit_h, old.limit_h);
    return error != nullptr;
  };
  EXPECT_TRUE(refused("49.9", "56.8", "7", "30", "6"));
  EXPECT_TRUE(refused("57.0", "57.4", "7", "30", "6"));
  EXPECT_TRUE(refused("56.0", "55.9", "7", "30", "6"));
  EXPECT_TRUE(refused("56.0", "57.7", "7", "30", "6"));
  EXPECT_TRUE(refused("56.0", "56.8", "61", "30", "6"));
  EXPECT_TRUE(refused("56.0", "56.8", "-1", "30", "6"));
  EXPECT_TRUE(refused("56.0", "56.8", "300", "30", "6"));  // would wrap to 44 in a byte
  EXPECT_TRUE(refused("56.0", "56.8", "7", "241", "6"));
  EXPECT_TRUE(refused("56.0", "56.8", "7", "30", "0"));
  EXPECT_TRUE(refused("56.0", "56.8", "7", "30", "25"));
  EXPECT_TRUE(refused("", "56.8", "7", "30", "6"));
  EXPECT_TRUE(refused("56.0V", "56.8", "7", "30", "6"));
  EXPECT_TRUE(refused("56.0", "56.8", "7.5", "30", "6"));
  EXPECT_TRUE(refused(nullptr, "56.8", "7", "30", "6"));
}

TEST(GivEnergyLvSettingsTest, Rs485InverterIsRefusedWithTheBattery) {
  EXPECT_NE(givenergy_lv::rs485_pairing_error(BatteryType::GivEnergyLv, InverterProtocolType::GivEnergyLV485), nullptr);
  EXPECT_NE(givenergy_lv::rs485_pairing_error(BatteryType::GivEnergyLv, InverterProtocolType::PylonLV485), nullptr);
  EXPECT_NE(givenergy_lv::rs485_pairing_error(BatteryType::GivEnergyLv, InverterProtocolType::Kostal), nullptr);
  EXPECT_NE(givenergy_lv::rs485_pairing_error(BatteryType::GivEnergyLv, InverterProtocolType::BydModbus), nullptr);
}

TEST(GivEnergyLvSettingsTest, CanInverterOrOtherBatteryIsAllowed) {
  EXPECT_EQ(givenergy_lv::rs485_pairing_error(BatteryType::GivEnergyLv, InverterProtocolType::None), nullptr);
  EXPECT_EQ(givenergy_lv::rs485_pairing_error(BatteryType::GivEnergyLv, InverterProtocolType::PylonLv), nullptr);
  EXPECT_EQ(givenergy_lv::rs485_pairing_error(BatteryType::GrowattLv, InverterProtocolType::GivEnergyLV485), nullptr);
}

}  // namespace

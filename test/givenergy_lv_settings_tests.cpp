#include <gtest/gtest.h>

#include <gtest/gtest-spi.h>

#include <cctype>
#include <cstdint>
#include <fstream>
#include <map>
#include <sstream>
#include <string>

#include "../Software/src/battery/GIVENERGY-LV-SETTINGS.h"

// Tests for the GivEnergy LV battery settings: loading them from the settings store and the ranges a
// save must keep to.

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

// The defaults: 55.2 V daily, 57.6 V top-ups, a top-up after 14 days without a full charge, a 30
// minute hold and a 6 hour limit.
TEST(GivEnergyLvSettingsTest, Defaults) {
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

// More than one decimal is refused, not rounded: 57.64 V would otherwise be saved as 57.6 V.
TEST(GivEnergyLvSettingsTest, VoltsWithASecondDecimalAreRefused) {
  TopUpSettings out;
  EXPECT_NE(givenergy_lv::parse_topup_settings("55.2", "57.64", "14", "30", "6", out), nullptr);
  EXPECT_NE(givenergy_lv::parse_topup_settings("55.25", "57.6", "14", "30", "6", out), nullptr);
  EXPECT_NE(givenergy_lv::parse_topup_settings("55.2", "57.61", "14", "30", "6", out), nullptr);
  EXPECT_EQ(out.topup_dV, TopUpSettings().topup_dV);
  // Trailing zeros are still one decimal.
  EXPECT_EQ(givenergy_lv::parse_topup_settings("55.20", "57.600", "14", "30", "6", out), nullptr);
  EXPECT_EQ(out.daily_dV, 552);
  EXPECT_EQ(out.topup_dV, 576);
}

// The save handler passes nullptr for a value not posted. Only some of the five refuse the whole
// save, so a partial post can never skip the checks.
TEST(GivEnergyLvSettingsTest, PartOfTheFiveIsRefused) {
  const char* full[5] = {"55.2", "57.6", "14", "30", "6"};
  for (int missing = 0; missing < 5; missing++) {
    const char* v[5];
    for (int i = 0; i < 5; i++) {
      v[i] = i == missing ? nullptr : full[i];
    }
    TopUpSettings out;
    out.daily_dV = 530;
    const char* error = givenergy_lv::parse_topup_settings(v[0], v[1], v[2], v[3], v[4], out);
    ASSERT_NE(error, nullptr) << missing;
    EXPECT_STREQ(error, "GivEnergy LV battery: the five top-up settings must be saved together.") << missing;
    EXPECT_EQ(out.daily_dV, 530) << missing;
  }
}

}  // namespace

namespace {

// The text from the first line holding start to the first line after it holding end, from a
// source file next to this test's own.
std::string source_between(const char* relative_path, const std::string& start, const std::string& end) {
  std::string path = __FILE__;
  path = path.substr(0, path.find_last_of("/\\") + 1) + relative_path;
  std::ifstream file(path);
  std::stringstream text;
  text << file.rdbuf();
  const std::string all = text.str();
  const size_t from = all.find(start);
  if (from == std::string::npos) {
    return std::string();
  }
  const size_t to = all.find(end, from + start.size());
  return all.substr(from, to == std::string::npos ? std::string::npos : to - from);
}

// The web server's template processor takes any two % signs less than 32 characters apart as a
// placeholder and replaces the text between them, so a % in plain text makes part of a sentence
// vanish. A % may only open a %NAME% placeholder; plain text writes &#37;.
void expect_only_placeholders(const std::string& text) {
  ASSERT_FALSE(text.empty());
  for (size_t i = text.find('%'); i != std::string::npos; i = text.find('%', i + 1)) {
    size_t j = i + 1;
    while (j < text.size() && (std::isupper(static_cast<unsigned char>(text[j])) ||
                               std::isdigit(static_cast<unsigned char>(text[j])) || text[j] == '_')) {
      j++;
    }
    ASSERT_TRUE(j > i + 1 && j < text.size() && text[j] == '%')
        << "a bare % at: " << text.substr(i > 40 ? i - 40 : 0, 80);
    i = j;
  }
}

}  // namespace

TEST(GivEnergyLvSettingsTest, SettingsPageTextHasNoBarePercentSign) {
  const char* page = "../Software/src/devboard/webserver/settings_html.cpp";
  expect_only_placeholders(source_between(page, "#define GIVENERGY_LV_BATTERY_SETTING_HTML", ")rawliteral\""));
  expect_only_placeholders(source_between(page, "function validateGivEnergyLvBattery()", "\n  }\n"));
}

TEST(GivEnergyLvSettingsTest, BarePercentSignIsCaught) {
  expect_only_placeholders("value=\"%GELVCVL%\" and 100&#37; are fine");
  EXPECT_FATAL_FAILURE(expect_only_placeholders("must be 100 % for the top-up and 80 % here"), "a bare %");
  EXPECT_FATAL_FAILURE(expect_only_placeholders("ends at 3 %."), "a bare %");
}

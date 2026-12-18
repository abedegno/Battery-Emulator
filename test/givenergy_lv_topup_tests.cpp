#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>

#include "../Software/src/battery/GIVENERGY-LV-TOPUP.h"
#include "../Software/src/datalayer/datalayer.h"
#include "../Software/src/devboard/utils/events.h"

// Tests for the top-up controller: the charge voltage it returns, its schedule, the battery's own
// full charge request, the hold and the time limit, and the step down after a top-up.

namespace {

using givenergy_lv::TopUp;
using givenergy_lv::TopUpReason;
using givenergy_lv::TopUpSettings;
using givenergy_lv::TopUpState;

constexpr unsigned long SECOND_MS = 1000UL, MINUTE_MS = 60 * SECOND_MS, HOUR_MS = 60 * MINUTE_MS, DAY_MS = 24 * HOUR_MS;
constexpr uint16_t REST_DV = 530;  // the pack at rest, below the daily voltage

EVENTS_STATE_TYPE state_of(EVENTS_ENUM_TYPE e) {
  return get_event_pointer(e)->state;
}

bool raised(EVENTS_ENUM_TYPE e) {
  const EVENTS_STATE_TYPE s = state_of(e);
  return s == EVENT_STATE_ACTIVE || s == EVENT_STATE_ACTIVE_LATCHED;
}

class GivEnergyLvTopUpTest : public ::testing::Test {
 protected:
  void SetUp() override {
    init_events();
    reset_all_events();
  }

  // Ticks once a second (or every step_ms) up to the time end_ms, with the inputs held. Returns the
  // last voltage. now_ is the time of the last tick.
  uint16_t run_until(unsigned long end_ms, bool full = false, bool request = false, uint16_t pack_dV = REST_DV,
                     unsigned long step_ms = SECOND_MS) {
    uint16_t v = last_;
    while (now_ + step_ms <= end_ms) {
      now_ += step_ms;
      v = tick(full, request, pack_dV);
    }
    return v;
  }

  uint16_t tick(bool full, bool request, uint16_t pack_dV = REST_DV) {
    last_ = t.tick(now_, full, request, pack_dV, s);
    return last_;
  }

  // Runs a scheduled top-up to the end of its hold: 7 days, then full after an hour, then 30
  // minutes of hold with full set. The pack sits at pack_dV through the hold. The charging pause
  // begins on the last tick, at now_.
  void complete_topup(uint16_t pack_dV) {
    tick(false, false);
    run_until(7 * DAY_MS, false, false, REST_DV, MINUTE_MS);
    ASSERT_EQ(t.state(), TopUpState::Charging);
    run_until(now_ + HOUR_MS, false, false, pack_dV, MINUTE_MS);
    now_ += SECOND_MS;
    tick(true, false, pack_dV);
    ASSERT_EQ(t.state(), TopUpState::Holding);
    run_until(now_ + 30 * MINUTE_MS, true, false, pack_dV);
    ASSERT_EQ(t.state(), TopUpState::Idle);
  }

  // Fixed settings, so that these tests of the controller's logic do not move with the defaults
  // (which the settings tests check).
  static TopUpSettings fixed_settings() {
    TopUpSettings f;
    f.daily_dV = 560;
    f.topup_dV = 568;
    f.every_days = 7;
    f.hold_min = 30;
    f.limit_h = 6;
    return f;
  }

  TopUp t;
  TopUpSettings s = fixed_settings();
  unsigned long now_ = 0;
  uint16_t last_ = 0;
};

}  // namespace

TEST_F(GivEnergyLvTopUpTest, DailyVoltageWhenIdle) {
  EXPECT_EQ(t.tick(0, false, false, REST_DV, s), 560);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_EQ(t.reason(), TopUpReason::None);
  EXPECT_EQ(t.hours_since_full(), 0u);
  EXPECT_EQ(t.hours_until_due(s), 7u * 24u);
}

TEST_F(GivEnergyLvTopUpTest, ScheduleStartsAfterSevenDays) {
  tick(false, false);
  EXPECT_EQ(run_until(7 * DAY_MS - SECOND_MS), 560);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_EQ(t.hours_since_full(), 7u * 24u - 1u);
  EXPECT_EQ(t.hours_until_due(s), 1u);
  EXPECT_FALSE(raised(EVENT_TOPUP_START));

  EXPECT_EQ(run_until(7 * DAY_MS), 568);
  EXPECT_EQ(t.state(), TopUpState::Charging);
  EXPECT_EQ(t.reason(), TopUpReason::Schedule);
  EXPECT_TRUE(raised(EVENT_TOPUP_START));
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_START)->occurences, 1);
  EXPECT_EQ(t.hours_until_due(s), 0u);

  // Raised once, then cleared, as the balancing start event is.
  run_until(now_ + SECOND_MS);
  EXPECT_FALSE(raised(EVENT_TOPUP_START));
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_START)->occurences, 1);
}

TEST_F(GivEnergyLvTopUpTest, SunnyDayFullRestartsTheCounter) {
  tick(false, false);
  run_until(5 * DAY_MS, false, false, REST_DV, MINUTE_MS);
  now_ += SECOND_MS;
  EXPECT_EQ(tick(true, false), 560);  // full by itself on day 5: no top-up, the counter restarts
  EXPECT_EQ(t.hours_since_full(), 0u);
  EXPECT_EQ(t.state(), TopUpState::Idle);

  EXPECT_EQ(run_until(12 * DAY_MS - MINUTE_MS, false, false, REST_DV, MINUTE_MS), 560);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_EQ(run_until(12 * DAY_MS + MINUTE_MS, false, false, REST_DV, MINUTE_MS), 568);
  EXPECT_EQ(t.state(), TopUpState::Charging);
}

TEST_F(GivEnergyLvTopUpTest, BatteryRequestStartsATopUp) {
  tick(false, false);
  run_until(DAY_MS, false, false, REST_DV, MINUTE_MS);
  now_ += SECOND_MS;
  EXPECT_EQ(tick(false, true), 568);
  EXPECT_EQ(t.state(), TopUpState::Charging);
  EXPECT_EQ(t.reason(), TopUpReason::BatteryRequest);
  EXPECT_TRUE(raised(EVENT_TOPUP_START));
}

TEST_F(GivEnergyLvTopUpTest, RequestAlreadySetAtStartCounts) {
  // The bridge may boot while the battery is already asking.
  EXPECT_EQ(tick(false, true), 568);
  EXPECT_EQ(t.reason(), TopUpReason::BatteryRequest);
}

TEST_F(GivEnergyLvTopUpTest, HoldsThirtyMinutesAtFullThenDrops) {
  tick(false, true);
  run_until(2 * HOUR_MS, false, true);
  now_ += SECOND_MS;
  EXPECT_EQ(tick(true, true), 568);
  EXPECT_EQ(t.state(), TopUpState::Holding);
  EXPECT_EQ(t.hours_since_full(), 0u);

  // full may come and go during the hold; the hold is timed from the first sight of it.
  EXPECT_EQ(run_until(now_ + 30 * MINUTE_MS - SECOND_MS, false, true), 568);
  EXPECT_EQ(t.state(), TopUpState::Holding);
  EXPECT_FALSE(raised(EVENT_TOPUP_END));

  // The battery still asks after the hold: that is not a new request.
  EXPECT_EQ(run_until(now_ + SECOND_MS, false, true), 568);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_EQ(t.reason(), TopUpReason::None);
  EXPECT_TRUE(raised(EVENT_TOPUP_END));
  EXPECT_FALSE(raised(EVENT_TOPUP_TIMEOUT));
  // Down to the daily voltage by 0.1 V a minute: 8 steps.
  EXPECT_EQ(run_until(now_ + 8 * MINUTE_MS - SECOND_MS, false, true), 561);
  EXPECT_EQ(run_until(now_ + SECOND_MS, false, true), 560);
  run_until(now_ + DAY_MS, false, true, REST_DV, MINUTE_MS);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_FALSE(raised(EVENT_TOPUP_END));
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_START)->occurences, 1);

  // A new rise of the request starts the next one.
  now_ += SECOND_MS;
  tick(false, false);
  now_ += SECOND_MS;
  EXPECT_EQ(tick(false, true), 568);
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_START)->occurences, 2);
}

TEST_F(GivEnergyLvTopUpTest, CappedBelowThePackProtection) {
  s.topup_dV = 580;
  EXPECT_EQ(givenergy_lv::TOPUP_CAP_DV, 576);
  EXPECT_EQ(tick(false, true), 576);
}

TEST_F(GivEnergyLvTopUpTest, TimeLimitWithZeroChargeLimit) {
  tick(false, true);
  EXPECT_EQ(run_until(6 * HOUR_MS - SECOND_MS, false, true), 568);
  EXPECT_EQ(t.state(), TopUpState::Charging);
  EXPECT_EQ(run_until(6 * HOUR_MS, false, true), 568);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_TRUE(raised(EVENT_TOPUP_TIMEOUT));
  EXPECT_EQ(run_until(6 * HOUR_MS + 8 * MINUTE_MS, false, true), 560);  // stepped down
  EXPECT_FALSE(raised(EVENT_TOPUP_END));

  // The request is still set: nothing new for 24 hours.
  EXPECT_EQ(run_until(30 * HOUR_MS - SECOND_MS, false, true), 560);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_START)->occurences, 1);

  // Then it is tried again, and the warning clears.
  EXPECT_EQ(run_until(30 * HOUR_MS, false, true), 568);
  EXPECT_EQ(t.state(), TopUpState::Charging);
  EXPECT_EQ(t.reason(), TopUpReason::BatteryRequest);
  EXPECT_FALSE(raised(EVENT_TOPUP_TIMEOUT));
}

TEST_F(GivEnergyLvTopUpTest, ScheduleAlsoWaitsADayAfterATimeout) {
  tick(false, false);
  run_until(7 * DAY_MS, false, false, REST_DV, MINUTE_MS);
  ASSERT_EQ(t.state(), TopUpState::Charging);
  run_until(7 * DAY_MS + 6 * HOUR_MS, false, false, REST_DV, MINUTE_MS);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_TRUE(raised(EVENT_TOPUP_TIMEOUT));
  EXPECT_EQ(run_until(8 * DAY_MS + 6 * HOUR_MS - MINUTE_MS, false, false, REST_DV, MINUTE_MS), 560);
  EXPECT_EQ(run_until(8 * DAY_MS + 6 * HOUR_MS, false, false, REST_DV, MINUTE_MS), 568);
  EXPECT_EQ(t.reason(), TopUpReason::Schedule);
}

TEST_F(GivEnergyLvTopUpTest, FullAfterATimeoutClearsTheWarning) {
  tick(false, true);
  run_until(6 * HOUR_MS, false, true, REST_DV, MINUTE_MS);
  ASSERT_TRUE(raised(EVENT_TOPUP_TIMEOUT));
  now_ += SECOND_MS;
  tick(true, false);
  EXPECT_FALSE(raised(EVENT_TOPUP_TIMEOUT));
  EXPECT_EQ(t.state(), TopUpState::Idle);
}

TEST_F(GivEnergyLvTopUpTest, EveryDaysZeroDisablesTheSchedule) {
  s.every_days = 0;
  tick(false, false);
  EXPECT_EQ(run_until(30 * DAY_MS, false, false, REST_DV, MINUTE_MS), 560);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_FALSE(raised(EVENT_TOPUP_START));
  EXPECT_EQ(t.hours_since_full(), 30u * 24u);
}

TEST_F(GivEnergyLvTopUpTest, WorksAcrossMillisWrap) {
  // millis() on the board is 32 bits wide. The host's unsigned long is 64 bits, so the times are
  // folded to 32 bits here, as the board would see them.
  const uint32_t start = 0xFFFFFFFFu - 5 * 60 * 1000u;
  int starts = 0;
  TopUpState previous = TopUpState::Idle;
  for (unsigned long elapsed = 0; elapsed <= 8 * DAY_MS; elapsed += SECOND_MS) {
    const unsigned long board_ms = static_cast<uint32_t>(start + elapsed);
    t.tick(board_ms, false, false, REST_DV, s);
    if (t.state() == TopUpState::Charging && previous == TopUpState::Idle) {
      starts++;
      EXPECT_EQ(elapsed, 7 * DAY_MS);
    }
    previous = t.state();
  }
  EXPECT_EQ(starts, 1);
}

// After the hold the pack is at 56.6 V, above the daily 56.0 V. The safety layer would raise an
// over-voltage event and stop the charge if the voltage sent fell below the pack's, so it steps
// down with the pack and never goes up again.
TEST_F(GivEnergyLvTopUpTest, StepsDownWithThePackAfterATopUp) {
  complete_topup(566);
  EXPECT_EQ(last_, 568);  // the hold has just ended: no step yet

  uint16_t pack = 566, previous = last_;
  bool reached_daily = false;
  unsigned long last_step_ms = now_;
  for (int step = 1; pack > 540; step++) {
    now_ += 10 * SECOND_MS;
    if (step % 6 == 0) {
      pack--;  // settles by 0.1 V a minute
    }
    const uint16_t v = tick(false, false, pack);
    EXPECT_GT(v, pack);
    EXPECT_LE(v, previous);
    EXPECT_GE(v, 560);
    if (v != previous) {
      EXPECT_EQ(v, previous - 1);
      EXPECT_GE(now_ - last_step_ms, MINUTE_MS);
      last_step_ms = now_;
    }
    if (v == 560 && !reached_daily) {
      reached_daily = true;
      EXPECT_LT(pack, 560);  // 56.0 V only once the pack has settled below it
    }
    previous = v;
  }
  EXPECT_TRUE(reached_daily);
  EXPECT_EQ(last_, 560);
}

TEST_F(GivEnergyLvTopUpTest, StepDownSurvivesASunnySpell) {
  complete_topup(566);
  uint16_t pack = 566, previous = last_;
  for (int minute = 0; minute < 120; minute++) {
    now_ += MINUTE_MS;
    if (minute < 3 || (minute >= 10 && minute < 60)) {
      pack--;  // settling
    } else if (minute < 10) {
      // A sunny spell: the inverter charges, and holds the pack no higher than the voltage sent.
      pack = std::min<uint16_t>(pack + 2, previous);
    }
    const uint16_t v = tick(false, false, pack);
    EXPECT_GE(v, pack);
    EXPECT_LE(v, previous);
    EXPECT_GE(v, 560);
    previous = v;
  }
  EXPECT_EQ(last_, 560);
}

TEST_F(GivEnergyLvTopUpTest, NewTopUpMayRaiseTheVoltageMidStepDown) {
  complete_topup(566);
  now_ += MINUTE_MS;
  EXPECT_EQ(tick(false, false, 564), 567);
  now_ += MINUTE_MS;
  EXPECT_EQ(tick(false, false, 564), 566);
  now_ += SECOND_MS;
  EXPECT_EQ(tick(false, true, 564), 568);  // only a start goes up
}

// Evening after a top-up: a house load pulls the pack down for a second, then it rebounds. A
// dip must not drag the voltage sent below where the pack rebounds to.
TEST_F(GivEnergyLvTopUpTest, ShortDipUnderLoadDoesNotDragTheVoltageDown) {
  complete_topup(566);
  ASSERT_EQ(last_, 568);
  uint16_t previous = last_;
  unsigned long last_step_ms = now_;
  for (int second = 1; second <= 30 * 60; second++) {
    now_ += SECOND_MS;
    const uint16_t pack = second == 1 ? 552 : (second < 60 ? 566 : 563);
    const uint16_t v = tick(false, false, pack);
    EXPECT_GT(v, pack) << "at second " << second;
    EXPECT_LE(v, previous);
    if (v != previous) {
      EXPECT_EQ(v, previous - 1);
      EXPECT_GE(now_ - last_step_ms, MINUTE_MS);
      last_step_ms = now_;
    }
    previous = v;
  }
  EXPECT_EQ(last_, 564);  // settled one step above the rebounded pack
}

TEST(GivEnergyLvTopUpFull, RequestOnlyFromFirmware3018) {
  EXPECT_FALSE(givenergy_lv::battery_requests_full(0x0001, 3017));
  EXPECT_TRUE(givenergy_lv::battery_requests_full(0x0001, 3018));
  EXPECT_TRUE(givenergy_lv::battery_requests_full(0x0003, 3022));
  EXPECT_FALSE(givenergy_lv::battery_requests_full(0x0002, 3022));
}

TEST_F(GivEnergyLvTopUpTest, EventsFollowTheBatteryNumber) {
  t.tick(0, false, true, REST_DV, s, 2);
  EXPECT_EQ(state_of(EVENT_TOPUP_START_BAT2), EVENT_STATE_ACTIVE);
  EXPECT_EQ(state_of(EVENT_TOPUP_START), EVENT_STATE_INACTIVE);
}

// A reboot during or just after a top-up: the first tick finds the pack still high.
TEST_F(GivEnergyLvTopUpTest, FirstTickStartsAboveAHighPack) {
  EXPECT_EQ(tick(false, false, 566), 567);
  uint16_t pack = 566, previous = last_;
  unsigned long last_step_ms = now_;
  for (int second = 1; second <= 30 * 60; second++) {
    now_ += SECOND_MS;
    if (second % 120 == 0 && pack > 540) {
      pack--;  // settles by 0.1 V every two minutes
    }
    const uint16_t v = tick(false, false, pack);
    EXPECT_GT(v, pack) << "at second " << second;
    EXPECT_LE(v, previous);
    if (v != previous) {
      EXPECT_EQ(v, previous - 1);
      EXPECT_GE(now_ - last_step_ms, MINUTE_MS);
      last_step_ms = now_;
    }
    previous = v;
  }
  EXPECT_EQ(last_, 560);
}

TEST_F(GivEnergyLvTopUpTest, FirstTickWithAPackAtRestGivesTheDailyVoltage) {
  EXPECT_EQ(tick(false, false, 530), 560);
}

TEST_F(GivEnergyLvTopUpTest, FirstTickIsCappedAtTheTopUpCap) {
  EXPECT_EQ(tick(false, false, 580), 576);
}

TEST_F(GivEnergyLvTopUpTest, RaisedDailySettingStaysAboveThePack) {
  EXPECT_EQ(tick(false, false, 530), 560);
  s.daily_dV = 562;
  now_ += SECOND_MS;
  EXPECT_EQ(tick(false, false, 530), 562);
  s.daily_dV = 563;
  now_ += SECOND_MS;
  EXPECT_EQ(tick(false, false, 564), 565);
}

// Ruling 17. An inverter that charges at constant voltage holds the pack at the voltage sent
// whenever it is allowed to charge. After the hold the controller pauses charging, so the pack
// relaxes (0.2 V every ten seconds here, to 53.0 V) and the voltage sent steps down to the daily
// voltage in about (568 - 560) minutes. The battery still reports full throughout.
TEST_F(GivEnergyLvTopUpTest, ChargingPausesAfterTheHoldUntilTheDailyVoltage) {
  complete_topup(568);
  ASSERT_EQ(last_, 568);
  EXPECT_TRUE(t.charge_paused());
  uint16_t pack = 568;
  const unsigned long hold_end_ms = now_;
  unsigned long resumed_ms = 0;
  for (int second = 1; second <= 30 * 60; second++) {
    now_ += SECOND_MS;
    if (t.charge_paused()) {
      if (second % 10 == 0 && pack > REST_DV + 1) {
        pack -= 2;
      }
    } else {
      pack = last_;  // the inverter holds the pack at the voltage sent
    }
    const uint16_t v = tick(true, false, pack);
    EXPECT_LE(pack, v) << "at second " << second;
    if (v > s.daily_dV) {
      EXPECT_TRUE(t.charge_paused()) << "at second " << second;
    } else {
      EXPECT_FALSE(t.charge_paused()) << "at second " << second;
      if (resumed_ms == 0) {
        resumed_ms = now_;
      }
    }
  }
  ASSERT_NE(resumed_ms, 0u);
  EXPECT_LE(resumed_ms - hold_end_ms, (568 - 560) * MINUTE_MS + MINUTE_MS);
  EXPECT_EQ(last_, 560);
  EXPECT_FALSE(t.charge_paused());
}

TEST_F(GivEnergyLvTopUpTest, NoChargingPauseBeforeTheHoldEnds) {
  tick(false, true);
  EXPECT_FALSE(t.charge_paused());
  run_until(HOUR_MS, false, true, 568);
  EXPECT_FALSE(t.charge_paused());
  now_ += SECOND_MS;
  tick(true, true, 568);
  ASSERT_EQ(t.state(), TopUpState::Holding);
  run_until(now_ + 30 * MINUTE_MS - SECOND_MS, true, true, 568);
  EXPECT_FALSE(t.charge_paused());
}

TEST_F(GivEnergyLvTopUpTest, NewTopUpEndsTheChargingPause) {
  complete_topup(566);
  run_until(now_ + 2 * MINUTE_MS, true, false, 540);
  ASSERT_TRUE(t.charge_paused());
  ASSERT_LT(last_, 568);
  now_ += SECOND_MS;
  EXPECT_EQ(tick(true, true, 540), 568);
  EXPECT_EQ(t.state(), TopUpState::Charging);
  EXPECT_FALSE(t.charge_paused());
}

// Once full has been clear for a minute without a break, for example because the house has drawn
// on the battery, the pause ends, even with the voltage sent still above the daily voltage. A later
// full does not start it again. The pack is held at the top-up voltage so the step down cannot end
// it.
TEST_F(GivEnergyLvTopUpTest, ChargingPauseEndsOnceFullHasBeenClearForAMinute) {
  complete_topup(568);
  ASSERT_TRUE(t.charge_paused());
  run_until(now_ + 10 * MINUTE_MS, true, false, 568);
  ASSERT_TRUE(t.charge_paused());
  now_ += SECOND_MS;
  const unsigned long clear_ms = now_;
  tick(false, false, 568);  // full goes clear here
  EXPECT_EQ(run_until(clear_ms + MINUTE_MS - SECOND_MS, false, false, 568), 568);
  EXPECT_TRUE(t.charge_paused());  // clear for 59 s
  now_ += SECOND_MS;
  EXPECT_EQ(tick(false, false, 568), 568);
  EXPECT_FALSE(t.charge_paused());  // clear for 60 s
  run_until(now_ + 10 * MINUTE_MS, true, false, 568);
  EXPECT_FALSE(t.charge_paused());
}

// The count settling one below full right after the latch is not a discharge: full clear for
// 59 s and then back leaves the pause on.
TEST_F(GivEnergyLvTopUpTest, FullClearForLessThanAMinuteKeepsThePause) {
  complete_topup(568);
  now_ += SECOND_MS;
  const unsigned long clear_ms = now_;
  tick(false, false, 568);
  run_until(clear_ms + MINUTE_MS - SECOND_MS, false, false, 568);
  ASSERT_TRUE(t.charge_paused());
  now_ += SECOND_MS;
  tick(true, false, 568);  // back after 59 s clear
  EXPECT_TRUE(t.charge_paused());
  run_until(now_ + 10 * MINUTE_MS, true, false, 568);
  EXPECT_TRUE(t.charge_paused());
}

// After a blip the wait starts again: a 30 s blip, full back for a while, then a drop that lasts
// ends the pause 60 s after the later drop began, not the first.
TEST_F(GivEnergyLvTopUpTest, BlipThenALaterDropEndsThePauseAtTheLaterOne) {
  complete_topup(568);
  run_until(now_ + 30 * SECOND_MS, false, false, 568);  // the blip
  run_until(now_ + 5 * MINUTE_MS, true, false, 568);
  ASSERT_TRUE(t.charge_paused());
  now_ += SECOND_MS;
  const unsigned long clear_ms = now_;
  tick(false, false, 568);
  run_until(clear_ms + MINUTE_MS - SECOND_MS, false, false, 568);
  EXPECT_TRUE(t.charge_paused());
  now_ += SECOND_MS;
  tick(false, false, 568);
  EXPECT_FALSE(t.charge_paused());
}

// Full already clear at the end of the hold: the minute is counted from when it went clear, during
// the hold. Clear for the whole hold, the pause ends on the tick it would begin, so there is none.
// Clear for only the last 30 s of the hold, the pause lasts the remaining 30 s.
TEST_F(GivEnergyLvTopUpTest, FullClearBeforeTheEndOfTheHoldCountsTowardTheMinute) {
  tick(false, true, 568);
  now_ += SECOND_MS;
  tick(true, true, 568);
  ASSERT_EQ(t.state(), TopUpState::Holding);
  run_until(now_ + 30 * MINUTE_MS, false, true, 568);
  ASSERT_EQ(t.state(), TopUpState::Idle);
  EXPECT_FALSE(t.charge_paused());

  TopUp late;
  t = late;
  now_ += SECOND_MS;
  tick(false, true, 568);
  now_ += SECOND_MS;
  const unsigned long hold_start_ms = now_;
  tick(true, true, 568);
  ASSERT_EQ(t.state(), TopUpState::Holding);
  run_until(hold_start_ms + 30 * MINUTE_MS - 31 * SECOND_MS, true, true, 568);  // clear from 30 s before the end
  run_until(hold_start_ms + 30 * MINUTE_MS, false, true, 568);
  ASSERT_EQ(t.state(), TopUpState::Idle);
  EXPECT_TRUE(t.charge_paused());
  run_until(now_ + 29 * SECOND_MS, false, true, 568);
  EXPECT_TRUE(t.charge_paused());
  now_ += SECOND_MS;
  tick(false, true, 568);
  EXPECT_FALSE(t.charge_paused());
}

// Full goes clear 20 s before the 32-bit millis() wraps, and the pause still ends exactly a minute
// later.
TEST_F(GivEnergyLvTopUpTest, FullClearMinuteSurvivesTheMillisWrap) {
  // A request starts the top-up on the first tick, full comes a second later and the hold ends 30
  // minutes after that, at 1801 s. Full goes clear 10 minutes later.
  const unsigned long clear_at_ms = 1801 * SECOND_MS + 10 * MINUTE_MS;
  const uint32_t base = static_cast<uint32_t>(0x100000000ULL - 20 * SECOND_MS - clear_at_ms);
  unsigned long paused_from = 0, paused_until = 0;
  for (unsigned long elapsed = 0; elapsed <= HOUR_MS; elapsed += SECOND_MS) {
    const unsigned long board_ms = static_cast<uint32_t>(base + elapsed);
    t.tick(board_ms, elapsed > 0 && elapsed < clear_at_ms, true, 568, s);
    if (t.charge_paused() && paused_from == 0) {
      paused_from = elapsed;
    }
    if (!t.charge_paused() && paused_from != 0 && paused_until == 0) {
      paused_until = elapsed;
    }
  }
  EXPECT_EQ(paused_from, 1801 * SECOND_MS);
  EXPECT_EQ(paused_until, clear_at_ms + MINUTE_MS);
}

// With full still set and the pack held at the top-up voltage, so the voltage sent cannot step
// down, the pause ends an hour after it began, and not a second sooner.
TEST_F(GivEnergyLvTopUpTest, ChargingPauseEndsAfterAnHour) {
  complete_topup(568);
  ASSERT_TRUE(t.charge_paused());
  const unsigned long pause_start_ms = now_;
  EXPECT_EQ(run_until(pause_start_ms + HOUR_MS - SECOND_MS, true, false, 568), 568);
  EXPECT_TRUE(t.charge_paused());
  now_ += SECOND_MS;
  EXPECT_EQ(tick(true, false, 568), 568);
  EXPECT_FALSE(t.charge_paused());
  run_until(now_ + HOUR_MS, true, false, 568);
  EXPECT_FALSE(t.charge_paused());
}

// The pause begins ten minutes before the 32-bit millis() wraps, and still lasts exactly an hour.
TEST_F(GivEnergyLvTopUpTest, ChargingPauseHourSurvivesTheMillisWrap) {
  // A request starts the top-up on the first tick, full comes a second later and the hold ends 30
  // minutes after that: the pause begins at 1801 s.
  const unsigned long pause_at_ms = 1801 * SECOND_MS;
  const uint32_t base = static_cast<uint32_t>(0x100000000ULL - 10 * MINUTE_MS - pause_at_ms);
  unsigned long paused_from = 0, paused_until = 0;
  for (unsigned long elapsed = 0; elapsed <= 3 * HOUR_MS; elapsed += SECOND_MS) {
    const unsigned long board_ms = static_cast<uint32_t>(base + elapsed);
    t.tick(board_ms, elapsed > 0, true, 568, s);
    if (t.charge_paused() && paused_from == 0) {
      paused_from = elapsed;
    }
    if (!t.charge_paused() && paused_from != 0 && paused_until == 0) {
      paused_until = elapsed;
    }
  }
  EXPECT_EQ(paused_from, pause_at_ms);
  EXPECT_EQ(paused_until, pause_at_ms + HOUR_MS);
}

TEST_F(GivEnergyLvTopUpTest, TimeoutWithoutFullDoesNotPauseCharging) {
  tick(false, true);
  run_until(6 * HOUR_MS, false, true, 568);
  ASSERT_EQ(t.state(), TopUpState::Idle);
  EXPECT_FALSE(t.charge_paused());
}

// A firmware block drops a top-up under way: Idle, no pause, no event, and the next tick starts
// again as the first one does, above the pack.
TEST_F(GivEnergyLvTopUpTest, AbandonDropsATopUpUnderWay) {
  tick(false, true, 550);
  ASSERT_EQ(t.state(), TopUpState::Charging);
  ASSERT_EQ(last_, 568);
  t.abandon();
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_EQ(t.reason(), TopUpReason::None);
  EXPECT_FALSE(t.charge_paused());
  EXPECT_FALSE(raised(EVENT_TOPUP_START));
  EXPECT_FALSE(raised(EVENT_TOPUP_END));
  EXPECT_FALSE(raised(EVENT_TOPUP_TIMEOUT));

  // On resume with the pack at 56.5 V: one step above it, not the top-up voltage and not the daily
  // voltage, and no new top-up, as the request has not risen again.
  now_ += 10 * MINUTE_MS;
  EXPECT_EQ(tick(false, true, 565), 566);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  EXPECT_EQ(get_event_pointer(EVENT_TOPUP_START)->occurences, 1);
  // With the pack at rest the first tick gives the daily voltage.
  t.abandon();
  now_ += SECOND_MS;
  EXPECT_EQ(tick(false, false, REST_DV), 560);
}

TEST_F(GivEnergyLvTopUpTest, AbandonEndsTheChargingPause) {
  complete_topup(566);
  ASSERT_TRUE(t.charge_paused());
  t.abandon();
  EXPECT_FALSE(t.charge_paused());
  EXPECT_EQ(t.state(), TopUpState::Idle);
  now_ += SECOND_MS;
  EXPECT_EQ(tick(false, false, 566), 567);  // the first tick's floor, above the pack
  EXPECT_FALSE(t.charge_paused());
}

TEST_F(GivEnergyLvTopUpTest, AbandonKeepsTheHoursSinceFull) {
  tick(false, false);
  run_until(3 * DAY_MS, false, false, REST_DV, MINUTE_MS);
  ASSERT_EQ(t.hours_since_full(), 72u);
  t.abandon();
  now_ += SECOND_MS;
  tick(false, false);
  EXPECT_EQ(t.hours_since_full(), 72u);
  run_until(now_ + 4 * DAY_MS - HOUR_MS, false, false, REST_DV, MINUTE_MS);
  EXPECT_EQ(t.state(), TopUpState::Idle);
  run_until(now_ + HOUR_MS, false, false, REST_DV, MINUTE_MS);
  EXPECT_EQ(t.state(), TopUpState::Charging);  // due after 7 days in all
  EXPECT_EQ(t.reason(), TopUpReason::Schedule);
}

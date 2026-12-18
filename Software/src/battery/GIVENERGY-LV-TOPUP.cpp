#ifndef SMALL_FLASH_DEVICE  // As a new integration, left out of the small flash devices
#include "GIVENERGY-LV-TOPUP.h"

#include "../devboard/utils/events.h"

namespace givenergy_lv {

namespace {

constexpr uint32_t MINUTE_MS = 60UL * 1000UL, HOUR_MS = 60UL * MINUTE_MS;
// After a timeout nothing starts a new top-up for this long.
constexpr uint32_t RETRY_WAIT_MS = 24UL * HOUR_MS;
// After a top-up the charge voltage comes down by 0.1 V at most this often.
constexpr uint32_t STEP_DOWN_INTERVAL_MS = MINUTE_MS;
// The pause after a top-up ends at the latest this long after it began. The pause lets the pack
// relax so that the voltage sent can step down. From the cap to the default daily voltage is 24
// steps a minute apart, so a pack that relaxes freely is back at the daily voltage well within the
// hour. On a pack out of balance the pack stayed high, the voltage stepped down slowly and the
// pause lasted about 5 h a day, which lost the midday solar.
constexpr uint32_t PAUSE_LIMIT_MS = HOUR_MS;
// The pause ends once full has been clear for this long without a break. Right after the full latch
// the battery's count often settles one below full for up to a minute, which is not a discharge; in
// the simulator runs every real discharge kept full clear for more than 10 minutes.
constexpr uint32_t FULL_CLEAR_MS = MINUTE_MS;
// HR15 bit 0.
constexpr uint16_t HR15_REQUEST = 0x0001;

uint16_t min16(uint16_t a, uint16_t b) {
  return a < b ? a : b;
}

}  // namespace

bool battery_requests_full(uint16_t hr15, uint16_t hr13) {
  return hr13 >= FIRST_REQUEST_FIRMWARE && (hr15 & HR15_REQUEST) != 0;
}

// The lowest output that keeps the pack below it: max(daily_dV, pack_dV + 1), but no higher than
// the top-up cap.
uint16_t TopUp::floor_dV(const TopUpSettings& s, uint16_t pack_dV) {
  const uint32_t cap = TOPUP_CAP_DV;
  uint32_t v = static_cast<uint32_t>(pack_dV) + 1U;
  if (v > cap) {
    v = cap;
  }
  return v > s.daily_dV ? static_cast<uint16_t>(v) : s.daily_dV;
}

uint16_t TopUp::tick(unsigned long now_ms, bool full, bool request, uint16_t pack_dV, const TopUpSettings& s,
                     uint8_t battery) {
  // Differences are taken in 32 bits, as millis() is on the board, so they survive its wrap.
  const uint32_t now = static_cast<uint32_t>(now_ms);
  if (!started_) {
    started_ = true;
    hour_start_ms_ = now;
    // After a reboot during or just after a top-up the pack may still sit above the daily voltage,
    // so start above the pack and let the step down bring it to daily.
    voltage_dV_ = floor_dV(s, pack_dV);
    last_step_ms_ = now;
  }

  // The start and end events are raised for one tick, as the balancing events are.
  clear_event(EVENT_TOPUP_START, battery);
  clear_event(EVENT_TOPUP_END, battery);

  // Hours since full. Any full restarts the count, whether or not a top-up is running.
  if (full) {
    hours_since_full_ = 0;
    hour_start_ms_ = now;
    clear_event(EVENT_TOPUP_TIMEOUT, battery);
  } else {
    while (now - hour_start_ms_ >= HOUR_MS) {
      hour_start_ms_ += HOUR_MS;
      if (hours_since_full_ < UINT32_MAX) {
        hours_since_full_++;
      }
    }
  }

  // How long full has been clear without a break, for the end of the pause. Once the time has
  // passed it is kept as a flag, so a 32-bit difference that wraps after 49.7 days cannot undo it.
  if (full) {
    full_clear_ = false;
    full_clear_long_enough_ = false;
  } else if (!full_clear_) {
    full_clear_ = true;
    full_clear_since_ms_ = now;
  } else if (!full_clear_long_enough_ && now - full_clear_since_ms_ >= FULL_CLEAR_MS) {
    full_clear_long_enough_ = true;
  }

  // A rise of the request is kept until a top-up can start; one that rises during a top-up is
  // already answered by it.
  if (request && !previous_request_ && state_ == TopUpState::Idle) {
    request_pending_ = true;
  }
  previous_request_ = request;

  // The top-up under way.
  if (state_ != TopUpState::Idle) {
    if (state_ == TopUpState::Charging && full) {
      state_ = TopUpState::Holding;
      hold_start_ms_ = now;
    }
    const uint64_t limit_ms = static_cast<uint64_t>(s.limit_h) * HOUR_MS;
    const uint64_t hold_ms = static_cast<uint64_t>(s.hold_min) * MINUTE_MS;
    if (state_ == TopUpState::Holding && (now - hold_start_ms_ >= hold_ms || now - topup_start_ms_ >= limit_ms)) {
      // The battery reached full, so the top-up has done its job even if the time limit cuts the
      // hold short.
      state_ = TopUpState::Idle;
      reason_ = TopUpReason::None;
      set_event(EVENT_TOPUP_END, 0, battery);
      last_step_ms_ = now;  // the first step down comes a minute after the end
      charge_paused_ = true;
      pause_start_ms_ = now;
    } else if (state_ == TopUpState::Charging && now - topup_start_ms_ >= limit_ms) {
      set_event(EVENT_TOPUP_TIMEOUT, static_cast<int16_t>(reason_), battery);
      state_ = TopUpState::Idle;
      reason_ = TopUpReason::None;
      retry_wait_ = true;
      retry_start_ms_ = now;
      last_step_ms_ = now;
      // A request still set is tried again once the wait is over.
      request_pending_ = request;
    }
  }

  // A new top-up.
  if (retry_wait_ && now - retry_start_ms_ >= RETRY_WAIT_MS) {
    retry_wait_ = false;
  }
  if (state_ == TopUpState::Idle && !retry_wait_) {
    const bool due = s.every_days > 0 && hours_since_full_ >= static_cast<uint32_t>(s.every_days) * 24U;
    if (request_pending_) {
      start(TopUpReason::BatteryRequest, now, battery);
    } else if (due) {
      start(TopUpReason::Schedule, now, battery);
    }
  }

  if (state_ != TopUpState::Idle) {
    voltage_dV_ = min16(s.topup_dV, TOPUP_CAP_DV);
    last_step_ms_ = now;
  } else if (voltage_dV_ < s.daily_dV) {
    // The daily setting has been raised above the output: it goes up to the new daily voltage, or
    // above the pack if the pack is higher still.
    voltage_dV_ = floor_dV(s, pack_dV);
    last_step_ms_ = now;
  } else if (voltage_dV_ > s.daily_dV && now - last_step_ms_ >= STEP_DOWN_INTERVAL_MS &&
             voltage_dV_ - 1U >= pack_dV + 1U) {
    // Steps down toward the daily voltage by 0.1 V at most once a minute, and only while the pack
    // is at least 0.1 V below the lower voltage, so the safety layer does not see the pack above
    // the voltage it is sent. A short dip under load moves it by one step at most, so the pack's
    // rebound stays below it.
    voltage_dV_--;
    last_step_ms_ = now;
  }
  // The pause after a hold lasts until the daily voltage is reached, full has been clear for a
  // minute or an hour has passed, whichever comes first; a new top-up ends it too. It is not set
  // again until the next hold ends.
  if (state_ != TopUpState::Idle || voltage_dV_ <= s.daily_dV || full_clear_long_enough_ ||
      now - pause_start_ms_ >= PAUSE_LIMIT_MS) {
    charge_paused_ = false;
  }
  return voltage_dV_;
}

void TopUp::abandon(uint8_t battery) {
  state_ = TopUpState::Idle;
  reason_ = TopUpReason::None;
  charge_paused_ = false;
  started_ = false;
  clear_event(EVENT_TOPUP_START, battery);
  clear_event(EVENT_TOPUP_END, battery);
}

void TopUp::start(TopUpReason why, uint32_t now, uint8_t battery) {
  state_ = TopUpState::Charging;
  reason_ = why;
  topup_start_ms_ = now;
  request_pending_ = false;
  clear_event(EVENT_TOPUP_TIMEOUT, battery);
  set_event(EVENT_TOPUP_START, static_cast<int16_t>(why), battery);
}

uint32_t TopUp::hours_until_due(const TopUpSettings& s) const {
  const uint32_t due_hours = static_cast<uint32_t>(s.every_days) * 24U;
  return hours_since_full_ >= due_hours ? 0 : due_hours - hours_since_full_;
}

}  // namespace givenergy_lv

#endif  // SMALL_FLASH_DEVICE

#ifndef GIVENERGY_LV_TOPUP_H
#define GIVENERGY_LV_TOPUP_H

#include <stdint.h>

#include "GIVENERGY-LV-POLLER.h"

// A GivEnergy LV battery only puts its state of charge right when it is charged to its own full
// point; left at rest it drifts. The top-up controller raises the charge voltage sent to the
// inverter now and then so that the battery reaches full: every few days without a full charge,
// and whenever the battery asks for one. It only chooses the charge voltage, within a cap below
// the battery's own over-voltage alarm. The battery's own limits still govern the current, with one
// exception: once a top-up's hold is over, charge_paused reports a charge current limit of 0 until
// the charge voltage is back at the daily voltage (see TopUp::charge_paused).
namespace givenergy_lv {

// The daily charge voltage, 56.0 V. Provisional: plan 3 sets it.
constexpr uint16_t PROVISIONAL_DAILY_DV = 560;
// The firmware from which HR15 bit 0 is the battery's request for a full charge.
constexpr uint16_t FIRST_REQUEST_FIRMWARE = 3018;

// All provisional: plan 3 sets these.
struct TopUpSettings {
  uint16_t daily_dV = PROVISIONAL_DAILY_DV;  // charge voltage outside a top-up
  uint16_t topup_dV = 568;                   // charge voltage during a top-up, before the cap
  uint8_t every_days = 7;                    // days without a full charge before a top-up; 0 turns this off
  uint16_t hold_min = 30;                    // minutes held at the top-up voltage once full is seen
  uint16_t limit_h = 6;                      // hours after which any top-up ends
};

enum class TopUpState { Idle, Charging, Holding };
enum class TopUpReason { None, Schedule, BatteryRequest };

// The highest charge voltage the controller ever returns, 57.4 V, below the pack over-voltage alarm
// of firmware 3022, the only firmware the battery type runs with (see firmware_supported).
// Provisional: plan 3 sets it.
constexpr uint16_t TOPUP_CAP_DV = 574;

// True when the battery reports full: HR20 bit 2 (the flag the mapping also reports as full), or
// any present and fully read pack whose remaining capacity has reached its full capacity (the
// latch in IR block 2). packs holds count entries.
bool pack_full(const PackState& pack);
bool battery_full(uint16_t hr20, const PackState* packs, uint8_t count);
// The same for what the poller has read; false before the first holding reply.
bool battery_full(const Poller& p);

// True when the battery asks for a full charge: HR15 bit 0, from firmware 3018.
bool battery_requests_full(uint16_t hr15, uint16_t hr13);

class TopUp {
 public:
  // Call once a second. full: see battery_full. request: see battery_requests_full. pack_dV: the
  // pack voltage (HR22) in dV. battery: 1, 2 or 3, the battery the events are raised on. Returns
  // the charge voltage to send, in dV.
  //
  // During a top-up that is min(topup_dV, TOPUP_CAP_DV). Outside one it steps down to
  // daily_dV by 1 dV at most once a minute, and only to a voltage at or above pack_dV + 1 at the
  // moment of the step. So after a top-up it follows the pack down as the pack settles, a short
  // dip does not drag it down, and it never goes up except when a top-up starts or daily_dV itself
  // is raised. The first tick, and a raised daily_dV, give max(daily_dV, pack_dV + 1) capped at
  // TOPUP_CAP_DV, so a reboot with the pack still high does not send a voltage below it.
  //
  // The battery class calls it only once the battery has answered, so no hours are counted and no
  // top-up starts without battery data.
  uint16_t tick(unsigned long now_ms, bool full, bool request, uint16_t pack_dV, const TopUpSettings& s,
                uint8_t battery = 1);

  TopUpState state() const { return state_; }
  // True from the end of a top-up's hold while the charge voltage is still above the daily voltage.
  // The battery then reports a charge current limit of 0, so an inverter that charges at constant
  // voltage stops holding the pack at the top-up voltage, the pack relaxes and the step down can go
  // on. The battery has reported full by then, so this only ends the top-up; it never raises a
  // current. It ends when the charge voltage reaches the daily voltage or a new top-up starts. A
  // top-up that times out without reaching full does not pause charging.
  bool charge_paused() const { return charge_paused_; }
  TopUpReason reason() const { return reason_; }
  // Whole hours since the battery last reported full, or since boot: the count is kept in RAM only.
  uint32_t hours_since_full() const { return hours_since_full_; }
  // Whole hours until the schedule starts a top-up: 0 when it is due, or when every_days is 0.
  uint32_t hours_until_due(const TopUpSettings& s) const;

 private:
  void start(TopUpReason why, uint32_t now, uint8_t battery);
  static uint16_t floor_dV(const TopUpSettings& s, uint16_t pack_dV);

  bool started_ = false;  // false until the first tick
  TopUpState state_ = TopUpState::Idle;
  TopUpReason reason_ = TopUpReason::None;
  uint32_t hours_since_full_ = 0;
  uint32_t hour_start_ms_ = 0;     // when the hour now being counted began
  uint32_t topup_start_ms_ = 0;    // when the top-up began, for limit_h
  uint32_t hold_start_ms_ = 0;     // when full was first seen in the top-up, for hold_min
  bool previous_request_ = false;  // for the rise of request
  bool request_pending_ = false;   // a request waiting to start a top-up
  bool retry_wait_ = false;        // after a timeout, nothing starts until retry_start_ms_ + 24 h
  uint32_t retry_start_ms_ = 0;
  uint16_t voltage_dV_ = PROVISIONAL_DAILY_DV;  // the voltage returned last
  uint32_t last_step_ms_ = 0;                   // the last step down, or the end of the top-up
  bool charge_paused_ = false;                  // see charge_paused
};

}  // namespace givenergy_lv

#endif

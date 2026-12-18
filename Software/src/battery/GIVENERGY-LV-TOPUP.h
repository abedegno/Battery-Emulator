#ifndef GIVENERGY_LV_TOPUP_H
#define GIVENERGY_LV_TOPUP_H

#include <stdint.h>

// A GivEnergy LV battery only puts its state of charge right when it is charged to its own full
// point; left at rest it drifts. The top-up controller raises the charge voltage sent to the
// inverter now and then so that the battery reaches full: every few days without a full charge,
// and whenever the battery asks for one. It only chooses the charge voltage, within a cap just
// above the battery's own pack over-voltage alarm and below its protection. The battery's own
// limits still govern the current, with one exception: once a top-up's hold is over,
// charge_paused reports a charge current limit of 0 for a while, an hour at most (see
// TopUp::charge_paused).
namespace givenergy_lv {

// The daily charge voltage, 55.2 V: of the daily voltages tried against the battery's own firmware,
// the one that kept its state of charge closest to the cells' true charge between full charges.
constexpr uint16_t DEFAULT_DAILY_DV = 552;
// The firmware from which HR15 bit 0 is the battery's request for a full charge.
constexpr uint16_t FIRST_REQUEST_FIRMWARE = 3018;

// The defaults were chosen from 90 day runs of the battery's own firmware 3022 in a simulator.
struct TopUpSettings {
  uint16_t daily_dV = DEFAULT_DAILY_DV;  // charge voltage outside a top-up
  // Charge voltage during a top-up, before the cap. At 57.6 V a balanced pack reaches its own full
  // point through the pack over-voltage alarm; at 57.4 V it never did.
  uint16_t topup_dV = 576;
  // Days without a full charge before a top-up; 0 turns this off. A backstop for the battery's own
  // request, which in the runs could go 80 days without asking.
  uint8_t every_days = 14;
  // Minutes held at the top-up voltage once full is seen. No current flowed in any hold in the
  // runs, so the length changed nothing there.
  uint16_t hold_min = 30;
  // Hours after which any top-up ends. Every 57.6 V top-up in the runs was full within 4 h 50 min.
  uint16_t limit_h = 6;
};

enum class TopUpState { Idle, Charging, Holding };
enum class TopUpReason { None, Schedule, BatteryRequest };

// The highest charge voltage the controller ever returns, 57.6 V. Firmware 3022, the only firmware
// the battery type runs with (see firmware_supported), raises its pack over-voltage alarm above
// 57.50 V and puts its count at full there, which is how a balanced pack reaches full; its pack
// protection acts at 58.0 V, 0.4 V higher.
constexpr uint16_t TOPUP_CAP_DV = 576;

// True when the battery asks for a full charge: HR15 bit 0, from firmware 3018.
bool battery_requests_full(uint16_t hr15, uint16_t hr13);

class TopUp {
 public:
  // Call once a second. full: see FullRule::full. request: see battery_requests_full. pack_dV: the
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

  // Drops a top-up under way, or the pause after one, without raising any event: the state goes to
  // Idle with no pause, and the next tick starts again as the first one does, at max(daily_dV,
  // pack_dV + 1) capped at TOPUP_CAP_DV. The battery class calls it while a firmware other than
  // 3022 blocks the battery, so a top-up never resumes across the block. The hours since full keep
  // their count.
  void abandon(uint8_t battery = 1);

  TopUpState state() const { return state_; }
  // True from the end of a top-up's hold while the charge voltage is still above the daily voltage.
  // The battery then reports a charge current limit of 0, so an inverter that charges at constant
  // voltage stops holding the pack at the top-up voltage, the pack relaxes and the step down can go
  // on. The battery has reported full by then, so this only ends the top-up; it never raises a
  // current. It ends when the charge voltage reaches the daily voltage, when full has been clear for
  // a minute without a break, an hour after it began, or when a new top-up starts, whichever comes
  // first. A top-up that times out without reaching full does not pause charging.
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
  uint16_t voltage_dV_ = DEFAULT_DAILY_DV;  // the voltage returned last
  uint32_t last_step_ms_ = 0;               // the last step down, or the end of the top-up
  bool charge_paused_ = false;              // see charge_paused
  uint32_t pause_start_ms_ = 0;             // when the pause began, for its hour
  bool full_clear_ = false;                 // full was clear on the last tick
  bool full_clear_long_enough_ = false;     // and has been for FULL_CLEAR_MS without a break
  uint32_t full_clear_since_ms_ = 0;        // when full last went clear
};

}  // namespace givenergy_lv

#endif

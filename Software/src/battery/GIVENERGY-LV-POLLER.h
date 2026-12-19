#ifndef GIVENERGY_LV_POLLER_H
#define GIVENERGY_LV_POLLER_H

#include <stddef.h>
#include <stdint.h>

#include "../inverter/GIVENERGY-LV-FRAMES.h"

// Polls a real GivEnergy LV battery, or a stack of up to five, over its RS485 link. It only ever
// builds FC3 and FC4 read requests, so it can never change anything in the battery. It knows
// nothing about the serial port or the clock: the caller sends what next_request returns, feeds
// back what it receives and passes in the time in milliseconds. Every timer uses unsigned
// subtraction, so it keeps working when millis() wraps.
namespace givenergy_lv {

constexpr unsigned long HOLDING_PERIOD_MS = 2000, BLOCK_GAP_MS = 250, SCAN_PERIOD_MS = 60000, REPLY_TIMEOUT_MS = 500,
                        SILENCE_AFTER_ERROR_MS = 125, PACK_STALE_MS = 30000;

// The bits of PackState::blocks_read.
constexpr uint8_t block_bit(uint8_t block) {
  return static_cast<uint8_t>(1u << block);
}
constexpr uint8_t BLOCKS_2_AND_3 = block_bit(2) | block_bit(3);

struct PackState {
  bool present;
  // block_bit(n) set while block n has decoded since the pack became present, within PACK_STALE_MS
  uint8_t blocks_read;
  unsigned long last_good_ms;  // the last block of any number
  unsigned long block_ms[4];   // the last good read of block n, for n from 1 to 3
  Snapshot snap;               // snap holds blocks 1 to 3

  bool has_block(uint8_t block) const { return (blocks_read & block_bit(block)) != 0; }
  // Blocks 2 and 3 have both been read since the pack became present, and neither read is older
  // than PACK_STALE_MS. Until then the pack's cells, capacities, current and firmware are not used.
  bool complete() const { return (blocks_read & BLOCKS_2_AND_3) == BLOCKS_2_AND_3; }
};

class Poller {
 public:
  // Returns the length of the next request to send now (8), or 0 when nothing is due.
  size_t next_request(unsigned long now_ms, uint8_t* out);
  // Feed received bytes; the poller frames by expected_reply_len and decodes when complete.
  void on_bytes(const uint8_t* data, size_t len, unsigned long now_ms);
  const Snapshot& holding() const { return holding_; }                // decoded HR0..HR27 of device 1 (the stack)
  unsigned long holding_good_ms() const { return holding_good_ms_; }  // 0 until the first good reply
  const PackState& pack(uint8_t device) const;                        // devices 1..LAST_DEVICE
  const PackState* packs() const { return packs_; }                   // LAST_DEVICE entries, device 1 first
  uint8_t pack_count() const;                                         // present packs
  // True once a scan of every device has finished that began after the battery first answered a
  // holding read, so every pack that answers has been found at least once.
  bool scan_done() const { return scan_done_; }
  uint32_t good_replies() const { return good_; }
  uint32_t bad_replies() const { return bad_; }

 private:
  enum class Kind : uint8_t { Holding, Scan, Block };

  void drop(uint8_t index);
  void check_timeout(unsigned long now_ms);
  void end_request();
  void finish_reply(ReplyStatus status, unsigned long now_ms);
  void take_reply(unsigned long now_ms);
  bool next_block(uint8_t& device, uint8_t& block);
  size_t send(uint8_t device, uint8_t function, uint8_t block, Kind kind, unsigned long now_ms, uint8_t* out);

  Snapshot holding_{};
  unsigned long holding_good_ms_ = 0;
  PackState packs_[LAST_DEVICE]{};
  uint32_t good_ = 0;
  uint32_t bad_ = 0;

  // The request in flight and its reply so far.
  bool in_flight_ = false;
  Kind kind_ = Kind::Holding;
  uint8_t block_ = 0;
  uint8_t request_[REQUEST_LEN]{};
  uint8_t rx_[MAX_REPLY_LEN]{};
  size_t rx_len_ = 0;
  unsigned long sent_ms_ = 0;

  // After an error the line must be quiet for SILENCE_AFTER_ERROR_MS before the next request.
  bool need_quiet_ = false;
  unsigned long quiet_since_ms_ = 0;

  // Schedule.
  bool started_ = false;
  unsigned long holding_slot_ms_ = 0;  // when the latest holding poll was due
  unsigned long last_request_ms_ = 0;
  unsigned long scan_started_ms_ = 0;
  uint8_t scan_next_ = 0;     // next device to scan, or 0 when no scan is running
  bool scan_counts_ = false;  // the running scan began after the first good holding reply
  bool scan_done_ = false;
  uint8_t cycle_device_ = 1;
  uint8_t cycle_block_ = 1;
};

}  // namespace givenergy_lv

#endif

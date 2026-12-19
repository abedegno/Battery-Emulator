#ifndef SMALL_FLASH_DEVICE  // As a new integration, left out of the small flash devices
#include "GIVENERGY-LV-POLLER.h"

namespace givenergy_lv {

namespace {

struct Block {
  uint16_t start;
  uint16_t count;
};

// Blocks 1, 2 and 3, by number.
constexpr Block BLOCKS[4] = {{0, 0},
                             {BLOCK1_START, BLOCK1_COUNT},
                             {BLOCK2_START, BLOCK2_COUNT},
                             {BLOCK3_START, BLOCK3_COUNT}};

// Milliseconds from then to now. millis() is 32 bits on the ESP32, so the difference is taken in 32
// bits on every host and stays right when the counter wraps.
uint32_t since(unsigned long now_ms, unsigned long then_ms) {
  return static_cast<uint32_t>(now_ms - then_ms);
}

}  // namespace

size_t Poller::next_request(unsigned long now_ms, uint8_t* out) {
  // First, so that a noisy line, which keeps the quiet wait below from ending, cannot keep stale
  // packs reported as present. A pack with no good block for PACK_STALE_MS is dropped; a block
  // that alone has not been read for that long no longer counts, so the pack is not complete.
  for (uint8_t i = 0; i < LAST_DEVICE; i++) {
    PackState& p = packs_[i];
    if (!p.present) {
      continue;
    }
    if (since(now_ms, p.last_good_ms) >= PACK_STALE_MS) {
      drop(i);
      continue;
    }
    for (uint8_t block = 1; block <= 3; block++) {
      if (p.has_block(block) && since(now_ms, p.block_ms[block]) >= PACK_STALE_MS) {
        p.blocks_read &= static_cast<uint8_t>(~block_bit(block));
      }
    }
  }

  check_timeout(now_ms);
  if (in_flight_) {
    return 0;
  }
  if (need_quiet_) {
    if (since(now_ms, quiet_since_ms_) < SILENCE_AFTER_ERROR_MS) {
      return 0;
    }
    need_quiet_ = false;
  }

  if (!started_) {
    // The holding poll goes first, then a scan for packs.
    started_ = true;
    holding_slot_ms_ = now_ms;
    scan_started_ms_ = now_ms;
    scan_next_ = 1;
    return send(PACK_DEVICE, 3, 0, Kind::Holding, now_ms, out);
  }

  const uint32_t since_holding = since(now_ms, holding_slot_ms_);
  if (since_holding >= HOLDING_PERIOD_MS) {
    // Keep to the two second grid unless a whole period has been lost, for example to timeouts.
    holding_slot_ms_ = since_holding < 2 * HOLDING_PERIOD_MS ? holding_slot_ms_ + HOLDING_PERIOD_MS : now_ms;
    return send(PACK_DEVICE, 3, 0, Kind::Holding, now_ms, out);
  }

  // Block reads fill the gaps. None starts within BLOCK_GAP_MS of the next holding poll, so a normal
  // reply is in before that poll is due. A block read that times out can still hold up the holding
  // poll by as much as its timeout and the quiet wait after it, but the next holding slot is counted
  // from when the last one was due, not from when it went out, so the two second grid survives.
  if (since(now_ms, last_request_ms_) < BLOCK_GAP_MS || since_holding + BLOCK_GAP_MS > HOLDING_PERIOD_MS) {
    return 0;
  }
  if (scan_next_ == 0 && since(now_ms, scan_started_ms_) >= SCAN_PERIOD_MS) {
    scan_started_ms_ = now_ms;
    scan_next_ = 1;
  }
  if (scan_next_ != 0) {
    const uint8_t device = scan_next_;
    if (device == PACK_DEVICE) {
      scan_counts_ = holding_good_ms_ != 0;
    }
    scan_next_ = device == LAST_DEVICE ? 0 : device + 1;
    return send(device, 4, 1, Kind::Scan, now_ms, out);
  }
  uint8_t device;
  uint8_t block;
  if (!next_block(device, block)) {
    return 0;
  }
  return send(device, 4, block, Kind::Block, now_ms, out);
}

void Poller::on_bytes(const uint8_t* data, size_t len, unsigned long now_ms) {
  check_timeout(now_ms);
  if (len > 0) {
    quiet_since_ms_ = now_ms;
  }
  for (size_t i = 0; i < len; i++) {
    if (!in_flight_) {
      // Noise, the tail of a broken reply or a frame that is not ours. Wait for the line to go quiet.
      need_quiet_ = true;
      continue;
    }
    rx_[rx_len_++] = data[i];
    // The reply is whole at its expected length, or at five bytes when it is an exception. Only then
    // is it checked, so the CRC is worked out once per reply. Anything other than Ok counts as bad.
    // Every request the poller sends expects at most MAX_REPLY_LEN bytes, so rx_ cannot overflow.
    const bool exception = rx_len_ == EXCEPTION_LEN && rx_[1] == (request_[1] | 0x80);
    if (exception || rx_len_ == expected_reply_len(request_)) {
      finish_reply(check_reply(request_, rx_, rx_len_), now_ms);
    }
  }
}

const PackState& Poller::pack(uint8_t device) const {
  static const PackState none{};
  if (device < PACK_DEVICE || device > LAST_DEVICE) {
    return none;
  }
  return packs_[device - 1];
}

uint8_t Poller::pack_count() const {
  uint8_t n = 0;
  for (const PackState& p : packs_) {
    n += p.present ? 1 : 0;
  }
  return n;
}

void Poller::drop(uint8_t index) {
  packs_[index].present = false;
  packs_[index].blocks_read = 0;
}

void Poller::check_timeout(unsigned long now_ms) {
  if (in_flight_ && since(now_ms, sent_ms_) >= REPLY_TIMEOUT_MS) {
    in_flight_ = false;
    bad_++;
    need_quiet_ = true;
    quiet_since_ms_ = now_ms;
    end_request();
  }
}

// Called once the request in flight has its answer, good, bad or none.
void Poller::end_request() {
  if (kind_ == Kind::Scan && request_[0] == LAST_DEVICE && scan_counts_) {
    scan_done_ = true;
  }
}

void Poller::finish_reply(ReplyStatus status, unsigned long now_ms) {
  in_flight_ = false;
  if (status == ReplyStatus::Ok) {
    good_++;
    take_reply(now_ms);
  } else {
    bad_++;
    need_quiet_ = true;
    quiet_since_ms_ = now_ms;
  }
  end_request();
}

// Decodes a reply that check_reply has passed as the answer to the request in flight.
void Poller::take_reply(unsigned long now_ms) {
  if (kind_ == Kind::Holding) {
    if (decode_holding(rx_, rx_len_, holding_)) {
      holding_good_ms_ = now_ms != 0 ? now_ms : 1;  // 0 means no good reply yet
      // The battery answers but no pack is known, for example after it has booted. Look for packs
      // now rather than at the next periodic scan.
      if (scan_next_ == 0 && pack_count() == 0) {
        scan_started_ms_ = now_ms;
        scan_next_ = 1;
      }
    }
    return;
  }
  const uint8_t index = request_[0] - 1;
  PackState& p = packs_[index];
  // An empty slot answers every block with the empty record. So does a pack the master has lost,
  // once it has zeroed that pack's record, and the first such reply may come through any block.
  // Its cells would read 0 mV and its temperatures -273.0 degrees C, so it is no pack.
  const bool absent = (block_ == 1 && block1_is_absent(rx_, rx_len_)) ||
                      (block_ == 2 && block2_is_absent(rx_, rx_len_)) ||
                      (block_ == 3 && block3_is_absent(rx_, rx_len_));
  if (absent) {
    drop(index);
    return;
  }
  if (kind_ == Kind::Block && !p.present) {
    return;  // dropped while this request was in flight
  }
  bool ok = false;
  switch (block_) {
    case 1:
      ok = decode_block1(rx_, rx_len_, p.snap);
      break;
    case 2:
      ok = decode_block2(rx_, rx_len_, p.snap);
      break;
    case 3:
      ok = decode_block3(rx_, rx_len_, p.snap);
      break;
    default:
      break;
  }
  if (ok) {
    p.present = true;
    p.last_good_ms = now_ms;
    p.block_ms[block_] = now_ms;
    p.blocks_read |= block_bit(block_);
  }
}

// The next block of the next present pack, in turn.
bool Poller::next_block(uint8_t& device, uint8_t& block) {
  for (uint8_t tries = 0; tries < LAST_DEVICE; tries++) {
    if (packs_[cycle_device_ - 1].present) {
      device = cycle_device_;
      block = cycle_block_;
      if (++cycle_block_ > 3) {
        cycle_block_ = 1;
        cycle_device_ = cycle_device_ == LAST_DEVICE ? PACK_DEVICE : cycle_device_ + 1;
      }
      return true;
    }
    cycle_block_ = 1;
    cycle_device_ = cycle_device_ == LAST_DEVICE ? PACK_DEVICE : cycle_device_ + 1;
  }
  return false;
}

size_t Poller::send(uint8_t device, uint8_t function, uint8_t block, Kind kind, unsigned long now_ms, uint8_t* out) {
  const size_t len = function == 3 ? build_read_request(device, 3, 0, HOLDING_COUNT, out)
                                   : build_read_request(device, 4, BLOCKS[block].start, BLOCKS[block].count, out);
  for (size_t i = 0; i < REQUEST_LEN; i++) {
    request_[i] = out[i];
  }
  kind_ = kind;
  block_ = block;
  rx_len_ = 0;
  in_flight_ = true;
  sent_ms_ = now_ms;
  last_request_ms_ = now_ms;
  return len;
}

}  // namespace givenergy_lv

#endif  // SMALL_FLASH_DEVICE

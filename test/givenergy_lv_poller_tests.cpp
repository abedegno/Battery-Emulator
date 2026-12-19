#include <gtest/gtest.h>

#include <algorithm>
#include <cstring>
#include <deque>
#include <functional>
#include <random>
#include <vector>

#include "../Software/src/battery/GIVENERGY-LV-MAPPING.h"
#include "../Software/src/battery/GIVENERGY-LV-POLLER.h"
#include "../Software/src/datalayer/datalayer.h"

// Tests for the read-only poller that talks to a real GivEnergy LV battery. A fake battery built
// from build_reply answers on a fake RS485 line: the reply starts 38 ms after the request has
// gone out, and each byte takes 1.0417 ms at 9600 baud.

namespace {

using givenergy_lv::Poller;
using givenergy_lv::Snapshot;

constexpr uint64_t BYTE_US = 1042;
constexpr uint64_t REPLY_DELAY_US = 38000;

std::vector<uint8_t> with_crc(std::vector<uint8_t> frame) {
  const uint16_t crc = givenergy_lv::crc16(frame.data(), frame.size());
  frame.push_back(crc & 0xFF);
  frame.push_back(crc >> 8);
  return frame;
}

void fix_crc(std::vector<uint8_t>& frame) {
  frame.resize(frame.size() - 2);
  frame = with_crc(frame);
}

// A realistic pack. The serial is a placeholder in lower case.
Snapshot pack_snapshot(uint16_t cycles, uint16_t first_cell_mV) {
  Snapshot s{};
  std::strcpy(s.serial, "pack000001");
  s.firmware = 3020;
  s.capacity_Ah = 160;
  s.clock_hash = 0x3448A151;
  s.status = 0x00CF;
  s.soc_pct = 97;
  s.voltage_cV = 5617;
  s.current_cA = -11;
  s.temperature_C = 26;
  s.limit_cA = 9000;
  s.charge_limit_cA = 320;
  s.discharge_limit_cA = 8000;
  const int16_t sensors[5] = {260, 253, 253, 260, 259};
  std::memcpy(s.sensor_temps_dC, sensors, sizeof(sensors));
  s.cell_count = 16;
  s.cycles = cycles;
  s.pack_voltage_mV = 56224;
  s.cell_sum_mV = 56155;
  s.current_mA = -105;
  s.full_capacity_cAh = 14766;
  s.design_capacity_cAh = 16000;
  s.remaining_cAh = 14256;
  s.block2_soc_pct = 97;
  s.block2_word28 = 0x0610;
  for (int i = 0; i < 16; i++) {
    s.cells_mV[i] = 3510;
  }
  s.cells_mV[0] = first_cell_mV;
  s.temp_max_dC = 260;
  s.temp_min_dC = 253;
  s.cell_max_mV = 3520;
  s.cell_min_mV = 3472;
  return s;
}

enum class Slot { Pack, Empty, Silent };

struct Request {
  uint64_t t_ms;  // relative to the start of the test
  std::vector<uint8_t> bytes;
  uint64_t last_byte_ms;  // when the poller last received a byte before this request
};

// The fake line: the poller and a fake battery stack.
struct Sim {
  Poller poller;
  unsigned long base_ms = 0;
  uint64_t now_us = 0;
  uint64_t step_us = 1000;  // how often the main loop runs
  Slot slots[6] = {Slot::Silent, Slot::Pack, Slot::Empty, Slot::Empty, Slot::Empty, Slot::Empty};
  Snapshot snaps[6] = {};
  // For a Pack slot, the blocks (bit n for block n) answered as an empty slot: a master that has
  // just zeroed a lost pack's record, read before that pack's block 1 has been read again.
  uint8_t empty_blocks[6] = {};
  // For a Pack slot, the blocks (bit n for block n) left unanswered.
  uint8_t silent_blocks[6] = {};
  uint64_t silent_until_us = 0;
  uint64_t noise_every_us = 0;                    // when set, a junk byte reaches the poller this often
  std::deque<std::pair<uint64_t, uint8_t>> line;  // bytes on their way to the poller
  std::vector<Request> sent;
  uint64_t last_byte_ms = 0;  // when the poller last received a byte
  bool overlap = false;       // a request went out while a reply was still on the line
  // Optional fault applied to a reply before it goes out.
  std::function<void(const std::vector<uint8_t>& request, std::vector<uint8_t>& reply)> mangle;

  Sim() {
    for (auto& s : snaps) {
      s = pack_snapshot(740, 3517);
    }
  }

  // millis() is 32 bits on the ESP32, so the test clock wraps there too.
  unsigned long now_ms() const { return static_cast<uint32_t>(base_ms + now_us / 1000); }
  uint64_t t_ms() const { return now_us / 1000; }

  std::vector<uint8_t> answer(const std::vector<uint8_t>& request) {
    const uint8_t device = request[0];
    if (device < 1 || device > 5 || now_us < silent_until_us || slots[device] == Slot::Silent) {
      return {};
    }
    // build_reply answers as device 1 for the pack and as an empty slot for any other device.
    std::vector<uint8_t> req = request;
    const uint16_t start = request[2] << 8 | request[3];
    const uint8_t block = request[1] != 4                       ? 0
                          : start == givenergy_lv::BLOCK1_START ? 1
                          : start == givenergy_lv::BLOCK2_START ? 2
                                                                : 3;
    if (block != 0 && (silent_blocks[device] & (1u << block)) != 0) {
      return {};
    }
    const bool empty_block = block != 0 && (empty_blocks[device] & (1u << block)) != 0;
    req[0] = slots[device] == Slot::Pack && !empty_block ? 1 : 2;
    fix_crc(req);
    uint8_t out[givenergy_lv::MAX_REPLY_LEN];
    const size_t len = givenergy_lv::build_reply(req.data(), snaps[device], out);
    std::vector<uint8_t> reply(out, out + len);
    if (!reply.empty()) {
      reply[0] = device;
      fix_crc(reply);
    }
    return reply;
  }

  // Puts bytes on the line, one every byte time, the first at start_us.
  void put(const std::vector<uint8_t>& bytes, uint64_t start_us, uint64_t spacing_us = BYTE_US) {
    for (size_t i = 0; i < bytes.size(); i++) {
      line.emplace_back(start_us + (i + 1) * spacing_us, bytes[i]);
    }
    if (!std::is_sorted(line.begin(), line.end(), [](const auto& a, const auto& b) { return a.first < b.first; })) {
      std::stable_sort(line.begin(), line.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    }
  }

  void step() {
    now_us += step_us;
    uint8_t arrived[64];
    size_t count = 0;
    while (!line.empty() && line.front().first <= now_us) {
      last_byte_ms = t_ms();
      arrived[count++] = line.front().second;
      line.pop_front();
      if (count == sizeof(arrived) || line.empty() || line.front().first > now_us) {
        poller.on_bytes(arrived, count, now_ms());
        count = 0;
      }
    }
    if (noise_every_us != 0 && now_us % noise_every_us == 0) {
      const uint8_t junk = 0xA5;
      last_byte_ms = t_ms();
      poller.on_bytes(&junk, 1, now_ms());
    }
    uint8_t out[16];
    const size_t n = poller.next_request(now_ms(), out);
    if (n == 0) {
      return;
    }
    std::vector<uint8_t> request(out, out + n);
    sent.push_back({t_ms(), request, last_byte_ms});
    if (!line.empty()) {
      overlap = true;
      line.clear();  // the battery cuts its reply
    }
    std::vector<uint8_t> reply = answer(request);
    if (mangle) {
      mangle(request, reply);
    }
    put(reply, now_us + n * BYTE_US + REPLY_DELAY_US);
  }

  void run_ms(uint64_t ms) {
    const uint64_t end_us = now_us + ms * 1000;
    while (now_us < end_us) {
      step();
    }
  }

  std::vector<Request> requests(uint8_t function) const {
    std::vector<Request> out;
    for (const auto& r : sent) {
      if (r.bytes[1] == function) {
        out.push_back(r);
      }
    }
    return out;
  }
};

TEST(GivEnergyLvPoller, PollsHoldingEveryTwoSeconds) {
  Sim sim;
  sim.run_ms(60000);
  const auto fc3 = sim.requests(3);
  ASSERT_EQ(fc3.size(), 30u);
  for (size_t i = 0; i < fc3.size(); i++) {
    EXPECT_EQ(fc3[i].bytes, with_crc({0x01, 0x03, 0x00, 0x00, 0x00, 0x1C}));
    if (i > 0) {
      EXPECT_EQ(fc3[i].t_ms - fc3[i - 1].t_ms, givenergy_lv::HOLDING_PERIOD_MS);
    }
  }
  EXPECT_EQ(sim.poller.bad_replies(), 0u);
  EXPECT_NE(sim.poller.holding_good_ms(), 0u);
  EXPECT_EQ(sim.poller.holding().soc_pct, 97);
  EXPECT_EQ(sim.poller.holding().charge_limit_cA, 320);
}

TEST(GivEnergyLvPoller, NeverTwoRequestsInFlight) {
  Sim sim;
  sim.slots[2] = Slot::Pack;
  sim.slots[4] = Slot::Silent;
  // Every fifth reply is cut short, so the poller has to wait for the timeout.
  int n = 0;
  std::vector<uint64_t> cut;  // when each request with a cut reply went out
  sim.mangle = [&n, &cut, &sim](const std::vector<uint8_t>&, std::vector<uint8_t>& reply) {
    if (++n % 5 == 0 && reply.size() > 10) {
      reply.resize(10);
      cut.push_back(sim.t_ms());
    }
  };
  sim.run_ms(10 * 60 * 1000);
  EXPECT_FALSE(sim.overlap);
  ASSERT_GT(cut.size(), 100u);
  // After a reply that was cut short, the next request waits for the timeout and the silence.
  size_t checked = 0;
  for (size_t i = 1; i < sim.sent.size(); i++) {
    const uint64_t gap = sim.sent[i].t_ms - sim.sent[i - 1].t_ms;
    if (std::find(cut.begin(), cut.end(), sim.sent[i - 1].t_ms) != cut.end()) {
      EXPECT_GE(gap, givenergy_lv::REPLY_TIMEOUT_MS + givenergy_lv::SILENCE_AFTER_ERROR_MS);
      checked++;
    } else {
      EXPECT_GE(gap, 90u);  // long enough for any whole reply to arrive
    }
  }
  EXPECT_EQ(checked, cut.size() - (cut.back() == sim.sent.back().t_ms ? 1 : 0));
  EXPECT_GT(sim.poller.good_replies(), 1000u);
}

TEST(GivEnergyLvPoller, OnlyReadsEverLeave) {
  Sim sim;
  sim.slots[2] = Slot::Pack;
  std::mt19937 rng(12345);
  sim.mangle = [&rng](const std::vector<uint8_t>& request, std::vector<uint8_t>& reply) {
    switch (rng() % 12) {
      case 0:
        reply.clear();
        break;
      case 1:
        if (!reply.empty()) {
          reply[rng() % reply.size()] ^= 1 << (rng() % 8);
        }
        break;
      case 2:
        if (reply.size() > 3) {
          reply.resize(rng() % reply.size());
        }
        break;
      case 3:
        reply = with_crc({request[0], static_cast<uint8_t>(request[1] | 0x80), 0x04});
        break;
      case 4:
        for (int i = 0; i < 20; i++) {
          reply.push_back(rng() & 0xFF);
        }
        break;
      default:
        break;
    }
  };
  sim.step_us = 10000;  // a slow main loop, which also keeps this test quick
  sim.run_ms(24ull * 3600 * 1000);
  ASSERT_GT(sim.sent.size(), 100000u);
  for (const auto& r : sim.sent) {
    ASSERT_EQ(r.bytes.size(), givenergy_lv::REQUEST_LEN);
    ASSERT_TRUE(r.bytes[1] == 3 || r.bytes[1] == 4);
    ASSERT_EQ(givenergy_lv::crc16(r.bytes.data(), 6), r.bytes[6] | r.bytes[7] << 8);
  }
  EXPECT_FALSE(sim.overlap);
  EXPECT_GT(sim.poller.good_replies(), 100000u);
  EXPECT_GT(sim.poller.bad_replies(), 10000u);
}

TEST(GivEnergyLvPoller, FindsTwoPacksAndReadsTheirBlocks) {
  Sim sim;
  sim.slots[2] = Slot::Pack;
  sim.snaps[1] = pack_snapshot(740, 3517);
  sim.snaps[2] = pack_snapshot(512, 3333);
  sim.run_ms(10000);
  EXPECT_EQ(sim.poller.pack_count(), 2);
  EXPECT_TRUE(sim.poller.pack(1).present);
  EXPECT_TRUE(sim.poller.pack(2).present);
  for (uint8_t d = 3; d <= 5; d++) {
    EXPECT_FALSE(sim.poller.pack(d).present);
  }
  EXPECT_EQ(sim.poller.pack(1).snap.cycles, 740);
  EXPECT_EQ(sim.poller.pack(2).snap.cycles, 512);
  EXPECT_EQ(sim.poller.pack(1).snap.cells_mV[0], 3517);
  EXPECT_EQ(sim.poller.pack(2).snap.cells_mV[0], 3333);
  EXPECT_EQ(sim.poller.pack(2).snap.sensor_temps_dC[0], 260);
  EXPECT_EQ(sim.poller.pack(2).snap.full_capacity_cAh, 14766u);
  EXPECT_EQ(sim.poller.bad_replies(), 0u);
  // Every device was scanned for block 1 at the start.
  int scanned[6] = {};
  for (const auto& r : sim.requests(4)) {
    if (r.bytes[3] == givenergy_lv::BLOCK1_START && r.t_ms < 3000) {
      scanned[r.bytes[0]]++;
    }
  }
  for (int d = 1; d <= 5; d++) {
    EXPECT_GE(scanned[d], 1) << "device " << d;
  }
  // Empty slots are not read beyond the scan.
  for (const auto& r : sim.requests(4)) {
    if (r.bytes[0] >= 3) {
      EXPECT_EQ(r.bytes[3], givenergy_lv::BLOCK1_START);
    }
  }
}

TEST(GivEnergyLvPoller, PackThatVanishesIsDropped) {
  for (Slot gone : {Slot::Empty, Slot::Silent}) {
    Sim sim;
    sim.slots[2] = Slot::Pack;
    sim.run_ms(10000);
    ASSERT_EQ(sim.poller.pack_count(), 2);
    sim.slots[2] = gone;
    sim.run_ms(givenergy_lv::SCAN_PERIOD_MS + givenergy_lv::PACK_STALE_MS);
    EXPECT_FALSE(sim.poller.pack(2).present);
    EXPECT_EQ(sim.poller.pack_count(), 1);
    EXPECT_TRUE(sim.poller.pack(1).present);
  }
}

TEST(GivEnergyLvPoller, TimeoutThenSilence) {
  Sim sim;
  for (auto& s : sim.slots) {
    s = Slot::Silent;
  }
  sim.run_ms(20000);
  ASSERT_GT(sim.sent.size(), 10u);
  EXPECT_EQ(sim.sent[0].t_ms, 1u);
  EXPECT_EQ(sim.sent[1].t_ms - sim.sent[0].t_ms, givenergy_lv::REPLY_TIMEOUT_MS + givenergy_lv::SILENCE_AFTER_ERROR_MS);
  for (size_t i = 1; i < sim.sent.size(); i++) {
    EXPECT_GE(sim.sent[i].t_ms - sim.sent[i - 1].t_ms,
              givenergy_lv::REPLY_TIMEOUT_MS + givenergy_lv::SILENCE_AFTER_ERROR_MS);
  }
  EXPECT_EQ(sim.poller.good_replies(), 0u);
  // The last request may still be waiting for its timeout.
  EXPECT_GE(sim.poller.bad_replies(), sim.sent.size() - 1);
  EXPECT_LE(sim.poller.bad_replies(), sim.sent.size());
  EXPECT_EQ(sim.poller.holding_good_ms(), 0u);
  EXPECT_EQ(sim.poller.pack_count(), 0);
}

TEST(GivEnergyLvPoller, BadFrameThenSilence) {
  using Fault = std::function<void(std::vector<uint8_t>&)>;
  const Fault faults[] = {
      [](std::vector<uint8_t>& r) { r = with_crc({0x01, 0x83, 0x04}); },
      [](std::vector<uint8_t>& r) {
        r[0] = 2;
        fix_crc(r);
      },
      [](std::vector<uint8_t>& r) {
        r[1] = 4;
        fix_crc(r);
      },
      [](std::vector<uint8_t>& r) { r.back() ^= 0x55; },
  };
  for (size_t f = 0; f < 4; f++) {
    Sim sim;
    const Fault fault = faults[f];
    // The first holding reply is broken, and some noise follows it for 200 ms.
    sim.mangle = [&sim, fault](const std::vector<uint8_t>& request, std::vector<uint8_t>& reply) {
      if (request[1] == 3 && sim.sent.size() == 1) {
        fault(reply);
        const uint64_t end_us = sim.now_us + 8 * BYTE_US + REPLY_DELAY_US + reply.size() * BYTE_US;
        sim.put(std::vector<uint8_t>(20, 0x00), end_us, 10000);
      }
    };
    sim.run_ms(1000);
    ASSERT_GE(sim.sent.size(), 2u) << "fault " << f;
    EXPECT_EQ(sim.poller.bad_replies(), 1u) << "fault " << f;
    EXPECT_EQ(sim.poller.holding_good_ms(), 0u) << "fault " << f;
    EXPECT_EQ(sim.poller.holding().soc_pct, 0) << "fault " << f;
    // The last noise byte came at about 300 ms. Nothing goes out until 125 ms after it.
    EXPECT_GT(sim.sent[1].last_byte_ms, 250u) << "fault " << f;
    EXPECT_EQ(sim.sent[1].t_ms, sim.sent[1].last_byte_ms + givenergy_lv::SILENCE_AFTER_ERROR_MS) << "fault " << f;
  }
}

TEST(GivEnergyLvPoller, GarbageBetweenFramesIsIgnored) {
  Sim sim;
  sim.run_ms(150);  // the first holding reply is in
  ASSERT_EQ(sim.sent.size(), 1u);
  ASSERT_EQ(sim.poller.good_replies(), 1u);
  // A whole valid holding reply with a different state of charge, then a few stray bytes, all while
  // no request is in flight.
  Snapshot other = pack_snapshot(1, 1);
  other.soc_pct = 42;
  uint8_t out[givenergy_lv::MAX_REPLY_LEN];
  const auto poll = with_crc({0x01, 0x03, 0x00, 0x00, 0x00, 0x1C});
  const size_t len = givenergy_lv::build_reply(poll.data(), other, out);
  std::vector<uint8_t> garbage(out, out + len);
  garbage.insert(garbage.end(), {0xFF, 0x00, 0x12});
  sim.put(garbage, sim.now_us);
  sim.run_ms(1000);
  EXPECT_EQ(sim.poller.holding().soc_pct, 97);
  // The garbage ended at about 215 ms; the next request follows 125 ms of quiet.
  ASSERT_GE(sim.sent.size(), 2u);
  const uint64_t garbage_end_ms = (150000 + garbage.size() * BYTE_US + 999) / 1000;
  EXPECT_EQ(sim.sent[1].t_ms, garbage_end_ms + givenergy_lv::SILENCE_AFTER_ERROR_MS);
  EXPECT_EQ(sim.poller.bad_replies(), 0u);
}

TEST(GivEnergyLvPoller, WorksAcrossMillisWrap) {
  Sim sim;
  // The counter wraps 10.5 s in, halfway between two holding polls.
  sim.base_ms = 0xFFFFFFFFul - 10500;
  sim.run_ms(30000);
  const auto fc3 = sim.requests(3);
  ASSERT_EQ(fc3.size(), 15u);
  for (size_t i = 1; i < fc3.size(); i++) {
    EXPECT_EQ(fc3[i].t_ms - fc3[i - 1].t_ms, givenergy_lv::HOLDING_PERIOD_MS);
  }
  EXPECT_EQ(sim.poller.bad_replies(), 0u);
  EXPECT_EQ(sim.poller.pack_count(), 1);
  // The latest holding reply came after the wrap.
  EXPECT_LT(sim.poller.holding_good_ms(), 30000u);
  EXPECT_TRUE(sim.poller.pack(1).present);
  // Only the scan at the start reached the empty slots; the wrap did not trigger another.
  int empty_slot_reads = 0;
  for (const auto& r : sim.requests(4)) {
    empty_slot_reads += r.bytes[0] == 3 ? 1 : 0;
  }
  EXPECT_EQ(empty_slot_reads, 1);
}

TEST(GivEnergyLvPoller, BatteryBootIsTolerated) {
  Sim sim;
  sim.silent_until_us = 14100 * 1000ull;
  sim.run_ms(14100);
  EXPECT_EQ(sim.poller.good_replies(), 0u);
  EXPECT_EQ(sim.poller.holding_good_ms(), 0u);
  sim.run_ms(givenergy_lv::HOLDING_PERIOD_MS + 150);
  EXPECT_GT(sim.poller.good_replies(), 0u);
  EXPECT_NE(sim.poller.holding_good_ms(), 0u);
  EXPECT_EQ(sim.poller.holding().soc_pct, 97);
}

TEST(GivEnergyLvPoller, PacksAreFoundSoonAfterBatteryBoot) {
  Sim sim;
  sim.silent_until_us = 14000 * 1000ull;
  sim.run_ms(14000);
  ASSERT_EQ(sim.poller.pack_count(), 0);
  // Run until the first good holding reply, then give the scan a few seconds.
  while (sim.poller.holding_good_ms() == 0 && sim.t_ms() < 20000) {
    sim.step();
  }
  ASSERT_NE(sim.poller.holding_good_ms(), 0u);
  sim.run_ms(3000);
  EXPECT_EQ(sim.poller.pack_count(), 1);
  EXPECT_TRUE(sim.poller.pack(1).present);
  EXPECT_EQ(sim.poller.pack(1).snap.cycles, 740);
}

TEST(GivEnergyLvPoller, NoisyLineStillDropsStalePacks) {
  Sim sim;
  sim.slots[2] = Slot::Pack;
  sim.run_ms(10000);
  ASSERT_EQ(sim.poller.pack_count(), 2);
  // The battery goes quiet and junk arrives every 50 ms, so the line never has 125 ms of silence.
  for (auto& slot : sim.slots) {
    slot = Slot::Silent;
  }
  sim.noise_every_us = 50000;
  sim.run_ms(givenergy_lv::PACK_STALE_MS);
  EXPECT_EQ(sim.poller.pack_count(), 0);
  EXPECT_FALSE(sim.poller.pack(1).present);
  EXPECT_FALSE(sim.poller.pack(2).present);
}

TEST(GivEnergyLvPoller, PackWhoseBlock1TurnsEmptyIsDroppedQuickly) {
  Sim sim;
  sim.slots[2] = Slot::Pack;
  sim.run_ms(10000);
  ASSERT_EQ(sim.poller.pack_count(), 2);
  sim.slots[2] = Slot::Empty;
  // Two pack cycles at most: six blocks each, at no more than seven blocks per holding period.
  const uint64_t start = sim.t_ms();
  while (sim.poller.pack(2).present && sim.t_ms() - start < 10000) {
    sim.step();
  }
  EXPECT_FALSE(sim.poller.pack(2).present);
  EXPECT_LE(sim.t_ms() - start, 4000u);  // well before the next scan or the stale timer
  EXPECT_TRUE(sim.poller.pack(1).present);
  EXPECT_EQ(sim.poller.bad_replies(), 0u);
}

TEST(GivEnergyLvPoller, GoodReplyWithTrailingJunkDecodesThenWaitsForQuiet) {
  Poller poller;
  uint8_t request[16];
  ASSERT_EQ(poller.next_request(0, request), givenergy_lv::REQUEST_LEN);
  ASSERT_EQ(request[1], 3);
  uint8_t reply[givenergy_lv::MAX_REPLY_LEN + 3];
  const size_t len = givenergy_lv::build_reply(request, pack_snapshot(740, 3517), reply);
  reply[len] = 0x00;
  reply[len + 1] = 0xFF;
  reply[len + 2] = 0x12;
  poller.on_bytes(reply, len + 3, 200);
  EXPECT_EQ(poller.good_replies(), 1u);
  EXPECT_EQ(poller.bad_replies(), 0u);
  EXPECT_EQ(poller.holding_good_ms(), 200u);
  EXPECT_EQ(poller.holding().soc_pct, 97);
  uint8_t out[16];
  EXPECT_EQ(poller.next_request(200 + givenergy_lv::SILENCE_AFTER_ERROR_MS - 1, out), 0u);
  EXPECT_EQ(poller.next_request(200 + givenergy_lv::SILENCE_AFTER_ERROR_MS, out), givenergy_lv::REQUEST_LEN);
}

}  // namespace

TEST(GivEnergyLvPoller, PackIsCompleteOnlyOnceBlocks2And3AreRead) {
  for (Slot gone : {Slot::Empty, Slot::Silent}) {
    Sim sim;
    // Block 1 from the scan makes the pack present; blocks 2 and 3 have not been read yet.
    while (!sim.poller.pack(1).present && sim.t_ms() < 10000) {
      sim.step();
    }
    ASSERT_TRUE(sim.poller.pack(1).present);
    EXPECT_FALSE(sim.poller.pack(1).complete());
    while (!sim.poller.pack(1).complete() && sim.t_ms() < 10000) {
      sim.step();
    }
    EXPECT_TRUE(sim.poller.pack(1).complete());

    sim.slots[1] = gone;
    sim.run_ms(givenergy_lv::SCAN_PERIOD_MS + givenergy_lv::PACK_STALE_MS);
    EXPECT_FALSE(sim.poller.pack(1).present);
    EXPECT_FALSE(sim.poller.pack(1).complete());

    // Back again: incomplete until its blocks 2 and 3 have been read afresh.
    sim.slots[1] = Slot::Pack;
    const uint64_t start = sim.t_ms();
    while (!sim.poller.pack(1).present && sim.t_ms() - start < 2 * givenergy_lv::SCAN_PERIOD_MS) {
      sim.step();
    }
    ASSERT_TRUE(sim.poller.pack(1).present);
    EXPECT_FALSE(sim.poller.pack(1).complete());
  }
}

TEST(GivEnergyLvPoller, PackThatJoinsARunningStackIsFoundAndCounted) {
  Sim sim;
  sim.snaps[2] = pack_snapshot(512, 3333);
  sim.snaps[2].current_mA = -2000;
  sim.run_ms(10000);
  ASSERT_EQ(sim.poller.pack_count(), 1);
  ASSERT_TRUE(sim.poller.pack(1).complete());

  sim.slots[2] = Slot::Pack;  // a second pack is connected
  const uint64_t start = sim.t_ms();
  while (!sim.poller.pack(2).present && sim.t_ms() - start < givenergy_lv::SCAN_PERIOD_MS + 10000) {
    sim.step();
  }
  ASSERT_TRUE(sim.poller.pack(2).present);
  EXPECT_LE(sim.t_ms() - start, givenergy_lv::SCAN_PERIOD_MS + 3000);
  const uint64_t found = sim.t_ms();
  while (!sim.poller.pack(2).complete() && sim.t_ms() - found < 10000) {
    sim.step();
  }
  ASSERT_TRUE(sim.poller.pack(2).complete());
  EXPECT_LE(sim.t_ms() - found, 4000u);

  DATALAYER_BATTERY_TYPE battery;
  givenergy_lv::map_to_datalayer(sim.poller, battery, 560);
  EXPECT_EQ(battery.info.number_of_cells, 32);
  EXPECT_EQ(battery.status.cell_voltages_mV[0], 3517);
  EXPECT_EQ(battery.status.cell_voltages_mV[16], 3333);
  EXPECT_EQ(battery.status.current_dA, (-105 - 2000) / 100);
  EXPECT_EQ(sim.poller.bad_replies(), 0u);
}

TEST(GivEnergyLvPoller, PackThatReturnsIsReadAfreshBeforeItCounts) {
  Sim sim;
  sim.slots[2] = Slot::Pack;
  sim.run_ms(10000);
  ASSERT_TRUE(sim.poller.pack(2).complete());

  sim.slots[2] = Slot::Empty;
  const uint64_t start = sim.t_ms();
  while (sim.poller.pack(2).present && sim.t_ms() - start < 10000) {
    sim.step();
  }
  ASSERT_FALSE(sim.poller.pack(2).present);

  // It comes back with new readings, which must be read before the pack counts again.
  sim.snaps[2] = pack_snapshot(513, 3456);
  sim.snaps[2].current_mA = -3000;
  sim.slots[2] = Slot::Pack;
  const uint64_t back = sim.t_ms();
  while (!sim.poller.pack(2).present && sim.t_ms() - back < givenergy_lv::SCAN_PERIOD_MS + 10000) {
    sim.step();
  }
  ASSERT_TRUE(sim.poller.pack(2).present);
  DATALAYER_BATTERY_TYPE battery;
  int incomplete_passes = 0;
  while (!sim.poller.pack(2).complete() && sim.t_ms() - back < givenergy_lv::SCAN_PERIOD_MS + 20000) {
    // Until pack 2 is read again no pack figures are used and nothing may run.
    givenergy_lv::map_to_datalayer(sim.poller, battery, 560);
    EXPECT_EQ(battery.info.number_of_cells, 0);
    EXPECT_EQ(battery.status.max_charge_current_dA, 0);
    EXPECT_EQ(battery.status.max_discharge_current_dA, 0);
    incomplete_passes++;
    sim.step();
  }
  ASSERT_TRUE(sim.poller.pack(2).complete());
  EXPECT_GT(incomplete_passes, 0);
  givenergy_lv::map_to_datalayer(sim.poller, battery, 560);
  EXPECT_EQ(battery.info.number_of_cells, 32);
  EXPECT_EQ(battery.status.cell_voltages_mV[16], 3456);
  EXPECT_EQ(battery.status.current_dA, (-105 - 3000) / 100);
  EXPECT_EQ(sim.poller.pack(2).snap.cycles, 513);
}

// A master that loses a pack zeroes its record and answers for it as an empty slot, and the first
// such reply can come through block 2 or block 3 while block 1 was last read with the pack's own
// values. That pack is dropped at once and never counts: its cells would read 0 mV.
TEST(GivEnergyLvPoller, PackWhoseBlock2Or3TurnsEmptyIsDropped) {
  for (uint8_t block : {2, 3}) {
    Sim sim;
    sim.slots[2] = Slot::Pack;
    sim.run_ms(10000);
    ASSERT_TRUE(sim.poller.pack(2).complete());

    sim.empty_blocks[2] = static_cast<uint8_t>(1u << block);
    const uint64_t start = sim.t_ms();
    while (sim.poller.pack(2).present && sim.t_ms() - start < 10000) {
      sim.step();
    }
    EXPECT_FALSE(sim.poller.pack(2).present) << "block " << int(block);
    EXPECT_LE(sim.t_ms() - start, 4000u) << "block " << int(block);
    EXPECT_TRUE(sim.poller.pack(1).complete());

    // Block 1 still reads the pack, so each scan finds it again, but it never counts: while it is
    // present nothing runs, and once it is dropped again only pack 1 is used.
    DATALAYER_BATTERY_TYPE battery;
    for (uint64_t t = 0; t < 3 * givenergy_lv::SCAN_PERIOD_MS; t += 1000) {
      sim.run_ms(1000);
      EXPECT_FALSE(sim.poller.pack(2).complete()) << "block " << int(block);
      givenergy_lv::map_to_datalayer(sim.poller, battery, 552);
      if (sim.poller.pack(2).present) {
        ASSERT_EQ(battery.info.number_of_cells, 0) << "block " << int(block);
        EXPECT_EQ(battery.status.max_discharge_current_dA, 0) << "block " << int(block);
      } else {
        ASSERT_EQ(battery.info.number_of_cells, 16) << "block " << int(block);
      }
      EXPECT_GT(battery.status.cell_min_voltage_mV, 3000) << "block " << int(block);
      EXPECT_GT(battery.status.temperature_min_dC, 0) << "block " << int(block);
    }
    EXPECT_EQ(sim.poller.bad_replies(), 0u);
  }
}

// One block that stops arriving while the others still do: once it is older than PACK_STALE_MS the
// pack is no longer complete, so its old readings stop counting, and it is complete again once the
// block is read again.
TEST(GivEnergyLvPoller, PackWithOneStaleBlockIsNotComplete) {
  for (uint8_t block : {2, 3}) {
    Sim sim;
    sim.snaps[1].firmware = 3022;
    sim.run_ms(10000);
    ASSERT_TRUE(sim.poller.pack(1).complete());
    DATALAYER_BATTERY_TYPE battery;
    givenergy_lv::map_to_datalayer(sim.poller, battery, 552);
    ASSERT_GT(battery.status.max_discharge_current_dA, 0);

    sim.silent_blocks[1] = static_cast<uint8_t>(1u << block);
    sim.run_ms(givenergy_lv::PACK_STALE_MS - 5000);
    EXPECT_TRUE(sim.poller.pack(1).complete()) << "block " << int(block);
    sim.run_ms(10000);
    EXPECT_TRUE(sim.poller.pack(1).present) << "block " << int(block);
    EXPECT_FALSE(sim.poller.pack(1).complete()) << "block " << int(block);
    givenergy_lv::map_to_datalayer(sim.poller, battery, 552);
    EXPECT_EQ(battery.info.number_of_cells, 0) << "block " << int(block);
    EXPECT_EQ(battery.status.max_charge_current_dA, 0) << "block " << int(block);
    EXPECT_EQ(battery.status.max_discharge_current_dA, 0) << "block " << int(block);

    sim.silent_blocks[1] = 0;
    sim.run_ms(5000);
    EXPECT_TRUE(sim.poller.pack(1).complete()) << "block " << int(block);
  }
}

TEST(GivEnergyLvPoller, ScanIsDoneOnceEveryDeviceHasAnswered) {
  Sim sim;
  EXPECT_FALSE(sim.poller.scan_done());
  while (!sim.poller.scan_done() && sim.t_ms() < 10000) {
    sim.step();
  }
  EXPECT_TRUE(sim.poller.scan_done());
  EXPECT_LE(sim.t_ms(), 4000u);
  // Every device had its scan request answered or timed out by then.
  for (uint8_t d = 1; d <= 5; d++) {
    bool scanned = false;
    for (const auto& r : sim.requests(4)) {
      scanned = scanned || (r.bytes[0] == d && r.bytes[3] == givenergy_lv::BLOCK1_START);
    }
    EXPECT_TRUE(scanned) << "device " << int(d);
  }
}

// A scan that ran while the battery did not answer at all does not count.
TEST(GivEnergyLvPoller, ScanBeforeTheBatteryAnswersDoesNotCount) {
  Sim sim;
  sim.silent_until_us = 14000 * 1000ull;
  sim.run_ms(14000);
  EXPECT_FALSE(sim.poller.scan_done());
  while (sim.poller.holding_good_ms() == 0 && sim.t_ms() < 20000) {
    sim.step();
  }
  ASSERT_NE(sim.poller.holding_good_ms(), 0u);
  sim.run_ms(4000);
  EXPECT_TRUE(sim.poller.scan_done());
  EXPECT_EQ(sim.poller.pack_count(), 1);
}

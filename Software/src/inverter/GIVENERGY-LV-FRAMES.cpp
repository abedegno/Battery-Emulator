#include "GIVENERGY-LV-FRAMES.h"

#include <string.h>

namespace givenergy_lv {

namespace {

// Where each value sits on the wire. The encoder and the decoders both use these, so they cannot
// disagree about the layout.

// Holding registers, by register number.
constexpr int HR_MARKER = 0;  // 0x0065 on every battery seen
constexpr int HR_SERIAL = 5;  // HR5 to HR9, two ASCII characters each
constexpr int HR_CAPACITY = 11;
constexpr int HR_HARDWARE = 12;
constexpr int HR_FIRMWARE = 13;
constexpr int HR_15 = 15;
constexpr int HR_CLOCK_LOW = 17;
constexpr int HR_CLOCK_HIGH = 18;
constexpr int HR_STATUS = 19;
constexpr int HR_ALARMS = 20;
constexpr int HR_SOC = 21;
constexpr int HR_VOLTAGE = 22;
constexpr int HR_CURRENT = 23;
constexpr int HR_TEMPERATURE = 24;
constexpr int HR_LIMIT = 25;
constexpr int HR_CHARGE_LIMIT = 26;
constexpr int HR_DISCHARGE_LIMIT = 27;

// IR block 1, by byte offset into the register data.
constexpr size_t B1_SERIAL = 0;
constexpr size_t B1_SERIAL_WIDTH = 20;  // the serial padded with spaces
constexpr size_t B1_TEMPS = 22;         // five signed temperatures, 0.1 degrees C
constexpr int B1_TEMP_COUNT = 5;
constexpr size_t B1_WORD32 = 32;  // 0x0001 on a pack
constexpr size_t B1_WORD34 = 34;  // 0x0008 on a pack

// IR block 2, by byte offset. Several values are not aligned to a register.
constexpr size_t B2_CELL_COUNT = 0;
constexpr size_t B2_CYCLES = 1;
constexpr size_t B2_PACK_VOLTAGE = 5;
constexpr size_t B2_CELL_SUM = 7;
constexpr size_t B2_CURRENT = 9;     // i32 BE, mA
constexpr size_t B2_FULL = 13;       // u32 BE, 0.01 Ah
constexpr size_t B2_DESIGN = 17;     // u32 BE, 0.01 Ah
constexpr size_t B2_REMAINING = 21;  // u32 BE, 0.01 Ah
constexpr size_t B2_SOC = 25;
constexpr size_t B2_WORD28 = 28;
constexpr size_t B2_WORD32 = 32;
constexpr size_t B2_FIRMWARE = 35;

// IR block 3, by byte offset.
constexpr size_t B3_CELLS = 0;
constexpr int B3_CELL_COUNT = 16;
constexpr size_t B3_TEMP_MAX = 32;
constexpr size_t B3_TEMP_MIN = 34;
constexpr size_t B3_CELL_MAX = 36;
constexpr size_t B3_CELL_MIN = 38;

// Reply framing.
constexpr size_t FC3_DATA = 3;  // device, function, byte count
constexpr size_t FC4_DATA = 4;  // device, function, start address
constexpr size_t CRC_LEN = 2;

void put16(uint8_t* p, uint16_t value) {
  p[0] = value >> 8;
  p[1] = value & 0xFF;
}

void put32(uint8_t* p, uint32_t value) {
  put16(p, static_cast<uint16_t>(value >> 16));
  put16(p + 2, static_cast<uint16_t>(value & 0xFFFF));
}

uint16_t get16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0] << 8 | p[1]);
}

uint32_t get32(const uint8_t* p) {
  return static_cast<uint32_t>(get16(p)) << 16 | get16(p + 2);
}

// True when the last two bytes of the frame are its CRC, low byte first.
bool crc_ok(const uint8_t* frame, size_t len) {
  return len >= CRC_LEN + 1 && crc16(frame, len - CRC_LEN) == (frame[len - 2] | frame[len - 1] << 8);
}

// Appends the CRC, low byte first, and returns the frame length.
size_t finish(uint8_t* out, size_t len) {
  const uint16_t crc = crc16(out, len);
  out[len] = crc & 0xFF;
  out[len + 1] = crc >> 8;
  return len + 2;
}

size_t exception(uint8_t* out, uint8_t device, uint8_t function, uint8_t code) {
  out[0] = device;
  out[1] = function | 0x80;
  out[2] = code;
  return finish(out, 3);
}

// The serial as the battery sends it: ASCII, padded with spaces.
void put_serial(uint8_t* p, size_t width, const char* serial) {
  memset(p, ' ', width);
  for (size_t i = 0; i < width && serial[i] != '\0'; i++) {
    p[i] = serial[i];
  }
}

// The reverse of put_serial: the first SERIAL_LEN bytes, without the padding.
void get_serial(const uint8_t* p, char* serial) {
  size_t len = SERIAL_LEN;
  while (len > 0 && (p[len - 1] == ' ' || p[len - 1] == '\0')) {
    len--;
  }
  memcpy(serial, p, len);
  serial[len] = '\0';
}

void holding_registers(const Snapshot& s, uint16_t* r) {
  uint8_t serial[SERIAL_LEN];
  put_serial(serial, sizeof(serial), s.serial);
  r[HR_MARKER] = 0x0065;  // device marker
  r[1] = r[2] = r[3] = r[4] = 0xFFFF;
  for (int i = 0; i < 5; i++) {
    r[HR_SERIAL + i] = get16(serial + 2 * i);
  }
  r[10] = 0xFFFF;
  r[HR_CAPACITY] = s.capacity_Ah;
  r[HR_HARDWARE] = 0x0030;  // hardware revision
  r[HR_FIRMWARE] = s.firmware;
  r[14] = r[HR_15] = r[16] = 0;
  r[HR_CLOCK_LOW] = s.clock_hash & 0xFFFF;
  r[HR_CLOCK_HIGH] = s.clock_hash >> 16;
  r[HR_STATUS] = s.status;
  r[HR_ALARMS] = s.alarms;
  r[HR_SOC] = s.soc_pct;
  r[HR_VOLTAGE] = s.voltage_cV;
  r[HR_CURRENT] = static_cast<uint16_t>(s.current_cA);
  r[HR_TEMPERATURE] = static_cast<uint16_t>(s.temperature_C);
  r[HR_LIMIT] = s.limit_cA;
  r[HR_CHARGE_LIMIT] = s.charge_limit_cA;
  r[HR_DISCHARGE_LIMIT] = s.discharge_limit_cA;
}

constexpr uint16_t EMPTY_SLOT_TEMPERATURE = 0xF556;  // -273.0 °C

size_t block1(const Snapshot* s, uint8_t* d) {
  memset(d, 0, BLOCK1_COUNT * 2);
  for (int i = 0; i < B1_TEMP_COUNT; i++) {
    put16(d + B1_TEMPS + 2 * i, s ? static_cast<uint16_t>(s->sensor_temps_dC[i]) : EMPTY_SLOT_TEMPERATURE);
  }
  if (s) {
    put_serial(d + B1_SERIAL, B1_SERIAL_WIDTH, s->serial);
    put16(d + B1_WORD32, 0x0001);
    put16(d + B1_WORD34, 0x0008);
  }
  return BLOCK1_COUNT * 2;
}

size_t block2(const Snapshot* s, uint8_t* d) {
  memset(d, 0, BLOCK2_COUNT * 2);
  if (s) {
    d[B2_CELL_COUNT] = s->cell_count;
    put16(d + B2_CYCLES, s->cycles);
    put16(d + B2_PACK_VOLTAGE, s->pack_voltage_mV);
    put16(d + B2_CELL_SUM, s->cell_sum_mV);
    put32(d + B2_CURRENT, static_cast<uint32_t>(s->current_mA));
    put32(d + B2_FULL, s->full_capacity_cAh);
    put32(d + B2_DESIGN, s->design_capacity_cAh);
    put32(d + B2_REMAINING, s->remaining_cAh);
    d[B2_SOC] = s->block2_soc_pct;
    put16(d + B2_WORD28, s->block2_word28);
    put16(d + B2_WORD32, s->block2_word32);
    put16(d + B2_FIRMWARE, s->firmware);
  }
  return BLOCK2_COUNT * 2;
}

size_t block3(const Snapshot* s, uint8_t* d) {
  memset(d, 0, BLOCK3_COUNT * 2);
  if (s) {
    for (int i = 0; i < B3_CELL_COUNT; i++) {
      put16(d + B3_CELLS + 2 * i, s->cells_mV[i]);
    }
    put16(d + B3_TEMP_MAX, static_cast<uint16_t>(s->temp_max_dC));
    put16(d + B3_TEMP_MIN, static_cast<uint16_t>(s->temp_min_dC));
    put16(d + B3_CELL_MAX, s->cell_max_mV);
    put16(d + B3_CELL_MIN, s->cell_min_mV);
  } else {
    put16(d + B3_TEMP_MAX, EMPTY_SLOT_TEMPERATURE);
    put16(d + B3_TEMP_MIN, EMPTY_SLOT_TEMPERATURE);
  }
  return BLOCK3_COUNT * 2;
}

// The register data of a valid FC4 reply to the block at start and count, or nullptr.
const uint8_t* block_data(const uint8_t* reply, size_t len, uint16_t start, uint16_t count) {
  if (len != FC4_DATA + count * 2 + CRC_LEN || reply[1] != 4 || get16(reply + 2) != start || !crc_ok(reply, len)) {
    return nullptr;
  }
  return reply + FC4_DATA;
}

}  // namespace

uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
  }
  return crc;
}

bool is_request(const uint8_t* frame) {
  if (frame[1] != 3 && frame[1] != 4 && frame[1] != 6) {
    return false;
  }
  return crc16(frame, 6) == (frame[6] | frame[7] << 8);
}

bool valid_serial(const char* serial) {
  size_t len = 0;
  for (; serial[len] != '\0'; len++) {
    const char c = serial[len];
    const bool alnum = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
    if (!alnum || len == SERIAL_LEN) {
      return false;
    }
  }
  return len == SERIAL_LEN;
}

size_t build_reply(const uint8_t* request, const Snapshot& s, uint8_t* out) {
  const uint8_t device = request[0];
  const uint8_t function = request[1];
  const uint16_t start = get16(request + 2);
  const uint16_t count = get16(request + 4);
  if (device < PACK_DEVICE || device > LAST_DEVICE) {
    return 0;
  }
  const bool present = device == PACK_DEVICE;

  switch (function) {
    case 3: {
      // The master battery only answers holding polls for itself.
      if (!present) {
        return 0;
      }
      if (count == 0 || start + count > HOLDING_COUNT) {
        return exception(out, device, function, 2);
      }
      uint16_t registers[HOLDING_COUNT];
      holding_registers(s, registers);
      out[0] = device;
      out[1] = function;
      out[2] = count * 2;
      for (uint16_t i = 0; i < count; i++) {
        put16(out + 3 + 2 * i, registers[start + i]);
      }
      return finish(out, 3 + count * 2);
    }
    case 4: {
      // No byte count: GivEnergy echoes the start address instead.
      out[0] = device;
      out[1] = function;
      put16(out + 2, start);
      const Snapshot* pack = present ? &s : nullptr;
      size_t len;
      if (start == BLOCK1_START && count == BLOCK1_COUNT) {
        len = block1(pack, out + 4);
      } else if (start == BLOCK2_START && count == BLOCK2_COUNT) {
        len = block2(pack, out + 4);
      } else if (start == BLOCK3_START && count == BLOCK3_COUNT) {
        len = block3(pack, out + 4);
      } else {
        return exception(out, device, function, 2);
      }
      return finish(out, 4 + len);
    }
    case 6:
      // Firmware 3022 acknowledges a write with the master address, FC6, a zero status and the CRC.
      out[0] = PACK_DEVICE;
      out[1] = function;
      out[2] = 0;
      return finish(out, 3);
    default:
      return 0;
  }
}

size_t build_read_request(uint8_t device, uint8_t function, uint16_t start, uint16_t count, uint8_t* out) {
  if (function != 3 && function != 4) {
    return 0;
  }
  out[0] = device;
  out[1] = function;
  put16(out + 2, start);
  put16(out + 4, count);
  return finish(out, 6);
}

size_t expected_reply_len(const uint8_t* request) {
  const uint16_t count = get16(request + 4);
  switch (request[1]) {
    case 3:
      return FC3_DATA + count * 2 + CRC_LEN;
    case 4:
      return FC4_DATA + count * 2 + CRC_LEN;
    default:
      return 0;
  }
}

ReplyStatus check_reply(const uint8_t* request, const uint8_t* reply, size_t len) {
  const uint8_t device = request[0];
  const uint8_t function = request[1];
  const size_t expected = expected_reply_len(request);
  if (expected == 0) {
    return ReplyStatus::Mismatch;
  }
  if (len < 2) {
    return ReplyStatus::Incomplete;
  }
  if (reply[1] == (function | 0x80)) {
    if (len < EXCEPTION_LEN) {
      return ReplyStatus::Incomplete;
    }
    if (len > EXCEPTION_LEN) {
      return ReplyStatus::Mismatch;
    }
    if (!crc_ok(reply, len)) {
      return ReplyStatus::BadCrc;
    }
    return reply[0] == device ? ReplyStatus::Exception : ReplyStatus::Mismatch;
  }
  if (len >= FC4_DATA + CRC_LEN && crc_ok(reply, len)) {
    // A whole frame. It must be the reply to this request.
    const bool header_ok =
        reply[0] == device && reply[1] == function &&
        (function == 3 ? reply[2] == get16(request + 4) * 2 : get16(reply + 2) == get16(request + 2));
    if (header_ok && len == expected) {
      return ReplyStatus::Ok;
    }
    // The start of the right reply can still end in two bytes that happen to pass the CRC.
    if (header_ok && len < expected) {
      return ReplyStatus::Incomplete;
    }
    return ReplyStatus::Mismatch;
  }
  return len < expected ? ReplyStatus::Incomplete : ReplyStatus::BadCrc;
}

bool decode_holding(const uint8_t* reply, size_t len, Snapshot& s) {
  if (len != FC3_DATA + HOLDING_COUNT * 2 + CRC_LEN || reply[1] != 3 || reply[2] != HOLDING_COUNT * 2 ||
      !crc_ok(reply, len)) {
    return false;
  }
  const uint8_t* d = reply + FC3_DATA;
  auto reg = [d](int n) {
    return get16(d + 2 * n);
  };
  get_serial(d + 2 * HR_SERIAL, s.serial);
  s.hr0 = reg(HR_MARKER);
  s.capacity_Ah = reg(HR_CAPACITY);
  s.firmware = reg(HR_FIRMWARE);
  s.hr15 = reg(HR_15);
  s.clock_hash = static_cast<uint32_t>(reg(HR_CLOCK_HIGH)) << 16 | reg(HR_CLOCK_LOW);
  s.status = reg(HR_STATUS);
  s.alarms = reg(HR_ALARMS);
  s.soc_pct = reg(HR_SOC);
  s.voltage_cV = reg(HR_VOLTAGE);
  s.current_cA = static_cast<int16_t>(reg(HR_CURRENT));
  s.temperature_C = static_cast<int16_t>(reg(HR_TEMPERATURE));
  s.limit_cA = reg(HR_LIMIT);
  s.charge_limit_cA = reg(HR_CHARGE_LIMIT);
  s.discharge_limit_cA = reg(HR_DISCHARGE_LIMIT);
  return true;
}

bool decode_block1(const uint8_t* reply, size_t len, Snapshot& s) {
  const uint8_t* d = block_data(reply, len, BLOCK1_START, BLOCK1_COUNT);
  if (!d) {
    return false;
  }
  get_serial(d + B1_SERIAL, s.serial);
  for (int i = 0; i < B1_TEMP_COUNT; i++) {
    s.sensor_temps_dC[i] = static_cast<int16_t>(get16(d + B1_TEMPS + 2 * i));
  }
  return true;
}

bool decode_block2(const uint8_t* reply, size_t len, Snapshot& s) {
  const uint8_t* d = block_data(reply, len, BLOCK2_START, BLOCK2_COUNT);
  if (!d) {
    return false;
  }
  s.cell_count = d[B2_CELL_COUNT];
  s.cycles = get16(d + B2_CYCLES);
  s.pack_voltage_mV = get16(d + B2_PACK_VOLTAGE);
  s.cell_sum_mV = get16(d + B2_CELL_SUM);
  s.current_mA = static_cast<int32_t>(get32(d + B2_CURRENT));
  s.full_capacity_cAh = get32(d + B2_FULL);
  s.design_capacity_cAh = get32(d + B2_DESIGN);
  s.remaining_cAh = get32(d + B2_REMAINING);
  s.block2_soc_pct = d[B2_SOC];
  s.block2_word28 = get16(d + B2_WORD28);
  s.block2_word32 = get16(d + B2_WORD32);
  s.firmware = get16(d + B2_FIRMWARE);
  return true;
}

bool decode_block3(const uint8_t* reply, size_t len, Snapshot& s) {
  const uint8_t* d = block_data(reply, len, BLOCK3_START, BLOCK3_COUNT);
  if (!d) {
    return false;
  }
  for (int i = 0; i < B3_CELL_COUNT; i++) {
    s.cells_mV[i] = get16(d + B3_CELLS + 2 * i);
  }
  s.temp_max_dC = static_cast<int16_t>(get16(d + B3_TEMP_MAX));
  s.temp_min_dC = static_cast<int16_t>(get16(d + B3_TEMP_MIN));
  s.cell_max_mV = get16(d + B3_CELL_MAX);
  s.cell_min_mV = get16(d + B3_CELL_MIN);
  return true;
}

namespace {

// Compares the reply's block with what the encoder sends for an empty slot.
bool block_is_absent(const uint8_t* reply, size_t len, uint16_t start, uint16_t count,
                     size_t (*encode)(const Snapshot*, uint8_t*)) {
  const uint8_t* d = block_data(reply, len, start, count);
  if (!d) {
    return false;
  }
  uint8_t empty[MAX_REPLY_LEN];  // larger than any block
  const size_t n = encode(nullptr, empty);
  return memcmp(d, empty, n) == 0;
}

}  // namespace

bool block1_is_absent(const uint8_t* reply, size_t len) {
  return block_is_absent(reply, len, BLOCK1_START, BLOCK1_COUNT, block1);
}

bool block2_is_absent(const uint8_t* reply, size_t len) {
  return block_is_absent(reply, len, BLOCK2_START, BLOCK2_COUNT, block2);
}

bool block3_is_absent(const uint8_t* reply, size_t len) {
  return block_is_absent(reply, len, BLOCK3_START, BLOCK3_COUNT, block3);
}

}  // namespace givenergy_lv

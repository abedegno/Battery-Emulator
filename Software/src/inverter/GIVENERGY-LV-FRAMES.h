#ifndef GIVENERGY_LV_FRAMES_H
#define GIVENERGY_LV_FRAMES_H

#include <stddef.h>
#include <stdint.h>

// Wire format of the GivEnergy LV battery bus as a G3 inverter polls it.
// Modbus RTU, except that FC4 replies echo the start address where standard
// Modbus has a byte count. The tests hold golden frames from a real battery.
namespace givenergy_lv {

constexpr size_t REQUEST_LEN = 8;
constexpr size_t MAX_REPLY_LEN = 61;  // FC3 reply to HR0..HR27
constexpr uint8_t PACK_DEVICE = 1;    // the pack; 2 to 5 are empty slots
constexpr uint8_t LAST_DEVICE = 5;
constexpr uint16_t HOLDING_COUNT = 28;
constexpr size_t SERIAL_LEN = 10;    // HR5 to HR9, and the start of IR block 1
constexpr size_t EXCEPTION_LEN = 5;  // an exception reply: device, 0x80 | function, code, CRC

// The three input-register blocks the inverter reads from each device.
constexpr uint16_t BLOCK1_START = 0x00, BLOCK1_COUNT = 21;
constexpr uint16_t BLOCK2_START = 0x15, BLOCK2_COUNT = 19;
constexpr uint16_t BLOCK3_START = 0x28, BLOCK3_COUNT = 20;

uint16_t crc16(const uint8_t* data, size_t len);

// True for an 8-byte FC3, FC4 or FC6 request with a valid CRC.
bool is_request(const uint8_t* frame);

// True for a serial the module can send as it is: exactly SERIAL_LEN letters or digits, as on a
// real battery (DX2319G000). A shorter one would be padded with spaces on the wire, and the
// inverter passes the serial on to GivTCP, which builds MQTT topics and Home Assistant entity IDs
// from it.
bool valid_serial(const char* serial);

// Every value the battery puts on the wire, already in wire units. The
// inverter module fills it from the datalayer; the tests fill it from a
// capture.
struct Snapshot {
  char serial[SERIAL_LEN + 1];  // 10 ASCII characters
  uint16_t firmware;            // HR13 and IR block 2. 3011 or higher makes the G3 use HR26/HR27
  // Holding registers
  uint16_t capacity_Ah;         // HR11
  uint32_t clock_hash;          // HR17 (low half) and HR18 (high half); ticks once a second
  uint16_t status;              // HR19
  uint16_t alarms;              // HR20
  uint16_t soc_pct;             // HR21
  uint16_t voltage_cV;          // HR22, 0.01 V
  int16_t current_cA;           // HR23, 0.01 A, positive = charging
  int16_t temperature_C;        // HR24
  uint16_t limit_cA;            // HR25, only used by the G3 below firmware 3011
  uint16_t charge_limit_cA;     // HR26
  uint16_t discharge_limit_cA;  // HR27
  // Read back from a real battery only. The encoder always sends 0x0065 in HR0 and 0 in HR15.
  uint16_t hr15;
  uint16_t hr0;
  // IR block 1
  int16_t sensor_temps_dC[5];
  // IR block 2
  uint8_t cell_count;
  uint16_t cycles;
  uint16_t pack_voltage_mV;
  uint16_t cell_sum_mV;
  int32_t current_mA;
  uint32_t full_capacity_cAh;
  uint32_t design_capacity_cAh;
  uint32_t remaining_cAh;
  uint8_t block2_soc_pct;  // state of charge again. The inverter's reserve acts on HR21, not on this
  uint16_t block2_word28;  // output status and current-direction latch bytes; 0x0E10 or 0x0610 on a real battery
  // Capacity latch and voltage/current limit bytes: 0 on a real battery, or 4 at its pack over-voltage
  // warning. Always 0 here.
  uint16_t block2_word32;
  // IR block 3
  uint16_t cells_mV[16];
  int16_t temp_max_dC;
  int16_t temp_min_dC;
  uint16_t cell_max_mV;
  uint16_t cell_min_mV;
};

// Writes the reply to an 8-byte request into out (MAX_REPLY_LEN bytes) and
// returns its length, or 0 when the battery would stay silent.
size_t build_reply(const uint8_t* request, const Snapshot& s, uint8_t* out);

// The other direction: polling a real battery. Only reads can be built; there is no way to make
// an FC6 or FC16 request with this codec.

// Writes an FC3 or FC4 read request (REQUEST_LEN bytes) into out and returns REQUEST_LEN, or 0 for
// any other function.
size_t build_read_request(uint8_t device, uint8_t function, uint16_t start, uint16_t count, uint8_t* out);

// The length of a normal reply to an 8-byte read request: 5 + 2 * count for FC3, 6 + 2 * count for
// FC4 (the start address takes two bytes where Modbus has a one-byte count). 0 for other functions.
size_t expected_reply_len(const uint8_t* request);

enum class ReplyStatus {
  Ok,          // a complete reply to this request with a valid CRC
  Incomplete,  // too short so far; more bytes may still arrive
  BadCrc,      // long enough, but the CRC is wrong
  Exception,   // a 5-byte exception reply: device, 0x80 | function, code, CRC
  Mismatch,    // a valid frame, but not the reply to this request
};

ReplyStatus check_reply(const uint8_t* request, const uint8_t* reply, size_t len);

// Each decoder takes a whole reply, checks that it is the right kind of frame with a valid CRC and
// fills the fields that the frame carries. On false the snapshot is left as it was.
// decode_holding wants the FC3 reply to HR0..HR27; the block decoders want the FC4 reply to
// their block.
bool decode_holding(const uint8_t* reply, size_t len, Snapshot& s);
bool decode_block1(const uint8_t* reply, size_t len, Snapshot& s);
bool decode_block2(const uint8_t* reply, size_t len, Snapshot& s);
bool decode_block3(const uint8_t* reply, size_t len, Snapshot& s);

// True for a valid block 1 reply from an empty slot: all zeros, with 0xF556 (-273.0 degrees C) in
// the five temperature fields.
bool block1_is_absent(const uint8_t* reply, size_t len);
// The same for blocks 2 and 3: block 2 all zeros, block 3 all zeros but for 0xF556 in its two
// temperatures. A master that has lost a pack zeroes that pack's record and then answers for it with
// these, the same as for a slot that never held a pack.
bool block2_is_absent(const uint8_t* reply, size_t len);
bool block3_is_absent(const uint8_t* reply, size_t len);

}  // namespace givenergy_lv

#endif

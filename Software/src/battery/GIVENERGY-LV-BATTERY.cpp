#ifndef SMALL_FLASH_DEVICE  // As a new integration, left out of the small flash devices
#include "GIVENERGY-LV-BATTERY.h"

#include <Arduino.h>
#include <cstring>

#include "../communication/rs485/comm_rs485.h"
#include "../datalayer/datalayer.h"
#include "../devboard/utils/events.h"
#include "../devboard/utils/logging.h"
#include "../devboard/utils/types.h"

namespace {

bool event_raised(EVENTS_ENUM_TYPE e) {
  const EVENTS_STATE_TYPE state = get_event_pointer(e)->state;
  return state == EVENT_STATE_ACTIVE || state == EVENT_STATE_ACTIVE_LATCHED;
}

}  // namespace

void GivEnergyLvBattery::setup() {
  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';

  datalayer.battery.info.chemistry = battery_chemistry_enum::LFP;
  datalayer.battery.info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer.battery.info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer.battery.info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
  // The pack voltage limits come from the mapping once the battery has answered.

  // Allowed only while the stack may run (see givenergy_lv::StackCheck); the battery switches its
  // own MOSFETs.
  datalayer.system.status.battery_allows_contactor_closing = false;

  port_ready = rs485_begin(Name, Serial2, 9600, SERIAL_8N1);
  if (!port_ready) {
    logging.println("Failed to initialize RS485 pins!");
    // A pin clash has already raised its event in the HAL; any other failure raises it here.
    if (!event_raised(EVENT_GPIO_CONFLICT) && !event_raised(EVENT_GPIO_NOT_DEFINED)) {
      set_event(EVENT_GPIO_CONFLICT, 0);
    }
  }
}

void GivEnergyLvBattery::update_values() {
  uint32_t capacity_Wh = 0;
  const givenergy_lv::StackCheck stack = givenergy_lv::check_stack(poller);
  if (poller.holding_good_ms() == 0) {
    // The top-up only runs once the battery has answered: until then no hours are counted and
    // nothing starts, as there is no battery data to act on.
    charge_voltage = user_selected_givenergy_lv_topup.daily_dV;
    capacity_Wh = givenergy_lv::map_to_datalayer(poller, datalayer.battery, charge_voltage);
  } else {
    // Until every pack has been read on firmware 3022, the mapping blocks both directions.
    const unsigned long now_ms = millis();
    full_rule.update(now_ms, poller);
    const givenergy_lv::Snapshot& hr = poller.holding();
    topup_request = givenergy_lv::battery_requests_full(hr.hr15, hr.firmware);
    if (stack.firmware == givenergy_lv::FirmwareCheck::Unsupported) {
      // A top-up under way is dropped, with no pause after it, so that it does not carry on once
      // the battery has been updated.
      topup.abandon(battery_index);
      charge_voltage = user_selected_givenergy_lv_topup.daily_dV;
      capacity_Wh =
          givenergy_lv::map_to_datalayer(poller, datalayer.battery, charge_voltage, false, full_rule.signal());
    } else {
      // While packs are still being read the stack is not full, so a hold cannot start.
      charge_voltage = topup.tick(now_ms, stack.ready() && full_rule.full(), topup_request, hr.voltage_cV / 10,
                                  user_selected_givenergy_lv_topup, battery_index);
      capacity_Wh = givenergy_lv::map_to_datalayer(poller, datalayer.battery, charge_voltage, topup.charge_paused(),
                                                   full_rule.signal());
    }
  }
  datalayer.system.status.battery_allows_contactor_closing = stack.ready();
  // The stack's full capacity, from the packs read. It keeps its last value while none is.
  if (capacity_Wh != 0) {
    datalayer.battery.info.total_capacity_Wh = capacity_Wh;
  }
}

void GivEnergyLvBattery::transmit_rs485(unsigned long now_ms) {
  if (!port_ready) {
    return;
  }
  uint8_t request[givenergy_lv::REQUEST_LEN];
  const size_t len = poller.next_request(now_ms, request);
  if (len > 0) {
    // One buffer write, so the request goes out as one frame.
    Serial2.write(request, len);
  }
}

void GivEnergyLvBattery::receive() {
  if (!port_ready) {
    return;
  }
  const unsigned long now_ms = millis();
  uint8_t buffer[givenergy_lv::MAX_REPLY_LEN];
  // Fed in buffer-sized chunks until Serial2 is empty. The poller is called even with nothing
  // received, so it sees the time pass.
  size_t len;
  do {
    len = 0;
    while (len < sizeof(buffer) && Serial2.available() > 0) {
      const int byte = Serial2.read();
      if (byte < 0) {
        break;
      }
      buffer[len++] = static_cast<uint8_t>(byte);
    }
    poller.on_bytes(buffer, len, now_ms);
  } while (len == sizeof(buffer));

  if (poller.holding_good_ms() != holding_good_seen_ms) {
    holding_good_seen_ms = poller.holding_good_ms();
    datalayer.battery.status.CAN_battery_still_alive = CAN_STILL_ALIVE;
  }
}

#endif  // SMALL_FLASH_DEVICE

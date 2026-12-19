#ifndef SMALL_FLASH_DEVICE  // As a new integration, left out of the small flash devices
#include "GIVENERGY-LV-HTML.h"

#include <stdio.h>

#include "GIVENERGY-LV-BATTERY.h"
#include "GIVENERGY-LV-MAPPING.h"

namespace {

// A value in hundredths, such as cA or cAh, with two decimals.
String hundredths(int32_t value) {
  const unsigned long magnitude = value < 0 ? 0UL - (unsigned long)value : (unsigned long)value;
  char text[16];
  snprintf(text, sizeof(text), "%s%lu.%02lu", value < 0 ? "-" : "", magnitude / 100, magnitude % 100);
  return String(text);
}

// The HR20 bits, from bit 0 up.
const char* const ALARM_NAMES[] = {"over-current",
                                   "short circuit",
                                   "over-voltage",
                                   "under-voltage",
                                   "discharge over-temperature",
                                   "charge over-temperature",
                                   "discharge under-temperature",
                                   "charge under-temperature"};

}  // namespace

String GivEnergyLvHtmlRenderer::get_status_html() {
  const givenergy_lv::Poller& p = battery.poller_state();
  CheckedHtml content;
  content.reserve(1500);

  content += "<h4>Packs found: " + String(p.pack_count()) +
             " (up to five packs are read, at device addresses 1 to 5; a sixth is not seen)</h4>";
  for (uint8_t device = 1; device <= givenergy_lv::LAST_DEVICE; device++) {
    const givenergy_lv::PackState& pack = p.pack(device);
    if (!pack.present) {
      continue;
    }
    content += "<h4>Pack " + String(device) + ": ";
    if (!pack.complete()) {
      content += "reading</h4>";
      continue;
    }
    const givenergy_lv::Snapshot& s = pack.snap;
    content += "firmware " + String(s.firmware) + ", " + String(s.cycles) + " cycles, design capacity " +
               hundredths(s.design_capacity_cAh) + " Ah, full capacity " + hundredths(s.full_capacity_cAh) +
               " Ah, current " + hundredths(s.current_mA / 10) + " A, cell min " + String(s.cell_min_mV) +
               " mV, cell max " + String(s.cell_max_mV) + " mV, state of charge " + String(s.block2_soc_pct) +
               " %</h4>";
  }

  if (p.holding_good_ms() == 0) {
    content += "<h4>Waiting for the battery to answer</h4>";
  } else {
    const givenergy_lv::Snapshot& hr = p.holding();
    content += "<h4>Stack firmware (HR13): " + String(hr.firmware) + "</h4>";
    const givenergy_lv::StackCheck stack = givenergy_lv::check_stack(p);
    if (stack.firmware == givenergy_lv::FirmwareCheck::Unsupported) {
      content += "<h4>Firmware " + String(stack.unsupported) +
                 " is not supported: update every pack to firmware 3022 from a USB stick (BMS_ARM.bin). "
                 "The battery deletes the file from the stick after a failed check or if it already runs that "
                 "version, so keep a copy. Charging and discharging are blocked until then.</h4>";
    } else if (!stack.all_read) {
      content += "<h4>Reading the packs: charging and discharging are blocked until every pack has been read</h4>";
    }
    content += "<h4>State of charge (HR21): " + String(hr.soc_pct) + " %</h4>";
    content += "<h4>Current limit (HR25): " + hundredths(hr.limit_cA) + " A</h4>";
    content += "<h4>Charge current limit (HR26): " + hundredths(hr.charge_limit_cA) + " A</h4>";
    content += "<h4>Discharge current limit (HR27): " + hundredths(hr.discharge_limit_cA) + " A</h4>";
    content += "<h4>Alarms (HR20): ";
    bool any = false;
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (hr.alarms & (1u << bit)) {
        content += any ? ", " : "";
        content += ALARM_NAMES[bit];
        any = true;
      }
    }
    content += any ? "</h4>" : "none</h4>";
  }

  content += "<h4>Replies: " + String(p.good_replies()) + " good, " + String(p.bad_replies()) + " bad</h4>";

  render_failed = !content.good();
  return content.take();
}

#endif  // SMALL_FLASH_DEVICE

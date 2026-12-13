#ifndef GIVENERGY_LV_HTML_H
#define GIVENERGY_LV_HTML_H

#include "../devboard/webserver/BatteryHtmlRenderer.h"

class GivEnergyLvBattery;

// The status page of a GivEnergy LV battery: what the poller has read and the top-up's state.
// Only numbers and fixed text are rendered. The battery's serial numbers never appear.
class GivEnergyLvHtmlRenderer : public BatteryHtmlRenderer {
 public:
  explicit GivEnergyLvHtmlRenderer(const GivEnergyLvBattery& battery) : battery(battery) {}

  String get_status_html() override;
  bool html_render_failed() const override { return render_failed; }
  // Everything comes from its own battery instance.
  bool renders_own_battery_data() override { return true; }

 private:
  const GivEnergyLvBattery& battery;
  bool render_failed = false;
};

#endif

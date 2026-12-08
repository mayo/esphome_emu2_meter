#pragma once

#include <mutex>

#include "esphome/core/component.h"
#include "esphome/components/sensor/sensor.h"

#include "emu2_parser.h"

namespace esphome {
namespace emu2_meter {

class Emu2Meter : public Component {
  public:
    void setup() override;
    void loop() override;
    void dump_config() override;
    void on_shutdown() override;
    float get_setup_priority() const override { return setup_priority::HARDWARE; }

    // void update() override;

    void set_total_active_energy_sensor(sensor::Sensor *total_active_energy_sensor) { total_active_energy_sensor_ = total_active_energy_sensor; }
    void set_import_active_energy_sensor(sensor::Sensor *import_active_energy_sensor) { import_active_energy_sensor_ = import_active_energy_sensor; }
    void set_export_active_energy_sensor(sensor::Sensor *export_active_energy_sensor) { export_active_energy_sensor_ = export_active_energy_sensor; }
    void set_demand_sensor(sensor::Sensor *demand_sensor) { demand_sensor_ = demand_sensor; }
    void set_price_sensor(sensor::Sensor *price_sensor) { price_sensor_ = price_sensor; }
    void set_link_strength_sensor(sensor::Sensor *link_strength_sensor) { link_strength_sensor_ = link_strength_sensor; }
    void set_dropped_metrics_sensor(sensor::Sensor *dropped_metrics_sensor) { dropped_metrics_sensor_ = dropped_metrics_sensor; }
    void set_xml_errors_sensor(sensor::Sensor *xml_errors_sensor) { xml_errors_sensor_ = xml_errors_sensor; }

    // Called from the USB task. The values are stored and published from
    // loop(), since ESPHome components must only be touched from the main loop.
    void update_active_energy(double import_active_energy, double export_active_energy);
    void update_demand(double demand);
    void update_price(double price);
    void update_link_strength(uint8_t link_strength);

  protected:
    sensor::Sensor *total_active_energy_sensor_{nullptr};
    sensor::Sensor *import_active_energy_sensor_{nullptr};
    sensor::Sensor *export_active_energy_sensor_{nullptr};
    sensor::Sensor *demand_sensor_{nullptr};
    sensor::Sensor *price_sensor_{nullptr};
    sensor::Sensor *link_strength_sensor_{nullptr};
    sensor::Sensor *dropped_metrics_sensor_{nullptr};
    sensor::Sensor *xml_errors_sensor_{nullptr};

    // The counts last published; -1 until the first publish.
    int64_t published_dropped_metrics_{-1};
    int64_t published_xml_errors_{-1};
    static void publish_counter_(sensor::Sensor *sensor, uint32_t value, int64_t &published);

    // Values received since the last loop(); a newer value replaces an
    // unpublished older one. Guarded by pending_mutex_.
    struct PendingValues {
      bool has_active_energy{false};
      double import_active_energy{0};
      double export_active_energy{0};
      bool has_demand{false};
      double demand{0};
      bool has_price{false};
      double price{0};
      bool has_link_strength{false};
      uint8_t link_strength{0};
    };
    std::mutex pending_mutex_;
    PendingValues pending_;

    enum ErrorCode {
      NONE = 0,
      COMMUNICATION_FAILED,
    } error_code_{NONE};
};

}  // namespace emu2
}  // namespace esphome

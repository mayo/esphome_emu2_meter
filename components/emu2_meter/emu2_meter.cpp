#include "emu2_meter.h"

#include <atomic>
#include <cinttypes>
#include <cstring>

#include "esphome/core/defines.h"
#include "esphome/core/version.h"
#include "esphome/core/log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "usb/usb_host.h"
#include "usb/cdc_acm_host.h"

#include "xml_parser.h"
#include "emu2_parser.h"
#include "murmur3.h"

#define USB_HOST_PRIORITY   (20)

//these need to define the device we've looking for
#define USB_DEVICE_VID      (0x04b4)
#define USB_DEVICE_PID      (0x0003) // 0x303A:0x4001 (TinyUSB CDC device)
#define USB_DEVICE_DUAL_PID (0x0003) // 0x303A:0x4002 (TinyUSB Dual CDC device)

// Change these values to match your needs
// #define BAUDRATE     (115200)
// #define STOP_BITS    (0)      // 0: 1 stopbit, 1: 1.5 stopbits, 2: 2 stopbits
// #define PARITY       (0)      // 0: None, 1: Odd, 2: Even, 3: Mark, 4: Space
// #define DATA_BITS    (8)

#define TX_TIMEOUT_MS       (9000)
#define BUFFER_SIZE       (512)

namespace esphome {
namespace emu2_meter {

static SemaphoreHandle_t device_disconnected_sem;

static XmlParser xml_parser;
static Emu2Parser emu2_parser;

// Counted on the USB task, published from loop(); since boot.
static std::atomic<uint32_t> dropped_metrics{0};
static std::atomic<uint32_t> xml_errors{0};

cdc_acm_dev_hdl_t cdc_dev = NULL;

// Set from the USB task when the EMU-2 reports it (re)joined the meter;
// device_task() then asks for the current price.
static std::atomic<bool> meter_joined{false};

static const char *const TAG = "emu2_meter";

/**
 * @brief Data received callback
 *
 * @param[in] data     Pointer to received data
 * @param[in] data_len Length of received data in bytes
 * @param[in] arg      Argument we passed to the device open function
 * @return
 *   true:  We have processed the received data
 *   false: We expect more data
 */
static bool handle_rx(const uint8_t *data, size_t data_len, void *arg) {
    // ESP_LOGI(TAG, "Data received");
    // ESP_LOG_BUFFER_HEXDUMP(TAG, data, data_len, ESP_LOG_INFO);
    // printf("%.*s\n", data_len, data);

    xml_parser_process(&xml_parser, (const char *)data, data_len);

    return true;
}

/**
 * @brief Device event callback
 *
 * Apart from handling device disconnection it doesn't do anything useful
 *
 * @param[in] event    Device event type and data
 * @param[in] user_ctx Argument we passed to the device open function
 */
static void handle_event(const cdc_acm_host_dev_event_data_t *event, void *user_ctx) {
    switch (event->type) {
        case CDC_ACM_HOST_ERROR:
            ESP_LOGE(TAG, "CDC-ACM error has occurred, err_no = %i", event->data.error);
            break;
        case CDC_ACM_HOST_DEVICE_DISCONNECTED:
            ESP_LOGI(TAG, "Device suddenly disconnected");
            ESP_ERROR_CHECK(cdc_acm_host_close(event->data.cdc_hdl));
            cdc_dev = NULL;
            xSemaphoreGive(device_disconnected_sem);
            break;
        case CDC_ACM_HOST_SERIAL_STATE:
            ESP_LOGI(TAG, "Serial state notif 0x%04X", event->data.serial_state.val);
            break;
        case CDC_ACM_HOST_NETWORK_CONNECTION:
        default:
            ESP_LOGW(TAG, "Unsupported CDC event: %i", event->type);
            break;
    }
}

/**
 * @brief USB Host library handling task
 *
 * @param arg Unused
 */
static void usb_lib_task(void *arg) {
    while (1) {
        // Start handling system events
        uint32_t event_flags;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);

        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            ESP_ERROR_CHECK(usb_host_device_free_all());
        }
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE) {
            ESP_LOGI(TAG, "USB: All devices freed");
            // Continue handling USB events to allow device reconnection
        }
    }
}

// Sends a command to the EMU-2. Its reply arrives like any other message.
static void send_command(const char *command) {
    if (cdc_dev == NULL) {
        return;
    }

    esp_err_t err = cdc_acm_host_data_tx_blocking(cdc_dev, (const uint8_t *)command, strlen(command), TX_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to send command to the EMU-2: %s", esp_err_to_name(err));
    }
}

// The EMU-2 sends PriceCluster and ConnectionStatus rarely (e.g. only on a
// change), so after a restart those sensors would stay unknown for a long
// time. Ask for them instead. Refresh makes the EMU-2 read the price from the
// meter rather than its cache.
static void request_price() {
    ESP_LOGD(TAG, "Requesting the current price");
    send_command("<Command><Name>get_current_price</Name><Refresh>Y</Refresh></Command>\r\n");
}

static void request_connection_status() {
    ESP_LOGD(TAG, "Requesting the connection status");
    send_command("<Command><Name>get_connection_status</Name></Command>\r\n");
}

/**
 * @brief Device handling task
 *
 * Opens the EMU-2, then waits until it disconnects and opens it again. Runs in
 * its own task so that ESPHome's loop() never blocks while no EMU-2 is
 * plugged in.
 *
 * @param arg Unused
 */
static void device_task(void *arg) {
    const cdc_acm_host_device_config_t dev_config = {
        .connection_timeout_ms = TX_TIMEOUT_MS,
        .out_buffer_size = BUFFER_SIZE,
        .in_buffer_size = BUFFER_SIZE,
        .event_cb = handle_event,
        .data_cb = handle_rx,
        .user_arg = NULL,
    };

    while (true) {
        ESP_LOGI(TAG, "Opening CDC ACM device 0x%04X:0x%04X...", USB_DEVICE_VID, USB_DEVICE_PID);
        esp_err_t err = cdc_acm_host_open(USB_DEVICE_VID, USB_DEVICE_PID, 0, &dev_config, &cdc_dev);
        if (err != ESP_OK) {
            // cdc_acm_host_open() already waits up to TX_TIMEOUT_MS for the
            // device; the delay only keeps a fast failure from spinning.
            ESP_LOGD(TAG, "Failed to open device: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        ESP_LOGI(TAG, "Opened device");

        // cdc_acm_line_coding_t line_coding = {
        //     .dwDTERate = EXAMPLE_BAUDRATE,
        //     .bCharFormat = EXAMPLE_STOP_BITS,
        //     .bParityType = EXAMPLE_PARITY,
        //     .bDataBits = EXAMPLE_DATA_BITS,
        // };

        // Give the EMU-2 a moment after opening before talking to it.
        vTaskDelay(pdMS_TO_TICKS(1000));
        request_connection_status();
        request_price();

        // handle_event() closes the device and gives this on disconnect. Until
        // then, ask for the price whenever the EMU-2 rejoins the meter.
        while (xSemaphoreTake(device_disconnected_sem, pdMS_TO_TICKS(1000)) != pdTRUE) {
            if (meter_joined.exchange(false)) {
                request_price();
            }
        }
    }
}

static void handle_tag(const char *tag, int is_terminating, void *userdata) {
  Emu2Parser *emu2_parser = (Emu2Parser *)userdata;
//   uint32_t hash = murmur3_32(tag, strlen(tag), 42);
//   printf("Tag: %s, hash: %08lx, end: %d\n", tag, hash, is_terminating);

  emu2_parser_process_tag(emu2_parser, tag, is_terminating);
}

static void handle_data(const char *data, void *userdata) {
  Emu2Parser *emu2_parser = (Emu2Parser *)userdata;

  // printf("Data: %s\n", data);
  emu2_parser_process_data(emu2_parser, data);
}

// The XML parser hit malformed input (e.g. bytes lost on the serial line) and
// is resyncing. Drop the partially collected metric, so fields from before the
// error can't end up in a metric that is otherwise reported as complete.
static void handle_xml_error(void *userdata) {
  Emu2Parser *emu2_parser = (Emu2Parser *)userdata;

  ESP_LOGD(TAG, "Malformed XML from the EMU-2, resyncing");
  xml_errors++;
  emu2_parser_reset(emu2_parser);
}

// The parser dropped a metric: a field didn't parse, or a field the value
// depends on was missing. The metric being dropped is still in the parser.
// (userdata is the Emu2Meter, shared with handle_metric.)
static void handle_emu2_error(void * /* userdata */) {
  const char *name = emu2_tag_name(emu2_parser.metric.tag);

  ESP_LOGD(TAG, "Dropped %s: %s", name != NULL ? name : "metric",
           emu2_parser.metric_invalid ? "a field didn't parse" : "a required field is missing");
  dropped_metrics++;
}

// Applies a reading's Multiplier and Divisor. Per the RAVEn XML API Manual
// (v1.27, InstantaneousDemand and CurrentSummationDelivered), each is to be
// ignored if zero, i.e. treated as 1. Without this a zero divisor published
// infinity, and a zero multiplier published 0.
static double scale_reading(double raw, uint32_t multiplier, uint32_t divisor) {
  double value = raw;

  if (multiplier != 0)
    value *= multiplier;
  if (divisor != 0)
    value /= divisor;

  return value;
}

void handle_metric(const Emu2Metric *metric, void *userdata) {
    Emu2Meter *meter = (Emu2Meter *)userdata;

    ESP_LOGV(TAG, "Metric: tag = 0x%08" PRIx32 ", meter_mac_id = 0x%016" PRIx64 ", device_mac_id = 0x%016" PRIx64,
      metric->tag, metric->meter_mac_id, metric->device_mac_id);
     switch (metric->tag) {
      case EMU2_METRIC_InstantaneousDemand:
        ESP_LOGV(TAG, "InstantaneousDemand: demand = %" PRId32 ", multiplier = %" PRIu32 ", divisor = %" PRIu32
          ", digits_left = %u, digits_right = %u, suppress_leading_zero = %d",
          metric->instantaneous_demand.demand,
          metric->instantaneous_demand.multiplier,
          metric->instantaneous_demand.divisor,
          metric->instantaneous_demand.digits_left,
          metric->instantaneous_demand.digits_right,
          metric->instantaneous_demand.suppress_leading_zero);

          meter->update_demand(scale_reading(
            metric->instantaneous_demand.demand,
            metric->instantaneous_demand.multiplier,
            metric->instantaneous_demand.divisor));
          // meter  total_energy
        break;

      case EMU2_METRIC_CurrentSummationDelivered:
        ESP_LOGV(TAG, "CurrentSummationDelivered: summation_delivered = %" PRIu64 ", summation_received = %" PRIu64
          ", multiplier = %" PRIu32 ", divisor = %" PRIu32 ", digits_left = %u, digits_right = %u, suppress_leading_zero = %d",
          metric->current_summation_delivered.summation_delivered,
          metric->current_summation_delivered.summation_received,
          metric->current_summation_delivered.multiplier,
          metric->current_summation_delivered.divisor,
          metric->current_summation_delivered.digits_left,
          metric->current_summation_delivered.digits_right,
          metric->current_summation_delivered.suppress_leading_zero);

          meter->update_active_energy(
            scale_reading(
              (double)metric->current_summation_delivered.summation_delivered,
              metric->current_summation_delivered.multiplier,
              metric->current_summation_delivered.divisor),
            scale_reading(
              (double)metric->current_summation_delivered.summation_received,
              metric->current_summation_delivered.multiplier,
              metric->current_summation_delivered.divisor)
          );
        break;

      case EMU2_METRIC_PriceCluster:
        ESP_LOGV(TAG, "PriceCluster: price = %" PRIu32 ", trailing_digits = %u, currency = %u, tier = %u"
          ", start_time = %" PRIu32 ", duration = %u, rate_label = %s",
          metric->price_cluster.price,
          metric->price_cluster.trailing_digits,
          metric->price_cluster.currency,
          metric->price_cluster.tier,
          metric->price_cluster.start_time,
          metric->price_cluster.duration,
          metric->price_cluster.rate_label);

          meter->update_price(
            (float)metric->price_cluster.price / (float)pow(10, metric->price_cluster.trailing_digits)
          );
        break;

      case EMU2_METRIC_ConnectionStatus:
        ESP_LOGV(TAG, "ConnectionStatus: status = %d, link_strength = %u, channel = %u, short_addr = 0x%04x"
          ", ext_pan_id = 0x%016" PRIx64,
          metric->connection_status.status,
          metric->connection_status.link_strength,
          metric->connection_status.channel,
          metric->connection_status.short_addr,
          metric->connection_status.ext_pan_id);

          meter->update_link_strength(metric->connection_status.link_strength);

          // Ask for the price once the EMU-2 is (re)connected to the meter.
          // This runs on the USB task, which mustn't send itself, so leave
          // it to device_task().
          {
            static Emu2ConnectionStatus_status last_status = EMU2ConnectionStatus_Unknown;
            if (metric->connection_status.status == EMU2ConnectionStatus_Connected &&
                last_status != EMU2ConnectionStatus_Connected) {
              meter_joined = true;
            }
            last_status = metric->connection_status.status;
          }
        break;
    }
}

void Emu2Meter::setup() {
    device_disconnected_sem = xSemaphoreCreateBinary();
    assert(device_disconnected_sem);

    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_LOGI(TAG, "Installing USB host");
    ESP_ERROR_CHECK(usb_host_install(&host_config));
    ESP_LOGI(TAG, "Installed USB host");


    // Create a task that will handle USB library events
    BaseType_t task_created = xTaskCreate(usb_lib_task, "usb_lib", 4096, xTaskGetCurrentTaskHandle(), USB_HOST_PRIORITY, NULL);
    // BaseType_t task_created = xTaskCreate(usb_lib_task, "usb_lib", 4096, NULL, 10, NULL);
    assert(task_created == pdTRUE);

    ESP_LOGI(TAG, "Installing CDC-ACM driver");
    ESP_ERROR_CHECK(cdc_acm_host_install(NULL));

    emu2_parser_init(&emu2_parser, handle_metric, handle_emu2_error, this);
    xml_parser_init(&xml_parser, handle_tag, handle_data, handle_xml_error, &emu2_parser);

    // The parsers are ready before the device can deliver data.
    task_created = xTaskCreate(device_task, "emu2_device", 4096, NULL, 5, NULL);
    assert(task_created == pdTRUE);
}

void Emu2Meter::loop() {
    PendingValues pending;
    {
        std::lock_guard<std::mutex> lock(this->pending_mutex_);
        pending = this->pending_;
        this->pending_ = PendingValues();
    }

    // Every sensor is optional in the YAML config; one that isn't configured
    // has a nullptr here and is skipped.
    if (pending.has_active_energy) {
        if (this->import_active_energy_sensor_ != nullptr)
            this->import_active_energy_sensor_->publish_state(pending.import_active_energy);
        if (this->export_active_energy_sensor_ != nullptr)
            this->export_active_energy_sensor_->publish_state(pending.export_active_energy);
        if (this->total_active_energy_sensor_ != nullptr)
            this->total_active_energy_sensor_->publish_state(pending.import_active_energy - pending.export_active_energy);
    }
    if (pending.has_demand && this->demand_sensor_ != nullptr)
        this->demand_sensor_->publish_state(pending.demand);
    if (pending.has_price && this->price_sensor_ != nullptr)
        this->price_sensor_->publish_state(pending.price);
    if (pending.has_link_strength && this->link_strength_sensor_ != nullptr)
        this->link_strength_sensor_->publish_state(pending.link_strength);

    // Diagnostic counters: published once at start (as 0) and then whenever
    // they change.
    publish_counter_(this->dropped_metrics_sensor_, dropped_metrics.load(), this->published_dropped_metrics_);
    publish_counter_(this->xml_errors_sensor_, xml_errors.load(), this->published_xml_errors_);
}

void Emu2Meter::publish_counter_(sensor::Sensor *sensor, uint32_t value, int64_t &published) {
    if (sensor != nullptr && value != published) {
        sensor->publish_state(value);
        published = value;
    }
}

void Emu2Meter::on_shutdown() {
}

// void Emu2Meter::update() {
// }

void Emu2Meter::dump_config() {
}

void Emu2Meter::update_active_energy(double import_active_energy, double export_active_energy) {
  std::lock_guard<std::mutex> lock(this->pending_mutex_);
  this->pending_.has_active_energy = true;
  this->pending_.import_active_energy = import_active_energy;
  this->pending_.export_active_energy = export_active_energy;
}

void Emu2Meter::update_demand(double demand) {
  std::lock_guard<std::mutex> lock(this->pending_mutex_);
  this->pending_.has_demand = true;
  this->pending_.demand = demand;
}

void Emu2Meter::update_price(double price) {
  std::lock_guard<std::mutex> lock(this->pending_mutex_);
  this->pending_.has_price = true;
  this->pending_.price = price;
}

void Emu2Meter::update_link_strength(uint8_t link_strength) {
  std::lock_guard<std::mutex> lock(this->pending_mutex_);
  this->pending_.has_link_strength = true;
  this->pending_.link_strength = link_strength;
}

}  // namespace emu2_meter
}  // namespace esphome

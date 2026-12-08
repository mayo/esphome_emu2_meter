#ifndef EMU2_PARSER
#define EMU2_PARSER

#include <stdint.h>
#include "emu2_tags.h"

#ifdef __cplusplus
extern "C" {
#endif

// The tag of the root element a metric came from. Like Emu2Tag, these are
// uint32_t constants rather than an enum (see emu2_tags.h); they still work as
// switch case labels.
typedef Emu2Tag Emu2MetricTag;

#define EMU2_METRIC_InstantaneousDemand EMU2_TAG_InstantaneousDemand
#define EMU2_METRIC_CurrentSummationDelivered EMU2_TAG_CurrentSummationDelivered
#define EMU2_METRIC_PriceCluster EMU2_TAG_PriceCluster
#define EMU2_METRIC_ConnectionStatus EMU2_TAG_ConnectionStatus

typedef enum {
    EMU2_BOOL_false,
    EMU2_BOOL_true
} Emu2Bool;

typedef struct {
  //TODO: device_mac_id, meter_mac_id
  uint8_t digits_left;
  uint8_t digits_right;
  // Signed: negative while power flows to the grid (e.g. from solar). Zigbee
  // Smart Energy defines InstantaneousDemand as a signed 24-bit integer.
  int32_t demand;
  uint32_t multiplier;
  uint32_t divisor;
  uint32_t timestamp;
  Emu2Bool suppress_leading_zero;
} Emu2InstantaneousDemand;

typedef struct  {
  //TODO: device_mac_id, meter_mac_id
  uint8_t digits_left;
  uint8_t digits_right;
  uint32_t multiplier;
  uint32_t divisor;
  uint32_t timestamp;
  uint64_t summation_delivered;
  uint64_t summation_received;
  Emu2Bool suppress_leading_zero;
} Emu2CurrentSummationDelivered;

typedef struct {
  //TODO: device_mac_id, meter_mac_id
  uint8_t trailing_digits;
  uint8_t tier;
  uint16_t currency;
  uint16_t duration;
  uint32_t price;
  uint32_t start_time;
  uint32_t timestamp;
  char rate_label[128];
} Emu2PriceCluster;

// Values of ConnectionStatus <Status>, as listed in the RAVEn XML API Manual
// v1.27 (the EMU-2 speaks the same protocol but has no XML API manual of its
// own). "Connected" and "Rejoining" are confirmed on an EMU-2; the others come
// from the manual only. Any other string is EMU2ConnectionStatus_Unknown.
//
// The first three keep the values they had when only they existed; new ones
// are added after them.
typedef enum {
    EMU2ConnectionStatus_Rejoining,                // "Rejoining"
    EMU2ConnectionStatus_Connected,                // "Connected"

    EMU2ConnectionStatus_Unknown,

    EMU2ConnectionStatus_Initializing,             // "Initializing"
    EMU2ConnectionStatus_NetworkDiscovery,         // "Network Discovery"
    EMU2ConnectionStatus_Joining,                  // "Joining"
    EMU2ConnectionStatus_JoinFail,                 // "Join: Fail"
    EMU2ConnectionStatus_JoinSuccess,              // "Join: Success"
    EMU2ConnectionStatus_Authenticating,           // "Authenticating"
    EMU2ConnectionStatus_AuthenticatingSuccess,    // "Authenticating: Success"
    EMU2ConnectionStatus_AuthenticatingFail,       // "Authenticating: Fail"
    EMU2ConnectionStatus_Disconnected,             // "Disconnected"
} Emu2ConnectionStatus_status;

typedef struct {
  //TODO: uint64_t device_mac_id, meter_mac_id
  uint8_t link_strength;
  uint8_t channel;
  uint16_t short_addr;
  Emu2ConnectionStatus_status status;
  uint64_t ext_pan_id;
  //description - just a long worded version of "status"
} Emu2ConnectionStatus;

typedef struct {
    Emu2MetricTag tag;
    union {
      Emu2InstantaneousDemand instantaneous_demand;
      Emu2CurrentSummationDelivered current_summation_delivered;
      Emu2PriceCluster price_cluster;
      Emu2ConnectionStatus connection_status;
    };
    uint64_t device_mac_id;
    uint64_t meter_mac_id;
} Emu2Metric;

typedef enum {
  EMU2_STATE_Idle,
  EMU2_STATE_CollectingRootData,
} Emu2ParserState;

// Callbacks may be NULL.
// The metric pointer is only valid during the call; copy the struct to keep it.
typedef void (*Emu2MetricHandler)(const Emu2Metric *metric, void *userdata);

// Called when a metric is dropped because a field failed to parse or a
// required field is missing.
typedef void (*Emu2ErrorHandler)(void *userdata);

typedef struct {
  Emu2Tag current_tag;
  Emu2ParserState state;
  Emu2Metric metric;
  // Set when a field of the metric being collected fails to parse; the metric
  // is then dropped instead of reported.
  int metric_invalid;
  // One bit per entry of the metric's required fields (see emu2_parser.c),
  // set when that field's data arrives. A metric missing any is dropped.
  uint32_t required_fields_seen;

  Emu2MetricHandler metric_handler_cb;
  Emu2ErrorHandler error_handler_cb;

  void *handler_userdata;
} Emu2Parser;

void emu2_parser_init(Emu2Parser *emu2_parser, Emu2MetricHandler handle_metric_cb, Emu2ErrorHandler handle_error_cb, void *handler_userdata);

// Drop any partially collected metric, e.g. after the XML layer reports
// malformed input.
void emu2_parser_reset(Emu2Parser *emu2_parser);

void emu2_parser_process_tag(Emu2Parser *emu2_parser, const char *tag, int is_terminating);

void emu2_parser_process_data(Emu2Parser *emu2_parser, const char *data);

#ifdef __cplusplus
}
#endif

#endif

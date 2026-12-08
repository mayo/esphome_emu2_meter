#include <stdlib.h>
#include <errno.h>
#include <string.h>
#include <ctype.h>
#include "emu2_parser.h"
#include "murmur3.h"
#include "emu2_log.h"

static const Emu2Metric EmptyEmu2Metric;

// Parses a value in the given base (16: with or without a 0x prefix; 10:
// digits only) that must fit in max.
// Returns 1 on success. On failure returns 0 and leaves *value untouched.
static int parse_uint(const char *data, int base, unsigned long long max, unsigned long long *value) {
    char *end = NULL;

    // strtoull() would also accept leading whitespace, a sign, and an empty
    // string (as 0); none of those are valid EMU-2 values.
    int first_ok = base == 16 ? isxdigit((unsigned char)data[0]) : isdigit((unsigned char)data[0]);
    if (!first_ok) {
        EMU2_LOG("Invalid number: '%s'", data);
        return 0;
    }

    errno = 0;
    unsigned long long parsed = strtoull(data, &end, base);

    if (errno == ERANGE || parsed > max) {
        EMU2_LOG("Number out of range: '%s'", data);
        return 0;
    }

    if (*end != '\0') {
        EMU2_LOG("Left over data after conversion: '%s'", end);
        return 0;
    }

    *value = parsed;
    return 1;
}

static int is_root_tag(Emu2Tag tag) {
  if (tag == EMU2_TAG_InstantaneousDemand ||
      tag == EMU2_TAG_CurrentSummationDelivered ||
      tag == EMU2_TAG_PriceCluster ||
      tag == EMU2_TAG_ConnectionStatus) {
    return 1;
  }

  return 0;
}

// Fields a metric must contain to be reported: those its value can't be
// interpreted without. Without these, e.g. an empty <InstantaneousDemand>
// would be reported as a demand of 0. Other fields the RAVEn XML API Manual
// (v1.27) lists as mandatory aren't required here, since the EMU-2 doesn't
// follow that manual exactly.
static const Emu2Tag REQUIRED_InstantaneousDemand[] = {
  EMU2_TAG_Demand, EMU2_TAG_Multiplier, EMU2_TAG_Divisor,
};
static const Emu2Tag REQUIRED_CurrentSummationDelivered[] = {
  EMU2_TAG_SummationDelivered, EMU2_TAG_SummationReceived, EMU2_TAG_Multiplier, EMU2_TAG_Divisor,
};
static const Emu2Tag REQUIRED_PriceCluster[] = {
  EMU2_TAG_Price, EMU2_TAG_TrailingDigits,
};
static const Emu2Tag REQUIRED_ConnectionStatus[] = {
  EMU2_TAG_Status, EMU2_TAG_LinkStrength,
};

#define COUNT_OF(a) (sizeof(a) / sizeof((a)[0]))

static const Emu2Tag *required_fields(Emu2Tag root, size_t *count) {
  switch (root) {
    case EMU2_TAG_InstantaneousDemand:
      *count = COUNT_OF(REQUIRED_InstantaneousDemand);
      return REQUIRED_InstantaneousDemand;
    case EMU2_TAG_CurrentSummationDelivered:
      *count = COUNT_OF(REQUIRED_CurrentSummationDelivered);
      return REQUIRED_CurrentSummationDelivered;
    case EMU2_TAG_PriceCluster:
      *count = COUNT_OF(REQUIRED_PriceCluster);
      return REQUIRED_PriceCluster;
    case EMU2_TAG_ConnectionStatus:
      *count = COUNT_OF(REQUIRED_ConnectionStatus);
      return REQUIRED_ConnectionStatus;
  }

  *count = 0;
  return NULL;
}

// The bit for field in root's required fields, or 0 if it isn't one.
static uint32_t required_field_bit(Emu2Tag root, Emu2Tag field) {
  size_t count;
  const Emu2Tag *fields = required_fields(root, &count);

  for (size_t i = 0; i < count; i++) {
    if (fields[i] == field) {
      return UINT32_C(1) << i;
    }
  }
  return 0;
}

// Logs the first missing required field and returns 0 if any is missing.
static int has_required_fields(const Emu2Parser *emu2_parser) {
  size_t count;
  const Emu2Tag *fields = required_fields(emu2_parser->metric.tag, &count);
  (void)fields;  // Only used by EMU2_LOG, which is a no-op by default.

  for (size_t i = 0; i < count; i++) {
    if (!(emu2_parser->required_fields_seen & (UINT32_C(1) << i))) {
      EMU2_LOG("Dropping %s without %s", emu2_tag_name(emu2_parser->metric.tag), emu2_tag_name(fields[i]));
      return 0;
    }
  }
  return 1;
}

static void parser_to_Idle(Emu2Parser *emu2_parser) {
  emu2_parser->state = EMU2_STATE_Idle;
  emu2_parser->current_tag = EMU2_TAG_None;
  emu2_parser->metric = EmptyEmu2Metric;
  emu2_parser->metric_invalid = 0;
  emu2_parser->required_fields_seen = 0;
}

static void parser_to_CollectingRootData(Emu2Parser *emu2_parser, Emu2Tag tag_id) {
  // printf("Root: %d\n", tag_id);
  emu2_parser->state = EMU2_STATE_CollectingRootData;
  emu2_parser->current_tag = EMU2_TAG_None;
  // Start from a clean metric, so nothing from an unterminated previous root
  // (MAC IDs, union fields) leaks into this one.
  emu2_parser->metric = EmptyEmu2Metric;
  emu2_parser->metric.tag = tag_id;
  emu2_parser->metric_invalid = 0;
  emu2_parser->required_fields_seen = 0;
}

void emu2_parser_init(Emu2Parser *emu2_parser, Emu2MetricHandler handle_metric_cb, Emu2ErrorHandler handle_error_cb, void *handler_userdata) {
  emu2_parser->state = EMU2_STATE_Idle;
  emu2_parser->current_tag = EMU2_TAG_None;
  emu2_parser->metric = EmptyEmu2Metric;
  emu2_parser->metric_invalid = 0;
  emu2_parser->required_fields_seen = 0;
  emu2_parser->metric_handler_cb = handle_metric_cb;
  emu2_parser->error_handler_cb = handle_error_cb;
  emu2_parser->handler_userdata = handler_userdata;
}

void emu2_parser_reset(Emu2Parser *emu2_parser) {
  parser_to_Idle(emu2_parser);
}

void emu2_parser_process_tag(Emu2Parser *emu2_parser, const char *tag, int is_terminating) {
  Emu2Tag tag_id = murmur3_32(tag, strlen(tag), 42);

  // Tag IDs are hashes, so an unknown (e.g. corrupted) tag name can hash to
  // the ID of a known tag. If the name doesn't match, ignore the tag rather
  // than store its value in the known tag's field.
  const char *known_name = emu2_tag_name(tag_id);
  if (known_name != NULL && strcmp(known_name, tag) != 0) {
    EMU2_LOG("Tag '%s' has the same ID as '%s', ignoring it", tag, known_name);
    tag_id = EMU2_TAG_None;
  }

  int is_root = is_root_tag(tag_id);

/*
  switch(emu2_parser->state) {
    case EMU2_STATE_Idle:
      //non-root tags or terminating root tags aren't useful when we're not looking for data
      if (!is_root || is_terminating) {
        break;
      }

      emu2_parser_to_CollectingRootData(emu2_parser, tag_id);
      break;

    case EMU2_STATE_CollectingRootData:
      if (is_root) {
        //If we're terminating current root
        if (is_terminating && tag_id == emu2_parser->current_root) {
          printf("Finished root: %d\n", emu2_parser->current_root);
          emu2_parser_to_Idle(emu2_parser);
          break;

        } else {
          //Not terminating current root.

          if (is_terminating) {
            emu2_parser_to_Idle(emu2_parser);
            break;
          
          } else {
            emu2_parser_to_CollectingRootData(emu2_parser, tag_id);
            break;
          }
        }

      //Not a root tag
      } else {
        //case where we don't have tag
        //case where we're terminating 
        if (is_terminating) {

        } else {

        }
      }
  }
*/

  // printf("processing tag: %s, end: %d; tag_id: %d, root: %d, state: %d\n", tag, is_terminating, tag_id, is_root, emu2_parser->state);

  if (is_terminating == 0 && is_root && emu2_parser->state == EMU2_STATE_Idle) {
    parser_to_CollectingRootData(emu2_parser, tag_id);
    return;
  }

  if (is_terminating == 1 && tag_id == emu2_parser->metric.tag && emu2_parser->state == EMU2_STATE_CollectingRootData) {
    // printf("Finished root: %d\n", emu2_parser->metric.tag);
    if (emu2_parser->metric_invalid) {
      // At least one field couldn't be parsed; don't report a half-wrong metric.
      EMU2_LOG("Dropping metric with invalid fields");
      if (emu2_parser->error_handler_cb != NULL) {
        emu2_parser->error_handler_cb(emu2_parser->handler_userdata);
      }
    } else if (!has_required_fields(emu2_parser)) {
      if (emu2_parser->error_handler_cb != NULL) {
        emu2_parser->error_handler_cb(emu2_parser->handler_userdata);
      }
    } else if (emu2_parser->metric_handler_cb != NULL) {
      emu2_parser->metric_handler_cb(&emu2_parser->metric, emu2_parser->handler_userdata);
    }
    parser_to_Idle(emu2_parser);
    return;
  }

  // Any other root tag while collecting means the current root was never
  // terminated. That includes a root of the same type opening again, which
  // would otherwise merge two messages into one metric.
  if (is_root && emu2_parser->state == EMU2_STATE_CollectingRootData) {
    EMU2_LOG("Unterminated root, starting anew");

    if (is_terminating) {
      parser_to_Idle(emu2_parser);
      return;
    } else {
      parser_to_CollectingRootData(emu2_parser, tag_id);
      return;
    }
  }

  // Non-root tag. Unknown tags go through here too: their data is ignored,
  // but they must still open and close in pairs, which catches most
  // corrupted tag names. Ignored tags (EMU2_TAG_None) are skipped entirely.
  if (!is_root && tag_id != EMU2_TAG_None && emu2_parser->state == EMU2_STATE_CollectingRootData) {
    //Opening tag. If there is a tag in progress, reset
    if (!is_terminating) {
      if (emu2_parser->current_tag == EMU2_TAG_None) {
        // printf("start sub-tag: %s, end: %d\n", tag, is_terminating);

        emu2_parser->current_tag = tag_id;
        return;

      } else {
        //tag mismatch, start over
        parser_to_Idle(emu2_parser);
        return;
      }

    //Closing tag
    } else {
      //is mismatched, start over
      if (tag_id != emu2_parser->current_tag) {
        parser_to_Idle(emu2_parser);
        EMU2_LOG("Mismatched closing tag: '%s'", tag);
        return;
      }

      emu2_parser->current_tag = EMU2_TAG_None;
    }
  }

}

static int fill_uint8_field(Emu2Tag current_tag, Emu2Tag field_tag, uint8_t *field, const char *data) {

  if (current_tag != field_tag) {
    return 1;
  }

  unsigned long long value;
  if (!parse_uint(data, 16, UINT8_MAX, &value)) {
    return 0;
  }

  *field = (uint8_t)value;
  return 1;
}

// Most EMU-2 numbers are hex with a 0x prefix, but a few (Channel) are
// plain decimal.
static int fill_uint8_decimal_field(Emu2Tag current_tag, Emu2Tag field_tag, uint8_t *field, const char *data) {

  if (current_tag != field_tag) {
    return 1;
  }

  unsigned long long value;
  if (!parse_uint(data, 10, UINT8_MAX, &value)) {
    return 0;
  }

  *field = (uint8_t)value;
  return 1;
}

static int fill_uint16_field(Emu2Tag current_tag, Emu2Tag field_tag, uint16_t *field, const char *data) {

  if (current_tag != field_tag) {
    return 1;
  }

  unsigned long long value;
  if (!parse_uint(data, 16, UINT16_MAX, &value)) {
    return 0;
  }

  *field = (uint16_t)value;
  return 1;
}

// A signed 24-bit value (Zigbee Smart Energy's InstantaneousDemand), in
// either of two hex encodings:
//   - 24-bit two's complement, 0x000000-0xFFFFFF: 0xFFFE0C is -500. Positive
//     values come this way (e.g. 0x000416).
//   - 32-bit two's complement, 0xFF800000-0xFFFFFFFF: 0xFFFFFE0C is -500.
//     The EMU-2's format for negative values isn't documented. aioraven
//     (used by Home Assistant's EMU-2 integration) sign-extends from 32 bits
//     to fix huge readings while exporting, which suggests devices send this.
// Each accepted value has only one reading in the signed 24-bit range.
// Anything else is invalid.
static int fill_int24_field(Emu2Tag current_tag, Emu2Tag field_tag, int32_t *field, const char *data) {

  if (current_tag != field_tag) {
    return 1;
  }

  unsigned long long value;
  if (!parse_uint(data, 16, 0xFFFFFFFF, &value)) {
    return 0;
  }

  if (value <= 0xFFFFFF) {
    *field = value & 0x800000 ? (int32_t)value - 0x1000000 : (int32_t)value;
  } else if (value >= 0xFF800000) {
    *field = (int32_t)((long long)value - 0x100000000LL);
  } else {
    EMU2_LOG("Demand out of range: '%s'", data);
    return 0;
  }
  return 1;
}

static int fill_uint32_field(Emu2Tag current_tag, Emu2Tag field_tag, uint32_t *field, const char *data) {

  if (current_tag != field_tag) {
    return 1;
  }

  unsigned long long value;
  if (!parse_uint(data, 16, UINT32_MAX, &value)) {
    return 0;
  }

  *field = (uint32_t)value;
  return 1;
}

static int fill_uint64_field(Emu2Tag current_tag, Emu2Tag field_tag, uint64_t *field, const char *data) {

  if (current_tag != field_tag) {
    return 1;
  }

  unsigned long long value;
  if (!parse_uint(data, 16, UINT64_MAX, &value)) {
    return 0;
  }

  *field = (uint64_t)value;
  return 1;
}

// Booleans are sent as exactly "Y" or "N". Anything else is malformed, and
// fails like an unparseable number does, leaving the field untouched.
static int fill_bool_field(Emu2Tag current_tag, Emu2Tag field_tag, Emu2Bool *field, const char *data) {

  if (current_tag != field_tag) {
    return 1;
  }

  if (strcmp(data, "Y") == 0) {
    *field = EMU2_BOOL_true;
  } else if (strcmp(data, "N") == 0) {
    *field = EMU2_BOOL_false;
  } else {
    EMU2_LOG("Invalid boolean: '%s'", data);
    return 0;
  }

  return 1;
}

static void fill_char_field(Emu2Tag current_tag, Emu2Tag field_tag, char *field, int size, const char *data) {

  if (current_tag != field_tag) {
    return;
  }

  if (size <= 0) {
    return;
  }

  // Truncate to fit, always leaving room for the terminator.
  strncpy(field, data, size - 1);
  field[size - 1] = '\0';
}

static const struct {
  const char *name;
  Emu2ConnectionStatus_status status;
} connection_statuses[] = {
  {"Initializing", EMU2ConnectionStatus_Initializing},
  {"Network Discovery", EMU2ConnectionStatus_NetworkDiscovery},
  {"Joining", EMU2ConnectionStatus_Joining},
  {"Join: Fail", EMU2ConnectionStatus_JoinFail},
  {"Join: Success", EMU2ConnectionStatus_JoinSuccess},
  {"Authenticating", EMU2ConnectionStatus_Authenticating},
  {"Authenticating: Success", EMU2ConnectionStatus_AuthenticatingSuccess},
  {"Authenticating: Fail", EMU2ConnectionStatus_AuthenticatingFail},
  {"Connected", EMU2ConnectionStatus_Connected},
  {"Disconnected", EMU2ConnectionStatus_Disconnected},
  {"Rejoining", EMU2ConnectionStatus_Rejoining},
};

// Status is an open set (the list comes from the RAVEn manual, not an EMU-2
// one), so an unrecognised value is reported as Unknown rather than treated
// as a parse error.
static void fill_connection_status_field(Emu2Tag current_tag, Emu2Tag field_tag, Emu2ConnectionStatus_status *field, const char *data) {

  if (current_tag != field_tag) {
    return;
  }

  for (size_t i = 0; i < sizeof(connection_statuses) / sizeof(connection_statuses[0]); i++) {
    if (strcmp(data, connection_statuses[i].name) == 0) {
      *field = connection_statuses[i].status;
      return;
    }
  }

  EMU2_LOG("Unknown connection status: '%s'", data);
  *field = EMU2ConnectionStatus_Unknown;
}

void emu2_parser_process_data(Emu2Parser *emu2_parser, const char *data) {
  int ok = 1;

  ok &= fill_uint64_field(emu2_parser->current_tag, EMU2_TAG_MeterMacId, &(emu2_parser->metric.meter_mac_id), data);
  ok &= fill_uint64_field(emu2_parser->current_tag, EMU2_TAG_DeviceMacId, &(emu2_parser->metric.device_mac_id), data);

  switch(emu2_parser->metric.tag) {
    case EMU2_TAG_InstantaneousDemand:
      ok &= fill_uint8_field(emu2_parser->current_tag, EMU2_TAG_DigitsLeft, &(emu2_parser->metric.instantaneous_demand.digits_left), data);
      ok &= fill_uint8_field(emu2_parser->current_tag, EMU2_TAG_DigitsRight, &(emu2_parser->metric.instantaneous_demand.digits_right), data);
      ok &= fill_int24_field(emu2_parser->current_tag, EMU2_TAG_Demand, &(emu2_parser->metric.instantaneous_demand.demand), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_Multiplier, &(emu2_parser->metric.instantaneous_demand.multiplier), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_Divisor, &(emu2_parser->metric.instantaneous_demand.divisor), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_TimeStamp, &(emu2_parser->metric.instantaneous_demand.timestamp), data);
      ok &= fill_bool_field(emu2_parser->current_tag, EMU2_TAG_SuppressLeadingZero, &(emu2_parser->metric.instantaneous_demand.suppress_leading_zero), data);

      break;

    case EMU2_TAG_CurrentSummationDelivered:
      ok &= fill_uint8_field(emu2_parser->current_tag, EMU2_TAG_DigitsLeft, &(emu2_parser->metric.current_summation_delivered.digits_left), data);
      ok &= fill_uint8_field(emu2_parser->current_tag, EMU2_TAG_DigitsRight, &(emu2_parser->metric.current_summation_delivered.digits_right), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_Multiplier, &(emu2_parser->metric.current_summation_delivered.multiplier), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_Divisor, &(emu2_parser->metric.current_summation_delivered.divisor), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_TimeStamp, &(emu2_parser->metric.current_summation_delivered.timestamp), data);
      ok &= fill_uint64_field(emu2_parser->current_tag, EMU2_TAG_SummationDelivered, &(emu2_parser->metric.current_summation_delivered.summation_delivered), data);
      ok &= fill_uint64_field(emu2_parser->current_tag, EMU2_TAG_SummationReceived, &(emu2_parser->metric.current_summation_delivered.summation_received), data);
      ok &= fill_bool_field(emu2_parser->current_tag, EMU2_TAG_SuppressLeadingZero, &(emu2_parser->metric.current_summation_delivered.suppress_leading_zero), data);

      break;

    case EMU2_TAG_PriceCluster:
      ok &= fill_uint8_field(emu2_parser->current_tag, EMU2_TAG_TrailingDigits, &(emu2_parser->metric.price_cluster.trailing_digits), data);
      ok &= fill_uint8_field(emu2_parser->current_tag, EMU2_TAG_Tier, &(emu2_parser->metric.price_cluster.tier), data);
      ok &= fill_uint16_field(emu2_parser->current_tag, EMU2_TAG_Currency, &(emu2_parser->metric.price_cluster.currency), data);
      ok &= fill_uint16_field(emu2_parser->current_tag, EMU2_TAG_Duration, &(emu2_parser->metric.price_cluster.duration), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_Price, &(emu2_parser->metric.price_cluster.price), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_StartTime, &(emu2_parser->metric.price_cluster.start_time), data);
      ok &= fill_uint32_field(emu2_parser->current_tag, EMU2_TAG_TimeStamp, &(emu2_parser->metric.price_cluster.timestamp), data);
      fill_char_field(emu2_parser->current_tag, EMU2_TAG_RateLabel, (emu2_parser->metric.price_cluster.rate_label), sizeof(emu2_parser->metric.price_cluster.rate_label), data);

      break;

    case EMU2_TAG_ConnectionStatus:
      ok &= fill_uint8_field(emu2_parser->current_tag, EMU2_TAG_LinkStrength, &(emu2_parser->metric.connection_status.link_strength), data);
      ok &= fill_uint8_decimal_field(emu2_parser->current_tag, EMU2_TAG_Channel, &(emu2_parser->metric.connection_status.channel), data);
      ok &= fill_uint16_field(emu2_parser->current_tag, EMU2_TAG_ShortAddr, &(emu2_parser->metric.connection_status.short_addr), data);
      ok &= fill_uint64_field(emu2_parser->current_tag, EMU2_TAG_ExtPanId, &(emu2_parser->metric.connection_status.ext_pan_id), data);
      fill_connection_status_field(emu2_parser->current_tag, EMU2_TAG_Status, &(emu2_parser->metric.connection_status.status), data);

      break;
  }

  if (!ok) {
    emu2_parser->metric_invalid = 1;
  }

  emu2_parser->required_fields_seen |= required_field_bit(emu2_parser->metric.tag, emu2_parser->current_tag);
}
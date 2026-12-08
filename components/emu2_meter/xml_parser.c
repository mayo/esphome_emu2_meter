#include <ctype.h>
#include <string.h>
#include "xml_parser.h"

void xml_parser_init(XmlParser *xml_parser, XmlTagHandler handle_tag_cb, XmlDataHandler handle_data_cb, XmlErrorHandler handle_error_cb, void *handler_userdata) {
  xml_parser->state = XML_STATE_Initialized;
  xml_parser->current_token_len = 0;
  xml_parser->is_terminating_tag = 0;
  xml_parser->is_self_closing_tag = 0;
  xml_parser->tag_handler_cb = handle_tag_cb;
  xml_parser->data_handler_cb = handle_data_cb;
  xml_parser->error_handler_cb = handle_error_cb;
  xml_parser->handler_userdata = handler_userdata;
}

// Returns 0 if the token is full. One byte is always kept free for the '\0'.
static int add_to_token(XmlParser *xml_parser, char c) {
  if (xml_parser->current_token_len >= sizeof(xml_parser->current_token) - 1) {
    return 0;
  }

  xml_parser->current_token[xml_parser->current_token_len++] = c;
  return 1;
}

static void reset_token(XmlParser *xml_parser) {
  xml_parser->current_token_len = 0;
  xml_parser->is_terminating_tag = 0;
  xml_parser->is_self_closing_tag = 0;
}

// Drops trailing spaces from the token and terminates it.
static void finish_token(XmlParser *xml_parser) {
  while (xml_parser->current_token_len > 0 &&
         xml_parser->current_token[xml_parser->current_token_len - 1] == ' ') {
    xml_parser->current_token_len--;
  }
  xml_parser->current_token[xml_parser->current_token_len] = '\0';
}

static void emit_tag(XmlParser *xml_parser, int is_terminating) {
  if (xml_parser->tag_handler_cb != NULL) {
    xml_parser->tag_handler_cb(xml_parser->current_token, is_terminating, xml_parser->handler_userdata);
  }
}

static void xml_parser_to_ParseTag(XmlParser *xml_parser) {
  reset_token(xml_parser);
  xml_parser->state = XML_STATE_ParseTag;
}

// Malformed input (e.g. bytes dropped on the serial line). Drop the partial
// token, let the handler reset its own state, and resync on the next '<'.
static void xml_parser_error(XmlParser *xml_parser) {
  reset_token(xml_parser);
  xml_parser->state = XML_STATE_FindStartOfTag;

  if (xml_parser->error_handler_cb != NULL) {
    xml_parser->error_handler_cb(xml_parser->handler_userdata);
  }
}

void xml_parser_process(XmlParser *xml_parser, const char *buffer, size_t len) {
  for (const char *end = buffer + len; buffer < end; buffer++) {
    unsigned char c = (unsigned char)*buffer;

    // Ignore control characters. The EMU-2 output contains CR/LF, sometimes in
    // the middle of a tag name. Note iscntrl() returns any nonzero value for
    // true (newlib returns 0x20), so don't compare against 1.
    if (iscntrl(c)) {
      continue;
    }

    switch (xml_parser->state) {
      case XML_STATE_Initialized:
      case XML_STATE_FindStartOfTag:
        if (c == '<') {
          xml_parser_to_ParseTag(xml_parser);
        } else {
          xml_parser->state = XML_STATE_FindStartOfTag;
        }
        break;

      case XML_STATE_ParseTag:
        if (c == '<') {
          // Previous tag never closed; it's corrupt. Start over with this one.
          xml_parser_error(xml_parser);
          xml_parser_to_ParseTag(xml_parser);
          break;
        }

        if (c == '>') {
          // XML allows spaces after the name (<Tag >, </Tag >, <Tag />).
          finish_token(xml_parser);

          // An empty name (<> or </>), both kinds of '/' (</Tag/>), or a space
          // inside the name. The EMU-2 sends no attributes, so <Tag attr="x">
          // is malformed too.
          if (xml_parser->current_token_len == 0 ||
              (xml_parser->is_terminating_tag && xml_parser->is_self_closing_tag) ||
              strchr(xml_parser->current_token, ' ') != NULL) {
            xml_parser_error(xml_parser);
            break;
          }

          if (xml_parser->is_self_closing_tag) {
            emit_tag(xml_parser, 0);
            emit_tag(xml_parser, 1);
          } else {
            emit_tag(xml_parser, xml_parser->is_terminating_tag);
          }

          xml_parser->state = XML_STATE_EndOfTag;
          reset_token(xml_parser);
          break;
        }

        if (xml_parser->is_self_closing_tag) {
          // Something other than '>' after the '/' of <Tag/>.
          xml_parser_error(xml_parser);
          break;
        }

        if (c == '/') {
          if (xml_parser->current_token_len == 0 && !xml_parser->is_terminating_tag) {
            // </Tag>
            xml_parser->is_terminating_tag = 1;
          } else if (xml_parser->current_token_len > 0) {
            // <Tag/>, if '>' comes next
            xml_parser->is_self_closing_tag = 1;
          } else {
            // <//
            xml_parser_error(xml_parser);
          }
          break;
        }

        if (!add_to_token(xml_parser, c)) {
          xml_parser_error(xml_parser);
        }
        break;

      case XML_STATE_EndOfTag:
        //New tag starting
        if (c == '<') {
          xml_parser_to_ParseTag(xml_parser);
          break;
        }

        //Ignore whitespace
        if (c == ' ') {
          break;
        }

        //Most likely data
        xml_parser->state = XML_STATE_ParseData;
        if (!add_to_token(xml_parser, c)) {
          xml_parser_error(xml_parser);
        }
        break;

      case XML_STATE_ParseData:
        if (c == '<') {
          // Leading spaces were skipped in XML_STATE_EndOfTag; drop trailing
          // ones too, so "0x10 " parses as a number.
          finish_token(xml_parser);
          if (xml_parser->data_handler_cb != NULL) {
            xml_parser->data_handler_cb(xml_parser->current_token, xml_parser->handler_userdata);
          }
          xml_parser_to_ParseTag(xml_parser);
          break;
        }

        if (c == '>') {
          // '>' inside data: the opening '<' of a tag was lost.
          xml_parser_error(xml_parser);
          break;
        }

        if (!add_to_token(xml_parser, c)) {
          xml_parser_error(xml_parser);
        }
        break;
    }
  }
}

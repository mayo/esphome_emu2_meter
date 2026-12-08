#ifndef XML_PARSER
#define XML_PARSER

#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  XML_STATE_Initialized,

  XML_STATE_FindStartOfTag,
  XML_STATE_ParseTag,
  XML_STATE_EndOfTag,

  XML_STATE_ParseData,
} XmlParserState;

// Callbacks may be NULL.
//
// A self-closing tag (<Tag/>) is reported as an opening tag followed by a
// closing one.
typedef void (*XmlTagHandler)(const char *tag, int is_terminating, void *userdata);

typedef void (*XmlDataHandler)(const char *data, void *userdata);

// Called when the parser hits malformed input. The parser has already dropped
// the partial token and will resync on the next '<'; the handler should reset
// any state built from the tags seen so far.
typedef void (*XmlErrorHandler)(void *userdata);

typedef struct {
  char current_token[4096];
  size_t current_token_len;
  int is_terminating_tag;
  // A '/' followed the tag name, as in <Tag/>; only '>' may come next.
  int is_self_closing_tag;
  XmlParserState state;

  XmlTagHandler tag_handler_cb;
  XmlDataHandler data_handler_cb;
  XmlErrorHandler error_handler_cb;

  void *handler_userdata;

} XmlParser;

void xml_parser_init(XmlParser *xml_parser, XmlTagHandler handle_tag_cb, XmlDataHandler handle_data_cb, XmlErrorHandler handle_error_cb, void *handler_userdata);

void xml_parser_process(XmlParser *xml_parser, const char *buffer, size_t len);

#ifdef __cplusplus
}
#endif

#endif

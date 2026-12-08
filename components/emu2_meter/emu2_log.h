#ifndef EMU2_LOG_H
#define EMU2_LOG_H

// Diagnostic logging for the parser library. By default it compiles to
// nothing, so the library never writes to stdout/stderr on its own.
//
// To see the messages, either:
//   - define EMU2_LOG_STDERR to print them to stderr (used by the sample
//     `parse` program), or
//   - define EMU2_LOG(...) yourself before this header is seen, e.g. on ESP-IDF:
//       -include esp_log.h
//       '-DEMU2_LOG(...)=ESP_LOGD("emu2", __VA_ARGS__)'
//
// Messages are printf-style and have no trailing newline.

#ifndef EMU2_LOG
#  ifdef EMU2_LOG_STDERR
#    include <stdio.h>
#    define EMU2_LOG(...) (fprintf(stderr, __VA_ARGS__), fputc('\n', stderr))
#  else
#    define EMU2_LOG(...) ((void)0)
#  endif
#endif

#endif

// ===========================================================================
//  Diagnostic output on the USB serial port.
// ===========================================================================

#include "app.h"

namespace app {

// ---------------------------------------------------------------------------
//  Diagnostic output on the USB serial port
// ---------------------------------------------------------------------------
//  Only while a terminal has the port open, and never waiting for it: a line
//  that does not fit into the port's buffer is dropped, so a terminal that
//  stops reading cannot hold up the transmit timing. Every line starts with
//  the millisecond counter at the moment it was written. See DEVELOPMENT.md
//  for the lines.
bool debugOpen() { return Serial.dtr() != 0; }

void debugLine(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void debugLine(const char *fmt, ...) {
  if (!debugOpen()) return;
  char buf[200];
  int n = snprintf(buf, sizeof(buf), "%lu ", (unsigned long)millis());
  va_list args;
  va_start(args, fmt);
  const int body = vsnprintf(buf + n, sizeof(buf) - size_t(n) - 2, fmt, args);
  va_end(args);
  if (body < 0) return;
  n += body;
  if (n > int(sizeof(buf)) - 3) n = int(sizeof(buf)) - 3;
  buf[n++] = '\r';
  buf[n++] = '\n';
  if (Serial.availableForWrite() < n) return;
  Serial.write(buf, size_t(n));
  Serial.flush();
}

}  // namespace app

// A simulated ELM327 adapter for host builds of ELMduino (used by the fuzz harness and the self-test).
//
// The adapter's replies are a byte script. Like a real ELM327, nothing is readable until the library
// has sent a command: every command ELMduino writes ends in '\r', and each '\r' makes the next reply
// arrive, i.e. the script bytes up to and including the next '>' prompt (or the rest of the script).
// That matters because ELMduino's sendCommand() first flushes whatever is readable; a stream that
// offered all bytes at once would be drained by the first command.
//
// Time is a fake clock that only advances while the library waits on an empty line, so a reply is
// never cut short by a timeout, and a missing reply times out after a few calls. Everything is reset
// by elm_sim_reset(), so each run depends only on its script.
#pragma once
#include "Arduino.h"

struct ScriptedStream : public Stream {
  const uint8_t *d = nullptr;
  size_t n = 0, pos = 0, released = 0;

  void reset(const uint8_t *data, size_t size) {
    d = data;
    n = size;
    pos = released = 0;
  }
  size_t write(uint8_t c) override {
    if (c == '\r' && released < n) {
      if (released < pos) released = pos;
      while (released < n && d[released] != '>') released++;
      if (released < n) released++;  // include the '>' prompt
    }
    return 1;
  }
  int available() override { return pos < released ? (int)(released - pos) : 0; }
  int read() override { return pos < released ? d[pos++] : -1; }
  int peek() override { return pos < released ? d[pos] : -1; }
  bool exhausted() const { return pos >= n; }
};

extern ScriptedStream g_elm_stream;
extern uint32_t g_elm_now;

inline void elm_sim_reset(const uint8_t *data, size_t size) {
  g_elm_stream.reset(data, size);
  g_elm_now = 0;
}

#define ELM_SIM_DEFINE_GLOBALS                                    \
  ScriptedStream g_elm_stream;                                    \
  uint32_t g_elm_now = 0;                                         \
  NullSerial Serial;                                              \
  uint32_t millis() {                                             \
    if (!g_elm_stream.available()) g_elm_now += 50;               \
    return g_elm_now;                                             \
  }                                                               \
  void delay(unsigned long ms) { g_elm_now += ms; }

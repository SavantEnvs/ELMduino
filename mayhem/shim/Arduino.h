// Minimal host-side Arduino.h so the unmodified ELMduino library (src/ELMduino.cpp) builds on Linux.
// ELMduino only needs: byte, F(), millis()/delay(), a Stream it reads the ELM327 reply from and writes
// commands to, and a Serial object for debug prints. Time is a fake clock supplied by the program
// (harness or self-test) that defines millis()/delay(): there is no real hardware or wall clock here.
#pragma once
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

typedef uint8_t byte;
typedef bool boolean;
#define F(x) x
#define HEX 16
#define DEC 10

uint32_t millis();
void delay(unsigned long ms);

class Print {
public:
  virtual ~Print() {}
  virtual size_t write(uint8_t) { return 1; }
  // Strings and chars go through write(), so a Stream sees the commands the library sends.
  size_t print(const char *s) {
    size_t n = 0;
    while (s && *s) n += write((uint8_t)*s++);
    return n;
  }
  size_t print(char *s) { return print((const char *)s); }
  size_t print(char c) { return write((uint8_t)c); }
  // Numbers etc. are only used for debug output: formatted nowhere.
  template <typename T> size_t print(const T &) { return 0; }
  template <typename T> size_t print(const T &, int) { return 0; }
  size_t println(const char *s) { return print(s) + write('\r') + write('\n'); }
  size_t println(char *s) { return println((const char *)s); }
  size_t println(char c) { return print(c) + write('\r') + write('\n'); }
  template <typename T> size_t println(const T &) { return write('\r') + write('\n'); }
  template <typename T> size_t println(const T &, int) { return write('\r') + write('\n'); }
  size_t println() { return write('\r') + write('\n'); }
  size_t printf(const char *, ...) { return 0; }
};

class Stream : public Print {
public:
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() = 0;
  virtual void flush() {}
};

// Debug sink: ELMduino prints diagnostics to Serial when debug mode is on. Output is discarded.
class NullSerial : public Print {};
extern NullSerial Serial;

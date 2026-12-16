// Known-answer functional test for ELMduino (upstream ships no tests). Each case plays a scripted
// ELM327 conversation (elm_sim.h) through the library's public API and checks the decoded values
// against what the OBD-II / ELM327 documentation says they must be. Prints one PASS/FAIL line per
// case and a final "RESULT passed=<n> failed=<n>" line that mayhem/test.sh parses.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "Arduino.h"
#include "ELMduino.h"
#include "elm_sim.h"

ELM_SIM_DEFINE_GLOBALS

static int g_passed = 0, g_failed = 0;

static void check(const char *name, bool ok, const std::string &detail) {
  if (ok) {
    g_passed++;
    printf("PASS %s\n", name);
  } else {
    g_failed++;
    printf("FAIL %s: %s\n", name, detail.c_str());
  }
}

static std::string fmt(double v) {
  char b[64];
  snprintf(b, sizeof b, "%.6f", v);
  return b;
}

// Init handshake for auto protocol search: ATD, ATZ, ATE0, ATS0, ATAL, ATST and ATSP0 answered "OK",
// then the "0100" probe (supported PIDs 01-20).
static const std::string kInit = std::string("OK>OK>OK>OK>OK>OK>OK>") + "41 00 BE 1F A8 13\r\r>";

// Runs begin() on kInit + script; returns begin()'s result.
static bool start(ELM327 &elm, const std::string &script, std::string &storage) {
  storage = kInit + script;
  elm_sim_reset((const uint8_t *)storage.data(), storage.size());
  return elm.begin(g_elm_stream, false, 1000, '0', 128, 0);
}

template <typename Fn> static auto nb(ELM327 &elm, Fn fn) -> decltype(fn()) {
  auto v = fn();
  while (elm.nb_rx_state == ELM_GETTING_MSG) v = fn();
  return v;
}

int main() {
  std::string s;
  {
    ELM327 elm;
    bool ok = start(elm, "", s);
    check("begin_auto_protocol", ok && elm.connected, "begin() did not connect");
  }
  {
    ELM327 elm;
    std::string bad = "OK>OK>OK>OK>OK>OK>OK>UNABLE TO CONNECT\r\r>UNABLE TO CONNECT\r\r>";
    elm_sim_reset((const uint8_t *)bad.data(), bad.size());
    bool ok = elm.begin(g_elm_stream, false, 1000, '0', 128, 0);
    check("begin_unable_to_connect", !ok, "begin() connected to an adapter that refused");
  }
  {
    ELM327 elm;  // rpm = (256*A + B) / 4 with A=0x1A, B=0xF8 -> 1726
    start(elm, "41 0C 1A F8\r\r>", s);
    float v = nb(elm, [&] { return elm.rpm(); });
    check("rpm", elm.nb_rx_state == ELM_SUCCESS && fabs(v - 1726.0) < 1e-3, fmt(v));
  }
  {
    ELM327 elm;  // speed = A km/h
    start(elm, "41 0D 3C\r\r>", s);
    int32_t v = nb(elm, [&] { return elm.kph(); });
    check("kph", v == 60, fmt(v));
  }
  {
    ELM327 elm;  // coolant temp = A - 40 -> 0x7B - 40 = 83
    start(elm, "41 05 7B\r\r>", s);
    float v = nb(elm, [&] { return elm.engineCoolantTemp(); });
    check("coolant_temp", fabs(v - 83.0) < 1e-3, fmt(v));
  }
  {
    ELM327 elm;  // throttle = A * 100 / 255 -> 0x80 -> 50.196
    start(elm, "41 11 80\r\r>", s);
    float v = nb(elm, [&] { return elm.throttle(); });
    check("throttle", fabs(v - 128.0 * 100.0 / 255.0) < 1e-2, fmt(v));
  }
  {
    ELM327 elm;  // supported PIDs 01-20 bitmap 0xBE1FA813: PID 0x0C supported, PID 0x02 not
    start(elm, "41 00 BE 1F A8 13\r\r>41 00 BE 1F A8 13\r\r>", s);
    bool p0c = nb(elm, [&] { return elm.isPidSupported(0x0C); });
    bool p02 = nb(elm, [&] { return elm.isPidSupported(0x02); });
    check("supported_pids", p0c && !p02, std::string("0C=") + (p0c ? "1" : "0") + " 02=" + (p02 ? "1" : "0"));
  }
  {
    ELM327 elm;
    start(elm, "ATRV12.6V\r\r>", s);
    float v = nb(elm, [&] { return elm.batteryVoltage(); });
    check("battery_voltage", fabs(v - 12.6) < 1e-3, fmt(v));
  }
  {
    ELM327 elm;  // multi-line ISO 15765 VIN reply, 0x14 = 20 bytes
    start(elm, "014\r0: 49 02 01 31 44 34\r1: 47 50 30 30 52 35 35\r2: 42 31 32 33 34 35 36\r\r>", s);
    // Upstream asks for an 18-byte buffer but writes 19 bytes for a full reply: give it room.
    char vin[32] = {0};
    int8_t st = elm.get_vin_blocking(vin);
    // parseMultiLineResponse() joins the data of lines 0..2 into one hex string (20 bytes = 40 chars).
    // (vin itself is not checked: upstream writes it with snprintf(.., 1, "%c"), which stores only NULs.)
    check("vin_multiline", st == ELM_SUCCESS && strcmp(elm.payload, "4902013144344750303052353542313233343536") == 0,
          elm.payload);
  }
  {
    ELM327 elm;  // mode 03 reply "43 <count> ...": ELMduino decodes a code every 8 hex chars from offset 4
    start(elm, "43 02 01 33 00 00 43 00\r\r>", s);
    elm.currentDTCCodes(true);
    check("dtc_codes",
          elm.DTC_Response.codesFound == 2 && strcmp(elm.DTC_Response.codes[0], "P0133") == 0 &&
              strcmp(elm.DTC_Response.codes[1], "C0300") == 0,
          std::to_string(elm.DTC_Response.codesFound) + " " + elm.DTC_Response.codes[0] + " " +
              elm.DTC_Response.codes[1]);
  }
  {
    ELM327 elm;
    start(elm, "NO DATA\r\r>", s);
    float v = nb(elm, [&] { return elm.rpm(); });
    check("no_data", elm.nb_rx_state == ELM_NO_DATA && v == 0.0f, std::to_string(elm.nb_rx_state));
  }
  {
    ELM327 elm;
    start(elm, "44\r\r>", s);
    check("reset_dtc", elm.resetDTC(), "resetDTC() returned false");
  }
  {
    ELM327 elm;  // nothing answers: the query must time out
    start(elm, "", s);
    nb(elm, [&] { return elm.rpm(); });
    check("timeout", elm.nb_rx_state == ELM_TIMEOUT, std::to_string(elm.nb_rx_state));
  }
  printf("RESULT passed=%d failed=%d\n", g_passed, g_failed);
  return g_failed ? 1 : 0;
}

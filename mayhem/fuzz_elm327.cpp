// libFuzzer harness for ELMduino: the fuzz input is what an (untrusted) ELM327 adapter / vehicle sends
// back over the serial/Bluetooth/WiFi Stream. It drives the library's public API exactly as a sketch
// does: ELM327::begin() (the adapter init handshake), then a sequence of queries whose replies are
// parsed by get_response(), parseMultiLineResponse(), findResponse()/conditionResponse() and the PID
// calculators, the VIN decoder, the DTC decoder and the battery-voltage parser.
//
// Input layout:
//   byte 0      config: bits 0-2 payload buffer length (begin()'s payloadLen), bit 3 debug mode,
//               bit 4 fixed protocol '6' instead of auto-search '0'
//   bytes 1-4   four op selectors, used round-robin, one per query
//   bytes 5..   the adapter's replies, one per command, each ending at a '>' prompt (elm_sim.h)
//
// State: one ELM327 object per input; the simulated stream and fake clock are reset per input. The
// library's static response_A..H calculator inputs are written before every read (processPID).
#include "Arduino.h"
#include "ELMduino.h"
#include "elm_sim.h"

ELM_SIM_DEFINE_GLOBALS

namespace {

const uint16_t kPayloadLens[8] = {32, 64, 128, 200, 255, 256, 300, 512};
// Service 01 PIDs that have their own calculator (selectCalculator) plus a few plain scale/bias ones.
const uint16_t kService01Pids[16] = {0x0C, 0x10, 0x14, 0x1F, 0x22, 0x23, 0x24, 0x32,
                                     0x3C, 0x42, 0x43, 0x4F, 0x50, 0x5D, 0x5E, 0x61};

// Non-blocking API: the first call sends the query, later calls receive until the reply is
// complete, errored or timed out (the fake clock guarantees the timeout).
template <typename Fn> void nonBlocking(ELM327 &elm, Fn fn) {
  fn();
  while (elm.nb_rx_state == ELM_GETTING_MSG) fn();
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
  if (size < 5) return -1;
  const uint8_t cfg = data[0];
  const uint8_t *ops = data + 1;
  elm_sim_reset(data + 5, size - 5);

  ELM327 elm;
  const char protocol = (cfg & 0x10) ? '6' : '0';
  elm.begin(g_elm_stream, (cfg & 0x08) != 0, 1000, protocol, kPayloadLens[cfg & 7], 0);

  char vin[18];
  for (int round = 0; round < 32 && !g_elm_stream.exhausted(); round++) {
    const uint8_t op = ops[round % 4];
    const uint8_t arg = op >> 4;
    switch (op % 12) {
      case 0: nonBlocking(elm, [&] { elm.rpm(); }); break;
      case 1: elm.get_vin_blocking(vin); break;
      case 2: elm.currentDTCCodes(true); break;
      case 3: nonBlocking(elm, [&] { elm.batteryVoltage(); }); break;
      case 4: nonBlocking(elm, [&] { elm.isPidSupported((uint8_t)(arg * 8 + round)); }); break;
      case 5:  // mode 0x22 (manufacturer) query: 4-char PID, long-query response header
        nonBlocking(elm, [&] { elm.processPID(0x22, (uint16_t)(0x1100 + op), 1, (uint8_t)(arg % 8 + 1)); });
        break;
      case 6:
        nonBlocking(elm, [&] { elm.processPID(SERVICE_01, kService01Pids[arg], 1, (uint8_t)(round % 8 + 1), 1, 0); });
        break;
      case 7: elm.resetDTC(); break;
      case 8: nonBlocking(elm, [&] { elm.currentDTCCodes(false); }); break;
      case 9: nonBlocking(elm, [&] { elm.monitorStatus(); }); break;
      case 10: elm.sendCommand_Blocking("ATI"); break;
      case 11: nonBlocking(elm, [&] { elm.kph(); }); break;
    }
  }
  return 0;
}

// Exercise dap.cpp through its generic Arduino GPIO implementation.
#include "Arduino.h"
#include "dap.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <vector>

static const int swclk = 1, swdio = 2;
static const std::array<uint8_t, 8> pattern = {
    {0xd5, 0x1b, 0xa4, 0xe8, 0x38, 0x92, 0x6f, 0xc3}};
static int direction = INPUT, dataLevel = LOW, clockLevel = LOW;
static unsigned clocks;
static std::vector<int> outputBits;
static std::vector<unsigned> outputEnableClocks;

static int targetBit(unsigned bit) {
  return (pattern.at(bit / 8) >> (bit % 8)) & 1;
}

void pinMode(int pin, int mode) {
  if (pin == swdio) {
    direction = mode;
    if (mode == OUTPUT) {
      outputEnableClocks.push_back(clocks);
    }
  }
}

void digitalWrite(int pin, int value) {
  if (pin == swdio) {
    dataLevel = value;
  } else if (pin == swclk) {
    if (clockLevel == LOW && value == HIGH) {
      if (direction == OUTPUT) {
        outputBits.push_back(dataLevel);
      }
      ++clocks;
    }
    clockLevel = value;
  }
}

int digitalRead(int pin) {
  assert(pin == swdio && direction == INPUT);
  return targetBit(clocks);
}

static void clearTrace() {
  clocks = 0;
  outputBits.clear();
  outputEnableClocks.clear();
}

static void checkLength(unsigned bits) {
  uint8_t info = bits == 64 ? 0 : bits;
  auto tx = pattern;
  clearTrace();
  assert(dap_swd_sequence(info, tx.data(), true));
  assert(clocks == bits && outputBits.size() == bits);
  for (unsigned i = 0; i < bits; ++i) {
    assert(outputBits[i] == targetBit(i));
  }

  std::array<uint8_t, 9> rx;
  rx.fill(0xa5); // Include a guard byte even for a 64-clock capture.
  clearTrace();
  assert(dap_swd_sequence(info | 0x80, rx.data(), true));
  assert(clocks == bits && outputBits.empty() && direction == OUTPUT);
  for (unsigned i = 0; i < rx.size(); ++i) {
    if (8 * i < bits) {
      unsigned used = std::min(8U, bits - 8 * i);
      assert(rx[i] == (pattern[i] & ((1U << used) - 1)));
    } else {
      assert(rx[i] == 0xa5);
    }
  }
}

int main() {
  assert(dap_init(swclk, swdio, 3));
  uint8_t data = 0x5a;
  assert(!dap_swd_sequence(0x81, &data, true)); // Disconnected.
  assert(data == 0x5a && clocks == 0 && direction == INPUT_PULLUP);
  assert(outputEnableClocks.empty());
  uint8_t connect[] = {0x02, 0x01}; // DAP_Connect, SWD port
  uint8_t response[64];
  dap_process_request(connect, response);
  assert(response[1] == 1);
  clearTrace();
  assert(!dap_swd_sequence(0xc1, &data, true)); // Reserved descriptor bit.
  assert(data == 0x5a && clocks == 0 && direction == OUTPUT);
  assert(outputEnableClocks.empty());

  for (unsigned bits : {1, 8, 9, 63, 64}) {
    checkLength(bits);
  }

  // Capture one byte as two sequences. SWDIO must stay released between
  // them, then return to output immediately after the eighth clock.
  clearTrace();
  uint8_t first = 0, second = 0;
  assert(dap_swd_sequence(0x83, &first, false));
  assert(direction == INPUT && clocks == 3 && outputEnableClocks.empty());
  assert(dap_swd_sequence(0x85, &second, true));
  assert(clocks == 8 && outputBits.empty() && direction == OUTPUT);
  assert(outputEnableClocks.size() == 1 && outputEnableClocks[0] == 8);
  assert(first == (pattern[0] & 7) && second == (pattern[0] >> 3));
}

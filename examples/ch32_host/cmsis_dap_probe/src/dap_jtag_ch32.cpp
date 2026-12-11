// Four-wire JTAG scans for OpenOCD on the Adafruit Jaywalk header.
#include "dap_jtag_ch32.h"

#ifdef DAP_HOST_HAS_JTAG
#include <Adafruit_DAP.h>
#include <dap.h>
#include <dap_config.h>

static bool active;
static uint32_t half_period_us = 5; // Default to at most 100 kHz.
#if defined(DAP_JAYWALK_UF2) && defined(SYSCLK_FREQ_96MHz_HSI)
#define JAYWALK_FAST_JTAG
static uint32_t clock_hz = 100000;
static_assert(PIN_DAP_SWCLK == PB3 && PIN_DAP_SWDIO == PA15 &&
                  PIN_DAP_TDO == PB4 && PIN_DAP_TDI == PB5,
              "JTAG fast path requires the Jaywalk pin mapping");
#endif

void dap_host_jtag_disconnect(void) {
  if (active) {
    DAP_CONFIG_nRESET_write(1); // Release the open-drain reset line.
    DAP_CONFIG_DISCONNECT();
    pinMode(PIN_DAP_TDI, INPUT);
    active = false;
  }
}

// TDI and TMS are set up with TCK low. The target changes TDO on the
// falling edge, so capture it before lowering TCK for the next bit.
static bool clock_bit(void) {
  delayMicroseconds(half_period_us);
  DAP_CONFIG_SWCLK_TCK_set();
  bool tdo = digitalRead(PIN_DAP_TDO);
  delayMicroseconds(half_period_us);
  DAP_CONFIG_SWCLK_TCK_clr();
  return tdo;
}

#ifdef JAYWALK_FAST_JTAG
// TCK starts and ends low. Shift LSB first and sample TDO on each high
// phase. SWJ_Sequence changes TMS instead of TDI and uses the same clock.
template <unsigned low_pad, unsigned high_pad>
static __attribute__((always_inline)) inline uint8_t
shift_fast(uint32_t data, unsigned bits, GPIO_TypeDef *port, uint32_t pin) {
  uint32_t captured = 0;
  for (unsigned bit = 0; bit < bits; bit++) {
    // The upper half of BSHR clears a pin; the lower half sets it.
    unsigned shift = ((~data) & 1U) << 4;
    port->BSHR = pin << shift;
    __asm__ volatile(".rept %0\n nop\n .endr" :: "i"(low_pad) : "memory");
    GPIOB->BSHR = GPIO_Pin_3;
    captured |= ((GPIOB->INDR >> 4) & 1U) << bit;
    data >>= 1;
    __asm__ volatile(".rept %0\n nop\n .endr" :: "i"(high_pad) : "memory");
    GPIOB->BCR = GPIO_Pin_3;
  }
  return captured;
}

// At nominal 96 MHz the 1, 2 and 4 MHz clocks take 96, 48 and 24 cycles.
// The pads account for GPIO access, TDO sampling and the loop branch.
// Keep the loop in fast flash so these measured timings hold.
DAP_CONFIG_PERFORMANCE_ATTR __attribute__((noinline, noclone))
static uint8_t shift_fast_byte(uint8_t data, uint8_t bits, GPIO_TypeDef *port,
                               uint32_t pin) {
  if (clock_hz >= 4000000) {
    return shift_fast<0, 1>(data, bits, port, pin);
  }
  if (clock_hz >= 2000000) {
    return shift_fast<13, 14>(data, bits, port, pin);
  }
  return shift_fast<37, 38>(data, bits, port, pin);
}
#endif

static uint8_t shift_bits(uint8_t data, uint8_t bits, bool tms) {
#ifdef JAYWALK_FAST_JTAG
  if (clock_hz >= 1000000) {
    return shift_fast_byte(data, bits, tms ? GPIOA : GPIOB,
                           tms ? GPIO_Pin_15 : GPIO_Pin_5);
  }
#endif
  uint8_t captured = 0;
  for (uint8_t bit = 0; bit < bits; bit++) {
    if (tms) {
      DAP_CONFIG_SWDIO_TMS_write((data >> bit) & 1);
    } else {
      digitalWrite(PIN_DAP_TDI, (data >> bit) & 1);
    }
    if (clock_bit()) {
      captured |= 1U << bit;
    }
  }
  return captured;
}

static uint8_t sequence_bits(uint8_t info) {
  uint8_t bits = info & 0x3f;
  return bits ? bits : 64;
}

static uint16_t jtag_sequence(const uint8_t *req, uint16_t len, uint8_t *resp) {
  if (!active || len < 2 || !req[1] || len > DAP_CONFIG_PACKET_SIZE) {
    return 2;
  }
  // Validate the whole packet before changing the TAP state. Each captured
  // byte has a corresponding TDI byte in the request, so the reply also fits.
  uint16_t offset = 2;
  for (unsigned seq = 0; seq < req[1]; seq++) {
    if (offset >= len) {
      return 2;
    }
    uint8_t bits = sequence_bits(req[offset++]);
    offset += (bits + 7) / 8;
  }
  if (offset > len) {
    return 2;
  }

  offset = 2;
  uint16_t out = 2;
  DAP_CONFIG_SWCLK_TCK_clr();
  for (unsigned seq = 0; seq < req[1]; seq++) {
    uint8_t info = req[offset++];
    DAP_CONFIG_SWDIO_TMS_write(info & 0x40);
    uint8_t bits = sequence_bits(info);
    while (bits) {
      uint8_t tdi = req[offset++];
      uint8_t n = bits < 8 ? bits : 8;
      uint8_t tdo = shift_bits(tdi, n, false);
      if (info & 0x80) {
        resp[out++] = tdo;
      }
      bits -= n;
    }
  }
  resp[1] = DAP_OK;
  return out;
}

// Return zero to pass a command on to the existing SWD engine.
uint16_t dap_host_jtag_request(uint8_t *req, uint16_t len, uint8_t *resp) {
  resp[0] = req[0];
  resp[1] = DAP_ERROR;
  if (req[0] == ID_DAP_CONNECT) {
    dap_host_jtag_disconnect();
    if (len < 2) {
      resp[1] = 0;
      return 2;
    }
    if (req[1] != DAP_PORT_JTAG) {
      return 0;
    }
    // Release any previous SWD session before taking over the shared signals.
    uint8_t disconnect[] = {ID_DAP_DISCONNECT};
    dap_process_request(disconnect, resp);
    // Set the idle levels before driving the lines to avoid an extra TCK edge.
    DAP_CONFIG_SWCLK_TCK_clr();
    DAP_CONFIG_SWDIO_TMS_set();
    DAP_CONFIG_nRESET_write(1);
    DAP_CONFIG_CH32_mode(SWCLK_PORT, SWCLK_PINMASK, DAP_CH32_CFG_OUT_PP_2MHZ);
    DAP_CONFIG_SWDIO_TMS_out();
    digitalWrite(PIN_DAP_TDI, LOW);
    pinMode(PIN_DAP_TDI, OUTPUT);
    pinMode(PIN_DAP_TDO, INPUT);
    active = true;
    resp[0] = ID_DAP_CONNECT;
    resp[1] = DAP_PORT_JTAG;
    return 2;
  }
  if (req[0] == ID_DAP_JTAG_SEQUENCE) {
    return jtag_sequence(req, len, resp);
  }
  // OpenOCD performs its own chain configuration and IDCODE scans with
  // JTAG_Sequence. These separate Arm JTAG-DP commands are unsupported.
  if (req[0] == ID_DAP_JTAG_CONFIGURE || req[0] == ID_DAP_JTAG_IDCODE) {
    return 2;
  }
  if (req[0] == ID_DAP_SWJ_CLOCK && len >= 5) {
    uint32_t hz = req[1] | (uint32_t(req[2]) << 8) |
                  (uint32_t(req[3]) << 16) | (uint32_t(req[4]) << 24);
    if (hz) {
      half_period_us = 1 + (500000U - 1) / hz;
#ifdef JAYWALK_FAST_JTAG
      clock_hz = hz;
#endif
      // Let the host clock handler configure SWD too. A port change can
      // follow without another SWJ_Clock request.
      return 0;
    }
    if (active) {
      return 2;
    }
  }
  if (!active) {
    return 0;
  }
  switch (req[0]) {
  case ID_DAP_SWJ_PINS:
    if (len < 7) {
      return 2;
    }
    if (req[2] & DAP_SWJ_TDI) {
      digitalWrite(PIN_DAP_TDI, (req[1] & DAP_SWJ_TDI) != 0);
    }
    dap_process_request(req, resp); // Shared clock, mode select and reset.
    if (digitalRead(PIN_DAP_TDI)) {
      resp[1] |= DAP_SWJ_TDI;
    }
    if (digitalRead(PIN_DAP_TDO)) {
      resp[1] |= DAP_SWJ_TDO;
    }
    return 2;
  case ID_DAP_SWJ_SEQUENCE: {
    if (len < 2) {
      return 2;
    }
    unsigned bits = req[1] ? req[1] : 256;
    if (2 + (bits + 7) / 8 > len) {
      return 2;
    }
    DAP_CONFIG_SWCLK_TCK_clr();
    for (unsigned i = 0; i < bits; i += 8) {
      unsigned remaining = bits - i;
      shift_bits(req[2 + i / 8], remaining < 8 ? remaining : 8, true);
    }
    resp[1] = DAP_OK;
    return 2;
  }
  case ID_DAP_WRITE_ABORT:
  case ID_DAP_SWD_CONFIGURE:
    return 2;
  default:
    return 0;
  }
}
#endif

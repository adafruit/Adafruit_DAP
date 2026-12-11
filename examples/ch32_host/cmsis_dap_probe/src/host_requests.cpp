/*!
 * @file host_requests.cpp
 *
 * Runs CMSIS-DAP commands from a PC host on Adafruit_DAP's engine. Three
 * adjustments are made before a command reaches the engine:
 *
 * - DAP_TransferConfigure: idle cycles raised to DAP_HOST_MIN_IDLE_CYCLES
 * - DAP_SWJ_Clock: use the 1, 2 and 4 MHz clocks on the 96 MHz Adafruit Jaywalk
 *   for requests of at least 1 MHz; otherwise cap the delay-based clock
 *   at DAP_HOST_MAX_CLOCK and convert Hz to the engine's delay count
 * - DAP_Info protocol version: reported as "1.10", the CMSIS-DAP version
 *   whose commands the engine implements
 *
 */

#include "host_requests.h"
#include "dap_jtag_ch32.h"
#include "dap_swo_ch32.h"
#include <Arduino.h>
#include <Adafruit_DAP.h>
#include <dap.h>
#include <dap_config.h>

// CH32V203 SWD timing, measured: per half SWCLK period, about 56 CPU cycles
// plus 5.06 per delay unit. Rounded so SWCLK stays at or below the request.
static const uint32_t HALF_PERIOD_OVERHEAD = 52;
static const uint32_t DELAY_LOOP_CYCLES = 5;

static uint32_t get32(const uint8_t *p) {
  return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put32(uint8_t *p, uint32_t v) {
  p[0] = v;
  p[1] = v >> 8;
  p[2] = v >> 16;
  p[3] = v >> 24;
}

#ifdef DAP_HOST_HAS_SWO
// Trace uses the existing command endpoint.
static uint8_t swo_transport;
static uint8_t swo_mode;

/*! @brief Handle a SWO request, or return zero for another command.
 * @param req Request packet.
 * @param len Received length in bytes.
 * @param resp Response packet.
 * @return Response length, or zero if not a SWO command.
 */
static uint32_t swo_request(const uint8_t *req, uint16_t len, uint8_t *resp) {
  resp[0] = req[0];
  switch (req[0]) {
  case SWO_TRANSPORT:
  case SWO_MODE:
    // Transport: 0 = none, 1 = DAP_SWO_Data. Mode: 0 = off, 1 = UART.
    resp[1] = DAP_ERROR;
    if (len >= 2 && req[1] <= 1) {
      dap_swo_stop();
      if (req[0] == SWO_TRANSPORT) {
        swo_transport = req[1];
      } else {
        swo_mode = req[1];
      }
      resp[1] = DAP_OK;
    }
    return 2;
  case SWO_BAUDRATE:
    put32(&resp[1], len >= 5 ? dap_swo_baudrate(get32(&req[1])) : 0);
    return 5;
  case SWO_CONTROL:
    resp[1] = DAP_ERROR;
    if (len >= 2 && req[1] == 0) {
      dap_swo_stop();
      resp[1] = DAP_OK;
    } else if (len >= 2 && req[1] == 1 && swo_transport == 1 &&
               swo_mode == 1 && dap_swo_start()) {
      resp[1] = DAP_OK;
    }
    return 2;
  case SWO_STATUS:
    put32(&resp[2], dap_swo_available());
    resp[1] = dap_swo_status(); // The count snapshot can latch an overrun.
    return 6;
  case SWO_DATA: {
    uint16_t count = len >= 3 ? req[1] | (req[2] << 8) : 0;
    if (count > DAP_CONFIG_PACKET_SIZE - 4) {
      count = DAP_CONFIG_PACKET_SIZE - 4;
    }
    count = dap_swo_read(&resp[4], count);
    resp[1] = dap_swo_status();
    resp[2] = count;
    resp[3] = count >> 8;
    return 4 + count;
  }
  default:
    return 0;
  }
}
#endif

/*! @brief Release trace capture when USB or the debug session disconnects. */
void dap_host_disconnect(void) {
#ifdef DAP_HOST_HAS_JTAG
  dap_host_jtag_disconnect();
#endif
#ifdef DAP_HOST_HAS_SWO
  dap_swo_stop();
  swo_transport = 0;
  swo_mode = 0;
#endif
}

// SWCLK in Hz -> engine delay count
static uint32_t clock_delay(uint32_t hz) {
  if (hz == 0) {
    hz = 1;
  }
  uint32_t half = SystemCoreClock / 2U / hz;
  if (half <= HALF_PERIOD_OVERHEAD) {
    return 0;
  }
  return (half - HALF_PERIOD_OVERHEAD + DELAY_LOOP_CYCLES - 1U) /
         DELAY_LOOP_CYCLES;
}

// Response to an unknown command (CMSIS-DAP)
static const uint8_t ID_DAP_INVALID = 0xFF;

// CMSIS-DAP request bits (DAP_Transfer / DAP_TransferBlock)
static const uint8_t TRANSFER_RnW = 1 << 1;
static const uint8_t TRANSFER_MATCH_VALUE = 1 << 4;

// Exact length of the engine's response to a request
static uint32_t response_length(const uint8_t *req, uint16_t len,
                                const uint8_t *resp) {
  if (resp[0] == ID_DAP_INVALID) {
    return 1; // unknown command
  }
  switch (req[0]) {
  case ID_DAP_TRANSFER_ABORT:
    return 0; // no response
  case ID_DAP_INFO:
    return 2 + resp[1];
  case ID_DAP_TRANSFER: {
    // [cmd, count, ack, data of each completed read]
    uint32_t words = 0;
    uint16_t i = 3; // first transfer request: [cmd, index, count, ...]
    for (uint8_t n = 0; n < resp[1] && i < len; n++) {
      uint8_t request = req[i++];
      if (!(request & TRANSFER_RnW)) {
        i += 4; // write data
      } else if (request & TRANSFER_MATCH_VALUE) {
        i += 4; // match value, no data returned
      } else {
        words++;
      }
    }
    return 3 + 4 * words;
  }
  case ID_DAP_TRANSFER_BLOCK: {
    // [cmd, count (2), ack, data if reading]; request [cmd, index, count
    // (2), request]
    uint32_t count = resp[1] | (resp[2] << 8);
    return 4 + ((len > 4 && (req[4] & TRANSFER_RnW)) ? 4 * count : 0);
  }
  case ID_DAP_RESET_TARGET:
    return 3;
  case ID_DAP_JTAG_IDCODE:
    return 6;
  default:
    return 2; // command + status
  }
}

/*!
 * @brief Run one command from the host.
 * @param request Command packet (modified in place by the adjustments).
 * @param len Command length.
 * @param response Receives the response packet (DAP_CONFIG_PACKET_SIZE).
 * @return Response length (0: send no response).
 */
uint32_t dap_host_request(uint8_t *request, uint16_t len, uint8_t *response) {
  if (!len) {
    return 0;
  }
#ifdef DAP_JAYWALK
  // LED_BUILTIN is the active-high TX activity LED. Acknowledge host
  // connection status without letting it latch that LED on after disconnect.
  if (request[0] == ID_DAP_LED) {
    response[0] = ID_DAP_LED;
    response[1] = len >= 3 ? DAP_OK : DAP_ERROR;
    return 2;
  }
#endif
  if (request[0] == ID_DAP_DISCONNECT) {
    dap_host_disconnect();
  }
#ifdef DAP_HOST_HAS_JTAG
  if (len >= 2 && request[0] == ID_DAP_CONNECT && request[1] == DAP_PORT_JTAG) {
    dap_host_disconnect(); // SWO and TDO share a header pin.
  }
  uint16_t jtag_length = dap_host_jtag_request(request, len, response);
  if (jtag_length) {
    return jtag_length;
  }
#endif
#ifdef DAP_HOST_HAS_SWO
  uint32_t swo_length = swo_request(request, len, response);
  if (swo_length) {
    return swo_length;
  }
  if (len >= 2 && request[0] == ID_DAP_INFO &&
      request[1] == SWO_INFO_BUFFER_SIZE) {
    response[0] = ID_DAP_INFO;
    response[1] = 4;
    put32(&response[2], DAP_SWO_BUFFER_SIZE);
    return 6;
  }
#endif
  if (len >= 2 && request[0] == ID_DAP_TRANSFER_CONFIGURE &&
      request[1] < DAP_HOST_MIN_IDLE_CYCLES) {
    request[1] = DAP_HOST_MIN_IDLE_CYCLES;
  }
  if (len >= 5 && request[0] == ID_DAP_SWJ_CLOCK) {
    uint32_t hz = get32(&request[1]);
#ifdef DAP_JAYWALK_UF2
    if (dap_adapter_select_swd_clock(hz)) {
      response[0] = ID_DAP_SWJ_CLOCK;
      response[1] = DAP_OK;
      return 2;
    }
#endif
    if (hz > DAP_HOST_MAX_CLOCK) {
      hz = DAP_HOST_MAX_CLOCK;
    }
    put32(&request[1], clock_delay(hz));
  }
  dap_process_request(request, response);

  if (len >= 2 && request[0] == ID_DAP_INFO) {
    uint8_t id = request[1];
#ifdef DAP_HOST_HAS_JTAG
    if (id == DAP_INFO_CAPABILITIES) {
      response[2] |= DAP_PORT_JTAG;
    }
#endif
#ifdef DAP_HOST_HAS_SWO
    if (id == DAP_INFO_CAPABILITIES) {
      response[2] |= 1 << 2; // UART SWO; no Manchester or dedicated endpoint.
    }
#endif
    if (id == 0x04) {
      static const char version[] = "1.10"; // CMSIS-DAP protocol version
      response[1] = sizeof(version);        // length, including the NUL
      memcpy(&response[2], version, sizeof(version));
    } else if (!((id >= 0x01 && id <= 0x06) || id == 0xF0 || id == 0xFE ||
                 id == 0xFF)) {
      response[1] = 0; // not provided by the engine
    }
  }
  return response_length(request, len, response);
}

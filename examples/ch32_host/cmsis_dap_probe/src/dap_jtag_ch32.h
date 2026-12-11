#pragma once

#include <Arduino.h>

#if defined(CH32V20x) && defined(PIN_DAP_TDI) && defined(PIN_DAP_TDO)
#define DAP_HOST_HAS_JTAG

void dap_host_jtag_disconnect(void);
uint16_t dap_host_jtag_request(uint8_t *req, uint16_t len, uint8_t *resp);
#endif

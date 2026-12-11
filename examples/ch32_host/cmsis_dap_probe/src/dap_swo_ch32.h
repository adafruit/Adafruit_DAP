/*!
 * @file dap_swo_ch32.h
 * UART SWO capture for the CH32V203 DAP UART adapter (PA3 / USART2 RX).
 */
#ifndef DAP_SWO_CH32_H
#define DAP_SWO_CH32_H

#include <Arduino.h>

#if defined(CH32V20x) && defined(PIN_DAP_SWO)
#define DAP_HOST_HAS_SWO //!< This board reserves USART2 for SWO reception.
#define DAP_SWO_BUFFER_SIZE 2048U //!< Circular DMA trace buffer, in bytes.
#define DAP_SWO_MAX_BAUD 2000000UL //!< Maximum accepted UART SWO baud rate.
#define DAP_SWO_ACTIVE 0x01U //!< CMSIS-DAP trace capture is active.
#define DAP_SWO_ERROR 0x40U //!< CMSIS-DAP trace stream error.
#define DAP_SWO_OVERRUN 0x80U //!< CMSIS-DAP trace buffer overrun.

/*! @brief CMSIS-DAP SWO command and information identifiers. */
enum {
  SWO_TRANSPORT = 0x17, //!< Select command-channel trace transport.
  SWO_MODE = 0x18, //!< Select UART trace mode.
  SWO_BAUDRATE = 0x19, //!< Configure trace baud rate.
  SWO_CONTROL = 0x1A, //!< Start or stop capture.
  SWO_STATUS = 0x1B, //!< Read capture status and available byte count.
  SWO_DATA = 0x1C, //!< Read captured trace bytes.
  SWO_INFO_BUFFER_SIZE = 0xFD, //!< DAP_Info trace buffer size selector.
};

void dap_swo_stop(void);
uint32_t dap_swo_baudrate(uint32_t baud);
bool dap_swo_start(void);
uint32_t dap_swo_available(void);
uint8_t dap_swo_status(void);
uint16_t dap_swo_read(uint8_t *data, uint16_t count);
#endif
#endif

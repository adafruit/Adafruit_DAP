/*!
 * @file dap_swo_ch32.cpp
 * Receive-only USART2 and circular DMA. PA2 (VTREF) is never configured as TX.
 */
#include "dap_swo_ch32.h"

#ifdef DAP_HOST_HAS_SWO
#include "ch32v20x.h"
#include <string.h>

static_assert(PIN_DAP_SWO == PA3, "SWO capture requires PA3 / USART2 RX");
static volatile uint8_t trace_buffer[DAP_SWO_BUFFER_SIZE]
    __attribute__((aligned(4)));
static volatile uint32_t dma_wraps;
static volatile bool dma_error;
static uint8_t trace_errors;
static uint32_t trace_tail;
static uint32_t stopped_head;
static uint32_t trace_baud;
static bool capturing;

extern "C" void DMA1_Channel6_IRQHandler(void)
    __attribute__((interrupt("WCH-Interrupt-fast")));

/*! @brief Count DMA wraps even while a long SWD command occupies the main loop. */
extern "C" void DMA1_Channel6_IRQHandler(void) {
  if (DMA_GetITStatus(DMA1_IT_TC6)) {
    DMA_ClearITPendingBit(DMA1_IT_TC6);
    dma_wraps++;
  }
  if (DMA_GetITStatus(DMA1_IT_TE6)) {
    DMA_ClearITPendingBit(DMA1_IT_TE6);
    dma_error = true;
  }
}

/*! @brief Snapshot the DMA producer position without racing the wrap IRQ. */
static uint32_t trace_head(void) {
  if (!capturing) {
    return stopped_head;
  }
  // Only this IRQ updates dma_wraps. Leave USB and the system tick running;
  // WCH's global interrupt control uses a separate CSR from mstatus.
  NVIC_DisableIRQ(DMA1_Channel6_IRQn);
  uint32_t remaining;
  // DMA continues while IRQs are masked. Retry if it wraps during the snapshot
  // or the counter is momentarily zero before the circular reload completes.
  do {
    if (DMA_GetFlagStatus(DMA1_FLAG_TC6)) {
      DMA_ClearFlag(DMA1_FLAG_TC6);
      dma_wraps++;
    }
    remaining = DMA1_Channel6->CNTR;
  } while (DMA_GetFlagStatus(DMA1_FLAG_TC6) || remaining == 0);
  uint32_t head = dma_wraps * DAP_SWO_BUFFER_SIZE +
                  DAP_SWO_BUFFER_SIZE - remaining;
  NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  return head;
}

/*! @brief Stop receiving, preserving unread trace bytes. */
void dap_swo_stop(void) {
  if (!capturing) {
    return;
  }
  dap_swo_status(); // Preserve UART errors before disabling the receiver.
  USART_Cmd(USART2, DISABLE);
  stopped_head = trace_head();
  DMA_ITConfig(DMA1_Channel6, DMA_IT_TC | DMA_IT_TE, DISABLE);
  NVIC_DisableIRQ(DMA1_Channel6_IRQn);
  DMA_Cmd(DMA1_Channel6, DISABLE);
  USART_DMACmd(USART2, USART_DMAReq_Rx, DISABLE);
  // Preserve any error that arrived between the first sample and shutdown.
  dap_swo_status();
  capturing = false;
}

/*! @brief Configure UART SWO baud rate, stopping capture first.
 * @param baud Requested rate in bits per second.
 * @return Actual baud rate, or zero if the request cannot be configured.
 */
uint32_t dap_swo_baudrate(uint32_t baud) {
  dap_swo_stop();
  trace_baud = 0;
  if (baud == 0 || baud > DAP_SWO_MAX_BAUD) {
    return 0;
  }
  RCC_ClocksTypeDef clocks;
  RCC_GetClocksFreq(&clocks);
  uint32_t divisor = (clocks.PCLK1_Frequency + baud / 2) / baud;
  // USART2 uses 16x oversampling and a 16-bit baud divider.
  if (divisor < 16 || divisor > 65535) {
    return 0;
  }
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
  USART_InitTypeDef uart = {};
  uart.USART_BaudRate = baud;
  uart.USART_WordLength = USART_WordLength_8b;
  uart.USART_StopBits = USART_StopBits_1;
  uart.USART_Parity = USART_Parity_No;
  uart.USART_Mode = USART_Mode_Rx;
  uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
  USART_Init(USART2, &uart);
  USART2->BRR = divisor;
  trace_baud = clocks.PCLK1_Frequency / divisor;
  return trace_baud;
}

/*! @brief Start capture, discarding old data and clearing error flags.
 * @return True if a baud rate has been configured and capture started.
 */
bool dap_swo_start(void) {
  dap_swo_stop();
  if (!trace_baud) {
    return false;
  }
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
  GPIO_InitTypeDef gpio = {};
  gpio.GPIO_Pin = GPIO_Pin_3;
  gpio.GPIO_Mode = GPIO_Mode_IPU;
  GPIO_Init(GPIOA, &gpio);

  DMA_DeInit(DMA1_Channel6);
  DMA_InitTypeDef dma = {};
  dma.DMA_PeripheralBaseAddr = (uint32_t)&USART2->DATAR;
  dma.DMA_MemoryBaseAddr = (uint32_t)trace_buffer;
  dma.DMA_DIR = DMA_DIR_PeripheralSRC;
  dma.DMA_BufferSize = DAP_SWO_BUFFER_SIZE;
  dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
  dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
  dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
  dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
  dma.DMA_Mode = DMA_Mode_Circular;
  dma.DMA_Priority = DMA_Priority_High;
  dma.DMA_M2M = DMA_M2M_Disable;
  DMA_Init(DMA1_Channel6, &dma);

  // Reading status then data clears stale UART errors before the new capture.
  (void)USART2->STATR;
  (void)USART2->DATAR;
  dma_wraps = 0;
  trace_tail = 0;
  stopped_head = 0;
  trace_errors = 0;
  dma_error = false;
  DMA_ClearFlag(DMA1_FLAG_GL6);
  NVIC_ClearPendingIRQ(DMA1_Channel6_IRQn);
  DMA_ITConfig(DMA1_Channel6, DMA_IT_TC | DMA_IT_TE, ENABLE);
  NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  capturing = true;
  USART_DMACmd(USART2, USART_DMAReq_Rx, ENABLE);
  DMA_Cmd(DMA1_Channel6, ENABLE);
  USART_Cmd(USART2, ENABLE);
  return true;
}

/*! @return Unread bytes; an overrun discards overwritten bytes and latches error. */
uint32_t dap_swo_available(void) {
  uint32_t head = trace_head();
  if (head - trace_tail > DAP_SWO_BUFFER_SIZE) {
    trace_errors |= DAP_SWO_OVERRUN;
    trace_tail = head - DAP_SWO_BUFFER_SIZE;
  }
  return head - trace_tail;
}

/*! @return CMSIS-DAP active/error/overrun bits; errors persist until next start. */
uint8_t dap_swo_status(void) {
  if (dma_error || (capturing && DMA_GetFlagStatus(DMA1_FLAG_TE6))) {
    trace_errors |= DAP_SWO_ERROR;
  }
  if (capturing &&
      (USART2->STATR & (USART_FLAG_ORE | USART_FLAG_NE | USART_FLAG_FE))) {
    trace_errors |= DAP_SWO_ERROR;
  }
  return trace_errors | (capturing ? DAP_SWO_ACTIVE : 0);
}

/*! @brief Drain captured trace bytes.
 * @param data Destination buffer.
 * @param count Maximum bytes to copy.
 * @return Number of intact bytes copied.
 */
uint16_t dap_swo_read(uint8_t *data, uint16_t count) {
  for (unsigned attempt = 0; attempt < 2; attempt++) {
    uint32_t available = dap_swo_available();
    uint16_t length = count;
    if (length > available) {
      length = available;
    }
    if (!length) {
      return 0;
    }
    for (uint16_t i = 0; i < length; i++) {
      data[i] = trace_buffer[(trace_tail + i) % DAP_SWO_BUFFER_SIZE];
    }

    uint32_t pending = trace_head() - trace_tail;
    if (pending <= DAP_SWO_BUFFER_SIZE) {
      trace_tail += length;
      return length;
    }
    trace_errors |= DAP_SWO_OVERRUN;
    uint32_t overwritten = pending - DAP_SWO_BUFFER_SIZE;
    if (overwritten < length) {
      // The suffix was still in the ring when the copy finished.
      trace_tail += length;
      memmove(data, data + overwritten, length - overwritten);
      return length - overwritten;
    }

    // DMA replaced the whole copy. Allow 32 bytes (160 us at 2 Mbaud)
    // before the writer catches the reader again, and retry once.
    trace_tail += overwritten + 32;
  }
  return 0;
}
#endif

/*!
 * @file host_requests.h
 *
 * Runs CMSIS-DAP commands from a PC host with the adjustments
 * a CH32V203 host needs.
 *
 */

#ifndef HOST_REQUESTS_H
#define HOST_REQUESTS_H

#include <stdint.h>

/*! Limit in Hz for the delay-based SWD clock used with jumper wires.
 *  The 96 MHz Adafruit Jaywalk also supports timed 1, 2 and 4 MHz transfers. */
#define DAP_HOST_MAX_CLOCK 1000000UL

/*! Minimum idle cycles after each transfer: an STM32F405 needs 2 with the
 *  CH32V203's SWD timing. */
#define DAP_HOST_MIN_IDLE_CYCLES 2

uint32_t dap_host_request(uint8_t *request, uint16_t len, uint8_t *response);
void dap_host_disconnect(void);

#endif

/*
 * Copyright (c) 2013-2017, Alex Taradov <alex@taradov.com>, Adafruit
 * <info@adafruit.com>
 * All rights reserved.
 *
 * This is mostly a re-mix of Alex Taradovs excellent Free-DAP code - we just
 * put both halves into one library and wrapped it up in Arduino compatibility
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. The name of the author may not be used to endorse or promote products
 *    derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef _DAP_H_
#define _DAP_H_

/*- Includes ----------------------------------------------------------------*/
#include <stdint.h>

/*! CMSIS-DAP opcode for a sequence of SWDIO input and output operations. */
#define ID_DAP_SWD_SEQUENCE 0x1d

/*- Prototypes --------------------------------------------------------------*/
bool dap_init(int swclk, int swdio, int nreset);
void dap_filter_request(uint8_t *req);
void dap_process_request(uint8_t *req, uint8_t *resp);
/*! @brief Shift one CMSIS-DAP sequence using the current SWD clock.
 * @param info Sequence descriptor (bit 7 captures, bits 0-5 give the clock
 * count, with zero encoding 64).
 * @param data Output bytes to send, or storage for captured bytes, LSB first.
 * @param last True for the final sequence in a command.
 * @return True on success, false if SWD is disconnected or info is invalid.
 */
bool dap_swd_sequence(uint8_t info, uint8_t *data, bool last);
void dap_clock_test(int delay);
void dap_setup_clock(int cycles);
#if defined(ARDUINO_CH32V203G6_ADAFRUIT_JAYWALK_UF2) ||                        \
    defined(ARDUINO_CH32V203G6_ADAFRUIT_DAP_UF2)
#define DAP_JAYWALK_UF2
void dap_adapter_select_fast_clock(void);
#endif
// Select the fastest calibrated Jaywalk SWD clock at or below hz (1/2/4 MHz).
// Returns false without changing the clock when the board, pins or rate differ.
bool dap_adapter_select_swd_clock(uint32_t hz);
void dap_setup_min_clock_delay(int cycles);

#endif // _DAP_H_

# Adafruit_DAP
Port of Free-DAP + edbg CMSIS-DAP controller software to Arduino

This is a library that allows you to program various Cortex M chips that support programming via DAP from an arduino-compatible board. Tested with a Metro M0 / Arduino Zero as the 'host' and with ATSAMDxx M0 (SAMD21, SAMD09, SAMD10 etc), M4 ATSAMD51, nRF51, nRF52840, STM32F405 as the client but in theory any 3.3V Arduino board will work as host (just slower)

Works completely stand-alone, firmware is read from an SD card and uploaded directly from chip-to-chip. There are no computers required!

This is mostly a re-mix of Alex Taradovs excellent Free-DAP code @ https://github.com/ataradov/free-dap - we just put both halves into one library and wrapped it up in Arduino compatibility

The WCH CH32V203 also works as host, with the WCH Arduino core: SWD on A3 (SWDIO) / A2 (SWCLK), nRESET on A0, see `examples/stm32/stm32f4_test`. It uses register-level pin access with slow (2 MHz) output edges and 2 idle cycles per SWD transfer.

Target drivers support the ATSAMD, nRF, STM and CH32V407/CH32V467 series. Contributions for other targets are welcome.

Other ARM chips should be (easily?) supportable. Copy Adafruit_DAP_SAM to a new file and make changes to support your favorite SWD-programmable chip.

Matching guide with some more information here https://learn.adafruit.com/programming-an-m0-using-an-arduino

For USB probe firmware, see the [Adafruit Jaywalk examples](https://github.com/adafruit/Adafruit_Jaywalk/tree/e9d1ab578d6ae0ab14e6a018beaebbf7439431ab/examples).

## CH32V407/CH32V467 over single-wire debug

`Adafruit_DAP_CH32` programs the 992 KiB CH32V407RET and CH32V467RET from an
RP2040 running Arduino-Pico. It uses WCH SWIO, which is different from ARM SWD;
SWCLK is unused. The transport runs from RAM and requires Arduino-Pico's normal
CPU-clock SysTick timer (profiling/FreeRTOS timer configurations are rejected).

A CH32V20x on the WCH Arduino core (e.g. QT Py CH32V203, with **Adafruit
TinyUSB with USBD**) can also be the host. It reserves TIM4 for SWIO timing and
needs no external pull-up: each bit is read from how long the released line
takes to rise through the internal pull-up. `setRiseThreshold(ns)` sets the
cutoff (default 1140 ns). Tested on a QT Py CH32V203 with SWIO on A3 and RESET
on A0, programming a Metro CH32V407 over a 15 cm ribbon.

See the [Pico programming examples](examples/ch32) and the [bundled firmware notice](examples/ch32/flash_from_header/tinyuf2_metro407.LICENSE.txt). The SWIO transport is derived from [Open Embedded Probe v0.0.58](license-oep.txt).

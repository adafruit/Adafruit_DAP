# WCH-Link compatible CH32V203 probe

This example supports the QT Py CH32V203 and CH32V203 DAP UART board. It uses
single-wire SWIO to program CH32V407/CH32V467 targets through a WCH-Link-compatible
USB interface. The DAP UART variant selects PA15/SWIO, PA9/reset and PB1/NeoPixel;
the QT Py wiring is listed at the top of the sketch.

Select **Adafruit TinyUSB with USBD** in the board's USB support menu. USB CDC is
disabled because the peripheral cannot accommodate both CDC and the four probe
endpoints. With TinyUF2, double-click RESET to update; 1200-baud touch is not
available in this mode.

## Required TinyUSB version

Install Adafruit TinyUSB Library 3.8.1 or later through Arduino Library
Manager. Its CH32 control-endpoint fixes are already included; no local driver
patch is needed. Older versions, including 3.7.7 and the 3.3.0 copy bundled
with the WCH core, can fail during USB address assignment. Use a clean build
after updating the library. Tested with 3.8.1 and
[3.8.2](https://github.com/adafruit/Adafruit_TinyUSB_Arduino/releases/tag/3.8.2).

Windows 8.1 and later can select the built-in WinUSB driver from the probe's
Microsoft OS 2.0 descriptors, without Zadig or a custom INF. Use a WinUSB-capable
host tool, such as the Windows x64 build of `wlink`. The USB ID remains
`1A86:8010` for host-tool compatibility.

## Hardware check

Power the target separately, connect ground, SWIO and reset, and leave the
probe's power output disconnected. On the DAP UART board, use its straight-through
10-pin ribbon with pin 1 matched at both ends.

The tested setup is a DAP UART rev A at 96 MHz with TinyUF2, a Metro CH32V467
rev A, and Windows x64 `wlink` v0.1.3. The check reads chip ID `0x46750012`,
programs a disposable 4 KB pattern at `0x0807F000`, reads every byte back for
comparison, and resets the target. This overwrites that flash sector; use a
target whose firmware may be erased. A pattern test does not verify a runnable
application, ARM SWD, JTAG or SWO.

The December 10, 2026 retest used unmodified TinyUSB 3.8.2 and NeoPixel 1.15.6
with the probe changes in PR #63 commit `cf4bd2d`. Automatic WinUSB binding, a
newly changed 4 KB pattern with exact readback, and target reset passed. A cold
USB reconnect returned to green, followed by another exact 4 KB readback and
target reset. The DAP build used 41,684 bytes flash and 4,844 bytes static RAM.
The QT Py 144 MHz build
also compiled (41,772 bytes flash, 4,844 bytes static RAM); it was not tested on
QT Py hardware.

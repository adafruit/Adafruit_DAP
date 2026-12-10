// WCH-Link compatible probe on a CH32V203 host
//
// Turns the board into a WCH-LinkE style RISC-V probe for a CH32V407 or
// CH32V467 over single-wire SWIO. wlink and minichlink use it as they would a
// WCH-LinkE in RV mode: attach, chip info, debug registers, reset and fast
// flash programming.
//
// Wiring (QT Py CH32V203 -> target), the same three signals a WCH-LinkE uses:
//   A3 -> SWIO (Metro JDEBUG pin 2), A0 -> nRESET (pin 10), GND -> GND (pin 3)
// DAP UART rev A uses PA15/SWIO and PA9/nRESET through its 10-pin header.
//
// Tools > USB support: "Adafruit TinyUSB with USBD".
// The USB serial port is turned off: the USBD peripheral does not have packet
// memory for both it and the four WCH-Link endpoints.
// Windows 8.1+ loads WinUSB automatically from the Microsoft OS descriptors;
// no Zadig or WCH driver installation is needed for this single-interface probe.
// Use a WinUSB-capable host tool, such as the 64-bit Windows build of wlink.
// With TinyUF2, double-click RESET to update; 1200-baud touch needs USB serial.
// See README.md for the required CH32 USB driver update and tested setup.
// NeoPixel: blue = waiting for the PC, green = ready, white flicker =
// commands, red = the last attach or flash write failed.
//
// Memory reads run at about 4 KiB/s. A CH32V467 running CircuitPython drops
// its debug connection after about 35 s halted, so a dump larger than about
// 120 KB stops partway. Reset the target first (wlink reset), then dump.

// Include NeoPixel first: its timing-critical code must stay in the
// CH32V203's fast flash (the first 32 KB).
#include <Adafruit_NeoPixel.h>

#include <Adafruit_DAP.h>
#include <Adafruit_TinyUSB.h>

#include "src/Adafruit_USBD_WCHLink.h"

#if !defined(ARDUINO_ARCH_CH32)
#error "This example runs on a CH32V203 host board (e.g. QT Py CH32V203)"
#endif
#if !defined(USE_TINYUSB)
#error "Select Tools > USB support > 'Adafruit TinyUSB with USBD'"
#endif

#if defined(PIN_DAP_SWDIO)
#define SWIO_PIN PIN_DAP_SWDIO
#define NRST_PIN PIN_DAP_RESET
#define PROBE_NEOPIXEL_PIN PIN_NEOPIXEL
#else
#define SWIO_PIN A3
#define NRST_PIN A0
#define PROBE_NEOPIXEL_PIN PA4
#endif

// Host tools find a WCH-Link by this USB vendor and product ID (RV mode).
#define WCH_LINK_VID 0x1a86
#define WCH_LINK_PID 0x8010

Adafruit_DAP_CH32 programmer;
Adafruit_USBD_WCHLink wchLink;
Adafruit_NeoPixel pixel(1, PROBE_NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

void setup() {
  // The core starts USB before setup(). Disconnect while replacing its CDC
  // configuration so the host cannot read partially updated descriptors.
  TinyUSBDevice.detach();
#if defined(PIN_DAP_SWDIO)
  // DAP UART rev A: PA13/PA14 are LEDs; PA3/PB4 share the SWO/TDO net.
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
  GPIO_PinRemapConfig(GPIO_Remap_SWJ_Disable, ENABLE);
  pinMode(LED_RX, OUTPUT);
  pinMode(LED_TX, OUTPUT);
  digitalWrite(LED_RX, LOW);
  digitalWrite(LED_TX, LOW);
  pinMode(PIN_DAP_SWO, INPUT);
  pinMode(PIN_DAP_TDO, INPUT);
  pinMode(PIN_DAP_TDI, INPUT);
  pinMode(PIN_DAP_SWCLK, INPUT);
#endif
  pixel.begin();
  setPixel(0, 0, 20);

  // The WCH-Link interface must own endpoints 1 and 2, so drop the default
  // USB serial port first.
  Serial.end();
  TinyUSBDevice.setID(WCH_LINK_VID, WCH_LINK_PID);
  TinyUSBDevice.setManufacturerDescriptor("Adafruit");
#if defined(PIN_DAP_SWDIO)
  TinyUSBDevice.setProductDescriptor("CH32V203 DAP UART WCH-Link probe");
#else
  TinyUSBDevice.setProductDescriptor("QT Py WCH-Link compatible probe");
#endif

  if (!programmer.begin(SWIO_PIN, NRST_PIN) || !wchLink.begin(&programmer)) {
    while (true) {
      setPixel(20, 0, 0);
      delay(250);
      setPixel(0, 0, 0);
      delay(250);
    }
  }
  delay(100); // long enough for the host to see the disconnect
  TinyUSBDevice.attach();
}

void loop() {
  wchLink.task();

  // Status LED
  static uint32_t lastLedMillis = 0;
  uint32_t now = millis();
  if (now - lastLedMillis < 20)
    return;
  lastLedMillis = now;
  bool blink = (now / 40) & 1;
  if (!wchLink.mounted()) {
    setPixel(0, 0, 20); // blue: waiting for the PC
  } else if (wchLink.commandCount() && now - wchLink.lastCommandMillis() < 50 &&
             blink) {
    setPixel(20, 20, 20); // white flicker: commands
  } else if (wchLink.lastFailed()) {
    setPixel(20, 0, 0); // red: last attach or flash write failed
  } else {
    setPixel(0, 20, 0); // green: ready
  }
}

/** Set the NeoPixel to one color. */
void setPixel(uint8_t red, uint8_t green, uint8_t blue) {
  static uint32_t lastColor = UINT32_MAX;
  uint32_t color = pixel.Color(red, green, blue);
  // show() briefly disables interrupts; leave USB alone when nothing changed.
  if (color == lastColor) {
    return;
  }
  lastColor = color;
  pixel.setPixelColor(0, color);
  pixel.show();
}

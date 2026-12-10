// WCH-Link compatible probe on a CH32V203 host
//
// Turns the board into a WCH-LinkE style RISC-V probe for a CH32V407 or
// CH32V467 over single-wire SWIO. wlink and minichlink use it as they would a
// WCH-LinkE in RV mode: attach, chip info, debug registers, reset and fast
// flash programming.
//
// Wiring (QT Py CH32V203 -> target), the same three signals a WCH-LinkE uses:
//   A3 -> SWIO (Metro JDEBUG pin 2), A0 -> nRESET (pin 10), GND -> GND (pin 3)
//
// Tools > USB support: "Adafruit TinyUSB with USBD".
// The USB serial port is turned off: the USBD peripheral does not have packet
// memory for both it and the four WCH-Link endpoints.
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

#define SWIO_PIN A3
#define NRST_PIN A0

// Host tools find a WCH-Link by this USB vendor and product ID (RV mode).
#define WCH_LINK_VID 0x1a86
#define WCH_LINK_PID 0x8010

Adafruit_DAP_CH32 programmer;
Adafruit_USBD_WCHLink wchLink;
Adafruit_NeoPixel pixel(1, PA4, NEO_GRB + NEO_KHZ800);

void setup() {
  pixel.begin();
  setPixel(0, 0, 20);

  // The core connects to USB as a QT Py serial port before setup() runs.
  // Disconnect while the descriptors change, so a host that already started
  // enumerating only sees the WCH-Link device.
  TinyUSBDevice.detach();

  // The WCH-Link interface must own endpoints 1 and 2, so drop the default
  // USB serial port first.
  Serial.end();
  TinyUSBDevice.setID(WCH_LINK_VID, WCH_LINK_PID);
  TinyUSBDevice.setManufacturerDescriptor("Adafruit");
  TinyUSBDevice.setProductDescriptor("QT Py WCH-Link compatible probe");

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
  pixel.setPixelColor(0, pixel.Color(red, green, blue));
  pixel.show();
}

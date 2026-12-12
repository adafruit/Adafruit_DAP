// CMSIS-DAP debug probe on a QT Py CH32V203
//
// Turns the board into a USB debug probe for SWD targets
// pyOCD, OpenOCD and other CMSIS-DAP v2 tools find it as
// "Adafruit CMSIS-DAP v2". Its USB serial port is a
// bridge to the target's UART
//
// Wiring (QT Py CH32V203 -> target):
//   A3 -> SWDIO, A2 -> SWCLK, A0 -> nRESET
//   TX -> target RX, RX -> target TX, GND -> GND
// For the Adafruit Jaywalk hardware, use the Adafruit Jaywalk library.
//
// Tools > USB support: "Adafruit TinyUSB with USBD".
// NeoPixel: blue = waiting for the PC, green = ready, white flicker = SWD
// commands, purple flicker = UART traffic.

// Include NeoPixel first: its timing-critical code must stay in the
// CH32V203's fast flash (the first 32 KB).
#include <Adafruit_NeoPixel.h>

#include <Adafruit_DAP.h>
#include <Adafruit_TinyUSB.h>
#include <dap.h>

#include "src/Adafruit_CDC_UART_Bridge.h"
#include "src/Adafruit_USBD_CMSISDAP.h"

#if !defined(ARDUINO_ARCH_CH32)
#error "This example runs on a CH32V203 host board (e.g. QT Py CH32V203)"
#endif
#if defined(PIN_DAP_SWDIO)
#error "For this board, open the cmsis_dap_probe example in the Adafruit Jaywalk library."
#endif
#if !defined(USE_TINYUSB)
#error "Select Tools > USB support > 'Adafruit TinyUSB with USBD'"
#endif

#define SWDIO A3
#define SWCLK A2
#define SWRST A0

Adafruit_USBD_CMSISDAP usb_dap;
Adafruit_CDC_UART_Bridge bridge;
Adafruit_NeoPixel pixel(1, PA4, NEO_GRB + NEO_KHZ800);

void setup() {
  TinyUSBDevice.detach();
  pixel.begin();
  pixel.setPixelColor(0, pixel.Color(0, 0, 20));
  pixel.show();

  TinyUSBDevice.setManufacturerDescriptor("Adafruit");
  TinyUSBDevice.setProductDescriptor("QT Py CH32V203 CMSIS-DAP");
  TinyUSBDevice.setDeviceVersion(0x0103);

  Serial.begin(115200); // USB serial port
  bridge.begin(Serial); // UART starts at 115200 8N1

  dap_init(SWCLK, SWDIO, SWRST);
  usb_dap.begin(); // adds the CMSIS-DAP interface and re-enumerates
  delay(100);
  TinyUSBDevice.attach();
}

void loop() {
  usb_dap.task();
  bridge.task();

  // Status LED
  static uint32_t last_led = 0;
  uint32_t now = millis();
  if (now - last_led >= 20) {
    last_led = now;
    bool blink = (now / 40) & 1;
    uint32_t color = pixel.Color(0, 20, 0); // green: ready
    if (!usb_dap.mounted()) {
      color = pixel.Color(0, 0, 20); // blue: waiting for the PC
    } else if (usb_dap.commandCount() &&
               now - usb_dap.lastCommandMillis() < 50) {
      color = blink ? pixel.Color(20, 20, 20) : pixel.Color(0, 20, 0);
    } else if ((bridge.bytesToTarget() || bridge.bytesFromTarget()) &&
               now - bridge.lastActivityMillis() < 50) {
      color = blink ? pixel.Color(15, 0, 20) : pixel.Color(0, 20, 0);
    }
    static uint32_t last_color = UINT32_MAX;
    if (color != last_color) {
      last_color = color;
      pixel.setPixelColor(0, color);
      pixel.show();
    }
  }
}

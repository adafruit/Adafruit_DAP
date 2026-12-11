// CMSIS-DAP debug probe on a CH32V203 host
//
// Adafruit Jaywalk appears as "Jaywalk UART CMSIS-DAP" in USB debug tools.
// The QT Py exposes "Adafruit CMSIS-DAP v2" and bridges its target UART.
//
// Wiring (QT Py CH32V203 -> target):
//   A3 -> SWDIO, A2 -> SWCLK, A0 -> nRESET
//   TX -> target RX, RX -> target TX, GND -> GND
// Jaywalk's 10-pin header also supports four-wire JTAG scans.
// On Jaywalk, yellow TX pulses when sending SWD or JTAG transfers. Yellow
// RX pulses when a transfer returns captured data. Both go dark when idle.
// For an ESP32-S3 configured for external JTAG, use Espressif OpenOCD:
//   openocd -f interface/cmsis-dap.cfg -c "transport select jtag" -c "adapter speed 100" -f target/esp32s3.cfg
// Jaywalk uses PA3 for UART SWO when debugging over SWD.
// Its USB serial port supports 1200-baud touch to enter TinyUF2; the QT Py
// UART bridge is disabled because PA2/PA3 are VTREF/SWO on this adapter.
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
#include <dap_config.h>

#include "src/Adafruit_CDC_UART_Bridge.h"
#include "src/Adafruit_USBD_CMSISDAP.h"

#if !defined(ARDUINO_ARCH_CH32)
#error "This example runs on a CH32V203 host board (e.g. QT Py CH32V203)"
#endif
#if !defined(USE_TINYUSB)
#error "Select Tools > USB support > 'Adafruit TinyUSB with USBD'"
#endif

#if defined(PIN_DAP_SWDIO)
#define SWDIO PIN_DAP_SWDIO
#define SWCLK PIN_DAP_SWCLK
#define SWRST PIN_DAP_RESET
#define PROBE_NEOPIXEL_PIN PIN_NEOPIXEL
#else
#define SWDIO A3
#define SWCLK A2
#define SWRST A0
#define PROBE_NEOPIXEL_PIN PA4
#endif

Adafruit_USBD_CMSISDAP usb_dap;
Adafruit_CDC_UART_Bridge bridge;
Adafruit_NeoPixel pixel(1, PROBE_NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

void setup() {
  TinyUSBDevice.detach();
#if defined(PIN_DAP_SWDIO)
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
  GPIO_PinRemapConfig(GPIO_Remap_SWJ_Disable, ENABLE);
  pinMode(LED_RX, OUTPUT);
  pinMode(LED_TX, OUTPUT);
  digitalWrite(LED_RX, LOW);
  digitalWrite(LED_TX, LOW);
  pinMode(PIN_DAP_SWO, INPUT);
  pinMode(PIN_DAP_TDO, INPUT);
  pinMode(PIN_DAP_TDI, INPUT);
  pinMode(PA2, INPUT);
#endif
  pixel.begin();
  pixel.setPixelColor(0, pixel.Color(0, 0, 20));
  pixel.show();

  TinyUSBDevice.setManufacturerDescriptor("Adafruit");
#ifdef DAP_JAYWALK
  TinyUSBDevice.setID(0x239A, 0x8189);
  TinyUSBDevice.setProductDescriptor(DAP_CONFIG_PRODUCT_STR);
#else
  TinyUSBDevice.setProductDescriptor("QT Py CH32V203 CMSIS-DAP");
#endif
  TinyUSBDevice.setDeviceVersion(0x0103);

  Serial.begin(115200); // USB serial port
#if !defined(PIN_DAP_SWDIO)
  // The QT Py bridge uses PA2/PA3, which are VTREF/SWO on Jaywalk.
  bridge.begin(Serial); // UART starts at 115200 8N1
#endif

  dap_init(SWCLK, SWDIO, SWRST);
  usb_dap.begin(); // adds the CMSIS-DAP interface and re-enumerates
  delay(100);
  TinyUSBDevice.attach();
}

void loop() {
  usb_dap.task();
#ifdef DAP_JAYWALK_UF2
  static bool touch1200Armed = false;
  if (Serial.baud() != 1200) {
    touch1200Armed = false;
  } else if (Serial.dtr()) {
    touch1200Armed = true;
  } else if (touch1200Armed) {
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_BKP | RCC_APB1Periph_PWR, ENABLE);
    PWR->CTLR |= PWR_CTLR_DBP;
    BKP->DATAR10 = 0xf016; // TinyUF2 double-tap magic.
    NVIC_SystemReset();
  }
#endif
#if !defined(PIN_DAP_SWDIO)
  bridge.task();
#endif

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

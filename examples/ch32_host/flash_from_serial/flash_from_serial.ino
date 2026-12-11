// Serial-fed CH32V407/CH32V467 programmer on a CH32V203 host (QT Py CH32V203)
//
// The PC streams a firmware image over USB serial and this sketch programs it
// into a Metro CH32V407RET or CH32V467RET over WCH single-wire SWIO.
// See flash_from_serial.py for the host side and the protocol.
//
// Wiring (QT Py CH32V203 -> target):
//   A3 -> SWIO, A0 -> nRESET, GND -> GND
// Adafruit Jaywalk uses its 10-pin ribbon: PA15 -> SWIO, PA9 -> nRESET.
//
// Tools > USB support: "Adafruit TinyUSB with USBD".
//
// Protocol (each reply is one line, ending with a newline):
//   I: identify only, erases nothing.
//     Reply: ID <chip> <id_hex> | ERR <message>
//   P <address_hex> <size_dec> <crc32_hex>: start an image.
//     Erases the image's sectors before the reply, so the host waits longer.
//     Reply: OK <chip> | ERR <message>
//   <page of up to 256 raw bytes>: one per page, the last may be short.
//     Reply: K | ERR <message>
//   After the last page, reply: DONE <ms> | ERR <message>

#include <Adafruit_DAP.h>
#include <Adafruit_TinyUSB.h>

#if !defined(ARDUINO_ARCH_CH32)
#error "This example runs on a CH32V203 host board (e.g. QT Py CH32V203)"
#endif

#if defined(PIN_DAP_SWDIO)
#define SWIO_PIN PIN_DAP_SWDIO
#define NRST_PIN PIN_DAP_RESET
#else
#define SWIO_PIN A3
#define NRST_PIN A0
#endif
#define READ_TIMEOUT_MS 5000 // Longest wait for a command line or one page.
#define COMMAND_CAPACITY 64  // Longest command line, including its terminator.
#define QUIET_MS 100         // Line must be idle this long after an error.
// 1 also reads each page back over SWIO. Much slower; the target already
// checks each page's CRC in flash, and the whole image is checked at the end.
#define VERIFY_PAGES 0
// Bytes per target CRC call. Each call must finish inside the library's 5 s
// loader timeout; 256 KiB takes about 1.3 s.
#define CRC_CHUNK_SIZE (256UL * 1024)

Adafruit_DAP_CH32 programmer;
uint8_t pageBuffer[Adafruit_DAP_CH32::PAGESIZE];
bool programmerReady = false;

// PORT_CLOSED: the host dropped DTR. A retry then starts a new transfer.
enum LineStatus { LINE_OK, LINE_TOO_LONG, LINE_TIMEOUT, LINE_PORT_CLOSED };
enum ReadStatus { READ_OK, READ_TIMEOUT, READ_PORT_CLOSED };

void setup() {
#if defined(PIN_DAP_SWDIO)
  // Release PA15 from the host MCU's own JTAG interface.
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
  GPIO_PinRemapConfig(GPIO_Remap_SWJ_Disable, ENABLE);
#endif
  Serial.begin(115200);
  programmerReady = programmer.begin(SWIO_PIN, NRST_PIN);
  if (!programmerReady)
    Serial.print("ERR SWIO begin failed\n");
}

void loop() {
  // Print the banner once a host opens the port. Never block waiting for it.
  static bool bannerSent = false;
  if (!bannerSent && Serial) {
    Serial.print("CH32 flash_from_serial ready: send a P or I command\n");
    bannerSent = true;
  }
  // An idle port keeps USB running: only read once a byte is waiting.
  if (!Serial.available()) {
    yield();
    return;
  }
  char command[COMMAND_CAPACITY];
  switch (readCommandLine(command, sizeof(command))) {
  case LINE_TOO_LONG:
    replyError("command line is too long");
    drainUntilQuiet();
    return;
  case LINE_TIMEOUT:
    replyError("timed out reading the command line");
    drainUntilQuiet();
    return;
  case LINE_PORT_CLOSED:
    discardReceivedBytes();
    return;
  case LINE_OK:
    break;
  }
  if (command[0] == 'P')
    programImage(command);
  else if (command[0] == 'I')
    identifyChip();
  else {
    replyError("expected a P or I command");
    drainUntilQuiet();
  }
}

/** Connect to the target and select it. On failure, reply ERR. */
bool connectAndSelect(uint32_t *chipId) {
  if (!programmerReady) {
    replyError("SWIO is not ready");
    return false;
  }
  // select() rejects any chip other than CH32V407 or CH32V467.
  if (!programmer.targetConnect() || !programmer.select(chipId)) {
    replyError(programmer.error_message);
    programmer.deselect();
    return false;
  }
  return true;
}

/** Report the target chip without erasing or writing anything. */
void identifyChip() {
  uint32_t chipId;
  if (!connectAndSelect(&chipId))
    return;
  Serial.printf("ID %s %08lx\n", programmer.target_device.name,
                (unsigned long)chipId);
  programmer.deselect();
}

/** Program one image from the P header line and the pages that follow it. */
void programImage(const char *header) {
  unsigned long address = 0, size = 0, expectedCrc = 0;
  if (sscanf(header, "P %lx %lu %lx", &address, &size, &expectedCrc) != 3 ||
      size == 0 || size > Adafruit_DAP_CH32::FLASH_SIZE) {
    replyError("bad P header");
    drainUntilQuiet();
    return;
  }
  uint32_t startTimeMs = millis();

  uint32_t chipId;
  if (!connectAndSelect(&chipId))
    return;
  // program_start() checks the range, then erases the image's sectors. A bad
  // range fails before any erase; an erase failure can leave sectors erased.
  uint32_t targetAddress = programmer.program_start(address, size);
  if (targetAddress == UINT32_MAX) {
    Serial.printf("ERR %s; flash may be partly erased\n",
                  programmer.error_message);
    programmer.deselect();
    drainUntilQuiet();
    return;
  }
  Serial.printf("OK %s\n", programmer.target_device.name);

  // The target checks each page's CRC in flash before the K reply.
  Adafruit_DAP_CRC32 imageCrc;
  // CRC of each CRC_CHUNK_SIZE piece as received, checked against flash at the
  // end.
  uint32_t chunkCrcs[(Adafruit_DAP_CH32::FLASH_SIZE + CRC_CHUNK_SIZE - 1) /
                     CRC_CHUNK_SIZE];
  Adafruit_DAP_CRC32 chunkCrc;
  uint32_t offset = 0;
  while (offset < size) {
    uint32_t byteCount =
        min((uint32_t)Adafruit_DAP_CH32::PAGESIZE, size - offset);
    switch (readExact(pageBuffer, byteCount)) {
    case READ_TIMEOUT:
      return abortAfterErase("timed out waiting for a page");
    case READ_PORT_CLOSED:
      return abortPortClosed();
    case READ_OK:
      break;
    }
    imageCrc.add(pageBuffer, byteCount);
    chunkCrc.add(pageBuffer, byteCount);
    if (!programmer.programFlash(targetAddress + offset, pageBuffer, byteCount,
                                 VERIFY_PAGES))
      return abortAfterErase(programmer.error_message);
    Serial.print("K\n");
    offset += byteCount;
    if (offset % CRC_CHUNK_SIZE == 0 || offset == size) {
      chunkCrcs[(offset - 1) / CRC_CHUNK_SIZE] = chunkCrc.get();
      chunkCrc = Adafruit_DAP_CRC32();
    }
  }

  // Page checks cannot see bytes that changed between the PC and this board.
  // The CRC of the received bytes catches those.
  if (imageCrc.get() != expectedCrc)
    return abortAfterErase("image CRC32 mismatch: bytes changed in transit");
  // The target computes the CRC of each chunk as it now sits in flash.
  for (uint32_t start = 0; start < size; start += CRC_CHUNK_SIZE) {
    uint32_t length = min((uint32_t)(size - start), (uint32_t)CRC_CHUNK_SIZE);
    // A failed call also returns 0, which a chunk's real CRC can be.
    programmer.error_message = nullptr;
    uint32_t flashCrc =
        programmer.computeFlashCRC32(targetAddress + start, length);
    if (programmer.error_message)
      return abortAfterErase(programmer.error_message);
    if (flashCrc != chunkCrcs[start / CRC_CHUNK_SIZE])
      return abortAfterErase("flash CRC32 mismatch");
  }

  // deselect() resets the target and releases it, so the new firmware starts.
  programmer.deselect();
  Serial.printf("DONE %lu\n", (unsigned long)(millis() - startTimeMs));
}

/** Send one ERR line to the host. */
void replyError(const char *message) { Serial.printf("ERR %s\n", message); }

/**
 * Reply ERR after erasing started, then reset. The reset boots whatever is
 * in flash, which is now a partial image. The ERR line says so, and the host
 * must not treat the target as programmed. Reprogram it before use.
 */
void abortAfterErase(const char *message) {
  Serial.printf("ERR %s; image is incomplete, the target was reset\n", message);
  programmer.deselect();
  drainUntilQuiet();
}

/**
 * The host closed the port mid-transfer. Reset the target, which now holds a
 * partial image, and drop the old host's bytes. No reply and no quiet wait,
 * so the next host's first command is read.
 */
void abortPortClosed() {
  programmer.deselect();
  discardReceivedBytes();
}

/** Discard the bytes already received. */
void discardReceivedBytes() {
  while (Serial.available())
    Serial.read();
}

/** Discard bytes until the line has been quiet for QUIET_MS. */
void drainUntilQuiet() {
  uint32_t lastByteMs = millis();
  while (millis() - lastByteMs < QUIET_MS) {
    if (Serial.available()) {
      Serial.read();
      lastByteMs = millis();
    } else {
      yield();
    }
  }
}

// The CH32 core runs the USB stack from yield(). Stream timeouts never call it,
// so these reads call yield() while they wait for the host.

/**
 * Read one command line into buffer, without its newline. A line longer than
 * capacity - 1 is read to its newline and then reported as LINE_TOO_LONG.
 */
LineStatus readCommandLine(char *buffer, size_t capacity) {
  size_t length = 0;
  uint32_t startTimeMs = millis();
  while (millis() - startTimeMs < READ_TIMEOUT_MS) {
    if (!Serial.dtr())
      return LINE_PORT_CLOSED;
    int c = Serial.read();
    if (c < 0) {
      yield();
      continue;
    }
    if (c == '\n') {
      if (length > capacity - 1)
        return LINE_TOO_LONG;
      buffer[length] = '\0';
      return LINE_OK;
    }
    if (length < capacity - 1)
      buffer[length] = (char)c;
    length++;
  }
  return LINE_TIMEOUT;
}

/** Read exactly byteCount bytes, unless the wait times out or DTR drops. */
ReadStatus readExact(uint8_t *buffer, uint32_t byteCount) {
  uint32_t receivedCount = 0;
  uint32_t startTimeMs = millis();
  while (receivedCount < byteCount) {
    if (millis() - startTimeMs >= READ_TIMEOUT_MS)
      return READ_TIMEOUT;
    if (!Serial.dtr())
      return READ_PORT_CLOSED;
    int availableCount = Serial.available();
    if (availableCount <= 0) {
      yield();
      continue;
    }
    receivedCount += Serial.readBytes(
        buffer + receivedCount,
        min((uint32_t)availableCount, byteCount - receivedCount));
  }
  return READ_OK;
}

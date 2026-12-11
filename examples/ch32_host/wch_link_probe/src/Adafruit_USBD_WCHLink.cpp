/*!
 * @file Adafruit_USBD_WCHLink.cpp
 *
 * WCH-Link compatible USB interface. The protocol follows the open source
 * host tools wlink (docs/protocol) and minichlink, checked against a real
 * WCH-LinkE (firmware 2.20) on a CH32V467.
 *
 */

#include "Adafruit_USBD_WCHLink.h"

#if defined(USE_TINYUSB)

#include "wch_link_usb.h"

namespace {

// Frame bytes: a request is 81 <command> <length> <payload>, a reply is
// 82 <command> <length> <payload>, an error is 81 <reason> <length> ...
const uint8_t REQUEST = 0x81;
const uint8_t REPLY = 0x82;
const uint8_t ERROR_FAILED = 0x55;

enum Command : uint8_t {
  SET_WRITE_REGION = 0x01,
  PROGRAM = 0x02,
  SET_READ_REGION = 0x03,
  PROTECT = 0x06,
  DEBUG_REGISTER = 0x08,
  RESET_TARGET = 0x0b,
  SET_SPEED = 0x0c,
  CONTROL = 0x0d,
  CHIP_INFO = 0x11,
};

enum ControlSubcommand : uint8_t {
  PROBE_INFO = 0x01,
  ATTACH = 0x02,
  MEMORY_SPLIT = 0x04,
  DETACH = 0xff,
};

enum ProgramSubcommand : uint8_t {
  WRITE_FLASH = 0x02,
  WRITE_FLASH_LOADER = 0x05,
  FLASH_LOADER_DONE = 0x07,
  PROGRAM_END = 0x08,
  READ_MEMORY = 0x0c,
};

enum ProtectSubcommand : uint8_t {
  READ_PROTECT_STATUS = 0x01,
  WRITE_PROTECT_STATUS = 0x04,
};

enum DebugOperation : uint8_t {
  DEBUG_NOP = 0,
  DEBUG_READ = 1,
  DEBUG_WRITE = 2
};
enum DebugStatus : uint8_t { DEBUG_OK = 0, DEBUG_FAILED = 2 };

// Probe info a WCH-LinkE with firmware 2.20 reports; host tools check the
// version before using newer commands.
const uint8_t PROBE_VERSION_MAJOR = 2;
const uint8_t PROBE_VERSION_MINOR = 20;
const uint8_t PROBE_VARIANT_LINKE = 0x02;
const uint8_t CHIP_FAMILY_CH32V4X7 = 0xa6;
const uint8_t MEMORY_SPLIT_DEFAULT = 0x02; // the value a real LinkE returns

// Debug module registers whose reads have side effects while ABSTRACTAUTO
// is set: DATA0-11 and PROGBUF0-15.
const uint8_t DATA0 = 0x04, DATA_LAST = 0x0f;
const uint8_t PROGBUF0 = 0x20, PROGBUF_LAST = 0x2f;
const uint8_t DATA1 = 0x05;
const uint8_t ABSTRACTCS = 0x16;
const uint8_t COMMAND_REGISTER = 0x17;
const uint8_t ABSTRACTAUTO = 0x18;
const uint8_t CHIP_ID_REGISTER = 0x7f; // WCH debug module extension
const uint32_t ABSTRACT_BUSY = 0x1000;
const uint32_t ABSTRACT_ERROR = 0x700;
const uint32_t PROGBUF_SIZE_SHIFT = 24, PROGBUF_SIZE_MASK = 0x1f;
const uint32_t READ_CORE_REGISTER = 0x00221000; // 32-bit transfer, GPR x0
const uint32_t WRITE_CORE_REGISTER = 0x00231000;
const uint32_t ABSTRACT_TIMEOUT_MS = 100;
const uint32_t READ_CHUNK_SIZE = 1024; // fast reads checked per chunk

// Supported chips: CH32V407 and CH32V467, any package and revision.
const uint32_t CHIP_SERIES_MASK = 0xfff00000;
const uint32_t CHIP_SERIES_V4X7 = 0x46700000;

// Core registers the library's memory reads use: ra, sp, s0, s1, a0-a4.
const uint8_t SAVED_CORE_REGISTERS[] = {1, 2, 8, 9, 10, 11, 12, 13, 14};

// CH32V4x7 electronic signature and option bytes.
const uint32_t ESIG_FLASH_SIZE = 0x1ffff7e0;
const uint32_t ESIG_UNIQUE_ID = 0x1ffff7e8;
const uint32_t FLASH_OBR = 0x4002201c;
const uint32_t FLASH_OBR_READ_PROTECT = 0x02;

// Each 4 KiB block of flash data is acknowledged on the data endpoint.
const uint32_t BLOCK_SIZE = 4096;
const uint8_t BLOCK_OK[] = {0x41, 0x01, 0x01, 0x04};
const uint8_t BLOCK_FAILED[] = {0x41, 0x01, 0x01, 0x05};

uint32_t readBigEndian(const uint8_t *bytes) {
  return ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) |
         ((uint32_t)bytes[2] << 8) | bytes[3];
}

void writeBigEndian(uint8_t *bytes, uint32_t value) {
  bytes[0] = value >> 24;
  bytes[1] = value >> 16;
  bytes[2] = value >> 8;
  bytes[3] = value;
}

// A host that stops reading (or a USB reset) must not stall the probe.
const uint32_t SEND_TIMEOUT_MS = 1000;

/** Queue a packet, waiting at most SEND_TIMEOUT_MS while still mounted. */
bool sendWithin(bool (*send)(const uint8_t *, uint16_t), const uint8_t *data,
                uint16_t length) {
  uint32_t started = millis();
  while (!send(data, length)) {
    if (!wch_link_usb_mounted() || millis() - started > SEND_TIMEOUT_MS) {
      return false;
    }
    yield();
  }
  return true;
}

uint32_t readLittleEndian(const uint8_t *bytes) {
  return ((uint32_t)bytes[3] << 24) | ((uint32_t)bytes[2] << 16) |
         ((uint32_t)bytes[1] << 8) | bytes[0];
}

} // namespace

/*!
 * @brief Add the WCH-Link interface and re-enumerate.
 *
 * The interface must take endpoints 1 and 2, so call this before any other
 * interface is added (the sketch ends the default USB serial first).
 *
 * @param programmer CH32 programmer, after begin().
 * @return False if the interface could not be added.
 */
bool Adafruit_USBD_WCHLink::begin(Adafruit_DAP_CH32 *programmer) {
  _programmer = programmer;
  // Windows uses the BOS/MS OS 2.0 descriptors to load its built-in WinUSB
  // driver. Bump bcdDevice so earlier descriptor-less installations are
  // retried.
  TinyUSBDevice.setVersion(0x0210);
  TinyUSBDevice.setDeviceVersion(0x0102);
  if (!TinyUSBDevice.addInterface(*this)) {
    return false;
  }
  if (TinyUSBDevice.mounted()) {
    TinyUSBDevice.detach();
    delay(10);
    TinyUSBDevice.attach();
  }
  return true;
}

/*!
 * @brief Interface descriptor (Adafruit_USBD_Interface): vendor class,
 *        subclass 0x80, protocol 0x55 and four bulk endpoints, as on a
 *        WCH-LinkE.
 * @param itfnum_deprecated Unused.
 * @param buf Receives the descriptor, or nullptr to query the length.
 * @param bufsize Size of buf.
 * @return Descriptor length, or 0 if buf is too small or the endpoints are
 *         not 1 and 2.
 */
uint16_t
Adafruit_USBD_WCHLink::getInterfaceDescriptor(uint8_t itfnum_deprecated,
                                              uint8_t *buf, uint16_t bufsize) {
  (void)itfnum_deprecated;
  const uint16_t length = 9 + 4 * 7;
  if (!buf) {
    return length;
  }
  if (bufsize < length) {
    return 0;
  }
  uint8_t const itfnum = TinyUSBDevice.allocInterface(1);
  uint8_t const command_in = TinyUSBDevice.allocEndpoint(TUSB_DIR_IN);
  uint8_t const command_out = TinyUSBDevice.allocEndpoint(TUSB_DIR_OUT);
  uint8_t const data_in = TinyUSBDevice.allocEndpoint(TUSB_DIR_IN);
  uint8_t const data_out = TinyUSBDevice.allocEndpoint(TUSB_DIR_OUT);
  // Host tools use these endpoint numbers without reading the descriptor.
  if (command_in != 0x81 || command_out != 0x01 || data_in != 0x82 ||
      data_out != 0x02) {
    return 0;
  }
  uint8_t desc[] = {
      9, TUSB_DESC_INTERFACE, itfnum, 0, 4, TUSB_CLASS_VENDOR_SPECIFIC, 0x80,
      0x55, 0,
      // Data pair first, then the command pair, as a WCH-LinkE lists them.
      7, TUSB_DESC_ENDPOINT, data_in, TUSB_XFER_BULK, WCH_LINK_PACKET_SIZE, 0,
      0, 7, TUSB_DESC_ENDPOINT, data_out, TUSB_XFER_BULK, WCH_LINK_PACKET_SIZE,
      0, 0, 7, TUSB_DESC_ENDPOINT, command_in, TUSB_XFER_BULK,
      WCH_LINK_PACKET_SIZE, 0, 0, 7, TUSB_DESC_ENDPOINT, command_out,
      TUSB_XFER_BULK, WCH_LINK_PACKET_SIZE, 0, 0};
  memcpy(buf, desc, sizeof(desc));
  wch_link_usb_set_interface(itfnum);
  return sizeof(desc);
}

/*! @return True once the host has configured the interface. */
bool Adafruit_USBD_WCHLink::mounted(void) { return wch_link_usb_mounted(); }

/*! @brief Handle at most one command and one data packet. Call from loop(). */
void Adafruit_USBD_WCHLink::task(void) {
  // A USB reset ends any flash write in progress; the host must start again.
  if (!wch_link_usb_mounted() && _dataMode != DATA_IDLE) {
    _dataMode = DATA_IDLE;
    _pageFill = 0;
  }
  uint8_t *packet = nullptr;
  int length = wch_link_usb_get_data(&packet);
  if (length >= 0) {
    handleData(packet, length);
    wch_link_usb_release_data();
  }
  length = wch_link_usb_get_command(&packet);
  if (length >= 0) {
    handleCommand(packet, length);
    wch_link_usb_release_command();
  }
}

void Adafruit_USBD_WCHLink::handleCommand(const uint8_t *packet, int length) {
  _commands++;
  _lastCommandMillis = millis();
  if (length < 3 || packet[0] != REQUEST || packet[2] + 3 > length) {
    replyError(length >= 2 ? packet[1] : 0);
    return;
  }
  const uint8_t command = packet[1];
  const uint8_t payloadLength = packet[2];
  const uint8_t *payload = packet + 3;
  switch (command) {
  case CONTROL:
    if (payloadLength >= 1) {
      handleControl(payload[0]);
      return;
    }
    break;
  case SET_SPEED:
    // SWIO has fixed pulse widths, so every speed is accepted.
    replyByte(SET_SPEED, 0x01);
    return;
  case DEBUG_REGISTER:
    if (payloadLength == 6) {
      handleDebugRegister(payload);
      return;
    }
    break;
  case CHIP_INFO:
    handleChipInfo();
    return;
  case PROTECT:
    if (payloadLength >= 1) {
      handleProtect(payload[0]);
      return;
    }
    break;
  case RESET_TARGET:
    _programmer->dap_reset_target();
    _attached = _selected = false;
    replyByte(RESET_TARGET, payloadLength ? payload[0] : 0);
    return;
  case SET_WRITE_REGION:
    if (payloadLength == 8) {
      _regionAddress = readBigEndian(payload);
      _regionLength = readBigEndian(payload + 4);
      replyByte(SET_WRITE_REGION, 0x01);
      return;
    }
    break;
  case SET_READ_REGION:
    if (payloadLength == 8) {
      _readAddress = readBigEndian(payload);
      _readLength = readBigEndian(payload + 4);
      replyByte(SET_READ_REGION, 0x01);
      return;
    }
    break;
  case PROGRAM:
    if (payloadLength >= 1) {
      handleProgram(payload[0]);
      return;
    }
    break;
  }
  replyError(command);
}

void Adafruit_USBD_WCHLink::handleControl(uint8_t subcommand) {
  switch (subcommand) {
  case PROBE_INFO: {
    const uint8_t info[] = {PROBE_VERSION_MAJOR, PROBE_VERSION_MINOR,
                            PROBE_VARIANT_LINKE, 0};
    reply(CONTROL, info, sizeof(info));
    return;
  }
  case ATTACH: {
    if (!attach()) {
      replyError(CONTROL);
      return;
    }
    uint8_t chip[5] = {CHIP_FAMILY_CH32V4X7};
    writeBigEndian(chip + 1, _chipId);
    reply(CONTROL, chip, sizeof(chip));
    return;
  }
  case MEMORY_SPLIT:
    replyByte(CONTROL, MEMORY_SPLIT_DEFAULT);
    return;
  case DETACH:
    // Like a WCH-LinkE, leave the core as it is (halted or running). Release
    // the pins even if a failed restore already detached the probe.
    _programmer->dap_disconnect();
    _attached = _selected = false;
    replyByte(CONTROL, DETACH);
    return;
  }
  replyError(CONTROL);
}

/** Halt the target where it runs, as a WCH-LinkE does, then read its chip
 * ID from the debug module. If the core does not answer, reset it first. */
bool Adafruit_USBD_WCHLink::attach(void) {
  _attached = _selected = false;
  _abstractAuto = 0;
  if (!_programmer->targetAttach() && !_programmer->targetConnect()) {
    _failed = true;
    return false;
  }
  uint32_t id;
  if (!_programmer->readDebugRegister(CHIP_ID_REGISTER, id) ||
      (id & CHIP_SERIES_MASK) != CHIP_SERIES_V4X7) {
    _failed = true;
    return false;
  }
  _chipId = id;
  _attached = true;
  _failed = false;
  return true;
}

/** Run one abstract command and wait for it; clear any error it raised. */
bool Adafruit_USBD_WCHLink::runAbstract(uint32_t command) {
  _commandReplaced = true;
  _programmer->writeDebugRegister(COMMAND_REGISTER, command);
  uint32_t started = millis();
  uint32_t status;
  do {
    if (!_programmer->readDebugRegister(ABSTRACTCS, status))
      return false;
  } while ((status & ABSTRACT_BUSY) &&
           millis() - started < ABSTRACT_TIMEOUT_MS);
  if (status & (ABSTRACT_BUSY | ABSTRACT_ERROR)) {
    _programmer->writeDebugRegister(ABSTRACTCS, ABSTRACT_ERROR);
    return false;
  }
  return true;
}

/** Save what the library's memory reads overwrite, so a debugger attached
 * through this probe finds its registers and debug buffers unchanged. Also
 * select the chip for memory access the first time. */
bool Adafruit_USBD_WCHLink::saveDebugState(void) {
  _savedDataValid = false;
  _savedProgbufCount = _savedCoreCount = 0;
  // The probe's own abstract commands replace the host's command, which a
  // later DATA0 access would rerun while autoexec is on. Refuse instead.
  if (!_attached || _abstractAuto)
    return false;
  uint32_t status;
  if (!_programmer->readDebugRegister(ABSTRACTCS, status) ||
      !_programmer->readDebugRegister(DATA0, _savedData0) ||
      !_programmer->readDebugRegister(DATA1, _savedData1))
    return false;
  _savedDataValid = true;
  uint32_t progbufSize = min((status >> PROGBUF_SIZE_SHIFT) & PROGBUF_SIZE_MASK,
                             (uint32_t)MAX_SAVED_PROGBUF);
  for (; _savedProgbufCount < progbufSize; _savedProgbufCount++) {
    if (!_programmer->readDebugRegister(PROGBUF0 + _savedProgbufCount,
                                        _savedProgbuf[_savedProgbufCount])) {
      restoreDebugState();
      return false;
    }
  }
  for (; _savedCoreCount < sizeof(SAVED_CORE_REGISTERS); _savedCoreCount++) {
    if (!readCoreRegister(SAVED_CORE_REGISTERS[_savedCoreCount],
                          _savedCoreRegisters[_savedCoreCount])) {
      restoreDebugState();
      return false;
    }
  }
  if (!_selected) {
    uint32_t id;
    _selected = _programmer->select(&id);
    if (!_selected) {
      restoreDebugState();
      return false;
    }
  }
  return true;
}

/** Read a core register twice, with a different value in DATA0 before each
 * read. An idle debug module also looks like a completed command, so a lost
 * read command would leave DATA0 unchanged; the two reads then disagree.
 * @return True if both reads ran and agree. */
bool Adafruit_USBD_WCHLink::readCoreRegister(uint32_t reg, uint32_t &value) {
  uint32_t first, second;
  if (!writeVerified(DATA0, 0) || !runAbstract(READ_CORE_REGISTER | reg) ||
      !_programmer->readDebugRegister(DATA0, first) ||
      !writeVerified(DATA0, ~first) || !runAbstract(READ_CORE_REGISTER | reg) ||
      !_programmer->readDebugRegister(DATA0, second) || first != second)
    return false;
  value = first;
  return true;
}

/** SWIO writes are not acknowledged, so read the register back.
 * @return True if the register holds the value written. */
bool Adafruit_USBD_WCHLink::writeVerified(uint8_t reg, uint32_t value) {
  _programmer->writeDebugRegister(reg, value);
  uint32_t back;
  return _programmer->readDebugRegister(reg, back) && back == value;
}

/** Put back what saveDebugState() saved, even if part of it fails.
 * @return False if any core register could not be restored; the probe then
 * detaches, so the host sees the failure on its next request. */
bool Adafruit_USBD_WCHLink::restoreDebugState(void) {
  bool ok = true;
  for (uint32_t i = 0; i < _savedCoreCount; i++) {
    // An idle debug module also looks like a completed command, and a lost
    // SWIO write of COMMAND leaves it idle. Read the register back to confirm
    // the restore ran. DATA0 is set to a different value first, so a lost
    // read command cannot pass. DATA0 itself is restored below.
    uint32_t back;
    if (!writeVerified(DATA0, _savedCoreRegisters[i]) ||
        !runAbstract(WRITE_CORE_REGISTER | SAVED_CORE_REGISTERS[i]) ||
        !writeVerified(DATA0, ~_savedCoreRegisters[i]) ||
        !runAbstract(READ_CORE_REGISTER | SAVED_CORE_REGISTERS[i]) ||
        !_programmer->readDebugRegister(DATA0, back) ||
        back != _savedCoreRegisters[i]) {
      ok = false;
    }
  }
  for (uint32_t i = 0; i < _savedProgbufCount; i++) {
    ok = writeVerified(PROGBUF0 + i, _savedProgbuf[i]) && ok;
  }
  if (_savedDataValid) {
    ok = writeVerified(DATA0, _savedData0) && ok;
    ok = writeVerified(DATA1, _savedData1) && ok;
  }
  _savedDataValid = false;
  _savedProgbufCount = _savedCoreCount = 0;
  if (!ok) {
    // A memory read has no status after its data, so tell the host this way:
    // every later request fails until it attaches again. The core stays
    // halted; RESET or a new ATTACH recovers it.
    _failed = true;
    _attached = _selected = false;
  }
  return ok;
}

/** Payload: register, 32-bit value (big endian), operation. */
void Adafruit_USBD_WCHLink::handleDebugRegister(const uint8_t *payload) {
  const uint8_t reg = payload[0];
  uint32_t value = readBigEndian(payload + 1);
  const uint8_t operation = payload[5];
  uint8_t status = DEBUG_OK;
  if (!_attached) {
    status = DEBUG_FAILED;
  } else if (operation == DEBUG_WRITE && reg == ABSTRACTAUTO && value &&
             _commandReplaced) {
    // The probe ran its own abstract commands since the host last wrote
    // COMMAND. Autoexec would rerun the probe's command, not the host's, and
    // writing the host's command back would run it once more. Refuse instead.
    status = DEBUG_FAILED;
  } else if (operation == DEBUG_WRITE) {
    _programmer->writeDebugRegister(reg, value);
    if (reg == ABSTRACTAUTO) {
      _abstractAuto = value;
    } else if (reg == COMMAND_REGISTER) {
      _commandReplaced = false;
    }
  } else if (operation == DEBUG_READ) {
    // A second read would run the abstract command again, so read these
    // registers once while autoexec is on.
    bool sideEffects =
        _abstractAuto && ((reg >= DATA0 && reg <= DATA_LAST) ||
                          (reg >= PROGBUF0 && reg <= PROGBUF_LAST));
    bool ok = sideEffects ? _programmer->readDebugRegisterOnce(reg, value)
                          : _programmer->readDebugRegister(reg, value);
    if (!ok) {
      status = DEBUG_FAILED;
    }
  }
  uint8_t result[6] = {reg};
  writeBigEndian(result + 1, value);
  result[5] = status;
  reply(DEBUG_REGISTER, result, sizeof(result));
}

/** Reply with flash size, unique ID and chip ID, unframed, as a LinkE does. */
void Adafruit_USBD_WCHLink::handleChipInfo(void) {
  uint8_t flashSize[4], uniqueId[12];
  if (!saveDebugState()) {
    replyError(CHIP_INFO);
    return;
  }
  bool ok = _programmer->dap_read_block(ESIG_FLASH_SIZE, flashSize, 4) &&
            _programmer->dap_read_block(ESIG_UNIQUE_ID, uniqueId, 12);
  ok = restoreDebugState() && ok;
  if (!ok) {
    replyError(CHIP_INFO);
    return;
  }
  uint8_t info[20] = {0xff, 0xff, flashSize[1], flashSize[0]};
  for (int word = 0; word < 3; word++) {
    writeBigEndian(info + 4 + 4 * word, readLittleEndian(uniqueId + 4 * word));
  }
  writeBigEndian(info + 16, _chipId);
  sendWithin(wch_link_usb_send_reply, info, sizeof(info));
}

void Adafruit_USBD_WCHLink::handleProtect(uint8_t subcommand) {
  if (subcommand == READ_PROTECT_STATUS) {
    uint8_t options[4];
    if (!saveDebugState()) {
      replyError(PROTECT);
      return;
    }
    bool ok = _programmer->dap_read_block(FLASH_OBR, options, 4);
    ok = restoreDebugState() && ok;
    if (!ok) {
      replyError(PROTECT);
      return;
    }
    bool protectedFlash = readLittleEndian(options) & FLASH_OBR_READ_PROTECT;
    replyByte(PROTECT, protectedFlash ? 0x01 : 0x02);
    return;
  }
  if (subcommand == WRITE_PROTECT_STATUS) {
    // Write protection is not reported; option bytes are never changed here.
    replyByte(PROTECT, 0x00);
    return;
  }
  // Protect and unprotect change option bytes, which this probe never does.
  replyError(PROTECT);
}

void Adafruit_USBD_WCHLink::handleProgram(uint8_t subcommand) {
  switch (subcommand) {
  case WRITE_FLASH_LOADER:
    // The host sends a RAM flash loader next. This probe writes flash with
    // Adafruit_DAP's own loader, so those bytes are dropped.
    _dataMode = DATA_DISCARD;
    replyByte(PROGRAM, subcommand);
    return;
  case FLASH_LOADER_DONE:
    _dataMode = DATA_IDLE;
    replyByte(PROGRAM, subcommand);
    return;
  case WRITE_FLASH: {
    // The whole region must fit in flash before anything is erased.
    const uint32_t flashOffset = _regionAddress - Adafruit_DAP_CH32::FLASH_BASE;
    if (!_attached || _regionLength == 0 ||
        _regionAddress < Adafruit_DAP_CH32::FLASH_BASE ||
        _regionLength > Adafruit_DAP_CH32::FLASH_SIZE ||
        flashOffset > Adafruit_DAP_CH32::FLASH_SIZE - _regionLength ||
        _regionAddress % Adafruit_DAP_CH32::ERASE_SIZE) {
      _failed = true;
      replyError(PROGRAM);
      return;
    }
    // Reset and halt the chip first. Running firmware may have a watchdog,
    // which keeps counting while the core is halted and drops the debug link
    // partway through a long write. Host tools reset the chip afterwards
    // anyway. Selecting again also reloads the library's RAM loader.
    uint32_t id;
    _selected = _programmer->targetConnect() && _programmer->select(&id);
    _abstractAuto = 0;       // the reset cleared it
    _commandReplaced = true; // select() runs abstract commands
    if (!_selected) {
      _failed = true;
      _attached = false; // the core may not be halted now
      replyError(PROGRAM);
      return;
    }
    // Latch the region so a later SET_WRITE_REGION cannot move this write.
    _writeAddress = _regionAddress;
    _writeLength = _regionLength;
    // Flash writes use the library's RAM loader, which overwrites core
    // registers and target SRAM; host tools reset the chip afterwards.
    _dataMode = DATA_PROGRAM;
    _received = _pageFill = _programmed = _ackedBlocks = 0;
    _writeFailed = false;
    replyByte(PROGRAM, subcommand);
    return;
  }
  case PROGRAM_END: {
    // A write that failed or ended short is reported here.
    const bool writeFailed =
        _dataMode == DATA_PROGRAM || _dataMode == DATA_FAILED || _writeFailed;
    _dataMode = DATA_IDLE;
    _writeFailed = false;
    if (writeFailed) {
      _failed = true;
      replyError(PROGRAM);
    } else {
      replyByte(PROGRAM, subcommand);
    }
    return;
  }
  case READ_MEMORY:
    if (!_attached || _readAddress % 4 || _readLength % 4 || _readLength == 0 ||
        _readLength > UINT32_MAX - _readAddress) {
      replyError(PROGRAM);
      return;
    }
    if (!saveDebugState()) {
      replyError(PROGRAM);
      return;
    }
    replyByte(PROGRAM, subcommand);
    {
      bool ok = sendMemory();
      // A failed read can leave autoexec on, and the restore's DATA0 accesses
      // would then rerun the reader. Without confirmation, skip the restore
      // and detach, as a failed restore does.
      if (writeVerified(ABSTRACTAUTO, 0)) {
        ok = restoreDebugState() && ok;
      } else {
        ok = false;
        _attached = _selected = false;
      }
      _failed = !ok;
    }
    return;
  }
  replyError(PROGRAM);
}

/** Stream the read region on the data endpoint, each word big endian. Reads
 * go in chunks with the fast reader, falling back to the checked block read
 * if a chunk fails its check.
 * @return False if both reads failed or the host stopped reading; the stream
 * then ends short. */
bool Adafruit_USBD_WCHLink::sendMemory(void) {
  static uint8_t chunk[READ_CHUNK_SIZE];
  for (uint32_t offset = 0; offset < _readLength; offset += sizeof(chunk)) {
    uint32_t address = _readAddress + offset;
    uint32_t count = min((uint32_t)sizeof(chunk), _readLength - offset);
    if (!_programmer->readMemoryFast(address, chunk, count) &&
        !_programmer->dap_read_block(address, chunk, count)) {
      return false;
    }
    for (uint32_t word = 0; word < count; word += 4) {
      writeBigEndian(chunk + word, readLittleEndian(chunk + word));
    }
    for (uint32_t sent = 0; sent < count; sent += WCH_LINK_PACKET_SIZE) {
      uint32_t length = min((uint32_t)WCH_LINK_PACKET_SIZE, count - sent);
      if (!sendWithin(wch_link_usb_send_data, chunk + sent, length)) {
        return false;
      }
    }
  }
  return true;
}

/** Collect flash data into pages; acknowledge every 4 KiB block. */
void Adafruit_USBD_WCHLink::handleData(const uint8_t *packet, int length) {
  if (_dataMode != DATA_PROGRAM && _dataMode != DATA_FAILED) {
    return; // loader bytes, padding after the region, or nothing expected
  }
  // Hosts pad the last chunk; bytes past the region are not programmed. The
  // last block is acknowledged once the region is in, whatever the padding.
  _received += length;
  const bool regionDone = _received >= _writeLength;
  // A packet can cross a page boundary when the host sends short packets.
  int used = 0;
  while (_dataMode == DATA_PROGRAM && used < length) {
    uint32_t count = min((uint32_t)(length - used), sizeof(_page) - _pageFill);
    memcpy(_page + _pageFill, packet + used, count);
    _pageFill += count;
    used += count;
    if (_pageFill == sizeof(_page) || (regionDone && used == length)) {
      if (!programPage()) {
        _dataMode = DATA_FAILED;
        _failed = true;
      }
    }
  }
  // Acknowledge each 4 KiB block once it is in, even if its boundary fell
  // inside a packet. The block holding the region's end gets the final one.
  const bool ok = _dataMode == DATA_PROGRAM;
  const uint32_t lastBlock = (_writeLength - 1) / BLOCK_SIZE;
  while (_ackedBlocks < _received / BLOCK_SIZE && _ackedBlocks < lastBlock) {
    finishBlock(ok);
    _ackedBlocks++;
  }
  if (regionDone) {
    finishBlock(ok);
    if (ok) {
      _failed = false;
    }
    _writeFailed = !ok; // kept for PROGRAM_END
    _dataMode = DATA_DONE;
  }
}

/** Program the collected page, erasing its sector first at a sector start. */
bool Adafruit_USBD_WCHLink::programPage(void) {
  const uint32_t address = _writeAddress + _programmed;
  const uint32_t count = min((uint32_t)_pageFill, _writeLength - _programmed);
  _pageFill = 0;
  if (count == 0) {
    return true; // padding after the region
  }
  if (_programmed % Adafruit_DAP_CH32::ERASE_SIZE == 0) {
    uint32_t sectorLength = min((uint32_t)Adafruit_DAP_CH32::ERASE_SIZE,
                                _writeLength - _programmed);
    if (_programmer->program_start(address, sectorLength) == UINT32_MAX) {
      return false;
    }
  }
  // The target checks each page's CRC in flash; no SWIO read back.
  if (!_programmer->programFlash(address, _page, count, false)) {
    return false;
  }
  _programmed += count;
  return true;
}

void Adafruit_USBD_WCHLink::finishBlock(bool ok) {
  const uint8_t *status = ok ? BLOCK_OK : BLOCK_FAILED;
  sendWithin(wch_link_usb_send_data, status, sizeof(BLOCK_OK));
}

void Adafruit_USBD_WCHLink::reply(uint8_t command, const uint8_t *payload,
                                  uint8_t length) {
  uint8_t packet[WCH_LINK_PACKET_SIZE] = {REPLY, command, length};
  memcpy(packet + 3, payload, length);
  sendWithin(wch_link_usb_send_reply, packet, 3 + length);
}

void Adafruit_USBD_WCHLink::replyByte(uint8_t command, uint8_t value) {
  reply(command, &value, 1);
}

void Adafruit_USBD_WCHLink::replyError(uint8_t command) {
  const uint8_t packet[] = {REQUEST, ERROR_FAILED, 1, command};
  sendWithin(wch_link_usb_send_reply, packet, sizeof(packet));
}

#endif

/*!
 * @file Adafruit_USBD_WCHLink.h
 *
 * WCH-Link compatible USB interface: lets wlink and minichlink program and
 * debug a CH32V407/467 through Adafruit_DAP_CH32 over single-wire SWIO.
 *
 * Requires Tools > USB support > Adafruit TinyUSB with USBD.
 *
 */

#ifndef ADAFRUIT_USBD_WCHLINK_H
#define ADAFRUIT_USBD_WCHLINK_H

#include <Arduino.h>

#if defined(USE_TINYUSB)

#include <Adafruit_DAP.h>
#include <Adafruit_TinyUSB.h>

/*!
 * @brief WCH-Link compatible USB interface. Commands arrive on endpoint 0x01
 *        and are answered on 0x81; flash data arrives on 0x02 and each 4 KiB
 *        block is acknowledged on 0x82.
 */
class Adafruit_USBD_WCHLink : public Adafruit_USBD_Interface {
public:
  bool begin(Adafruit_DAP_CH32 *programmer);
  void task(void);
  bool mounted(void);

  /*! @return Commands handled so far. */
  uint32_t commandCount(void) const { return _commands; }
  /*! @return millis() of the last command. */
  uint32_t lastCommandMillis(void) const { return _lastCommandMillis; }
  /*! @return True if the last attach, flash write, memory read or register
   * restore failed. */
  bool lastFailed(void) const { return _failed; }

  uint16_t getInterfaceDescriptor(uint8_t itfnum_deprecated, uint8_t *buf,
                                  uint16_t bufsize) override;

private:
  /// What the data endpoint is carrying.
  enum DataMode {
    DATA_IDLE,
    DATA_DISCARD,
    DATA_PROGRAM,
    DATA_FAILED,
    DATA_DONE // region complete; later padding is ignored
  };

  void handleCommand(const uint8_t *packet, int length);
  void handleControl(uint8_t subcommand);
  void handleDebugRegister(const uint8_t *payload);
  void handleProgram(uint8_t subcommand);
  void handleChipInfo(void);
  void handleProtect(uint8_t subcommand);
  void handleData(const uint8_t *packet, int length);
  bool sendMemory(void);
  bool attach(void);
  bool runAbstract(uint32_t command);
  bool saveDebugState(void);
  bool restoreDebugState(void);
  bool writeVerified(uint8_t reg, uint32_t value);
  bool readCoreRegister(uint32_t reg, uint32_t &value);
  bool programPage(void);
  void finishBlock(bool ok);
  void reply(uint8_t command, const uint8_t *payload, uint8_t length);
  void replyByte(uint8_t command, uint8_t value);
  void replyError(uint8_t command);

  Adafruit_DAP_CH32 *_programmer = nullptr;
  bool _attached = false;
  bool _selected = false; // library select() done, memory access allowed
  uint32_t _chipId = 0;
  uint32_t _abstractAuto = 0; // last ABSTRACTAUTO value the host wrote
  // The probe ran an abstract command since the host last wrote COMMAND.
  // Starts true: COMMAND's contents are unknown until the host writes it.
  bool _commandReplaced = true;

  // State saved around memory reads (see saveDebugState()).
  static const uint32_t MAX_SAVED_PROGBUF = 8;
  uint32_t _savedCoreRegisters[9];
  uint32_t _savedData0 = 0, _savedData1 = 0;
  uint32_t _savedProgbuf[MAX_SAVED_PROGBUF];
  uint32_t _savedProgbufCount = 0;
  uint32_t _savedCoreCount = 0;
  bool _savedDataValid = false;

  DataMode _dataMode = DATA_IDLE;
  uint32_t _regionAddress = 0; // from command 0x01
  uint32_t _regionLength = 0;
  uint32_t _writeAddress = 0; // region latched by WRITE_FLASH
  uint32_t _writeLength = 0;
  bool _writeFailed = false; // a finished write had a failed page
  uint32_t _readAddress = 0; // from command 0x03
  uint32_t _readLength = 0;
  uint32_t _received = 0; // data bytes received for the region, with padding
  uint32_t _pageFill = 0;
  uint32_t _programmed = 0;  // region bytes written to flash
  uint32_t _ackedBlocks = 0; // 4 KiB blocks acknowledged so far
  uint8_t _page[Adafruit_DAP_CH32::PAGESIZE];

  uint32_t _commands = 0;
  uint32_t _lastCommandMillis = 0;
  bool _failed = false;
};

#endif // USE_TINYUSB
#endif

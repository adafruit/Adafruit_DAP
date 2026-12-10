// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026 Adafruit Industries
#ifndef ADAFRUIT_DAP_CH32_H
#define ADAFRUIT_DAP_CH32_H

#include "Adafruit_DAP.h"

// The nanosecond SWIO transport runs on the Arduino-Pico core (RP2040) and on
// the WCH core's CH32V20x (e.g. QT Py CH32V203).
#if (defined(ARDUINO_ARCH_RP2040) && !defined(__riscv)) ||                     \
    (defined(ARDUINO_ARCH_CH32) && defined(CH32V20x))

// The WCH core's ch32v20x.h defines FLASH_BASE (same 0x08000000) as a macro.
// It stays undefined so Adafruit_DAP_CH32::FLASH_BASE works in sketches.
#undef FLASH_BASE

/** Standalone CH32V407/CH32V467 programmer using WCH single-wire debug.
 * Connecting resets and halts the target. This is a flash programmer, not a
 * transparent debugger: deselect resets it again to start its firmware.
 * The RAM loader reserves target SRAM 0x20000000..0x20001fff.
 */
class Adafruit_DAP_CH32 : public Adafruit_DAP {
public:
  static const uint32_t FLASH_BASE =
      0x08000000; ///< Physical code-flash address.
  static const uint32_t FLASH_SIZE = 992 * 1024; ///< CH32V407/467 code flash.
  static const uint32_t ERASE_SIZE = 4096;       ///< Erase sector, bytes.
  static const uint32_t PAGESIZE = 256;          ///< Programming page, bytes.

  Adafruit_DAP_CH32();
#if defined(ARDUINO_ARCH_CH32)
  ~Adafruit_DAP_CH32();
#endif
  bool begin(uint16_t swio, int16_t nreset, ErrorHandler handler = nullptr);
  bool begin(int swclk, int swdio, int nreset, ErrorHandler handler) override;
  bool targetConnect(uint32_t unused_clock = 50) override;
  bool targetAttach();
#if defined(ARDUINO_ARCH_CH32)
  void setRiseThreshold(uint32_t ns);
#endif
  uint32_t getTypeID() override;
  bool select(uint32_t *id) override;
  void deselect() override;
  bool dap_disconnect() override;
  bool dap_reset_target() override;
  bool dap_read_block(uint32_t addr, uint8_t *data, int size) override;
  bool readMemoryFast(uint32_t addr, uint8_t *data, uint32_t size);
  void erase() override;
  uint32_t program_start(uint32_t addr, uint32_t size) override;
  void programBlock(uint32_t addr, const uint8_t *buf, uint32_t size) override;
  bool programFlash(uint32_t addr, const uint8_t *buf, uint32_t size,
                    bool do_verify = true) override;
  bool verifyFlash(uint32_t addr, const uint8_t *buf, uint32_t size);
  uint32_t computeFlashCRC32(uint32_t addr, uint32_t size) override;
  bool protectBoot() override;
  bool unprotectBoot() override;

  // Raw debug module access for probe sketches that pass a host tool's
  // requests straight through. These skip the checks the flash calls make.
  bool readDebugRegister(uint8_t reg, uint32_t &value);
  bool readDebugRegisterOnce(uint8_t reg, uint32_t &value);
  void writeDebugRegister(uint8_t reg, uint32_t value);

private:
  bool haltCore();
  // RISC-V debug module / WCH extension register addresses, not memory
  // addresses.
  enum : uint8_t {
    DATA0 = 0x04,
    DATA1 = 0x05,
    DMCONTROL = 0x10,
    DMSTATUS = 0x11,
    HARTINFO = 0x12,
    ABSTRACTCS = 0x16,
    COMMAND = 0x17,
    ABSTRACTAUTO = 0x18,
    PROGBUF0 = 0x20,
    PROGBUF1 = 0x21,
    PROGBUF2 = 0x22,
    DMCFGR = 0x7d,
    DMSHADOWCFGR = 0x7e
  };
  enum : uint32_t {
    SWIO_CONFIG = 0x5aa50400,
    SWIO_KEY_MASK = 0xffff0000,
    DM_ACTIVE = 1,
    DM_HALT = 0x80000000,
    DM_ACK_RESET = 0x10000000,
    DM_ALL_HALTED = 0x200,
    DM_AUTHENTICATED = 0x80,
    ABSTRACT_BUSY = 0x1000,
    ABSTRACT_ERROR = 0x700,
    COMMAND_READ = 0x00220000,
    COMMAND_WRITE = 0x00230000,
    COMMAND_EXECUTE = 0x00240000,
    AUTOEXEC_DATA0 = 1, ///< ABSTRACTAUTO: a DATA0 access reruns the command.
    REG_S0 = 0x1008,
    REG_S1 = 0x1009,
    REG_A0 = 0x100a,
    REG_A1 = 0x100b,
    REG_A2 = 0x100c,
    REG_A3 = 0x100d,
    REG_A4 = 0x100e,
    REG_SP = 0x1002,
    LOADER_BASE = 0x20000000,
    LOADER_BUFFER = 0x20001000,
    LOADER_STACK = 0x20002000,
    LOADER_DONE = 0x43524332,
    LOADER_TIMEOUT_MS = 5000,
    CALL_A4 = 0x000700e7, // jalr ra,0(a4)
    FENCE_I = 0x0000100f,
    DATA_WINDOW_BASE = 0xe0000000,
    DATA_ADDRESS_MASK = 0x7ff,
    PROGBUF_SIZE_SHIFT = 24,
    PROGBUF_SIZE_MASK = 0x1f,
    // RISC-V instructions: lw s1,0(s0); sw s1,0(s0); ebreak.
    LOAD_WORD = 0x00042483,
    STORE_WORD = 0x00942023,
    ADVANCE_ADDRESS = 0x00440413, ///< addi s0,s0,4 counts one completed access.
    BREAKPOINT = 0x00100073,
    CHIP_ID = 0x1ffff704,
    CHIP_ID_MASK = 0xffffff0f,
    CHIP_407R = 0x46720002,
    CHIP_467R = 0x46750002,
    FPEC = 0x40022000,
    FLASH_KEYR = FPEC + 4,
    FLASH_STATR = FPEC + 12,
    FLASH_CTLR = FPEC + 16,
    FLASH_ADDR = FPEC + 20,
    FLASH_MODEKEYR = FPEC + 36,
    FLASH_KEY1 = 0x45670123,
    FLASH_KEY2 = 0xcdef89ab,
    FLASH_BUSY = 3,
    FLASH_WRITE_ERROR = 0x10,
    FLASH_EOP = 0x20,
    FLASH_LOCK = 0x80,
    FLASH_FAST_LOCK = 0x8000,
    FLASH_SECTOR_ERASE = 2,
    FLASH_START = 0x40,
    FLASH_PAGE_PROGRAM = 0x10000,
    FLASH_PROGRAM_START = 0x200000,
    DEBUG_TIMEOUT_MS = 100,
    FLASH_TIMEOUT_MS = 2000,
    SYSTICK_RELOAD = 0xffffff,
    SYSTICK_ENABLED_CPU_CLOCK = 5,
    FLASH_SETTINGS_MASK = 0x07000000
  };
  struct Timing {
    uint32_t shortLow, longLow, high, half, recharge, zero, riseTimeout;
  };
  // RV32IC source and register contract: extras/ch32_swio_programs.S.
  // The reader performs exactly one load, then publishes DATA0 and next DATA1.
  static constexpr uint32_t BLOCK_READER[] = {0x40044180, 0xc1040411,
                                              0x9002c180};
  // The fast reader also adds each word to a2, so a whole run can be checked.
  static constexpr uint32_t FAST_READER[] = {0x40044180, 0xc1040411, 0x9626c180,
                                             0x00019002};
  uint16_t _swio = 0;
  int16_t _reset = -1;
  uint32_t _mask = 0;
  Timing _timing = {};
  static constexpr uint32_t RAM_WRITER[] = {0x76634180, 0x410400d4, 0x0411c004,
                                            0x9002c180};
  bool _loaderReady = false;
  bool _begun = false;
  bool _connected = false;
  bool _selected = false;
  bool _prepared = false;
  uint32_t _next = 0;
  uint32_t _end = 0;
  uint32_t _flashSettings = 0;
#if defined(ARDUINO_ARCH_CH32)
  uint32_t _riseNanoseconds = 1140;
#endif

  bool fail(const char *message);
  void releasePins();
  void wireWrite(uint8_t reg, uint32_t value);
  bool wireRead(uint8_t reg, uint32_t &value);
  static uint32_t sendBits(uint32_t mask, const Timing &timing, uint64_t bits,
                           int count, uint32_t deadline);
  static int readBit(uint32_t mask, const Timing &timing, uint32_t &riseLeft);
  bool readDmi(uint8_t reg, uint32_t &value);
  bool writeDmiChecked(uint8_t reg, uint32_t value);
  bool waitAbstract(uint32_t timeout = DEBUG_TIMEOUT_MS);
  bool readRegister(uint16_t reg, uint32_t &value);
  bool writeRegister(uint16_t reg, uint32_t value);
  bool readWord(uint32_t address, uint32_t &value);
  bool writeWord(uint32_t address, uint32_t value);
  bool loadBlock(const uint32_t *program, uint32_t words, uint32_t address);
  bool writeRAM(uint32_t address, const uint8_t *data, uint32_t size);
  bool prepareLoader();
  bool runLoader(uint32_t operation, uint32_t address, uint32_t size,
                 uint32_t expected, uint32_t &result);
  bool flashWait();
  bool flashUnlock();
  bool flashLock();
  bool eraseRange(uint32_t address, uint32_t size);
  bool programPage(uint32_t address, const uint8_t *data);
  bool flashAddress(uint32_t &address, uint32_t size);
};
#endif
#endif

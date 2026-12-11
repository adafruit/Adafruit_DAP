// SPDX-License-Identifier: BSD-3-Clause AND MIT
// Copyright (c) 2026 Adafruit Industries
// SWIO waveform and debug-mailbox block reader derived from Open Embedded Probe
// v0.0.58 OepSwioPhy.cpp and OepCh32Dm.cpp,
// Copyright (c) 2026 Open Embedded Probe. See license-oep.txt.
#include "Adafruit_DAP.h"

#if (defined(ARDUINO_ARCH_RP2040) && !defined(__riscv)) ||                     \
    (defined(ARDUINO_ARCH_CH32) && defined(CH32V20x))
#include "Adafruit_DAP_CH32_loader.h"

constexpr uint32_t Adafruit_DAP_CH32::BLOCK_READER[];
constexpr uint32_t Adafruit_DAP_CH32::FAST_READER[];
constexpr uint32_t Adafruit_DAP_CH32::RAM_WRITER[];
#endif

#if defined(ARDUINO_ARCH_RP2040) && !defined(__riscv)
#include <hardware/gpio.h>
#include <hardware/structs/sio.h>
#include <hardware/structs/systick.h>
#include <hardware/sync.h>
#include <string.h>

#define SWIO_FUNC(f) __not_in_flash_func(f)

namespace {
// SysTick is a 24-bit down counter at clk_sys on Arduino-Pico. All waveform
// helpers MUST be forced inline into the RAM functions: XIP stalls break SWIO.
const uint32_t TICK_MASK = 0xffffff;
__force_inline uint32_t ticks() { return (0u - systick_hw->cvr) & 0xffffff; }
__force_inline void waitUntil(uint32_t deadline) {
  while ((int32_t)((ticks() - deadline) << 8) < 0) {
  }
}
__force_inline void low(uint32_t mask) { sio_hw->gpio_clr = mask; }
__force_inline void high(uint32_t mask) { sio_hw->gpio_set = mask; }
__force_inline void drive(uint32_t mask) { sio_hw->gpio_oe_set = mask; }
__force_inline void release(uint32_t mask) { sio_hw->gpio_oe_clr = mask; }
__force_inline bool sample(uint32_t mask) {
  return (sio_hw->gpio_in & mask) != 0;
}
__force_inline uint32_t irqSave() { return save_and_disable_interrupts(); }
__force_inline void irqRestore(uint32_t saved) { restore_interrupts(saved); }
__force_inline void frameBegin() {}
uint32_t nanosecondsToTicks(uint32_t ns) {
  return ((uint64_t)ns * rp2040.f_cpu() + 999999999) / 1000000000;
}
void pinsInit(int swio, int nreset) {
  gpio_init(swio);
  gpio_set_drive_strength(swio, GPIO_DRIVE_STRENGTH_2MA);
  gpio_init(nreset);
}
void pinsRelease(int swio, int nreset) {
  gpio_set_dir(swio, GPIO_IN);
  gpio_disable_pulls(swio);
  if (nreset >= 0) {
    gpio_set_dir(nreset, GPIO_IN);
    gpio_disable_pulls(nreset);
  }
}
void resetAssert(int nreset) {
  gpio_put(nreset, 0);
  gpio_set_dir(nreset, GPIO_OUT);
}
void resetRelease(int nreset) { gpio_set_dir(nreset, GPIO_IN); }
bool swioPullUpRead(int swio) {
  gpio_pull_up(swio);
  delay(2);
  return gpio_get(swio);
}
} // namespace

#elif defined(ARDUINO_ARCH_CH32) && defined(CH32V20x)
#include "dap_config.h"
#include <string.h>

#define SWIO_FUNC(f) DAP_CONFIG_PERFORMANCE_ATTR __attribute__((noinline)) f
#ifndef __force_inline
#define __force_inline inline __attribute__((always_inline))
#endif

namespace {
// TIM4 is a free-running 16-bit up counter at the APB1 timer clock, reserved
// for SWIO timing.
const uint32_t TICK_MASK = 0xffff;
// SWIO is driven push-pull with 50 MHz edges, or released to input with the
// internal pull-up. drive() and release() rewrite the pin's whole CFGxR word,
// so frameBegin() captures the other pins' bits before each frame.
const uint32_t CFG_OUT_PP_50MHZ = 0x3;
GPIO_TypeDef *swioPort = nullptr, *resetPort = nullptr;
uint32_t resetMask = 0;
volatile uint32_t *swioConfig = nullptr;
uint32_t swioShift = 0;
uint32_t configDrive = 0, configRelease = 0;
uint32_t riseThreshold = 0; // timer ticks, see setRiseThreshold()
// The state above is shared, so the most recent begin() owns it.
Adafruit_DAP_CH32 *owner = nullptr;

__force_inline uint32_t ticks() { return TIM4->CNT; }
__force_inline void waitUntil(uint32_t deadline) {
  while ((int32_t)((ticks() - deadline) << 16) < 0) {
  }
}
__force_inline void low(uint32_t mask) { swioPort->BCR = mask; }
__force_inline void high(uint32_t mask) { swioPort->BSHR = mask; }
__force_inline void drive(uint32_t) { *swioConfig = configDrive; }
__force_inline void release(uint32_t) { *swioConfig = configRelease; }
__force_inline bool sample(uint32_t mask) {
  return (swioPort->INDR & mask) != 0;
}
// QingKe V4: the global interrupt enables live in CSR 0x800 (gintenr).
__force_inline uint32_t irqSave() {
  uint32_t saved;
  __asm volatile("csrrc %0, 0x800, %1" : "=r"(saved) : "r"(0x88));
  return saved;
}
__force_inline void irqRestore(uint32_t saved) {
  __asm volatile("csrs 0x800, %0" : : "r"(saved & 0x88));
}
__force_inline void frameBegin() {
  uint32_t others = *swioConfig & ~(0xfu << swioShift);
  configDrive = others | (CFG_OUT_PP_50MHZ << swioShift);
  configRelease = others | (DAP_CH32_CFG_IN_PULL << swioShift);
}
uint32_t nanosecondsToTicks(uint32_t ns) {
  RCC_ClocksTypeDef clocks;
  RCC_GetClocksFreq(&clocks);
  uint64_t hz = clocks.PCLK1_Frequency;
  if (RCC->CFGR0 & RCC_PPRE1) // APB1 prescaled: the timer clock is doubled
    hz *= 2;
  return (ns * hz + 999999999) / 1000000000;
}
bool validPin(int pin) {
  // Analog aliases (A0 = 0xC0...) are valid too, so ask the core.
  return pin >= 0 && digitalPinToPinName(pin) != NC;
}
void timerInit() {
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
  TIM4->CTLR1 = 0;
  TIM4->PSC = 0;
  TIM4->ATRLR = 0xffff;
  TIM4->SWEVGR = TIM_UG;
  TIM4->CTLR1 = TIM_CEN;
}
void pinsInit(int swio, int nreset) {
  pinMode(swio, INPUT); // enables the port clock
  pinMode(nreset, INPUT);
  swioPort = digitalPinToPort(swio);
  uint32_t pin = __builtin_ctz(digitalPinToBitMask(swio));
  swioConfig = (pin < 8) ? &swioPort->CFGLR : &swioPort->CFGHR;
  swioShift = (pin & 7) * 4;
  resetPort = digitalPinToPort(nreset);
  resetMask = digitalPinToBitMask(nreset);
}
void pinsRelease(int swio, int nreset) {
  if (swioPort)
    DAP_CONFIG_CH32_mode(swioPort, digitalPinToBitMask(swio),
                         DAP_CH32_CFG_IN_FLOAT);
  if (resetPort && nreset >= 0)
    DAP_CONFIG_CH32_mode(resetPort, resetMask, DAP_CH32_CFG_IN_FLOAT);
}
void resetAssert(int) {
  resetPort->BCR = resetMask;
  DAP_CONFIG_CH32_mode(resetPort, resetMask, DAP_CH32_CFG_OUT_OD);
}
void resetRelease(int) {
  DAP_CONFIG_CH32_mode(resetPort, resetMask, DAP_CH32_CFG_IN_FLOAT);
}
bool swioPullUpRead(int swio) {
  uint32_t mask = digitalPinToBitMask(swio);
  swioPort->BSHR = mask; // OUTDR high selects the pull-up
  DAP_CONFIG_CH32_mode(swioPort, mask, DAP_CH32_CFG_IN_PULL);
  delay(2);
  return (swioPort->INDR & mask) != 0;
}
} // namespace
#endif

#if (defined(ARDUINO_ARCH_RP2040) && !defined(__riscv)) ||                     \
    (defined(ARDUINO_ARCH_CH32) && defined(CH32V20x))
/** Create a disconnected CH32 programmer. */
Adafruit_DAP_CH32::Adafruit_DAP_CH32() {
  error_message = nullptr;
  perror_exit = nullptr;
  target_device = {};
}

#if defined(ARDUINO_ARCH_CH32)
/** Release the pins if this object still owns the shared SWIO state. */
Adafruit_DAP_CH32::~Adafruit_DAP_CH32() {
  if (owner == this) {
    releasePins();
    owner = nullptr;
  }
}
#endif

/** Initialize SWIO and an open-drain reset pin; both start released.
 * On a CH32V20x host this also takes over TIM4 for SWIO timing.
 * @param swio Host pin connected to target PA13/SWIO (RP2040: GPIO 0..29).
 * @param nreset Host pin connected to NRST (RP2040: GPIO 0..29), different
 * from swio.
 * @param handler Optional error notification; methods still return failure.
 * @return True when both pins are valid.
 */
bool Adafruit_DAP_CH32::begin(uint16_t swio, int16_t nreset,
                              ErrorHandler handler) {
  if (_begun)
    releasePins();
  _begun = _connected = _selected = _prepared = _loaderReady = false;
  perror_exit = handler;
  error_message = nullptr;
#if defined(ARDUINO_ARCH_CH32)
  if (owner && owner != this) {
    owner->releasePins();
    owner->_begun = owner->_connected = false;
    owner->_selected = owner->_prepared = owner->_loaderReady = false;
  }
  owner = nullptr;
  // Analog aliases name the same GPIO as a digital number, so compare names.
  if (!validPin(swio) || !validPin(nreset) ||
      digitalPinToPinName(swio) == digitalPinToPinName(nreset))
    return fail("CH32 requires separate SWIO and RESET pins");
  timerInit();
  _mask = digitalPinToBitMask(swio);
#else
  if (swio > 29 || nreset < 0 || nreset > 29 || swio == nreset)
    return fail("CH32 requires separate SWIO and RESET GPIOs 0..29");
  if (systick_hw->rvr != SYSTICK_RELOAD ||
      (systick_hw->csr & SYSTICK_ENABLED_CPU_CLOCK) !=
          SYSTICK_ENABLED_CPU_CLOCK)
    return fail("SWIO requires Arduino-Pico's CPU-clock SysTick timer");
  _mask = 1u << swio;
#endif
  _swio = swio;
  _reset = nreset;
  _timing = {nanosecondsToTicks(262),   nanosecondsToTicks(862),
             nanosecondsToTicks(262),   nanosecondsToTicks(131),
             nanosecondsToTicks(30),    nanosecondsToTicks(524),
             nanosecondsToTicks(100000)};
#if defined(ARDUINO_ARCH_CH32)
  riseThreshold = nanosecondsToTicks(_riseNanoseconds);
#endif
  pinsInit(_swio, _reset);
  releasePins();
#if defined(ARDUINO_ARCH_CH32)
  owner = this;
#endif
  _begun = true;
  return true;
}

/** Initialize through the common DAP API. SWCLK is unused and never driven.
 * @param swclk Unused clock pin.
 * @param swdio SWIO GPIO.
 * @param nreset Reset GPIO.
 * @param handler Optional error handler.
 * @return True on success.
 */
bool Adafruit_DAP_CH32::begin(int swclk, int swdio, int nreset,
                              ErrorHandler handler) {
  (void)swclk;
#if defined(ARDUINO_ARCH_CH32)
  if (!validPin(swdio) || !validPin(nreset)) {
    // begin() rejects a negative reset pin, and validPin() any SWIO pin
    // number the core does not know.
    return begin((uint16_t)UINT16_MAX, (int16_t)-1, handler);
  }
#else
  if (swdio < 0 || swdio > 29 || nreset < 0 || nreset > 29) {
    // Route invalid inputs through begin() too, to discard any prior session
    // and report the error consistently without truncating the pin numbers.
    return begin((uint16_t)30, (int16_t)-1, handler);
  }
#endif
  return begin((uint16_t)swdio, (int16_t)nreset, handler);
}

#if defined(ARDUINO_ARCH_CH32)
/** Set the SWIO read threshold. The host releases the line after its falling
 * edge and times the rise through its internal pull-up: a bit that reads high
 * again sooner than this is a 1. The default, 1140 ns, is the middle of the
 * 960..1320 ns range that read a Metro CH32V407 correctly over a 15 cm ribbon
 * with no external pull-up.
 * @param ns Threshold in nanoseconds.
 */
void Adafruit_DAP_CH32::setRiseThreshold(uint32_t ns) {
  _riseNanoseconds = ns;
  if (_begun)
    riseThreshold = nanosecondsToTicks(ns);
}
#endif

/** Release the programmer pins without ever driving RESET high. */
void Adafruit_DAP_CH32::releasePins() { pinsRelease(_swio, _reset); }

/** Record a failure and notify the optional callback. */
bool Adafruit_DAP_CH32::fail(const char *message) {
  error_message = (char *)message;
  _prepared = _loaderReady = false;
  if (perror_exit)
    perror_exit(message);
  return false;
}

// WCH SWIO frames are MSB first. A short low encodes one, a long low zero.
__force_inline uint32_t Adafruit_DAP_CH32::sendBits(uint32_t mask,
                                                    const Timing &timing,
                                                    uint64_t bits, int count,
                                                    uint32_t deadline) {
#if defined(ARDUINO_ARCH_CH32)
  // Every edge is chained from the previous deadline, so code time between a
  // pin write and a timer read does not stretch the phases. The chain starts
  // one idle-high period after the caller's timer read.
  deadline = (deadline + timing.high) & TICK_MASK;
#endif
  for (uint64_t bit = (uint64_t)1 << (count - 1); bit; bit >>= 1) {
    uint32_t width = timing.longLow;
    if (bits & bit)
      width = timing.shortLow;
    waitUntil(deadline);
    low(mask);
#if defined(ARDUINO_ARCH_CH32)
    waitUntil(deadline = (deadline + width) & TICK_MASK);
    high(mask);
    deadline = (deadline + timing.high) & TICK_MASK;
#else
    uint32_t fell = ticks();
    waitUntil((fell + width) & TICK_MASK);
    high(mask);
    deadline = (ticks() + timing.high) & TICK_MASK;
#endif
  }
  return deadline;
}

#if defined(ARDUINO_ARCH_CH32)
// A CH32 output overpowers a target holding the line low, so the recharge
// pulse used on the RP2040 would corrupt zeros. Instead the line is released
// to the internal pull-up and the bit is decoded from how long it takes to
// read high: a 1 rises early, a 0 is held low by the target first.
__force_inline int Adafruit_DAP_CH32::readBit(uint32_t mask,
                                              const Timing &timing,
                                              uint32_t &riseLeft) {
  uint32_t fell = ticks();
  low(mask);
  waitUntil((fell + timing.shortLow) & TICK_MASK);
  release(mask);
  high(mask); // input with pull-up
  while (!sample(mask)) {
    if (((ticks() - fell) & TICK_MASK) >= riseLeft)
      return 2;
  }
  uint32_t rise = (ticks() - fell) & TICK_MASK;
  drive(mask); // hold the line high until the next bit
  riseLeft = rise < riseLeft ? riseLeft - rise : 0;
  waitUntil((ticks() + timing.half) & TICK_MASK);
  return rise < riseThreshold;
}
#else
// Read turnaround includes a brief weak-drive recharge pulse, as in OEP.
__force_inline int Adafruit_DAP_CH32::readBit(uint32_t mask,
                                              const Timing &timing,
                                              uint32_t &riseLeft) {
  uint32_t deadline = ticks();
  low(mask);
  waitUntil(deadline = (deadline + timing.shortLow) & TICK_MASK);
  release(mask);
  high(mask);
  waitUntil(deadline = (deadline + timing.half) & TICK_MASK);
  drive(mask);
  waitUntil(deadline = (deadline + timing.recharge) & TICK_MASK);
  release(mask);
  waitUntil(deadline = (deadline + timing.half) & TICK_MASK);
  int value = sample(mask);
  if (!value) {
    waitUntil(deadline = (deadline + timing.zero) & TICK_MASK);
    drive(mask);
    waitUntil(deadline = (deadline + timing.recharge) & TICK_MASK);
    release(mask);
  }
  uint32_t started = ticks();
  do {
    if (sample(mask)) {
      drive(mask);
      uint32_t elapsed = (ticks() - started) & TICK_MASK;
      if (elapsed < riseLeft)
        riseLeft -= elapsed;
      else
        riseLeft = 0;
      waitUntil((ticks() + timing.half) & TICK_MASK);
      return value;
    }
  } while (((ticks() - started) & TICK_MASK) < riseLeft);
  return 2;
}
#endif

/** Send one WCH DMI register write from RAM with interrupts masked. */
void SWIO_FUNC(Adafruit_DAP_CH32::wireWrite)(uint8_t reg, uint32_t value) {
  const uint32_t mask = _mask;
  const Timing timing = _timing;
  uint32_t saved = irqSave();
  frameBegin();
  high(mask);
  drive(mask);
  uint64_t frame = ((uint64_t)1 << 40) | ((uint64_t)(reg & 0x7f) << 33) |
                   ((uint64_t)1 << 32) | value;
  waitUntil(sendBits(mask, timing, frame, 41, ticks()));
  irqRestore(saved);
  delayMicroseconds(8);
}

/** Read one WCH DMI register; SWIO has no parity, so callers confirm reads. */
bool SWIO_FUNC(Adafruit_DAP_CH32::wireRead)(uint8_t reg, uint32_t &value) {
  const uint32_t mask = _mask;
  const Timing timing = _timing;
  uint32_t saved = irqSave();
  frameBegin();
  high(mask);
  drive(mask);
  uint32_t result = 0;
  uint32_t riseLeft = _timing.riseTimeout;
  waitUntil(
      sendBits(mask, timing, (1u << 8) | ((reg & 0x7f) << 1), 9, ticks()));
  for (int bit = 0; bit < 32; bit++) {
    int decoded = readBit(mask, timing, riseLeft);
    if (decoded == 2) {
      release(_mask);
      irqRestore(saved);
      delayMicroseconds(8);
      return false;
    }
    result = (result << 1) | decoded;
  }
  irqRestore(saved);
  delayMicroseconds(8);
  value = result;
  return true;
}

/** Confirm a DMI value twice, separated by a different register read. */
bool Adafruit_DAP_CH32::readDmi(uint8_t reg, uint32_t &value) {
  uint32_t first = 0, second = 0, separator = 0;
  uint8_t other = DMSTATUS;
  if (reg == DMSTATUS)
    other = DMCONTROL;
  // Status can change between samples while a halt or command completes.
  // Re-read, without reissuing any command or target-memory write.
  for (int attempt = 0; attempt < 3; attempt++) {
    if (wireRead(reg, first) && wireRead(other, separator) &&
        wireRead(reg, second) && first == second) {
      value = second;
      return true;
    }
  }
  return fail("SWIO read did not agree");
}

/** Read a debug module register, confirmed by a second read.
 * @param reg Debug module register address (7 bits).
 * @param value Receives the register value; untouched on failure.
 * @return False when the two reads never agreed (see error_message).
 */
bool Adafruit_DAP_CH32::readDebugRegister(uint8_t reg, uint32_t &value) {
  return readDmi(reg, value);
}

/** Read a debug module register once. Use it where a read has side effects,
 * such as DATA0 while abstract command autoexec is on. SWIO has no parity, so
 * the value is not checked.
 * @param reg Debug module register address (7 bits).
 * @param value Receives the register value; untouched on failure.
 * @return False when the target did not answer.
 */
bool Adafruit_DAP_CH32::readDebugRegisterOnce(uint8_t reg, uint32_t &value) {
  if (!wireRead(reg, value))
    return fail("SWIO read got no answer");
  return true;
}

/** Write a debug module register. SWIO writes have no acknowledgement.
 * @param reg Debug module register address (7 bits).
 * @param value Value to write.
 */
void Adafruit_DAP_CH32::writeDebugRegister(uint8_t reg, uint32_t value) {
  wireWrite(reg, value);
}

/** Write a readable debug register and confirm it before executing code. */
bool Adafruit_DAP_CH32::writeDmiChecked(uint8_t reg, uint32_t value) {
  wireWrite(reg, value);
  uint32_t back;
  if (!readDmi(reg, back) || back != value)
    return fail("SWIO write did not verify");
  return true;
}

/** Reset the target, enable SWIO and halt its core. No flash is changed.
 * @param unused_clock Ignored; SWIO uses fixed pulse widths, not an SWD clock.
 * @return True when an authenticated halted debug module answers.
 */
bool Adafruit_DAP_CH32::targetConnect(uint32_t unused_clock) {
  (void)unused_clock;
  error_message = nullptr;
  _connected = _selected = _prepared = _loaderReady = false;
  target_device = {};
  if (!_begun)
    return fail("Call begin before connecting");
  resetAssert(_reset);
  delay(20);
  resetRelease(_reset);
  return haltCore();
}

/** Halt the core where it is running, without a reset, so a debugger sees
 * the program's state. No flash or core register is changed.
 * @return True when an authenticated halted debug module answers.
 */
bool Adafruit_DAP_CH32::targetAttach() {
  error_message = nullptr;
  _connected = _selected = _prepared = _loaderReady = false;
  target_device = {};
  if (!_begun)
    return fail("Call begin before connecting");
  return haltCore();
}

/** Enable SWIO, then halt the core and wait for the debug module. */
bool Adafruit_DAP_CH32::haltCore() {
  if (!swioPullUpRead(_swio))
    return fail("SWIO is held low");
  wireWrite(DMSHADOWCFGR, SWIO_CONFIG);
  wireWrite(DMCFGR, SWIO_CONFIG);
  wireWrite(DMSHADOWCFGR, SWIO_CONFIG);
  wireWrite(DMCFGR, SWIO_CONFIG);
  wireWrite(DMCONTROL, DM_ACTIVE);
  wireWrite(DMCONTROL, DM_ACTIVE);
  uint32_t config;
  if (!readDmi(DMCFGR, config) ||
      (config & SWIO_KEY_MASK) != (SWIO_CONFIG & SWIO_KEY_MASK))
    return fail("No WCH SWIO debug module");
  wireWrite(DMCONTROL, DM_ACTIVE | DM_HALT | DM_ACK_RESET);
  uint32_t started = millis();
  do {
    uint32_t status;
    if (!readDmi(DMSTATUS, status))
      return false;
    if ((status & 15) == 2 && (status & DM_AUTHENTICATED) &&
        (status & DM_ALL_HALTED)) {
      if (!writeDmiChecked(ABSTRACTAUTO, 0))
        return false;
      wireWrite(ABSTRACTCS, ABSTRACT_ERROR);
      _connected = waitAbstract();
      return _connected;
    }
  } while (millis() - started < DEBUG_TIMEOUT_MS);
  return fail("CH32 did not halt");
}

/** Wait for an abstract command, failing on a sticky error or timeout. */
bool Adafruit_DAP_CH32::waitAbstract(uint32_t timeout) {
  uint32_t started = millis();
  do {
    uint32_t status;
    if (!readDmi(ABSTRACTCS, status))
      return false;
    if (!(status & ABSTRACT_BUSY)) {
      if (!(status & ABSTRACT_ERROR))
        return true;
      wireWrite(ABSTRACTCS, ABSTRACT_ERROR);
      return fail("RISC-V abstract command failed");
    }
  } while (millis() - started < timeout);
  return fail("RISC-V abstract command timed out");
}

/** Read a core register over two distinct DATA0 sentinels. */
bool Adafruit_DAP_CH32::readRegister(uint16_t reg, uint32_t &value) {
  uint32_t first, second;
  wireWrite(DATA0, 0);
  wireWrite(COMMAND, COMMAND_READ | reg);
  if (!waitAbstract() || !readDmi(DATA0, first))
    return false;
  wireWrite(DATA0, UINT32_MAX);
  wireWrite(COMMAND, COMMAND_READ | reg);
  if (!waitAbstract() || !readDmi(DATA0, second))
    return false;
  if (first != second)
    return fail("Core register read did not agree");
  value = second;
  return true;
}

/** Set a core register and verify it before using it as an address or value. */
bool Adafruit_DAP_CH32::writeRegister(uint16_t reg, uint32_t value) {
  if (!writeDmiChecked(DATA0, value))
    return false;
  wireWrite(COMMAND, COMMAND_WRITE | reg);
  uint32_t back;
  if (!waitAbstract() || !readRegister(reg, back))
    return false;
  if (back != value)
    return fail("Core register write did not verify");
  return true;
}

/** Read an aligned target memory word through a verified program buffer. */
bool Adafruit_DAP_CH32::readWord(uint32_t address, uint32_t &value) {
  if (address % 4)
    return fail("Unaligned memory read");
  if (!writeRegister(REG_S0, address) ||
      !writeDmiChecked(PROGBUF0, LOAD_WORD) ||
      !writeDmiChecked(PROGBUF1, ADVANCE_ADDRESS) ||
      !writeDmiChecked(PROGBUF2, BREAKPOINT))
    return false;
  wireWrite(COMMAND, COMMAND_EXECUTE);
  uint32_t next;
  if (!waitAbstract() || !readRegister(REG_S0, next))
    return false;
  // SWIO has no acknowledgement: a lost execute command must not return the
  // previous load's value as though it came from this address.
  if (next != address + 4)
    return fail("Target memory read did not execute once");
  return readRegister(REG_S1, value);
}

/** Store an aligned target word exactly once; never blindly retry MMIO writes.
 */
bool Adafruit_DAP_CH32::writeWord(uint32_t address, uint32_t value) {
  if (address % 4)
    return fail("Unaligned memory write");
  if (!writeRegister(REG_S0, address) || !writeRegister(REG_S1, value) ||
      !writeDmiChecked(PROGBUF0, STORE_WORD) ||
      !writeDmiChecked(PROGBUF1, ADVANCE_ADDRESS) ||
      !writeDmiChecked(PROGBUF2, BREAKPOINT))
    return false;
  wireWrite(COMMAND, COMMAND_EXECUTE);
  uint32_t next;
  if (!waitAbstract() || !readRegister(REG_S0, next))
    return false;
  if (next != address + 4)
    return fail("Target memory write did not execute once");
  return true;
}

/** Prepare a checked debug-mailbox program once for a block of memory accesses.
 * DATA0 carries the data and DATA1 carries the next target address. Autoexec
 * stays disabled: each word runs only after an explicit execute command.
 */
bool Adafruit_DAP_CH32::loadBlock(const uint32_t *program, uint32_t words,
                                  uint32_t address) {
  uint32_t info, capabilities;
  if (!writeDmiChecked(ABSTRACTAUTO, 0) || !readDmi(HARTINFO, info) ||
      !readDmi(ABSTRACTCS, capabilities))
    return false;
  if (((capabilities >> PROGBUF_SIZE_SHIFT) & PROGBUF_SIZE_MASK) < words)
    return fail("CH32 debug program buffer is too small");

  // WCH maps the debug module's DATA registers into this target address window.
  uint32_t mailbox = DATA_WINDOW_BASE | (info & DATA_ADDRESS_MASK);
  if (!writeRegister(REG_A0, mailbox) || !writeRegister(REG_A1, mailbox + 4))
    return false;
  for (uint32_t i = 0; i < words; i++) {
    if (!writeDmiChecked(PROGBUF0 + i, program[i]))
      return false;
  }
  return writeDmiChecked(DATA1, address);
}

/** Read target memory with one SWIO read per word. Each DATA0 read runs the
 * reader again (abstract command autoexec), so the words are not confirmed one
 * by one. Instead the reader adds every word to a2, and the run is accepted
 * only if a2 matches the sum of the words received, DATA1 ends one word past
 * the block, and no abstract command failed. Uses s0, s1, a0, a1 and a2.
 * @param addr Word-aligned target address.
 * @param data Receives size bytes.
 * @param size Byte count, a multiple of 4.
 * @return False on any failed check (see error_message); data is then
 * incomplete and the caller can fall back to dap_read_block().
 */
bool Adafruit_DAP_CH32::readMemoryFast(uint32_t addr, uint8_t *data,
                                       uint32_t size) {
  if (!_selected || addr % 4 || size % 4 || (!data && size) ||
      size > UINT32_MAX - addr)
    return fail("Invalid CH32 fast memory read");
  if (!size)
    return true;
  if (!loadBlock(FAST_READER, sizeof(FAST_READER) / sizeof(uint32_t), addr) ||
      !writeRegister(REG_A2, 0))
    return false;
  // The first run loads word 0. With autoexec on, reading word n runs the
  // reader for word n + 1; autoexec goes off before the last word, so the
  // reader never loads past the block.
  wireWrite(COMMAND, COMMAND_EXECUTE);
  if (!waitAbstract())
    return false;
  uint32_t words = size / 4, sum = 0, word;
  if (words > 1)
    wireWrite(ABSTRACTAUTO, AUTOEXEC_DATA0);
  for (uint32_t i = 0; i < words; i++) {
    if (i == words - 1) {
      // SWIO writes are not acknowledged: confirm autoexec is off before the
      // last read, or that read would load past the block.
      if (!writeDmiChecked(ABSTRACTAUTO, 0) || !readDmi(DATA0, word))
        return false;
    } else if (!wireRead(DATA0, word)) {
      writeDmiChecked(ABSTRACTAUTO, 0);
      return fail("SWIO read got no answer");
    }
    memcpy(data + i * 4, &word, 4);
    sum += word;
  }
  uint32_t next, targetSum;
  if (!waitAbstract() || !readDmi(DATA1, next) ||
      !readRegister(REG_A2, targetSum))
    return false;
  if (next != addr + size)
    return fail("CH32 fast read did not run once per word");
  if (targetSum != sum)
    return fail("CH32 fast read checksum mismatch");
  return true;
}

/** Return this driver's common DAP type identifier. */
uint32_t Adafruit_DAP_CH32::getTypeID() { return DAP_TYPEID_CH32; }

/** Identify a supported 992 KiB Metro target before allowing flash changes.
 * @param id Receives the complete chip identifier, including revision.
 * @return True for CH32V407RET or CH32V467RET.
 */
bool Adafruit_DAP_CH32::select(uint32_t *id) {
  // Reinstall the RAM loader on the next flash call: target SRAM may have
  // changed since the last one.
  _selected = _prepared = _loaderReady = false;
  if (!_connected || !id)
    return fail("Invalid selection request");
  if (!readWord(CHIP_ID, *id))
    return false;
  const char *name;
  switch (*id & CHIP_ID_MASK) {
  case CHIP_407R:
    name = "CH32V407RET";
    break;
  case CHIP_467R:
    name = "CH32V467RET";
    break;
  default:
    return fail("Unsupported CH32 chip ID");
  }
  target_device = {*id, name, FLASH_SIZE, FLASH_SIZE / PAGESIZE};
  _selected = true;
  return true;
}

/** Reset and release the target after programming (also after a failure). */
bool Adafruit_DAP_CH32::dap_reset_target() {
  if (!_begun)
    return fail("Call begin before resetting");
  _connected = _selected = _prepared = _loaderReady = false;
  // Clear halt request before the physical reset; reset also relocks flash.
  wireWrite(ABSTRACTAUTO, 0);
  wireWrite(DMCONTROL, DM_ACTIVE);
  resetAssert(_reset);
  delay(20);
  releasePins();
  return true;
}

/** Restart the target, discard the programming session, and release its pins.
 */
void Adafruit_DAP_CH32::deselect() { dap_reset_target(); }

/** Release pins. Use deselect() first to restart a halted target. */
bool Adafruit_DAP_CH32::dap_disconnect() {
  if (_begun)
    releasePins();
  _connected = _selected = _prepared = _loaderReady = false;
  return true;
}

/** Read target memory without requiring word alignment in the caller's buffer.
 * @param addr Target memory address (physical or code alias).
 * @param data Destination buffer.
 * @param size Number of bytes.
 * @return True when every read completed.
 */
bool Adafruit_DAP_CH32::dap_read_block(uint32_t addr, uint8_t *data, int size) {
  if (!_selected || size < 0 || (!data && size) ||
      (uint32_t)size > UINT32_MAX - addr)
    return fail("Invalid CH32 memory read");
  if (!size)
    return true;
  uint32_t aligned = addr - addr % 4;
  if (!loadBlock(BLOCK_READER, sizeof(BLOCK_READER) / sizeof(uint32_t),
                 aligned))
    return false;
  while (size) {
    wireWrite(COMMAND, COMMAND_EXECUTE);
    uint32_t next, word;
    if (!waitAbstract() || !readDmi(DATA1, next))
      return false;
    // Confirm the load ran once before accepting its mailbox value. Reading
    // DATA0 twice does not execute another load or touch the next address.
    if (next != aligned + 4)
      return fail("CH32 block read did not advance once");
    if (!readDmi(DATA0, word))
      return false;
    uint32_t count = min((uint32_t)size, 4 - addr % 4);
    memcpy(data, (uint8_t *)&word + addr % 4, count);
    data += count;
    addr += count;
    size -= count;
    aligned += 4;
  }
  return true;
}

/** Validate a code-flash range and normalize its zero-based alias. */
bool Adafruit_DAP_CH32::flashAddress(uint32_t &address, uint32_t size) {
  if (address < FLASH_SIZE)
    address += FLASH_BASE;
  if (!_selected || !size || address < FLASH_BASE ||
      address >= FLASH_BASE + FLASH_SIZE ||
      size > FLASH_BASE + FLASH_SIZE - address)
    return fail("Invalid CH32 flash range");
  return true;
}

/** Wait for both flash busy bits, then check write-protection errors. */
bool Adafruit_DAP_CH32::flashWait() {
  uint32_t started = millis();
  do {
    uint32_t status;
    if (!readWord(FLASH_STATR, status))
      return false;
    if (!(status & FLASH_BUSY)) {
      if (status & FLASH_WRITE_ERROR)
        return fail("CH32 flash is write protected");
      return true;
    }
  } while (millis() - started < FLASH_TIMEOUT_MS);
  return fail("CH32 flash operation timed out");
}

/** Unlock normal and page programming; leave option bytes untouched. */
bool Adafruit_DAP_CH32::flashUnlock() {
  uint32_t control;
  if (!readWord(FLASH_CTLR, control))
    return false;
  // Preserve the flash access clock and enhanced-read setting.
  _flashSettings = control & FLASH_SETTINGS_MASK;
  if (control & FLASH_LOCK) {
    if (!writeWord(FLASH_KEYR, FLASH_KEY1) ||
        !writeWord(FLASH_KEYR, FLASH_KEY2))
      return false;
  }
  if (control & FLASH_FAST_LOCK) {
    if (!writeWord(FLASH_MODEKEYR, FLASH_KEY1) ||
        !writeWord(FLASH_MODEKEYR, FLASH_KEY2))
      return false;
  }
  if (!readWord(FLASH_CTLR, control))
    return false;
  if (control & (FLASH_LOCK | FLASH_FAST_LOCK))
    return fail("CH32 flash stayed locked");
  return writeWord(FLASH_STATR, FLASH_WRITE_ERROR | FLASH_EOP);
}

/** Relock both flash programming paths. */
bool Adafruit_DAP_CH32::flashLock() {
  return writeWord(FLASH_CTLR, _flashSettings | FLASH_LOCK | FLASH_FAST_LOCK);
}

/** Erase whole 4 KiB sectors in the explicitly requested range. */
bool Adafruit_DAP_CH32::eraseRange(uint32_t address, uint32_t size) {
  if (!flashUnlock())
    return false;
  bool ok = true;
  for (uint32_t offset = 0; offset < size && ok; offset += ERASE_SIZE) {
    ok = flashWait() &&
         writeWord(FLASH_CTLR, _flashSettings | FLASH_SECTOR_ERASE) &&
         writeWord(FLASH_ADDR, address + offset) &&
         writeWord(FLASH_CTLR,
                   _flashSettings | FLASH_SECTOR_ERASE | FLASH_START) &&
         flashWait() && writeWord(FLASH_CTLR, _flashSettings);
  }
  bool locked = flashLock();
  return ok && locked;
}

/** Erase all code flash. This does not erase or change option bytes. */
void Adafruit_DAP_CH32::erase() {
  _prepared = false;
  uint32_t address = FLASH_BASE;
  if (flashAddress(address, FLASH_SIZE))
    eraseRange(address, FLASH_SIZE);
}

/** Erase the sectors for an image and prepare sequential page writes.
 * @param addr Sector-aligned code address; zero-based alias is accepted.
 * @param size Image length. Its final sector is erased in full.
 * @return Normalized physical address, or UINT32_MAX on failure.
 */
uint32_t Adafruit_DAP_CH32::program_start(uint32_t addr, uint32_t size) {
  _prepared = false;
  if (!flashAddress(addr, size))
    return UINT32_MAX;
  if (addr % ERASE_SIZE) {
    fail("Image must start on a 4 KiB sector boundary");
    return UINT32_MAX;
  }
  uint32_t eraseSize = ((size + ERASE_SIZE - 1) / ERASE_SIZE) * ERASE_SIZE;
  if (!eraseRange(addr, eraseSize))
    return UINT32_MAX;
  _next = addr;
  // Keep the exact image limit; page padding is generated by programFlash(),
  // never accepted as additional caller data.
  _end = addr + size;
  _prepared = true;
  return addr;
}

/** Stage words in reserved target SRAM. Never use this stream for MMIO/flash.
 * The caller must verify staged data before executing it or programming flash.
 */
bool Adafruit_DAP_CH32::writeRAM(uint32_t address, const uint8_t *data,
                                 uint32_t size) {
  if (!size || size % 4 || address % 4 || address < LOADER_BASE ||
      address >= LOADER_BUFFER + PAGESIZE ||
      size > LOADER_BUFFER + PAGESIZE - address)
    return fail("Invalid loader SRAM range");
  if (!writeRegister(REG_A3, address + size) ||
      !loadBlock(RAM_WRITER, sizeof(RAM_WRITER) / 4, address))
    return false;
  for (uint32_t offset = 0; offset < size; offset += 4) {
    uint32_t word;
    memcpy(&word, data + offset, 4);
    wireWrite(DATA0, word);
    wireWrite(COMMAND, COMMAND_EXECUTE);
  }
  uint32_t next;
  if (!waitAbstract() || !readDmi(DATA1, next))
    return false;
  if (next != address + size)
    return fail("CH32 SRAM stream did not finish");
  return true;
}

/** Install the RAM helper once per connection and verify every instruction. */
bool Adafruit_DAP_CH32::prepareLoader() {
  if (_loaderReady)
    return true;
  static_assert(sizeof(ch32_loader) <= LOADER_BUFFER - LOADER_BASE,
                "CH32 loader overlaps its data buffer");
  if (!writeRAM(LOADER_BASE, (const uint8_t *)ch32_loader, sizeof(ch32_loader)))
    return false;
  uint8_t back[PAGESIZE];
  for (uint32_t offset = 0; offset < sizeof(ch32_loader);
       offset += sizeof(back)) {
    uint32_t count = min((uint32_t)sizeof(back), sizeof(ch32_loader) - offset);
    if (!dap_read_block(LOADER_BASE + offset, back, count))
      return false;
    if (memcmp(back, (const uint8_t *)ch32_loader + offset, count))
      return fail("CH32 RAM loader did not verify");
  }
  _loaderReady = true;
  return true;
}

/** Execute a verified RAM helper; the return cookie detects a lost command. */
bool Adafruit_DAP_CH32::runLoader(uint32_t operation, uint32_t address,
                                  uint32_t size, uint32_t expected,
                                  uint32_t &result) {
  if (!prepareLoader() || !writeRegister(REG_SP, LOADER_STACK) ||
      !writeRegister(REG_A0, operation) || !writeRegister(REG_A1, address) ||
      !writeRegister(REG_A2, size) || !writeRegister(REG_A3, expected) ||
      !writeRegister(REG_A4, LOADER_BASE) ||
      !writeDmiChecked(PROGBUF0, FENCE_I) ||
      !writeDmiChecked(PROGBUF1, CALL_A4) ||
      !writeDmiChecked(PROGBUF2, BREAKPOINT))
    return false;
  wireWrite(COMMAND, COMMAND_EXECUTE);
  uint32_t done;
  if (!waitAbstract(LOADER_TIMEOUT_MS) || !readRegister(REG_A1, done) ||
      !readRegister(REG_A0, result))
    return false;
  if (done != LOADER_DONE)
    return fail("CH32 RAM loader did not complete");
  return true;
}

/** Program a page from checked SRAM and verify its CRC on the target. */
bool Adafruit_DAP_CH32::programPage(uint32_t address, const uint8_t *data) {
  if (!prepareLoader() || !writeRAM(LOADER_BUFFER, data, PAGESIZE))
    return false;
  Adafruit_DAP_CRC32 crc;
  crc.add(data, PAGESIZE);
  uint32_t result;
  if (!runLoader(1, address, PAGESIZE, crc.get(), result))
    return false;
  if (result == 2)
    return fail("CH32 SRAM page CRC mismatch");
  if (result == 3)
    return fail("CH32 RAM flash operation failed or timed out");
  if (result == 4)
    return fail("CH32 flash CRC mismatch");
  if (result)
    return fail("CH32 RAM loader rejected the page");
  return true;
}

/** Program consecutive pages with target-side CRC, optionally read them back.
 * @param addr Next address in the prepared image range.
 * @param buf Source bytes; memory-mapped Pico flash arrays are supported.
 * @param size Byte count. Only the final page may be partial (padded with
 * 0xff).
 * @param do_verify Compare every programmed byte, including final-page padding.
 * @return True on complete success. Any failure invalidates the session.
 */
bool Adafruit_DAP_CH32::programFlash(uint32_t addr, const uint8_t *buf,
                                     uint32_t size, bool do_verify) {
  if (!flashAddress(addr, size))
    return false;
  if (!_prepared || !buf || addr != _next || size > _end - _next ||
      (size % PAGESIZE && size != _end - _next))
    return fail("Write must follow the prepared CH32 image range");
  if (!flashUnlock())
    return false;
  bool ok = true;
  uint8_t page[PAGESIZE];
  for (uint32_t offset = 0; offset < size && ok; offset += PAGESIZE) {
    uint32_t count = min(PAGESIZE, size - offset);
    memset(page, 0xff, sizeof(page));
    memcpy(page, buf + offset, count);
    ok = programPage(addr + offset, page);
    if (ok && do_verify)
      ok = verifyFlash(addr + offset, page, PAGESIZE);
  }
  bool locked = flashLock();
  if (!ok || !locked) {
    _prepared = false;
    return false;
  }
  _next += size;
  if (_next == _end)
    _prepared = false;
  return true;
}

/** Common DAP programming entry point; errors remain in error_message. */
void Adafruit_DAP_CH32::programBlock(uint32_t addr, const uint8_t *buf,
                                     uint32_t size) {
  programFlash(addr, buf, size, true);
}

/** Compare a flash range byte for byte with a source buffer.
 * @param addr Code address (physical or zero-based).
 * @param buf Expected bytes.
 * @param size Byte count.
 * @return True only when all bytes match.
 */
bool Adafruit_DAP_CH32::verifyFlash(uint32_t addr, const uint8_t *buf,
                                    uint32_t size) {
  if (!flashAddress(addr, size) || !buf)
    return false;
  uint8_t back[PAGESIZE];
  for (uint32_t offset = 0; offset < size; offset += sizeof(back)) {
    uint32_t count = min((uint32_t)sizeof(back), size - offset);
    if (!dap_read_block(addr + offset, back, count))
      return false;
    if (memcmp(back, buf + offset, count))
      return fail("CH32 flash readback mismatch");
  }
  return true;
}

/** Compute IEEE CRC32 on the target without streaming flash over SWIO.
 * @param addr Code-flash address.
 * @param size Number of bytes.
 * @return CRC32 on success; zero on error (see error_message).
 */
uint32_t Adafruit_DAP_CH32::computeFlashCRC32(uint32_t addr, uint32_t size) {
  if (!flashAddress(addr, size))
    return 0;
  uint32_t result;
  if (!runLoader(0, addr, size, 0, result))
    return 0;
  return result;
}

/** Option-byte changes are intentionally unsupported. */
bool Adafruit_DAP_CH32::protectBoot() {
  return fail("CH32 option-byte changes are unsupported");
}
/** Option-byte changes are intentionally unsupported. */
bool Adafruit_DAP_CH32::unprotectBoot() {
  return fail("CH32 option-byte changes are unsupported");
}
#endif

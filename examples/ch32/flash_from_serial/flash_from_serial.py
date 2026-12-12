#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 Adafruit Industries
"""Stream a firmware image to flash_from_serial.ino on a QT Py CH32V203.

Commands:
  flash_from_serial.py identify <tty>
      Print the target chip ID. Erases nothing.

  flash_from_serial.py dry-run <image.uf2|image.bin> [--address HEX]
      Parse the image and print its address, size and CRC32. No serial port.

  flash_from_serial.py flash <tty> <image.uf2|image.bin>
      (--expect CHIP | --any-chip) [--address HEX]
      Program the target. CHIP is CH32V407RET or CH32V467RET. Before any
      erase, the script sends I and exits 2 if the target is a different chip.
      --any-chip skips that check.

A .uf2 image is flattened to one contiguous image starting at its lowest block
address. A .bin image starts at 0x08010000. --address overrides either. A
zero-based address below 0x08000000 gets the flash base added, so both forms
reach the same flash.

Protocol (see flash_from_serial.ino). Each reply is one line:
  host: I                                      sketch: ID <chip> <id_hex>
  host: P <address_hex> <size_dec> <crc32_hex> sketch: OK <chip>
        (the OK reply waits for the sector erase, so the host allows extra time)
  host: one page of up to 256 bytes            sketch: K (once per page)
  after the last page                          sketch: DONE <ms>
  any step                                     sketch: ERR <message>
"""

import argparse
import struct
import sys
import time
import zlib
from typing import NamedTuple

FLASH_BASE = 0x08000000
FLASH_SIZE = 992 * 1024
SECTOR_SIZE = 4096
PAGE_SIZE = 256
DEFAULT_BIN_ADDRESS = 0x08010000
PROGRESS_EVERY_PAGES = 64
SERIAL_TIMEOUT_S = 5
# The final flash CRC check takes about 5 s for a full 992 KiB image.
DONE_TIMEOUT_S = 15
# Conservative time for one 4 KiB sector erase, added to the OK reply timeout.
ERASE_SECONDS_PER_SECTOR = 0.05
BAUD_RATE = 115200  # Ignored by USB CDC; pyserial still wants a value.
CHIP_NAMES = ("CH32V407RET", "CH32V467RET")

UF2_BLOCK_SIZE = 512
UF2_HEADER_SIZE = 32
UF2_PAYLOAD_MAX = 476  # Data bytes per UF2 block.
UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_NOT_MAIN_FLASH = 0x00000001  # Block is not for main flash: skip it.


class Firmware(NamedTuple):
    """A flat image ready to send: its flash address, bytes and CRC32."""

    address: int
    data: bytes
    crc32: int


class ChipMismatch(Exception):
    """The target chip is not the one the caller expected."""


def parse_address(text):
    """Parse a hex address for argparse. Negative values are rejected."""
    try:
        value = int(text, 16)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not a hex address: {text!r}")
    if value < 0:
        raise argparse.ArgumentTypeError(f"address must not be negative: {text}")
    return value


def load_uf2(data):
    """Return (lowest_block_address, flat_image_bytes) for UF2 file bytes."""
    blocks = {}
    seen_block_numbers = set()
    expected_block_count = None
    for block_offset in range(0, len(data), UF2_BLOCK_SIZE):
        block = data[block_offset:block_offset + UF2_BLOCK_SIZE]
        if len(block) != UF2_BLOCK_SIZE:
            raise ValueError("UF2 file ends in a partial block")
        (
            magic0,
            magic1,
            flags,
            target_address,
            payload_size,
            block_number,
            block_count,
        ) = struct.unpack_from("<IIIIIII", block, 0)
        magic_end = struct.unpack_from("<I", block, UF2_BLOCK_SIZE - 4)[0]
        if (magic0, magic1, magic_end) != (
            UF2_MAGIC_START0,
            UF2_MAGIC_START1,
            UF2_MAGIC_END,
        ):
            raise ValueError(f"bad UF2 magic at offset {block_offset:#x}")
        if payload_size > UF2_PAYLOAD_MAX:
            raise ValueError(f"UF2 payload too large at offset {block_offset:#x}")
        if expected_block_count is None:
            expected_block_count = block_count
        if block_count != expected_block_count or block_number >= block_count:
            raise ValueError(f"bad UF2 block number at offset {block_offset:#x}")
        if block_number in seen_block_numbers:
            raise ValueError(f"UF2 block {block_number} appears twice")
        seen_block_numbers.add(block_number)
        if flags & UF2_FLAG_NOT_MAIN_FLASH:
            continue
        blocks[target_address] = block[
            UF2_HEADER_SIZE:UF2_HEADER_SIZE + payload_size
        ]
    if not blocks:
        raise ValueError("UF2 file has no blocks")
    if len(seen_block_numbers) != expected_block_count:
        raise ValueError(
            f"UF2 file has {len(seen_block_numbers)} of its "
            f"{expected_block_count} blocks"
        )
    base_address = min(blocks)
    end_address = max(address + len(chunk) for address, chunk in blocks.items())
    # Check the span before building the image, so a bad file cannot ask for
    # gigabytes of memory.
    if end_address - base_address > FLASH_SIZE:
        raise ValueError("UF2 blocks span more than the code flash")
    image = bytearray(b"\xff" * (end_address - base_address))
    for address, chunk in blocks.items():
        start = address - base_address
        image[start:start + len(chunk)] = chunk
    return base_address, bytes(image)


def normalize_address(address):
    """Return the physical flash address for a physical or zero-based address."""
    if address < FLASH_BASE:
        return address + FLASH_BASE
    return address


def load_firmware(path, address_override):
    """Read a .uf2 or .bin file and return its Firmware."""
    with open(path, "rb") as image_file:
        file_bytes = image_file.read()
    if path.lower().endswith(".uf2"):
        address, data = load_uf2(file_bytes)
    else:
        address, data = DEFAULT_BIN_ADDRESS, file_bytes
    if address_override is not None:
        address = address_override
    address = normalize_address(address)
    if address % SECTOR_SIZE:
        raise ValueError(f"image address {address:#x} is not on a 4 KiB sector boundary")
    if not data:
        raise ValueError("image is empty")
    if address + len(data) > FLASH_BASE + FLASH_SIZE:
        raise ValueError(
            f"image {address:#x}..{address + len(data):#x} is outside code flash"
        )
    return Firmware(address, data, zlib.crc32(data) & 0xFFFFFFFF)


def open_port(port_name):
    """Open the USB serial port, or explain how to install pyserial."""
    try:
        import serial
    except ImportError:
        raise OSError("pyserial is missing: pip install pyserial")
    return serial.Serial(
        port_name,
        BAUD_RATE,
        timeout=SERIAL_TIMEOUT_S,
        write_timeout=SERIAL_TIMEOUT_S,
    )


def read_reply(ser, expected_prefix):
    """Read lines until one starts with expected_prefix. ERR raises."""
    while True:
        raw_line = ser.readline()
        if not raw_line:
            raise TimeoutError("no reply from sketch")
        line = raw_line.decode("ascii", errors="replace").strip()
        if line.startswith("ERR"):
            raise RuntimeError(line)
        if line.startswith(expected_prefix):
            return line
        # Other lines, such as the banner, are skipped.


def identify(ser):
    """Send I and return the ID reply line. Erases nothing on the target."""
    ser.write(b"I\n")
    return read_reply(ser, "ID")


def chip_from_identify_reply(reply):
    """Return the chip name from an ID reply line."""
    fields = reply.split()
    if len(fields) < 2:
        raise RuntimeError(f"unexpected identify reply: {reply}")
    return fields[1]


def run_identify(port_name):
    """Implement the identify command. Return the process exit status."""
    try:
        with open_port(port_name) as ser:
            ser.reset_input_buffer()
            print(identify(ser))
    except (RuntimeError, TimeoutError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    return 0


def flash(port_name, firmware, expected_chip):
    """Send the image. expected_chip is None when --any-chip was given."""
    sector_count = -(-len(firmware.data) // SECTOR_SIZE)
    erase_timeout_s = SERIAL_TIMEOUT_S + sector_count * ERASE_SECONDS_PER_SECTOR
    page_count = -(-len(firmware.data) // PAGE_SIZE)
    with open_port(port_name) as ser:
        ser.reset_input_buffer()
        if expected_chip is not None:
            # Check the chip before P, because P erases the image's sectors.
            chip = chip_from_identify_reply(identify(ser))
            if chip != expected_chip:
                raise ChipMismatch(
                    f"target is {chip}, expected {expected_chip}; nothing erased"
                )
            print(f"target {chip} matches --expect {expected_chip}")
        header = (
            f"P {firmware.address:x} {len(firmware.data)} {firmware.crc32:08x}\n"
        )
        ser.write(header.encode("ascii"))
        ser.timeout = erase_timeout_s
        print(f"{read_reply(ser, 'OK')}  (erase allowance {erase_timeout_s:.1f} s)")
        ser.timeout = SERIAL_TIMEOUT_S
        for page_index in range(page_count):
            start = page_index * PAGE_SIZE
            ser.write(firmware.data[start:start + PAGE_SIZE])
            read_reply(ser, "K")
            pages_done = page_index + 1
            if pages_done % PROGRESS_EVERY_PAGES == 0 or pages_done == page_count:
                sent = min(pages_done * PAGE_SIZE, len(firmware.data))
                print(
                    f"  {pages_done}/{page_count} pages ({sent} of "
                    f"{len(firmware.data)} bytes)",
                    flush=True,
                )
        ser.timeout = DONE_TIMEOUT_S
        print(read_reply(ser, "DONE"))


def run_flash(port_name, firmware, expected_chip):
    """Implement the flash command. Return the process exit status."""
    started_s = time.monotonic()
    try:
        flash(port_name, firmware, expected_chip)
    except ChipMismatch as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    except (RuntimeError, TimeoutError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    print(f"finished in {time.monotonic() - started_s:.1f} s")
    return 0


def build_parser():
    """Describe the three commands and their options."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    commands = parser.add_subparsers(dest="command", required=True)

    identify_parser = commands.add_parser(
        "identify", help="print the target chip ID; erases nothing"
    )
    identify_parser.add_argument("port", help="serial port, e.g. /dev/cu.usbmodem1101")

    dry_run_parser = commands.add_parser(
        "dry-run", help="parse the image and print address, size and CRC32"
    )
    dry_run_parser.add_argument("image", help=".uf2 or .bin firmware image")
    dry_run_parser.add_argument(
        "--address", type=parse_address, help="hex start address (optional)"
    )

    flash_parser = commands.add_parser(
        "flash", help="program the target over the serial port"
    )
    flash_parser.add_argument("port", help="serial port, e.g. /dev/cu.usbmodem1101")
    flash_parser.add_argument("image", help=".uf2 or .bin firmware image")
    flash_parser.add_argument(
        "--address", type=parse_address, help="hex start address (optional)"
    )
    chip_group = flash_parser.add_mutually_exclusive_group(required=True)
    chip_group.add_argument(
        "--expect",
        choices=CHIP_NAMES,
        help="stop with exit 2 unless the target is this chip",
    )
    chip_group.add_argument(
        "--any-chip", action="store_true", help="flash without checking the chip"
    )
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.command == "identify":
        return run_identify(args.port)

    try:
        firmware = load_firmware(args.image, args.address)
    except (OSError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    print(
        f"address {firmware.address:#010x}  size {len(firmware.data)} bytes  "
        f"crc32 {firmware.crc32:08x}"
    )
    if args.command == "dry-run":
        return 0
    expected_chip = args.expect  # None when --any-chip was given.
    return run_flash(args.port, firmware, expected_chip)


if __name__ == "__main__":
    sys.exit(main())

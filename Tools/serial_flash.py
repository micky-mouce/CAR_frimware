#!/usr/bin/env python3
"""C30D UART1 ISP. Default mode only shows the plan; never opens a port.

Uses pinned stm32loader 1.0.0 from the task-local tool cache.
Only sector 0 (16 KiB) is supported; no mass erase or protection changes.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import struct
import sys
from zoneinfo import ZoneInfo

CACHE = Path.home() / '.cache/c30d-tools/serial-loader-1.0.0'
ROOT = Path(__file__).resolve().parents[1]
ADDRESS = 0x08000000
SECTOR_SIZE = 16384


def check_image(path):
    data = path.read_bytes()
    if not 8 <= len(data) <= SECTOR_SIZE:
        raise ValueError('Only BIN firmware of 8..16384 bytes is supported')
    stack, reset = struct.unpack_from('<II', data)
    if not (0x20000000 < stack <= 0x20020000 and stack % 8 == 0):
        raise ValueError('Invalid STM32F407 SRAM stack pointer')
    if not (reset & 1 and ADDRESS <= (reset & ~1) < ADDRESS + len(data)):
        raise ValueError('Invalid application reset vector')
    return data


def program(boot, data, backup_dir):
    """Require two matching, saved sector backups before any erase."""
    backup_dir.mkdir(parents=True, exist_ok=False)
    copies = []
    for n in (1, 2):
        original = bytes(boot.read_memory_data(ADDRESS, SECTOR_SIZE))
        if len(original) != SECTOR_SIZE:
            raise RuntimeError('Incomplete backup; no erase attempted')
        (backup_dir / f'sector0-read{n}.bin').write_bytes(original)
        copies.append(original)
    if copies[0] != copies[1]:
        raise RuntimeError('Backup mismatch; no erase attempted')
    record = {'address': hex(ADDRESS), 'sector': 0,
              'backup_sha256': hashlib.sha256(copies[0]).hexdigest(),
              'firmware_sha256': hashlib.sha256(data).hexdigest(),
              'verified': False}
    metadata = backup_dir / 'metadata.json'
    metadata.write_text(json.dumps(record, indent=2) + '\n')
    print(f'Sector 0 backup saved: {backup_dir}', flush=True)
    boot.erase_memory([0])
    boot.write_memory_data(ADDRESS, data)
    actual = bytes(boot.read_memory_data(ADDRESS, len(data)))
    if actual != data:
        raise RuntimeError('Write verification failed; application not started')
    record['verified'] = True
    metadata.write_text(json.dumps(record, indent=2) + '\n')
    print('PASS: written and verified', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--list', action='store_true', help='List ports without opening them')
    mode.add_argument('--probe', action='store_true', help='Reset into ISP and identify; no erase/write')
    mode.add_argument('--flash', action='store_true', help='Backup sector 0, write, verify, start application')
    parser.add_argument('--port', help='UART1 device path, preferably /dev/serial/by-id/...')
    parser.add_argument('--baud', type=int, choices=(57600,115200), default=115200)
    parser.add_argument('--file', type=Path, default=ROOT/'build-keyboard-ps2logic/C30D_mecanum_keyboard.bin')
    args = parser.parse_args()
    if not CACHE.is_dir():
        parser.error(f'Missing tool cache: {CACHE}')
    sys.path.insert(0, str(CACHE))
    from serial.tools.list_ports import comports
    ports = [p for p in comports() if p.vid is not None or
             p.device.startswith(('/dev/ttyUSB', '/dev/ttyACM'))]
    if args.list:
        for p in ports:
            print(f'{p.device}  {p.description}  {p.hwid}')
        if not ports:
            print('No serial devices detected (no port opened).')
        return
    data = check_image(args.file)
    print(f'Firmware: {args.file}\nBytes: {len(data)}; address: {ADDRESS:#x}')
    print(f'UART1: {args.baud}, 8E1; C30D reset-active-high / BOOT-control-active-low')
    print('Only sector 0; two backup reads before erase; verify before GO.')
    if not (args.flash or args.probe):
        print('PLAN ONLY: no serial port opened, no reset, no write.')
        return
    if not args.port:
        parser.error('--port is required for --probe/--flash; use --list first')
    from stm32loader.uart import SerialConnection
    from stm32loader.bootloader import Stm32Bootloader
    conn = SerialConnection(args.port, args.baud, 'E')
    conn.reset_active_high = True
    conn.boot0_active_low = True
    # Schematic: Q5 resets only with DTR high / RTS low; Q6 raises
    # BOOT0 with RTS low. PySerial control levels are electrically inverted.
    try:
        conn.connect()
        conn.timeout = 30
        boot = Stm32Bootloader(conn, device_family='F4')
        boot.reset_from_system_memory()
        version = boot.get()
        chip = boot.get_id()
        if chip != 0x413:
            raise RuntimeError(f'Unexpected chip ID {chip:#x}; expected 0x413')
        print(f'Chip ID {chip:#x}, bootloader {version:#x}', flush=True)
        # F4 ROM rejects short reads in this system-memory region; the
        # library selects its documented 256-byte UID/size access workaround.
        boot.detect_device()
        size = boot.get_flash_size()
        if size != 512:
            raise RuntimeError(f'Unexpected flash size {size} KiB; expected 512')
        print(f'Chip {chip:#x}, flash {size} KiB, bootloader {version:#x}', flush=True)
        if args.flash:
            stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d-%H%M%S-%f')
            program(boot, data, ROOT/'serial-backups'/stamp)
        # Q5/Q6 share RTS: release BOOT0 and use ROM GO rather than relying
        # on a generic reset-from-flash pulse that this circuit cannot assert.
        conn.enable_boot0(False)
        boot.go(ADDRESS)
        print('Application started.')
    finally:
        conn.disconnect()


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'FAILED: {exc}', file=sys.stderr)
        sys.exit(1)

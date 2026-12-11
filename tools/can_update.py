#!/usr/bin/env python3
"""Installs firmware on the water/meth PCB over CAN, from a PC with a CAN adapter: the same
transfer the Frogdash dash makes (can_contract/firmware_update.h, version 2: 8 KB blocks,
each its own zlib stream, only missing frames sent again). For a board without a dash
(WaterMethPCBStandalone), or a Frogdash board on the bench.

    pip install python-can
    python tools/can_update.py WaterMethPCBStandalone.bin --interface slcan --channel COM5 --bitrate 500000
    python tools/can_update.py firmware.bin --interface socketcan --channel can0        # Linux / Raspberry Pi
    python tools/can_update.py --query --interface pcan --channel PCAN_USBBUS1          # What is it running?

The bus speed is the car's: the board answers at whatever its CAN is set to. A stand-alone
board set to "listening only" cannot answer and is not updated over CAN; use its web page.
The board refuses the update while injecting, and any image that is not for its build.
New firmware is kept once it has run a minute (stand-alone), or once confirmed (Frogdash
build: this tool confirms it after the restart).
"""
import argparse
import sys
import time
import zlib

ID_COMMAND, ID_REPLY = 0x680, 0x681
TARGET = 3                                        # TARGET_WATER_METH
QUERY, BEGIN, BLOCK_END, END, ABORT, CONFIRM = 0x80, 0x81, 0x82, 0x83, 0x84, 0x85
INFO, ACK = 1, 2
OK, RESEND, BAD_STATE, TOO_LARGE, FLASH_ERROR, CHECK_FAILED, WRONG_BUILD, BUSY, MISSING = range(9)
STATUS = ['OK', 'resend', 'not expected now', 'too large', 'flash error', 'check failed (not this board\'s image?)',
          'wrong build', 'busy (injecting, or another update)', 'frames missing']
MODE_LARGE, MODE_COMPRESSED = 1, 2
CHUNK, PER_FRAME = 8192, 6
FLAG_COMPRESSION = 4


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Board:
    def __init__(self, bus):
        self.bus = bus

    def send(self, data):
        import can
        msg = can.Message(arbitration_id=ID_COMMAND, data=bytes(data), is_extended_id=False)
        for _ in range(50):
            try:
                self.bus.send(msg, timeout=0.2)
                return
            except can.CanError:
                time.sleep(0.005)   # The adapter's queue is full: wait for it
        raise SystemExit('the CAN adapter will not send: check the wiring and the bitrate')

    def command(self, op, rest=b''):
        self.send(bytes([op, TARGET]) + rest + bytes(6 - len(rest)))

    def reply(self, kind, op=None, timeout=2.0):
        end = time.time() + timeout
        while time.time() < end:
            msg = self.bus.recv(timeout=max(0.0, end - time.time()))
            if msg is None:
                break
            d = msg.data
            if msg.arbitration_id != ID_REPLY or msg.is_extended_id or len(d) != 8 or d[1] != TARGET or d[0] != kind:
                continue
            if kind == ACK and op is not None and d[2] != op:
                continue
            return d
        return None

    def query(self, timeout=1.0):
        self.command(QUERY)
        d = self.reply(INFO, timeout=timeout)
        if d is None:
            return None
        return {'build': int.from_bytes(d[2:6], 'big'), 'flags': d[6], 'version': d[7]}


def send_block(board, index, wire, image_block_no):
    frames = [wire[i:i + PER_FRAME] for i in range(0, len(wire), PER_FRAME)]

    def push(first, last):
        for n in range(first, last + 1):
            chunk = frames[n] + b'\xff' * (PER_FRAME - len(frames[n]))
            board.send(bytes([(n >> 8) & 0x7F, n & 0xFF]) + chunk)
            if n % 48 == 47:
                time.sleep(0.003)   # The board's receive queue holds 128: let it drain

    push(0, len(frames) - 1)
    crc = crc16(wire)
    for _ in range(20):
        board.command(BLOCK_END, bytes([index >> 8, index & 0xFF, crc >> 8, crc & 0xFF, len(wire) >> 8, len(wire) & 0xFF]))
        d = board.reply(ACK, BLOCK_END, timeout=3.0)
        if d is None:
            continue   # Lost: BLOCK_END again (the board knows a block it already wrote)
        st = d[3]
        if st == OK:
            return
        if st == MISSING:
            push(int.from_bytes(d[4:6], 'big'), int.from_bytes(d[6:8], 'big'))
        elif st == RESEND:
            push(0, len(frames) - 1)
        else:
            raise SystemExit(f'block {image_block_no}: refused, {STATUS[st] if st < len(STATUS) else st}')
    raise SystemExit(f'block {image_block_no}: no answer')


def install(board, image, compress):
    info = board.query()
    if info is None:
        raise SystemExit('no answer from the water/meth board: check the bitrate, CAN H / CAN L, and that it is not listening only')
    if info['version'] < 2:
        raise SystemExit('the board speaks protocol version 1: install with the dash or USB')
    compress = compress and bool(info['flags'] & FLAG_COMPRESSION)
    print(f"Board running build {info['build']:08X}; sending {len(image)} bytes{' compressed' if compress else ''}")
    mode = MODE_LARGE | (MODE_COMPRESSED if compress else 0)
    n = len(image)
    board.command(BEGIN, bytes([n >> 16 & 0xFF, n >> 8 & 0xFF, n & 0xFF, 0x46, 0x57, mode]))
    d = board.reply(ACK, BEGIN, timeout=5.0)   # Erasing the slot takes a moment
    if d is None or d[3] != OK:
        raise SystemExit('refused: ' + ('no answer' if d is None else STATUS[d[3]]))
    started = time.time()
    try:
        blocks = (n + CHUNK - 1) // CHUNK
        for b in range(blocks):
            chunk = image[b * CHUNK:(b + 1) * CHUNK]
            send_block(board, b, zlib.compress(chunk, 9) if compress else chunk, b)
            print(f'\r  {100 * (b + 1) // blocks:3d} %  block {b + 1}/{blocks}', end='', flush=True)
        print()
        crc = zlib.crc32(image) & 0xFFFFFFFF
        board.command(END, crc.to_bytes(4, 'big'))
        d = board.reply(ACK, END, timeout=10.0)   # The board checks the whole image first
        if d is None or d[3] != OK:
            raise SystemExit('refused at the end: ' + ('no answer' if d is None else STATUS[d[3]]))
    except BaseException:
        board.command(ABORT)
        raise
    print(f'Installed in {time.time() - started:.0f} s; the board restarts into it')
    time.sleep(4)
    for _ in range(20):
        info = board.query()
        if info:
            break
        time.sleep(0.5)
    if not info:
        print('No answer after the restart yet: it goes back to the old firmware if the new one does not run')
        return
    print(f"Now running build {info['build']:08X}" + (' (on trial)' if info['flags'] & 1 else ''))
    if info['flags'] & 1:
        board.command(CONFIRM, info['build'].to_bytes(4, 'big'))
        d = board.reply(ACK, CONFIRM)
        print('Confirmed: it keeps this firmware' if d is not None and d[3] == OK else 'Not confirmed yet: a stand-alone board keeps it after a minute')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('image', nargs='?', help='the .bin: WaterMethPCBStandalone.bin or WaterMethPCBFrogDash.bin')
    ap.add_argument('--interface', required=True, help='python-can interface: slcan, socketcan, pcan, kvaser, gs_usb, ...')
    ap.add_argument('--channel', required=True, help='COM5, can0, PCAN_USBBUS1, ...')
    ap.add_argument('--bitrate', type=int, default=500000, help="the car's CAN speed (default 500000)")
    ap.add_argument('--query', action='store_true', help='only show what the board is running')
    ap.add_argument('--no-compress', action='store_true', help='send the image as it is (slower)')
    args = ap.parse_args()
    if not args.query and not args.image:
        ap.error('give the image, or --query')
    try:
        import can
    except ImportError:
        raise SystemExit('needs python-can: pip install python-can')
    with can.Bus(interface=args.interface, channel=args.channel, bitrate=args.bitrate,
                 can_filters=[{'can_id': ID_REPLY, 'can_mask': 0x7FF, 'extended': False}]) as bus:
        board = Board(bus)
        if args.query:
            info = board.query()
            print('no answer' if info is None else f"build {info['build']:08X}, flags {info['flags']:#x}, protocol {info['version']}")
            return 0
        with open(args.image, 'rb') as fh:
            image = fh.read()
        if len(image) < 1024 or image[0] != 0xE9:
            raise SystemExit('not an ESP32 application image (.bin from the build)')
        install(board, image, not args.no_compress)
    return 0


if __name__ == '__main__':
    sys.exit(main())

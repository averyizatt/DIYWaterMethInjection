#!/usr/bin/env python3
"""tools/can_update.py against the board's own receiver (virtual_board.cpp), with frames
lost on the way: the image the board ends up with must be the one sent, byte for byte.

    g++ -std=c++11 -O2 -I include test/test_can_update_tool/virtual_board.cpp -lz -o virtual_board
    python test/test_can_update_tool/test_can_update.py ./virtual_board
"""
import importlib.util
import os
import random
import subprocess
import sys
import tempfile
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('can_update', ROOT / 'tools' / 'can_update.py')
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)


class Message:
    def __init__(self, arbitration_id=0, data=b'', is_extended_id=False):
        self.arbitration_id, self.data, self.is_extended_id = arbitration_id, bytes(data), is_extended_id


class CanError(Exception):
    pass


sys.modules['can'] = types.SimpleNamespace(Message=Message, CanError=CanError)


class Bus:
    """The bus, with the board on it: every 97th data frame is lost."""

    def __init__(self, board, out):
        self.proc = subprocess.Popen([board, out], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.replies, self.sent, self.lost, self.restarted = [], 0, 0, False

    def send(self, msg, timeout=None):
        self.sent += 1
        if not (msg.data[0] & 0x80) and self.sent % 97 == 0:
            self.lost += 1
            return
        self.proc.stdin.write(msg.data.hex() + '\n')
        self.proc.stdin.flush()
        r = self.proc.stdout.readline().strip()
        if r != '-':
            self.replies.append(Message(tool.ID_REPLY, bytes.fromhex(r)))

    def recv(self, timeout=None):
        return self.replies.pop(0) if self.replies else None


def run(board, compress):
    random.seed(7)
    image = bytes([0xE9]) + bytes(random.getrandbits(8) for _ in range(30000)) + bytes(40000)   # Part noise, part zeros
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'installed.bin')
        bus = Bus(board, out)
        tool.time.sleep = lambda s: None
        tool.install(tool.Board(bus), image, compress)
        bus.proc.stdin.close()
        bus.proc.wait()
        got = Path(out).read_bytes()
    assert got == image, f'installed {len(got)} bytes, not the {len(image)} sent'
    assert bus.lost > 0
    print(f"{'compressed' if compress else 'plain'}: {len(image)} bytes installed, {bus.lost} frames lost and sent again")


if __name__ == '__main__':
    run(sys.argv[1], True)
    run(sys.argv[1], False)
    print('can_update.py: all passed')

#!/usr/bin/env python
import math
import os
import pty
import struct
import sys
import termios
import unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from worm_odometry.witmotion import Parser, decode


def packet(kind, values):
    raw = struct.pack('<BBhhhh', 0x55, kind, *values)
    return raw+struct.pack('B', sum(bytearray(raw)) & 255)


class ProtocolTest(unittest.TestCase):
    def test_fragmented_frames(self):
        raw = packet(0x52, [0x1311, 0x0a0d, -100, 0])
        parser = Parser();frames = []
        for value in bytearray(raw):
            frames.extend(parser.feed(struct.pack('B', value)))
        self.assertEqual(frames, [(0x52, (0x1311, 0x0a0d, -100, 0))])
        self.assertEqual(parser.counts[0x52], 1)

    def test_checksum_failure_and_resync(self):
        bad = bytearray(packet(0x52, [1, 2, 3, 4]));bad[-1] ^= 1
        parser = Parser()
        frames = parser.feed(b'noise'+bytes(bad)+packet(0x53, [0, 0, 16384, 0]))
        self.assertEqual(frames, [(0x53, (0, 0, 16384, 0))])
        self.assertGreater(parser.checksum_errors, 0)

    def test_units_and_orientation(self):
        self.assertAlmostEqual(decode(0x52, [16384, 0, 0, 0])[0], 1000*math.pi/180.)
        q = decode(0x53, [0, 0, 16384, 0])
        self.assertAlmostEqual(q[2], math.sqrt(.5))
        self.assertAlmostEqual(q[3], math.sqrt(.5))
        self.assertIsNone(decode(0x50, [0, 0, 0, 0]))

    def test_angles_do_not_count_as_new_gyro(self):
        parser = Parser()
        parser.feed(packet(0x52, [0, 0, 300, 0]))
        parser.feed(packet(0x53, [0, 0, 0, 0])*20)
        self.assertEqual(parser.counts[0x52], 1)
        self.assertEqual(parser.counts[0x53], 20)

    def test_uart_raw_keeps_control_bytes(self):
        import serial
        master, slave = pty.openpty()
        port = serial.Serial(os.ttyname(slave), 115200, timeout=.3, xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True)
        try:
            flags = termios.tcgetattr(port.fileno())[0]
            self.assertFalse(flags & (termios.ICRNL | termios.IXON | termios.IXOFF | termios.ISTRIP))
            raw = b'\x11\x13\x0a\x0d\x55\xff'
            os.write(master, raw)
            self.assertEqual(port.read(len(raw)), raw)
        finally:
            port.close();os.close(master);os.close(slave)


if __name__ == '__main__':
    unittest.main()

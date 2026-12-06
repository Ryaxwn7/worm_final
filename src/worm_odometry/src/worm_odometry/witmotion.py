"""Streaming WitMotion 11-byte protocol; Python 2/3, independent of ROS."""
import math
import struct
import os
import time


def monotonic():
    # Melodic Python 2 lacks time.monotonic; POSIX elapsed real ticks are not
    # stepped by NTP, unlike time.time. 10ms precision is enough for watchdogs.
    return time.monotonic() if hasattr(time, 'monotonic') else os.times()[4]


class Parser(object):
    def __init__(self):
        self.buffer = bytearray()
        self.checksum_errors = 0
        self.discarded_bytes = 0
        self.counts = {}

    def feed(self, data):
        self.buffer.extend(bytearray(data))
        frames = []
        while len(self.buffer) >= 11:
            if self.buffer[0] != 0x55:
                del self.buffer[0]
                self.discarded_bytes += 1
                continue
            if sum(self.buffer[:10]) & 0xff != self.buffer[10]:
                self.checksum_errors += 1
                del self.buffer[0]
                continue
            kind = self.buffer[1]
            values = struct.unpack('<hhhh', bytes(self.buffer[2:10]))
            del self.buffer[:11]
            self.counts[kind] = self.counts.get(kind, 0)+1
            frames.append((kind, values))
        return frames


def decode(kind, values):
    if kind == 0x51:
        return [v*16.*9.80665/32768. for v in values[:3]]
    if kind == 0x52:
        return [v*2000.*math.pi/(180.*32768.) for v in values[:3]]
    if kind == 0x53:
        r, p, y = [v*math.pi/32768. for v in values[:3]]
        cr, sr, cp, sp, cy, sy = math.cos(r/2), math.sin(r/2), math.cos(p/2), math.sin(p/2), math.cos(y/2), math.sin(y/2)
        return [sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy]
    return None

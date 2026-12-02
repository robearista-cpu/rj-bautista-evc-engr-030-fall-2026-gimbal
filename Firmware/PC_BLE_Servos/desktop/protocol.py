"""Receiver wire protocol, shared by the desktop app and its offline tests."""
from dataclasses import dataclass
import math
import secrets


def servo_limits(values):
    return (len(values) == 6 and all(math.isfinite(v) and v == int(v) and -90 <= v <= 270 for v in values)
            and values[0] < values[1] < values[2] and values[3] < values[4] < values[5])


def head_limits(values):
    return (len(values) == 6 and all(math.isfinite(v) and v == int(v) for v in values)
            and 1 <= abs(values[0]) <= 3 and 1 <= abs(values[1]) <= 3
            and abs(values[0]) != abs(values[1]) and all(500 <= v <= 36000 for v in values[2:]))


def parse_line(line):
    parts = line.strip().split(',')
    kind = parts[0]
    if kind not in ('G3', 'HC1', 'SC1', 'MC1'):
        return None
    try:
        values = tuple(float(x) for x in parts[1:])
        if not all(math.isfinite(v) for v in values):
            return None
        if kind == 'G3':
            if (len(values) != 16 or values[0] < 0 or not all(-90 <= v <= 270 for v in values[1:3])
                    or values[5] not in (0, 1, 2, 4) or not all(v in (0, 1) for v in values[6:9])):
                return None
        else:
            if not all(v == int(v) for v in values):
                return None
            values = tuple(int(v) for v in values)
            if len(values) != {'HC1':11,'SC1':12,'MC1':5}[kind]:
                return None
            if values[0] < 0 or not 1 <= values[1] <= 0xffffffff or not 1 <= values[2] <= 5:
                return None
            if kind == 'MC1':
                if values[2] not in (1,2) or values[3] not in (0,1,2) or not 5 <= values[4] <= 100:
                    return None
            elif kind == 'SC1':
                if not 0 <= values[3] <= 3 or not servo_limits(values[4:10]) or not all(-90 <= v <= 270 for v in values[10:12]):
                    return None
            elif (not 0 <= values[3] <= 10 or not 0 <= values[4] <= 6
                  or not all(abs(v) <= 3 for v in values[5:7]) or not all(0 <= v <= 36000 for v in values[7:11])):
                return None
        return kind, values
    except (ValueError, OverflowError):
        return None


class Decoder:
    def __init__(self):
        self.tail = b''

    def feed(self, data):
        pieces = (self.tail + data).split(b'\n')
        self.tail = pieces.pop()
        if len(self.tail) > 512:
            self.tail = b''
        return [frame for raw in pieces if len(raw) <= 512
                if (frame := parse_line(raw.decode('ascii', errors='replace'))) is not None]


@dataclass
class Pending:
    kind: str
    operation: int
    request: int
    wire: bytes
    sent: float
    retries: int = 0


class Commands:
    """Only one configuration/movement transaction at a time; retries reuse IDs."""
    def __init__(self):
        self.sequence = secrets.randbelow(1000000000) + 1
        self.pending = None

    def reset(self):
        self.pending = None

    def start(self, kind, operation, args, now, replace=False):
        if self.pending and not replace:
            return None
        self.sequence = self.sequence % 0xffffffff + 1
        expected = {'S':6,'H':7,'M':1}.get(kind)
        if expected is None or len(args) != expected:
            raise ValueError('Invalid command shape')
        values = (operation, self.sequence, *args)
        wire = ('@' + kind + ',' + ','.join(str(int(v)) for v in values) + '\n').encode('ascii')
        self.pending = Pending(kind, operation, self.sequence, wire, now)
        return wire

    def reply(self, kind, values, now):
        pending = self.pending
        if not pending or kind != pending.kind + 'C1' or values[1] != pending.request or values[2] != pending.operation:
            return None
        if kind == 'HC1' and values[3] == 1:
            pending.sent = now
            return 'busy'
        self.pending = None
        return 'done'

    def retry(self, now):
        if not self.pending or now - self.pending.sent < 3:
            return None
        if self.pending.retries >= 2:
            self.pending = None
            return 'timeout'
        self.pending.retries += 1
        self.pending.sent = now
        return self.pending.wire


def camera_rotation(pan, tilt, pan_center=90, tilt_center=90):
    # Keep this independent of numpy for protocol and geometry tests.
    a, b = math.radians(pan-pan_center), math.radians(tilt-tilt_center)
    ca, sa, cb, sb = math.cos(a), math.sin(a), math.cos(b), math.sin(b)
    return ((ca*cb, -sa, -ca*sb), (sa*cb, ca, -sa*sb), (sb, 0., cb))

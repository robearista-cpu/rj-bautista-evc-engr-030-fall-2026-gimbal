import time
import math
from protocol import Commands, head_limits, servo_limits

HEAD_ERRORS = {
    2: 'Wait for stable IMU readings, then try again.',
    3: 'Select different axes and head limits between 5 and 360 degrees.',
    4: 'The calibration step changed. Follow the current prompt.',
    5: 'Movement during capture. Hold still and capture this pose again.',
    6: 'Use clear opposite poses of at least 5 degrees. Start again at straight.',
    7: 'Saving failed. Previous head settings remain active.',
    8: 'Calibration cancelled. Tracking is paused.',
    9: 'Headset unavailable. Check its power and Bluetooth connection.',
    10: 'Headset did not reply. Both boards need the matching firmware.',
}


class Controller:
    def __init__(self, sender, clock=time.monotonic):
        self.sender, self.clock = sender, clock
        self.commands = Commands()
        self.link = False
        self.frame = None
        self.frame_at = -1e9
        self.limits = self.mapping = None
        self.servo_revision = self.head_revision = 0
        self.step = 0
        self.message = 'Power the receiver for Bluetooth, or choose Demo.'
        self.last_query = {'S': -1e9, 'H': -1e9}
        self.head_request = 0
        self.recenter_requested = None
        self.speed = None
        self.speed_revision = 0
        self.motion_probe = None

    @property
    def fresh(self):
        return self.link and self.frame is not None and self.clock()-self.frame_at < .8

    @property
    def head_fresh(self):
        return self.fresh and bool(self.frame[7])

    @property
    def calibrating(self):
        return 1 <= self.step <= 5

    @property
    def busy(self):
        return self.commands.pending is not None

    def connection(self, active):
        self.link = active
        self.commands.reset()
        self.frame = None
        self.frame_at = -1e9
        self.limits = self.mapping = None
        self.step = 0
        self.recenter_requested = None
        self.speed = None
        self.motion_probe = None
        self.last_query = {'S': -1e9, 'H': -1e9}
        self.message = 'Reading receiver settings…' if active else 'Receiver disconnected. Reconnecting automatically…'

    def transmit(self, wire):
        if wire and not self.sender(wire):
            self.commands.reset()
            self.message = 'Connection unavailable. The command was not queued.'
            return False
        return bool(wire)

    def request(self, kind, operation, args, replace=False):
        if not self.fresh:
            self.message = 'Wait for fresh receiver data.'
            return False
        wire = self.commands.start(kind, operation, args, self.clock(), replace)
        if wire:
            if operation != 1:
                self.recenter_requested = None
            if kind == 'H':
                self.head_request = self.commands.sequence
            self.message = 'Waiting for device confirmation…'
        return self.transmit(wire)

    def servo(self, operation, args=()):
        if self.calibrating or self.busy or self.limits is None:
            return False
        values = list(args) + [0] * (6-len(args))
        if operation == 2 and not servo_limits(values):
            self.message = 'Use whole degrees: −90 ≤ minimum < center < maximum ≤ 270.'
            return False
        return self.request('S', operation, values)

    def motion(self, speed):
        if self.speed is None or self.busy or self.calibrating:
            return False
        if not math.isfinite(speed) or speed != int(speed) or not 5 <= speed <= 100:
            self.message = 'Use a whole-number speed from 5 to 100 degrees/second.'
            return False
        return self.request('M',2,[speed])

    @property
    def speed_unavailable(self):
        return self.speed is None and self.motion_probe is not None and self.clock()-self.motion_probe[1]>2

    def head(self, operation, mapping=None, auto=True):
        if self.mapping is None or (not self.head_fresh and operation != 5):
            return False
        values = list(self.mapping if mapping is None else mapping)
        if operation == 2 and not head_limits(values):
            self.message = 'Choose different axes and head limits from 5 to 360 degrees.'
            return False
        if operation == 3 and auto:
            values[:2] = [0, 0]
        return self.request('H', operation, [self.step if operation == 4 else 0, *values], operation == 5)

    def key(self, key):
        if not self.fresh or (key == 'i' and (not self.head_fresh or self.calibrating or self.busy)):
            return False
        if key in ('x', 'v'):
            self.commands.reset()
        if self.transmit(key.encode()):
            self.recenter_requested = self.clock() if key == 'i' else None
            self.message = {'i': 'Recenter requested. Waiting for tracking feedback.',
                            'x': 'Hold requested.', 'v': 'Release requested.'}[key]
            return True
        return False

    def receive(self, kind, values):
        now = self.clock()
        if kind == 'G3':
            if self.frame and values[0] < self.frame[0]:
                self.connection(True)
                self.message = 'Receiver restarted. Reloading settings.'
            elif self.frame and self.frame[6] and not values[6]:
                self.mapping = None
                self.step = 0
            self.frame, self.frame_at = values, now
            if self.recenter_requested is not None and values[5] == 1 and values[8]:
                self.recenter_requested = None
                self.message = 'Head tracking active. Recenter whenever you want a new forward direction.'
            return
        matched = self.commands.reply(kind, values, now)
        if (kind == 'MC1' and self.motion_probe is not None and
                values[1] == self.motion_probe[0] and values[2] == 1):
            matched = 'done'
        unsolicited_cancel = kind == 'HC1' and values[3] == 8 and values[1] == self.head_request
        if not matched and not unsolicited_cancel:
            return
        if matched == 'busy':
            self.message = 'Capturing pose. Hold still…'
            return
        operation, result = values[2:4]
        if kind == 'MC1':
            self.speed = values[4]
            self.speed_revision += 1
            if result:
                self.message = {1:'Use a speed from 5 to 100 degrees/second.',
                                2:'Saving failed. The previous speed is still active.'}[result]
            elif operation == 2:
                self.message = f'Speed saved: {self.speed}°/s for pan and tilt.'
        elif kind == 'SC1':
            self.limits = list(values[4:10])
            if result:
                self.message = {1: 'Invalid servo limits.', 2: 'Saving failed. Previous limits remain active.',
                                3: 'Finish or cancel head calibration before manual movement.'}[result]
            else:
                if operation in (1, 2):
                    self.servo_revision += 1
                self.message = ('Travel limits saved on the receiver.' if operation == 2 else
                                f'Manual target: pan {values[10]}°, tilt {values[11]}°.' if operation > 2 else
                                'Receiver ready. Manual controls are available.')
        elif kind == 'HC1':
            self.step = values[4]
            if result in (0, 8) and head_limits(values[5:11]):
                self.mapping = list(values[5:11])
                if operation in (1, 2) or self.step == 6:
                    self.head_revision += 1
            if result:
                self.message = HEAD_ERRORS.get(result, 'Headset rejected the request.')
            elif self.step == 6:
                self.message = 'Calibration saved. Look forward and press Recenter & track.'
            elif operation == 2:
                self.message = 'Head mapping saved. Recenter to resume tracking.'
            elif self.calibrating:
                self.message = 'Move to the prompted pose, then press Capture pose.'
            else:
                self.message = 'Headset ready. Recenter to start tracking.'

    def tick(self):
        now = self.clock()
        if self.recenter_requested is not None and now-self.recenter_requested > 2:
            self.recenter_requested = None
            self.message = 'Tracking did not start. Wait for stable IMU data, then recenter again.'
        if self.busy:
            if not self.fresh:
                self.commands.reset()
                self.message = 'Telemetry interrupted. Pending commands will not replay after reconnection.'
                return
            retry = self.commands.retry(now)
            if retry == 'timeout':
                self.message = 'No settings reply. Install the matching firmware on both boards.'
            elif retry:
                self.transmit(retry)
            return
        for kind, missing, ready, args in (
            ('S', self.limits is None, self.fresh, [0]*6),
            ('H', self.mapping is None, self.head_fresh, [0, 1, 2, 9000, 9000, 18000, 18000]),
        ):
            if missing and ready and now-self.last_query[kind] > 15:
                self.last_query[kind] = now
                self.request(kind, 1, args)
                return
        # Probe the optional speed feature without blocking manual/head controls
        # on receivers running older firmware that do not understand @M yet.
        if self.fresh and self.limits is not None and self.motion_probe is None:
            wire = self.commands.start('M',1,[0],now)
            self.motion_probe = (self.commands.sequence,now)
            self.commands.reset()
            self.transmit(wire)

    def closing_wire(self):
        pending = self.commands.pending
        if self.calibrating or (pending and pending.kind == 'H' and pending.operation in (3, 4)):
            mapping = self.mapping or [1, 2, 9000, 9000, 18000, 18000]
            return self.commands.start('H', 5, [0, *mapping], self.clock(), True) + b'x'
        return b''

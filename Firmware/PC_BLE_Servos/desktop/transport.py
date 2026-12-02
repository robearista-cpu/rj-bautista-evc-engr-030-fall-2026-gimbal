"""USB worker. No serial read, port probe, or write runs on the GUI thread."""
import queue
import threading
import time
import serial
from serial.tools import list_ports
from protocol import Decoder


class LinkWorker(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.events = queue.Queue(maxsize=2048)
        self.outgoing = queue.Queue(maxsize=32)
        self.stopping = threading.Event()
        self.connected = False
        self.generation = 0
        self.close_wire = b''

    def event(self, kind, value):
        try:
            self.events.put_nowait((kind, value))
        except queue.Full:
            # Drop queued telemetry instead of blocking the USB worker.
            try:
                self.events.get_nowait()
            except queue.Empty:
                pass
            self.events.put_nowait((kind, value))

    def send(self, wire):
        if not self.connected or self.stopping.is_set():
            return False
        try:
            self.outgoing.put_nowait((self.generation, wire))
            return True
        except queue.Full:
            return False

    def stop(self, close_wire=b''):
        self.close_wire = close_wire
        self.stopping.set()


class SerialLink(LinkWorker):
    def __init__(self, preferred='Auto'):
        super().__init__()
        self.preferred = preferred

    def candidates(self):
        ports = list(list_ports.comports())
        if self.preferred != 'Auto':
            return [p.device for p in ports if p.device == self.preferred]
        # Never probe unrelated serial equipment. These are native Espressif USB ports.
        return [p.device for p in sorted(ports, key=lambda p: p.device) if p.vid == 0x303a]

    def run(self):
        while not self.stopping.is_set():
            try:
                candidates = self.candidates()
            except Exception as error:
                self.event('status', 'USB scan unavailable: ' + str(error))
                candidates = []
            for port in candidates:
                if self.stopping.is_set():
                    break
                device = None
                try:
                    device = serial.Serial(port=None, baudrate=115200, timeout=.04, write_timeout=.25)
                    # Configure control lines before opening; don't deliberately reboot a working board.
                    device.dtr = False
                    device.rts = False
                    device.port = port
                    device.open()
                    decoder = Decoder()
                    deadline = time.monotonic() + 3
                    identified = False
                    last_frame = time.monotonic()
                    while not self.stopping.is_set():
                        now = time.monotonic()
                        frames = decoder.feed(device.read(min(4096, max(1, device.in_waiting))))
                        for kind, values in frames:
                            if kind == 'G3':
                                last_frame = now
                                if not identified:
                                    identified = True
                                    self.generation += 1
                                    self.connected = True
                                    self.event('connected', port)
                            if identified:
                                self.event('frame', (kind, values))
                        if not identified and now > deadline:
                            break
                        if identified and now-last_frame > 2:
                            raise serial.SerialException('Receiver telemetry stopped')
                        while identified and not self.outgoing.empty():
                            generation, wire = self.outgoing.get_nowait()
                            if generation == self.generation:
                                if device.write(wire) != len(wire):
                                    raise serial.SerialTimeoutException('Incomplete command write')
                    if self.stopping.is_set() and identified and self.close_wire:
                        device.write(self.close_wire)
                except (serial.SerialException, OSError) as error:
                    self.event('status', f'{port}: {error}')
                finally:
                    was_connected = self.connected
                    self.connected = False
                    if device:
                        try:
                            device.close()
                        except Exception:
                            pass
                    while not self.outgoing.empty():
                        try:
                            self.outgoing.get_nowait()
                        except queue.Empty:
                            break
                    if was_connected:
                        self.event('disconnected', port)
            self.stopping.wait(1.2)

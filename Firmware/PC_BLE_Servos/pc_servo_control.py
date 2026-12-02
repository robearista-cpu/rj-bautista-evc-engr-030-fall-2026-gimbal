"""PC -> built-in ESP32-C3 BLE -> GPIO10/GPIO20 servos. Python 3.10+."""
from __future__ import annotations

import sys
sys.coinit_flags = 0  # Windows BLE worker uses MTA, independently of Tk's UI thread.

import argparse
import asyncio
import json
import queue
import secrets
import struct
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

SERVICE_UUID = "7af71001-c0de-4b10-a91b-7170616e7469"
COMMAND_UUID = "7af71002-c0de-4b10-a91b-7170616e7469"
STATUS_UUID = "7af71003-c0de-4b10-a91b-7170616e7469"
PACKET = struct.Struct("<HBBIIhh")
STATUS_PACKET = struct.Struct("<HBBIIhhHH")
MAGIC, VERSION = 0x474D, 2
MIN_ANGLE, MAX_ANGLE = 0, 180
TEST_MIN_ANGLE, TEST_MAX_ANGLE = -90, 270
ENABLE, EXTENDED, RELEASE = 1, 2, 4
SEND_SECONDS, STATUS_TIMEOUT = 0.05, 2.0


def nominal_to_pulse(angle):
    scaled = angle * 1000
    return 1000 + ((abs(scaled) + 90) // 180) * (1 if scaled >= 0 else -1)


def decode_status(data: bytes):
    if len(data) != STATUS_PACKET.size:
        return None
    magic, version, flags, session, sequence, pan, tilt, pan_us, tilt_us = STATUS_PACKET.unpack(data)
    if (magic != MAGIC or version != VERSION or flags & ~7 or
            not TEST_MIN_ANGLE <= pan <= TEST_MAX_ANGLE or not TEST_MIN_ANGLE <= tilt <= TEST_MAX_ANGLE):
        return None
    expected = (0, 0) if flags & RELEASE else (nominal_to_pulse(pan), nominal_to_pulse(tilt))
    if (pan_us, tilt_us) != expected:
        return None
    return flags, session, sequence, pan, tilt, pan_us, tilt_us


class ControlState:
    """Only this lock-protected model is shared with the BLE thread."""
    def __init__(self):
        self.lock = threading.Lock()
        self.pan = self.tilt = 90
        self.ready = self.enabled = False
        self.released = False
        self.remote_pan = self.remote_tilt = 90

    def snapshot(self):
        with self.lock:
            return self.pan, self.tilt, self.enabled and self.ready

    def initialize_position(self, pan, tilt, released=False):
        with self.lock:
            self.pan = self.remote_pan = pan
            self.tilt = self.remote_tilt = tilt
            self.ready = self.enabled = False
            self.released = released

    def change(self, pan=None, tilt=None):
        with self.lock:
            if not self.ready:
                return
            if pan is not None:
                self.pan = max(MIN_ANGLE, min(MAX_ANGLE, int(pan)))
            if tilt is not None:
                self.tilt = max(TEST_MIN_ANGLE, min(TEST_MAX_ANGLE, int(tilt)))
            self.enabled = True
            self.released = False

    def command(self, force_hold=False):
        with self.lock:
            flags = RELEASE if self.released else ENABLE if self.enabled and self.ready and not force_hold else 0
            if not MIN_ANGLE <= self.pan <= MAX_ANGLE or not MIN_ANGLE <= self.tilt <= MAX_ANGLE:
                flags |= EXTENDED
            return self.pan, self.tilt, flags

    def release(self):
        with self.lock:
            if not self.ready:
                return
            self.enabled = False
            self.released = True
            self.pan, self.tilt = self.remote_pan, self.remote_tilt

    def test_step(self, axis, direction):
        with self.lock:
            if not self.ready:
                return
            current = getattr(self, axis)
            target = min(TEST_MAX_ANGLE, max(MAX_ANGLE, current) + 5) if direction > 0 else \
                     max(TEST_MIN_ANGLE, min(MIN_ANGLE, current) - 5)
            setattr(self, axis, target)
            self.enabled = True
            self.released = False

    def stop(self, disconnected=False):
        with self.lock:
            self.enabled = False
            self.pan, self.tilt = self.remote_pan, self.remote_tilt
            if disconnected:
                self.ready = False

    def adjust(self, pan, tilt):
        with self.lock:
            if not self.ready:
                return
            self.pan = max(MIN_ANGLE, min(MAX_ANGLE, self.pan + pan))
            self.tilt = max(TEST_MIN_ANGLE, min(TEST_MAX_ANGLE, self.tilt + tilt))
            self.enabled = True
            self.released = False


class BleWorker:
    def __init__(self, state, events):
        self.state, self.events = state, events
        self.requested = threading.Event()
        self.shutdown = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True, name="Servo-BLE")

    def run(self):
        try:
            asyncio.run(self.main())  # One asyncio loop for all BLE operations.
        except Exception as exc:
            self.events.put(("error", str(exc)))

    async def main(self):
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError:
            self.events.put(("error", "Install the Bluetooth library: python -m pip install -r requirements.txt"))
            return
        while not self.shutdown.is_set():
            if not self.requested.is_set():
                await asyncio.sleep(0.1)
                continue
            self.state.stop(disconnected=True)
            self.events.put(("connection", "Searching for C3-Gimbal-RX..."))
            try:
                device = await BleakScanner.find_device_by_filter(
                    lambda _d, adv: SERVICE_UUID in [u.lower() for u in adv.service_uuids],
                    timeout=5.0, service_uuids=[SERVICE_UUID])
                if not self.requested.is_set() or self.shutdown.is_set():
                    continue
                if device is None:
                    raise RuntimeError("ESP32 v2 not found. Upload the updated ServoReceiverBLE sketch, power it on, then Connect.")
                self.events.put(("connection", "Connecting to ESP32..."))
                async with BleakClient(device, timeout=15.0, winrt={"use_cached_services": False}) as client:
                    await self.session(client)
            except Exception as exc:
                self.events.put(("error", str(exc)))
            finally:
                self.requested.clear()
                self.state.stop(disconnected=True)
                self.events.put(("disconnected", None))

    async def session(self, client):
        session = secrets.randbits(32)
        sequence = 0
        first_status = asyncio.Event()
        last_accepted = None
        last_application_status = time.monotonic()
        initialized = False
        closing = False

        def notification(_characteristic, data):
            nonlocal last_accepted, last_application_status, initialized
            if closing:
                return
            status = decode_status(data)
            if status is None:
                return
            flags, remote_session, remote_sequence, pan, tilt, pan_us, tilt_us = status
            with self.state.lock:
                self.state.remote_pan, self.state.remote_tilt = pan, tilt
            if not initialized:
                # Connecting first sends HOLD; do not unexpectedly jump to a PC default.
                initialized = True
                self.state.initialize_position(pan, tilt, released=bool(flags & RELEASE))
                self.events.put(("targets", (pan, tilt)))
                first_status.set()
            if remote_session != session:
                return
            if last_accepted is not None:
                advance = (remote_sequence - last_accepted) & 0xFFFFFFFF
                if not 0 < advance < 0x80000000:
                    return
            last_accepted = remote_sequence
            last_application_status = time.monotonic()
            with self.state.lock:
                was_ready = self.state.ready
                self.state.ready = True
            if not was_ready:
                self.events.put(("connected", None))
            self.events.put(("status", (pan, tilt, flags, pan_us, tilt_us)))

        async def write(enabled):
            nonlocal sequence
            pan, tilt, flags = self.state.command(force_hold=not enabled)
            sequence = (sequence + 1) & 0xFFFFFFFF
            data = PACKET.pack(MAGIC, VERSION, flags, session, sequence, pan, tilt)
            await asyncio.wait_for(client.write_gatt_char(COMMAND_UUID, data, response=False), 1.0)

        try:
            await client.start_notify(STATUS_UUID, notification)
            await asyncio.wait_for(first_status.wait(), STATUS_TIMEOUT)
            last_application_status = time.monotonic()
            while self.requested.is_set() and not self.shutdown.is_set() and client.is_connected:
                _, _, enabled = self.state.snapshot()
                await write(enabled)
                if time.monotonic() - last_application_status > STATUS_TIMEOUT:
                    raise RuntimeError("ESP32 stopped returning fresh command status. Link closed; click Connect to retry.")
                await asyncio.sleep(SEND_SECONDS)
        finally:
            closing = True
            self.state.stop(disconnected=True)
            if client.is_connected:
                try:
                    await asyncio.wait_for(write(False), 0.35)
                except Exception:
                    pass  # Receiver independently holds after 500ms without commands.


class ServoControlApp:
    def __init__(self, root, start_worker=True):
        self.root = root
        self.state = ControlState()
        self.events = queue.Queue()
        self.worker = BleWorker(self.state, self.events)
        self.connected = False
        self.updating = False
        self.closing = False
        root.title("ESP32-C3 Bluetooth Servo Control")
        root.minsize(610, 420)
        root.protocol("WM_DELETE_WINDOW", self.close)
        outer = ttk.Frame(root, padding=24)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="Bluetooth servo control", font=("Segoe UI", 19, "bold")).pack(anchor="w")
        ttk.Label(outer, text="Your PC connects directly to one ESP32-C3 Super Mini.").pack(anchor="w", pady=(5, 18))
        row = ttk.Frame(outer)
        row.pack(fill="x")
        self.connect_button = ttk.Button(row, text="Connect to ESP32", command=self.connect)
        self.connect_button.pack(side="left")
        self.disconnect_button = ttk.Button(row, text="Disconnect", command=self.disconnect, state="disabled")
        self.disconnect_button.pack(side="left", padx=8)
        self.connection_text = tk.StringVar(value="Disconnected")
        ttk.Label(outer, textvariable=self.connection_text, wraplength=550).pack(anchor="w", pady=(10, 18))
        self.controls = []
        self.pan_var, self.tilt_var = tk.DoubleVar(value=90), tk.DoubleVar(value=90)
        self.range_test_buttons = {}
        self.target_text = tk.StringVar(value="Targets: pan 90° / tilt 90°")
        for label, axis, variable in (("Pan — GPIO20", "pan", self.pan_var), ("Tilt — GPIO10", "tilt", self.tilt_var)):
            group = ttk.LabelFrame(outer, text=label, padding=10)
            group.pack(fill="x", pady=(0, 12))
            normal = ttk.Frame(group)
            normal.pack(fill="x")
            minus = ttk.Button(normal, text="−5°", width=7, command=lambda a=axis: self.step(a, -5))
            minus.pack(side="left")
            low, high = (MIN_ANGLE, MAX_ANGLE) if axis == "pan" else (TEST_MIN_ANGLE, TEST_MAX_ANGLE)
            slider = ttk.Scale(normal, from_=low, to=high, variable=variable,
                               command=lambda value, a=axis: self.slide(a, value))
            slider.pack(side="left", fill="x", expand=True, padx=12)
            plus = ttk.Button(normal, text="+5°", width=7, command=lambda a=axis: self.step(a, 5))
            plus.pack(side="left")
            self.controls.extend((minus, slider, plus))
            if axis == "tilt":
                ttk.Label(group, text="−90° to 270°").pack(anchor="w")
                continue
            tests = ttk.Frame(group)
            tests.pack(fill="x", pady=(8, 0))
            for direction, text, side in ((-1, "Test −5° below 0", "left"), (1, "Test +5° above 180", "right")):
                button = ttk.Button(tests, text=text, command=lambda a=axis, d=direction: self.test_range(a, d))
                button.pack(side=side)
                self.controls.append(button)
                self.range_test_buttons[axis, direction] = button
        together = ttk.LabelFrame(outer, text="Pan + tilt together", padding=10)
        together.pack(fill="x", pady=(0, 12))
        self.overall_pan_var, self.overall_tilt_var = tk.StringVar(), tk.StringVar()
        ttk.Label(together, text="Pan (°)").grid(row=0, column=0, padx=(0, 5))
        self.overall_pan_entry = ttk.Entry(together, textvariable=self.overall_pan_var, width=8)
        self.overall_pan_entry.grid(row=0, column=1, padx=(0, 14))
        ttk.Label(together, text="Tilt (°)").grid(row=0, column=2, padx=(0, 5))
        self.overall_tilt_entry = ttk.Entry(together, textvariable=self.overall_tilt_var, width=8)
        self.overall_tilt_entry.grid(row=0, column=3, padx=(0, 14))
        self.set_both_button = ttk.Button(together, text="Set Both", command=self.apply_both)
        self.set_both_button.grid(row=0, column=4, padx=(0, 6))
        self.add_both_button = ttk.Button(together, text="Add Both", command=lambda: self.apply_both(relative=True))
        self.add_both_button.grid(row=0, column=5)
        ttk.Label(together, text="Pan 0–180°   •   Tilt −90–270°",
                  wraplength=550).grid(row=1, column=0, columnspan=6, sticky="w", pady=(8, 0))
        self.controls.extend((self.overall_pan_entry, self.overall_tilt_entry,
                              self.set_both_button, self.add_both_button))
        ttk.Label(outer, textvariable=self.target_text).pack(anchor="w")
        self.receiver_text = tk.StringVar(value="Receiver command: waiting")
        ttk.Label(outer, textvariable=self.receiver_text, wraplength=550).pack(anchor="w", pady=(5, 14))
        actions = ttk.Frame(outer)
        actions.pack(fill="x")
        center = ttk.Button(actions, text="Center both (C)", command=self.center)
        center.pack(side="left")
        self.controls.append(center)
        tk.Button(actions, text="Release pulses (V)", command=self.release,
                  padx=8, pady=4).pack(side="left", padx=10)
        tk.Button(actions, text="STOP / HOLD (X)", command=self.stop,
                  background="#b91c1c", foreground="white", padx=16, pady=4).pack(side="right")
        ttk.Label(outer, text="Q/W pan • A/S tilt • X/Esc hold • C center • V release pulses\n"
                             "Test angles are estimates. Stop if the servo stalls; disconnect servo power if it keeps pushing.",
                  wraplength=550).pack(anchor="w", pady=(16, 0))
        root.bind("<KeyPress>", self.key)
        self.set_controls(False)
        root.update_idletasks()
        root.minsize(max(610, root.winfo_reqwidth()), root.winfo_reqheight())
        if start_worker:
            self.worker.thread.start()
        self.root.after(50, self.poll)

    def set_controls(self, enabled):
        for control in self.controls:
            control.configure(state="normal" if enabled else "disabled")

    def sync_targets(self):
        pan, tilt, _ = self.state.snapshot()
        self.updating = True
        self.pan_var.set(max(MIN_ANGLE, min(MAX_ANGLE, pan)))
        self.tilt_var.set(max(TEST_MIN_ANGLE, min(TEST_MAX_ANGLE, tilt)))
        self.updating = False
        self.target_text.set(f"Nominal targets: pan {pan}° ({nominal_to_pulse(pan)} µs) / tilt {tilt}° ({nominal_to_pulse(tilt)} µs)")

    def connect(self):
        if self.worker.thread.is_alive() and not self.closing:
            self.connect_button.configure(state="disabled")
            self.disconnect_button.configure(state="normal")
            self.worker.requested.set()

    def disconnect(self):
        self.stop()
        self.worker.requested.clear()
        self.set_controls(False)
        self.connection_text.set("Disconnecting...")

    def step(self, axis, amount):
        pan, tilt, _ = self.state.snapshot()
        self.state.change(**{axis: (pan if axis == "pan" else tilt) + amount})
        self.sync_targets()

    def slide(self, axis, value):
        if not self.updating:
            self.state.change(**{axis: round(float(value))})
            self.sync_targets()

    def center(self):
        self.state.change(pan=90, tilt=90)
        self.sync_targets()

    def test_range(self, axis, direction):
        self.state.test_step(axis, direction)
        self.sync_targets()

    def release(self):
        self.state.release()
        self.sync_targets()

    def apply_both(self, relative=False):
        with self.state.lock:
            ready = self.state.ready
        if not ready:
            return
        try:
            pan = int(self.overall_pan_var.get().strip())
            tilt = int(self.overall_tilt_var.get().strip())
        except ValueError:
            messagebox.showwarning("Pan and tilt", "Enter a whole number for both pan and tilt.", parent=self.root)
            return
        if not relative and not (MIN_ANGLE <= pan <= MAX_ANGLE and TEST_MIN_ANGLE <= tilt <= TEST_MAX_ANGLE):
            messagebox.showwarning("Pan and tilt", "Enter pan from 0° to 180° and tilt from −90° to 270°.", parent=self.root)
            return
        if relative:
            self.state.adjust(pan, tilt)
        else:
            self.state.change(pan=pan, tilt=tilt)
        self.sync_targets()

    def stop(self):
        self.state.stop()
        self.sync_targets()

    def key(self, event):
        key = event.keysym.lower()
        # Typing/editing numeric fields must not trigger servo shortcuts.
        editing = isinstance(getattr(event, "widget", None), (ttk.Entry, ttk.Spinbox, tk.Entry, tk.Spinbox))
        modified = getattr(event, "state", 0) & (0x4 | 0x8 | 0x20000)
        if key != "escape" and (editing or modified):
            return
        commands = {"q": ("pan", -5), "w": ("pan", 5), "a": ("tilt", -5), "s": ("tilt", 5)}
        if key in commands:
            self.step(*commands[key])
        elif key in ("x", "escape"):
            self.stop()
        elif key == "c":
            self.center()
        elif key == "v":
            self.release()

    def poll(self):
        while not self.events.empty():
            kind, value = self.events.get_nowait()
            if kind == "connection":
                self.connection_text.set(value)
            elif kind == "connected":
                self.connected = True
                self.connection_text.set("Connected — choose a target or use Q/W/A/S.")
                self.set_controls(True)
            elif kind == "targets":
                self.sync_targets()
            elif kind == "status":
                pan, tilt, flags, pan_us, tilt_us = value
                mode = "PULSES RELEASED" if flags & RELEASE else "LOCAL OVERRIDE (press r in ESP32 Serial Monitor)" if flags & 2 else "MOVING / ACTIVE" if flags & 1 else "HOLD"
                self.receiver_text.set(f"Receiver: pan {pan}° ({pan_us} µs) / tilt {tilt}° ({tilt_us} µs) — {mode}")
            elif kind in ("error", "disconnected"):
                self.connected = False
                self.set_controls(False)
                self.connect_button.configure(state="normal")
                self.disconnect_button.configure(state="disabled")
                if kind == "error":
                    self.connection_text.set(value)
                elif self.connection_text.get() == "Disconnecting..." or self.connection_text.get().startswith("Connected"):
                    self.connection_text.set("Disconnected — click Connect to retry.")
        if not self.closing:
            self.root.after(50, self.poll)

    def close(self):
        self.closing = True
        self.state.stop(disconnected=True)
        self.worker.requested.clear()
        self.worker.shutdown.set()
        self.set_controls(False)
        self.connection_text.set("Stopping and disconnecting...")
        deadline = time.monotonic() + 1.5
        def finish():
            if self.worker.thread.is_alive() and time.monotonic() < deadline:
                self.root.after(50, finish)
            else:
                self.root.destroy()
        finish()


async def scan_only():
    from bleak import BleakScanner
    devices = await BleakScanner.discover(timeout=5.0, return_adv=True, service_uuids=[SERVICE_UUID])
    return [{"name": adv.local_name or device.name, "address": device.address}
            for device, adv in devices.values() if SERVICE_UUID in [u.lower() for u in adv.service_uuids]]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--scan-only", action="store_true", help="Read-only Bluetooth discovery; no servo commands")
    args = parser.parse_args()
    if args.scan_only:
        try:
            print(json.dumps(asyncio.run(scan_only())))
        except Exception as exc:
            print(json.dumps({"error": str(exc)}))
            sys.exit(1)
    else:
        root = tk.Tk()
        ServoControlApp(root)
        root.mainloop()

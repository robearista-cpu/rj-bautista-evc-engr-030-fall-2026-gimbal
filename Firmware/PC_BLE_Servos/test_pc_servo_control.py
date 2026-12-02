import asyncio
import time
import tkinter as tk
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import pc_servo_control as app


class FakeClient:
    """BLE peer emulator: captures writes and optionally echoes application status."""
    is_connected = True

    def __init__(self, reply=True):
        self.reply = reply
        self.packets = []
        self.callback = None

    async def start_notify(self, _uuid, callback):
        self.callback = callback
        callback(None, app.STATUS_PACKET.pack(app.MAGIC, app.VERSION, 0, 0, 0, 88, 99,
                                             app.nominal_to_pulse(88), app.nominal_to_pulse(99)))

    async def write_gatt_char(self, _uuid, data, response):
        packet = app.PACKET.unpack(data)
        self.packets.append(packet)
        if self.reply:
            magic, version, flags, session, sequence, pan, tilt = packet
            released = bool(flags & app.RELEASE)
            status_flags = app.RELEASE if released else flags & app.ENABLE
            self.callback(None, app.STATUS_PACKET.pack(magic, version, status_flags, session, sequence, pan, tilt,
                0 if released else app.nominal_to_pulse(pan), 0 if released else app.nominal_to_pulse(tilt)))


class BluetoothSessionTests(unittest.IsolatedAsyncioTestCase):
    async def test_connect_starts_in_hold_and_disconnect_sends_hold(self):
        state = app.ControlState()
        worker = app.BleWorker(state, app.queue.Queue())
        worker.requested.set()
        client = FakeClient()
        with patch.object(app, "SEND_SECONDS", 0.01):
            task = asyncio.create_task(worker.session(client))
            deadline = time.monotonic() + 1
            while not state.ready and time.monotonic() < deadline:
                await asyncio.sleep(0.01)
            self.assertTrue(state.ready)
            self.assertEqual(state.snapshot(), (88, 99, False))
            state.change(pan=93)
            await asyncio.sleep(0.04)
            worker.requested.clear()
            await asyncio.wait_for(task, 1)
        self.assertEqual(client.packets[0][2], 0)
        self.assertTrue(any(p[2] == 1 and p[-2:] == (93, 99) for p in client.packets))
        self.assertEqual(client.packets[-1][2], 0)
        self.assertFalse(state.ready)

    async def test_missing_application_status_closes_session_with_stop(self):
        state = app.ControlState()
        worker = app.BleWorker(state, app.queue.Queue())
        worker.requested.set()
        client = FakeClient(reply=False)
        with patch.object(app, "STATUS_TIMEOUT", 0.06), patch.object(app, "SEND_SECONDS", 0.01):
            with self.assertRaisesRegex(RuntimeError, "fresh command status"):
                await worker.session(client)
        self.assertFalse(state.ready)
        self.assertEqual(client.packets[-1][2], 0)

    async def test_extended_target_and_release_cross_ble_protocol(self):
        state = app.ControlState()
        worker = app.BleWorker(state, app.queue.Queue())
        worker.requested.set()
        client = FakeClient()
        with patch.object(app, "SEND_SECONDS", 0.01):
            task = asyncio.create_task(worker.session(client))
            deadline = time.monotonic() + 1
            while not state.ready and time.monotonic() < deadline:
                await asyncio.sleep(0.01)
            self.assertTrue(state.ready)
            state.test_step("pan", 1)
            await asyncio.sleep(0.04)
            self.assertTrue(any(p[2] == app.ENABLE | app.EXTENDED and p[-2] == 185 for p in client.packets))
            state.release()
            await asyncio.sleep(0.04)
            self.assertEqual(client.packets[-1][2], app.RELEASE | app.EXTENDED)
            worker.requested.clear()
            await asyncio.wait_for(task, 1)
        self.assertFalse(state.ready)
        self.assertTrue(state.released)


class ProtocolAndWindowTests(unittest.TestCase):
    def test_rejects_corrupt_status_and_matches_firmware_packet_length(self):
        self.assertEqual(app.PACKET.size, 16)
        self.assertEqual(app.STATUS_PACKET.size, 20)
        self.assertIsNone(app.decode_status(b"bad"))
        for magic, flags, pan in ((0, 0, 90), (app.MAGIC, 8, 90), (app.MAGIC, 0, 271)):
            self.assertIsNone(app.decode_status(app.STATUS_PACKET.pack(magic, app.VERSION, flags, 1, 1, pan, 90, 1500, 1500)))
        # Old firmware and incorrect reported pulse widths cannot enable control.
        self.assertIsNone(app.decode_status(app.STATUS_PACKET.pack(app.MAGIC, 1, 0, 1, 1, 90, 90, 1500, 1500)))
        self.assertIsNone(app.decode_status(app.STATUS_PACKET.pack(app.MAGIC, app.VERSION, 0, 1, 1, 185, 90, 2000, 1500)))

    def test_nominal_endpoints_extension_and_packet_roundtrip(self):
        state = app.ControlState()
        state.ready = True
        state.change(pan=0, tilt=180)
        self.assertEqual(state.snapshot(), (0, 180, True))
        state.test_step("pan", 1)
        self.assertEqual(state.snapshot(), (185, 180, True))
        state.test_step("pan", 1)
        state.test_step("tilt", -1)
        pan, tilt, flags = state.command()
        self.assertEqual((pan, tilt, flags), (190, -5, app.ENABLE | app.EXTENDED))
        self.assertEqual(app.PACKET.unpack(app.PACKET.pack(app.MAGIC, app.VERSION, flags, 1, 1, pan, tilt))[-2:], (190, -5))
        for _ in range(100):
            state.test_step("pan", 1)
            state.test_step("tilt", -1)
        self.assertEqual(state.snapshot(), (270, -90, True))
        self.assertEqual([app.nominal_to_pulse(a) for a in (-90, -5, 0, 90, 180, 185, 270)],
                         [500, 972, 1000, 1500, 2000, 2028, 2500])
        state.change(pan=999, tilt=-999)
        self.assertEqual(state.command(), (180, -90, app.ENABLE | app.EXTENDED))

    def test_released_outputs_stay_released_until_explicit_motion(self):
        state = app.ControlState()
        state.initialize_position(185, -5, released=True)
        state.ready = True
        state.stop(disconnected=True)
        self.assertEqual(state.command(), (185, -5, app.RELEASE | app.EXTENDED))
        state.ready = True
        state.change(pan=90, tilt=90)
        self.assertEqual(state.command(), (90, 90, app.ENABLE))

    def test_window_keys_limits_and_hold(self):
        root = tk.Tk()
        root.withdraw()
        window = app.ServoControlApp(root, start_worker=False)
        try:
            window.key(SimpleNamespace(keysym="w"))
            self.assertEqual(window.state.snapshot(), (90, 90, False))
            window.state.ready = True
            window.set_controls(True)
            window.key(SimpleNamespace(keysym="w"))
            window.key(SimpleNamespace(keysym="a"))
            self.assertEqual(window.state.snapshot(), (95, 85, True))
            for _ in range(30):
                window.step("pan", 5)
            self.assertEqual(window.state.snapshot()[0], 180)
            window.state.remote_pan, window.state.remote_tilt = 92, 86
            window.key(SimpleNamespace(keysym="x"))
            self.assertEqual(window.state.snapshot(), (92, 86, False))
            window.overall_pan_var.set("100")
            window.overall_tilt_var.set("80")
            window.set_both_button.invoke()
            self.assertEqual(window.state.snapshot(), (100, 80, True))
            window.overall_pan_var.set("+10")
            window.overall_tilt_var.set("-5")
            window.add_both_button.invoke()
            self.assertEqual(window.state.snapshot(), (110, 75, True))
            # Editing the fields (including Ctrl+A) must not move either axis.
            window.key(SimpleNamespace(keysym="a", widget=window.overall_pan_entry, state=4))
            window.key(SimpleNamespace(keysym="c", widget=window.overall_tilt_entry, state=0))
            self.assertEqual(window.state.snapshot(), (110, 75, True))
            window.overall_pan_var.set("100")
            window.overall_tilt_var.set("-100")
            window.add_both_button.invoke()
            self.assertEqual(window.state.snapshot(), (180, -25, True))
            with patch.object(app.messagebox, "showwarning") as warning:
                window.overall_pan_var.set("181")
                window.overall_tilt_var.set("90")
                window.set_both_button.invoke()
                window.overall_tilt_var.set("bad input")
                window.add_both_button.invoke()
                self.assertEqual(warning.call_count, 2)
            self.assertEqual(window.state.snapshot(), (180, -25, True))
            window.range_test_buttons["pan", 1].invoke()
            self.assertEqual(window.state.snapshot(), (185, -25, True))
            window.range_test_buttons["pan", 1].invoke()
            window.slide("tilt", "270")
            self.assertEqual(window.state.command(), (190, 270, app.ENABLE | app.EXTENDED))
            window.overall_pan_var.set("120")
            window.overall_tilt_var.set("-90")
            window.set_both_button.invoke()
            self.assertEqual(window.state.command(), (120, -90, app.ENABLE | app.EXTENDED))
            window.key(SimpleNamespace(keysym="v"))
            self.assertEqual(window.state.command()[2], app.RELEASE)
            window.key(SimpleNamespace(keysym="Escape", widget=window.overall_pan_entry))
            self.assertEqual(window.state.snapshot(), (92, 86, False))
            root.update_idletasks()
        finally:
            window.closing = True
            root.destroy()


if __name__ == "__main__":
    unittest.main()

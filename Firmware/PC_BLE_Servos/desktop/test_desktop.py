import math
import queue
import types
import unittest
from unittest.mock import patch

from controller import Controller
from demo import DemoLink
from protocol import Commands, Decoder, camera_rotation, head_limits, parse_line, servo_limits
from transport import SerialLink


class Clock:
    def __init__(self):
        self.now = 0.
    def __call__(self):
        return self.now


class ProtocolTests(unittest.TestCase):
    def test_serial_chunks_and_noise(self):
        decoder = Decoder()
        self.assertEqual(decoder.feed(b'Booting\r\nG3,100,90,90,1500,'), [])
        frames = decoder.feed(b'1500,0,1,1,0,100,0,0,0,0,0,9.807\r\nJ1,100,0,0,0,0\n')
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][0], 'G3')
        self.assertEqual(frames[0][1][15], 9.807)
        self.assertEqual(decoder.feed(b'X'*600), [])
        self.assertEqual(decoder.tail, b'')

    def test_malformed_telemetry_and_limits(self):
        for line in ('SC1,0,1,1,0,0,90,180,-90,90,270,90,nan',
                     'G3,100,90', 'HC1,0,0,1,0,0,1,2,9000,9000,18000,18000'):
            self.assertIsNone(parse_line(line))
        self.assertTrue(servo_limits([0,90,185,-90,90,270]))
        self.assertFalse(servo_limits([90,90,180,-90,90,270]))
        self.assertFalse(servo_limits([0,90,180,-90,90,275]))
        self.assertFalse(servo_limits([0,90,180.5,-90,90,270]))
        self.assertTrue(head_limits([-3,2,500,36000,4500,4500]))
        self.assertFalse(head_limits([-2,2,4500,4500,4500,4500]))

    def test_retries_keep_request_id_and_reject_unrelated_reply(self):
        commands = Commands()
        first = commands.start('S',3,[1,5,0,0,0,0],0)
        request = commands.sequence
        self.assertIsNone(commands.reply('SC1',(0,request+1,3,0),1))
        self.assertIsNone(commands.reply('SC1',(0,request,2,0),1))
        self.assertIsNone(commands.retry(2.99))
        self.assertEqual(commands.retry(3),first)
        self.assertEqual(commands.retry(6),first)
        self.assertEqual(commands.retry(9),'timeout')
        self.assertIsNone(commands.pending)

    def test_busy_does_not_finish_capture(self):
        commands = Commands()
        commands.start('H',4,[1,1,2,4500,4500,3000,3000],0)
        request = commands.sequence
        self.assertEqual(commands.reply('HC1',(0,request,4,1),2),'busy')
        self.assertIsNone(commands.retry(4))
        self.assertEqual(commands.reply('HC1',(0,request,4,0),4),'done')

    def test_camera_forward_left_up_and_custom_center(self):
        for pan,tilt,expected in ((90,90,(1,0,0)),(180,90,(0,1,0)),(90,180,(0,0,1))):
            matrix = camera_rotation(pan,tilt)
            for i in range(3):
                self.assertAlmostEqual(matrix[i][0],expected[i])
        self.assertEqual(camera_rotation(100,80,100,80),camera_rotation(90,90))
        matrix = camera_rotation(37,-23)
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(sum(matrix[k][i]*matrix[k][j] for k in range(3)),float(i==j))


class DeviceWorkflowTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.device = DemoLink(self.clock)
        self.device.automatic = False
        self.sent = []
        def send(wire):
            self.sent.append(wire)
            return self.device.send(wire)
        self.model = Controller(send,self.clock)
        self.advance(.5)

    def drain(self):
        while True:
            try:
                kind,value = self.device.events.get_nowait()
            except queue.Empty:
                return
            if kind == 'connected':
                self.model.connection(True)
            elif kind == 'frame':
                self.model.receive(*value)

    def advance(self,seconds):
        for _ in range(math.ceil(seconds/.05)):
            self.clock.now += .05
            self.device.tick()
            self.drain()
            self.model.tick()
            self.drain()

    def test_connection_queries_settings_without_moving(self):
        self.assertIsNotNone(self.model.limits)
        self.assertIsNotNone(self.model.mapping)
        self.assertEqual(len(self.sent),3)
        self.assertTrue(all(w.startswith((b'@S,1,',b'@H,1,',b'@M,1,')) for w in self.sent))
        self.assertEqual(self.model.speed,35)
        self.assertEqual(self.device.mode,0)
        self.assertEqual(self.device.target,[90,90])

    def test_jog_retry_only_moves_once(self):
        self.assertTrue(self.model.servo(3,[1,5]))
        wire = self.sent[-1]
        self.device.send(wire)
        self.advance(.5)
        self.assertEqual(self.device.position,[95,90])
        self.assertFalse(self.model.busy)

    def test_edit_limits_and_use_custom_centers(self):
        self.assertTrue(self.model.servo(2,[-10,100,185,-90,80,270]))
        self.advance(.1)
        self.assertEqual(self.model.limits,[-10,100,185,-90,80,270])
        self.assertTrue(self.model.servo(4))
        self.advance(.5)
        self.assertEqual(self.device.position,[100,80])
        self.assertFalse(self.model.servo(2,[0,90,90,-90,90,270]))

    def test_all_five_poses_block_manual_and_finish(self):
        self.assertTrue(self.model.head(3))
        self.advance(.1)
        for step in range(1,6):
            self.assertEqual(self.model.step,step)
            self.assertFalse(self.model.servo(3,[1,5]))
            self.assertFalse(self.model.key('i'))
            self.assertTrue(self.model.head(4))
            self.advance(.2)
            self.assertTrue(self.model.busy)
            self.advance(.6)
        self.assertEqual(self.model.step,6)
        self.assertEqual(self.model.mapping[2:],[4500,4500,3000,3000])
        self.assertTrue(self.model.key('i'))
        self.advance(.1)
        self.assertEqual(self.model.frame[8],1)

    def test_recenter_claims_manual_or_released_control(self):
        for action in ('manual','release'):
            if action == 'manual':
                self.model.servo(3,[1,5])
            else:
                self.model.key('v')
            self.advance(.2)
            self.assertEqual(self.model.frame[5],2 if action=='manual' else 4)
            self.assertTrue(self.model.key('i'))
            self.advance(.3)
            self.assertEqual(self.model.frame[5],1)
            self.assertEqual(self.device.position,[90,90])
            self.assertIn('Head tracking active',self.model.message)

    def test_unanswered_recenter_does_not_wait_forever(self):
        self.model.sender = lambda wire: True
        self.assertTrue(self.model.key('i'))
        self.advance(2.2)
        self.assertIn('Tracking did not start',self.model.message)

    def test_cancel_and_close_during_capture(self):
        self.model.head(3)
        self.advance(.1)
        self.model.head(4)
        self.advance(.1)
        self.assertIn(b'@H,5,',self.model.closing_wire())
        self.assertTrue(self.model.head(5))
        self.advance(.8)
        self.assertEqual(self.model.step,0)
        self.assertFalse(self.model.busy)
        self.assertEqual(self.model.closing_wire(),b'')

    def test_disconnect_drops_pending_and_does_not_repeat_movement(self):
        self.model.servo(3,[1,5])
        self.model.connection(False)
        self.clock.now += 4
        self.model.tick()
        self.assertIsNone(self.model.commands.pending)
        self.assertFalse(self.model.key('i'))
        self.assertFalse(self.model.servo(3,[1,5]))
        self.sent.clear()
        self.model.connection(True)
        self.advance(.4)
        self.assertTrue(all(w.startswith((b'@S,1,',b'@H,1,',b'@M,1,')) for w in self.sent))

    def test_stale_data_disables_controls_and_clears_pending(self):
        self.model.servo(3,[1,5])
        self.clock.now += 1
        self.model.tick()
        self.assertFalse(self.model.fresh)
        self.assertFalse(self.model.busy)
        self.assertFalse(self.model.key('v'))

    def test_head_disconnected_still_allows_manual(self):
        self.device.headset = False
        self.advance(.1)
        self.assertFalse(self.model.head_fresh)
        self.assertIsNone(self.model.mapping)
        self.assertFalse(self.model.key('i'))
        self.assertTrue(self.model.servo(3,[2,-5]))

    def test_speed_save_confirmed_without_enabling_or_moving_released_servos(self):
        self.model.key('v'); self.advance(.1)
        self.assertTrue(self.model.motion(20))
        self.assertEqual(self.model.speed,35)
        self.advance(.1)
        self.assertEqual(self.model.speed,20)
        self.assertEqual(self.device.mode,4)
        self.assertEqual(self.device.position,[90,90])
        for speed in (4,101,20.5,float('nan')):
            self.assertFalse(self.model.motion(speed))

    def test_old_firmware_speed_probe_never_blocks_existing_controls(self):
        self.model.speed=None; self.model.motion_probe=None
        send=self.model.sender
        self.model.sender=lambda wire: True if wire.startswith(b'@M,') else send(wire)
        self.advance(3)
        self.assertTrue(self.model.speed_unavailable)
        self.assertFalse(self.model.busy)
        self.assertTrue(self.model.servo(3,[1,5]))
        self.advance(.5)
        self.assertEqual(self.device.position,[95,90])

    def test_speed_reply_validation(self):
        self.assertEqual(parse_line('MC1,20,2,2,0,35'),('MC1',(20,2,2,0,35)))
        for line in ('MC1,20,2,2,0,0','MC1,20,2,2,0,101','MC1,20,2,3,0,35',
                     'MC1,20,2,2,0,nan','MC1,20,2,2,0,35,80'):
            self.assertIsNone(parse_line(line))


class TransportTests(unittest.TestCase):
    def test_auto_only_native_esp32_and_manual_port_override(self):
        ports = [types.SimpleNamespace(device='COM5',vid=0x303a),
                 types.SimpleNamespace(device='COM9',vid=0x1234)]
        with patch('transport.list_ports.comports',return_value=ports):
            self.assertEqual(SerialLink().candidates(),['COM5'])
            self.assertEqual(SerialLink('COM9').candidates(),['COM9'])

    def test_disconnected_commands_never_queue(self):
        worker = SerialLink()
        self.assertFalse(worker.send(b'i'))
        self.assertTrue(worker.outgoing.empty())
        worker.connected = True
        worker.generation = 4
        self.assertTrue(worker.send(b'x'))
        self.assertEqual(worker.outgoing.get_nowait(),(4,b'x'))
        worker.stop()
        self.assertFalse(worker.send(b'i'))


if __name__ == '__main__':
    unittest.main()

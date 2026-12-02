import asyncio
import unittest
from unittest.mock import patch
from ble_transport import BleLink, PC_SERVICE, PC_NOTIFY, PC_WRITE, command_chunks

G3=b'G3,100,90,90,1500,1500,0,1,1,0,100,0,0,0,0,0,9.807\n'


class FakeClient:
    current=None
    def __init__(self,device,**kwargs):
        FakeClient.current=self
        self.kwargs=kwargs
        self.services=self
        self.is_connected=False
        self.writes=[]
    async def connect(self): self.is_connected=True
    async def disconnect(self): self.is_connected=False
    def get_service(self,uuid): return self if uuid==PC_SERVICE else None
    async def start_notify(self,uuid,callback):
        assert uuid==PC_NOTIFY
        callback(None,G3[:20]); callback(None,G3[20:])
    async def write_gatt_char(self,uuid,wire,response):
        assert uuid==PC_WRITE and response
        self.writes.append(wire)


class BleTransportTests(unittest.IsolatedAsyncioTestCase):
    def test_command_lines_fit_minimum_mtu(self):
        wire=b'@H,4,123456789,2,-3,1,4500,4500,3000,3000\n'
        chunks=command_chunks(wire)
        self.assertTrue(all(len(chunk)<=20 for chunk in chunks))
        self.assertEqual(b''.join(chunks),wire)
        self.assertEqual(command_chunks(b'i'),[b'i\n'])

    async def test_live_frames_and_stale_outgoing_generation(self):
        worker=BleLink()
        worker.stop_event=asyncio.Event()
        worker.outgoing.put((0,b'v')) # This belongs to the previous connection.
        with patch('ble_transport.BleakClient',FakeClient):
            task=asyncio.create_task(worker.session('receiver'))
            for _ in range(40):
                if worker.connected: break
                await asyncio.sleep(.01)
            self.assertTrue(worker.connected)
            self.assertTrue(worker.send(b'x'))
            await asyncio.sleep(.08)
            worker.stop()
            await asyncio.wait_for(task,1)
        client=FakeClient.current
        self.assertEqual(client.writes,[b'x\n'])
        self.assertFalse(client.is_connected)
        self.assertEqual(client.kwargs['winrt'],{'use_cached_services':False})
        self.assertNotIn('services',client.kwargs)
        self.assertFalse(worker.connected)
        self.assertTrue(worker.outgoing.empty())
        events=[]
        while not worker.events.empty(): events.append(worker.events.get_nowait())
        self.assertTrue(any(kind=='frame' and value[0]=='G3' for kind,value in events))
        self.assertTrue(any(kind=='disconnected' for kind,_ in events))

    async def test_scan_cancel_is_prompt(self):
        worker=BleLink()
        worker.stop_event=asyncio.Event()
        task=asyncio.create_task(worker.interruptible(asyncio.sleep(60)))
        await asyncio.sleep(.01)
        worker.stop_event.set()
        with self.assertRaises(asyncio.CancelledError):
            await asyncio.wait_for(task,.5)

    async def test_close_sends_wizard_cancel_without_replaying_queue(self):
        worker=BleLink()
        worker.stop_event=asyncio.Event()
        with patch('ble_transport.BleakClient',FakeClient):
            task=asyncio.create_task(worker.session('receiver'))
            for _ in range(40):
                if worker.connected: break
                await asyncio.sleep(.01)
            worker.stop(b'@H,5,44,0,1,2,4500,4500,3000,3000\nx')
            await asyncio.wait_for(task,1)
        self.assertEqual(b''.join(FakeClient.current.writes),b'@H,5,44,0,1,2,4500,4500,3000,3000\nx\n')


if __name__=='__main__':
    unittest.main()

"""Direct receiver BLE link, on its own asyncio/MTA thread (no USB bridge)."""
import asyncio
import contextlib
import queue
import sys
import time
from bleak import BleakClient, BleakScanner
from protocol import Decoder
from transport import LinkWorker

ADVERTISED_SERVICE = '7af71001-c0de-4b10-a91b-7170616e7469'
PC_SERVICE = '7af71201-c0de-4b10-a91b-7170616e7469'
PC_NOTIFY = '7af71202-c0de-4b10-a91b-7170616e7469'
PC_WRITE = '7af71203-c0de-4b10-a91b-7170616e7469'


def command_chunks(wire):
    """Newline framing and 20-byte chunks also work with the minimum ATT MTU."""
    wire = wire.rstrip(b'\r\n')+b'\n'
    return [wire[i:i+20] for i in range(0,len(wire),20)]


class BleLink(LinkWorker):
    def __init__(self):
        super().__init__()
        self.loop = self.stop_event = None

    def stop(self, close_wire=b''):
        super().stop(close_wire)
        if self.loop and self.stop_event:
            with contextlib.suppress(RuntimeError):
                self.loop.call_soon_threadsafe(self.stop_event.set)

    async def interruptible(self, awaitable):
        action = asyncio.ensure_future(awaitable)
        stopping = asyncio.create_task(self.stop_event.wait())
        try:
            done,_ = await asyncio.wait((action,stopping),return_when=asyncio.FIRST_COMPLETED)
            if stopping in done:
                raise asyncio.CancelledError()
            return await action
        finally:
            for task in (action,stopping):
                if not task.done():
                    task.cancel()
            await asyncio.gather(action,stopping,return_exceptions=True)

    async def write(self, client, wire):
        for chunk in command_chunks(wire):
            await asyncio.wait_for(client.write_gatt_char(PC_WRITE,chunk,response=True),3)

    async def session(self, device):
        # Enumerate all services. Filtering service discovery caused Windows
        # ERROR_BAD_COMMAND on this PC with the old telemetry bridge.
        client = BleakClient(device,timeout=12,winrt={'use_cached_services':False})
        decoder = Decoder()
        last_frame = time.monotonic()
        self.generation += 1
        generation = self.generation
        accepting = True

        def receive(_, data):
            nonlocal last_frame
            if not accepting or generation != self.generation:
                return
            for kind,values in decoder.feed(bytes(data)):
                if kind == 'G3':
                    last_frame = time.monotonic()
                    if not self.connected:
                        self.connected = True
                        self.event('connected','Bluetooth')
                if self.connected:
                    self.event('frame',(kind,values))

        try:
            self.event('status','Connecting to receiver over Bluetooth…')
            await self.interruptible(client.connect())
            if client.services.get_service(PC_SERVICE) is None:
                raise RuntimeError('Receiver needs the updated PC Bluetooth firmware.')
            await self.interruptible(client.start_notify(PC_NOTIFY,receive))
            last_frame = time.monotonic()
            while client.is_connected and not self.stopping.is_set():
                if time.monotonic()-last_frame > (2 if self.connected else 5):
                    raise TimeoutError('Receiver Bluetooth telemetry stopped.')
                if self.connected:
                    try:
                        queued_generation,wire = self.outgoing.get_nowait()
                    except queue.Empty:
                        pass
                    else:
                        if queued_generation == generation:
                            await self.interruptible(self.write(client,wire))
                await asyncio.sleep(.025)
        finally:
            accepting = False
            was_connected = self.connected
            self.connected = False
            if self.stopping.is_set() and was_connected and self.close_wire and client.is_connected:
                with contextlib.suppress(Exception):
                    await asyncio.wait_for(self.write(client,self.close_wire),2)
            while not self.outgoing.empty():
                with contextlib.suppress(queue.Empty):
                    self.outgoing.get_nowait()
            with contextlib.suppress(Exception):
                await asyncio.wait_for(client.disconnect(),4)
            if was_connected:
                self.event('disconnected','Bluetooth')

    async def main(self):
        self.loop = asyncio.get_running_loop()
        self.stop_event = asyncio.Event()
        if self.stopping.is_set():
            self.stop_event.set()
        while not self.stopping.is_set():
            try:
                self.event('status','Looking for C3-Gimbal-RX over Bluetooth…')
                device = await self.interruptible(BleakScanner.find_device_by_filter(
                    lambda _,adv: ADVERTISED_SERVICE in [u.lower() for u in adv.service_uuids],
                    timeout=5,service_uuids=[ADVERTISED_SERVICE]))
                if device:
                    await self.session(device)
                else:
                    self.event('status','Receiver not found. Check its power and PC Bluetooth.')
                await self.interruptible(asyncio.sleep(1.2))
            except asyncio.CancelledError:
                break
            except Exception as error:
                self.event('status',f'Bluetooth: {error} Retrying…')
                try:
                    await self.interruptible(asyncio.sleep(2))
                except asyncio.CancelledError:
                    break

    def run(self):
        try:
            if sys.platform == 'win32':
                from bleak.backends.winrt.util import uninitialize_sta
                uninitialize_sta()
            asyncio.run(self.main())
        except Exception as error:
            self.event('status',f'Bluetooth unavailable: {error}')
        finally:
            self.loop = self.stop_event = None

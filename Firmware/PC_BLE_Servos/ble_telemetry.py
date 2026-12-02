"""Subscribe to the thumbstick host and forward viewer frames to Octave on this PC."""
import asyncio
import socket
import struct
import sys

from bleak import BleakClient, BleakError, BleakScanner

SERVICE = "7af71101-c0de-4b10-a91b-7170616e7469"
NOTIFY = "7af71102-c0de-4b10-a91b-7170616e7469"
FRAME = struct.Struct("<HBBIhhHHbbBB")
DESTINATION = ("127.0.0.1", 47625)


def viewer_lines(data):
    """Return complete G3/J1 records and whether the receiver feedback is fresh."""
    if len(data) != FRAME.size:
        return None
    magic, version, link, ms, pan, tilt, pan_us, tilt_us, x, y, buttons, flags = FRAME.unpack(data)
    if magic != 0x5654 or version != 1 or link not in (0, 1, 3):
        return None
    if abs(x) > 100 or abs(y) > 100 or buttons & ~3 or flags & ~7:
        return None
    lines = []
    fresh = link == 3
    if fresh:
        if not (-90 <= pan <= 270 and -90 <= tilt <= 270):
            return None
        if flags & 4:
            if (pan_us, tilt_us) != (0, 0):
                return None
            mode = 4
        else:
            if not (500 <= pan_us <= 2500 and 500 <= tilt_us <= 2500):
                return None
            mode = 2 if flags & 2 else flags & 1
        lines.append(f"G3,{ms},{pan},{tilt},{pan_us},{tilt_us},{mode},1,0,0,0,0,0,0,0,0,0\n")
    lines.append(f"J1,{ms},1,{x},{y},{buttons}\n")
    return "".join(lines).encode("ascii"), fresh


async def relay(client, udp):
    loop = asyncio.get_running_loop()
    last = loop.time()
    previous_fresh = None

    def receive(_, data):
        nonlocal last, previous_fresh
        result = viewer_lines(data)
        if result is None:
            return
        lines, fresh = result
        udp.sendto(lines, DESTINATION)
        last = loop.time()
        if previous_fresh != fresh:
            print("Receiving stick and gimbal position." if fresh else
                  "Receiving stick. Waiting for fresh gimbal feedback.", flush=True)
            previous_fresh = fresh

    await client.start_notify(NOTIFY, receive)
    try:
        while client.is_connected:
            await asyncio.sleep(0.25)
            if loop.time() - last > 8:
                raise TimeoutError("Telemetry stopped")
    finally:
        udp.sendto(b"J1,0,0,0,0,0\n", DESTINATION)


async def main():
    print("Enable PC Bluetooth. In the viewer folder run gimbal_live('ble').")
    print("Leave this window open during use. Ctrl+C closes the bridge.", flush=True)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        while True:
            stage = "scanning for the host"
            try:
                print("Looking for the thumbstick telemetry service...", flush=True)
                device = await BleakScanner.find_device_by_filter(
                    lambda _, adv: SERVICE in [u.lower() for u in adv.service_uuids],
                    timeout=6, service_uuids=[SERVICE])
                if device is None:
                    print("Power the updated thumbstick host with the stick centered.", flush=True)
                else:
                    stage = "opening host services"
                    print("Found thumbstick host. Opening its Bluetooth services...", flush=True)
                    # Windows can return ERROR_BAD_COMMAND for discovery restricted
                    # to this UUID. Enumerate all services, then subscribe by UUID.
                    async with BleakClient(device, timeout=12,
                                           winrt={"use_cached_services": False}) as client:
                        stage = "subscribing to or receiving telemetry"
                        print("Connected to thumbstick host.", flush=True)
                        await relay(client, udp)
            except (BleakError, OSError, TimeoutError) as exc:
                print(f"Bluetooth error while {stage} ({exc}). Retrying...", flush=True)
            await asyncio.sleep(1)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        sys.exit(0)

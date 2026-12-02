#!/usr/bin/env python3
"""Serve a receiver's live aircraft words as a raw Mode S ("AVR") TCP feed.

The firmware prints each decoded word as "*<hex>;" over USB serial, over
Bluetooth LE (Nordic UART Service) on the T-Echo, and over TCP port 30002
on WiFi boards. readsb, dump1090 and tar1090 read that format, so this
bridge only has to carry the lines:

    adsb_bridge.py --serial /dev/ttyACM0             # USB
    adsb_bridge.py --ble                             # first ADSB-* board in range
    adsb_bridge.py --ble ADSB-TEcho-1A2B --listen 30002
    adsb_bridge.py --serial /dev/ttyACM0 --connect 127.0.0.1:30001

--listen (default 30002) serves every client that connects, for example
readsb --net-connector=<bridge-host>,30002,raw_in. --connect pushes to a
readsb raw input port (--net-ri-port, usually 30001) and reconnects.

Requires pyserial for --serial and bleak for --ble.
"""
import argparse
import asyncio
import logging
import re
import sys

NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # notifications from the board
NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # writes to the board
WORD = re.compile(rb"^\*([0-9a-fA-F]{14}|[0-9a-fA-F]{28});$")
log = logging.getLogger("adsb-bridge")


class Hub:
    """Fan one stream of lines out to TCP clients and an optional upstream."""

    def __init__(self):
        self.clients = set()
        self.frames = 0

    def publish(self, line: bytes):
        line = line.strip()
        if not WORD.match(line):
            if line:
                log.debug("board: %s", line.decode(errors="replace"))
            return
        self.frames += 1
        data = line.lower() + b"\n"
        for writer in list(self.clients):
            if writer.transport.get_write_buffer_size() > 1 << 16:
                continue  # a stalled client misses words rather than block others
            writer.write(data)

    async def serve(self, host: str, port: int):
        async def client(reader, writer):
            peer = writer.get_extra_info("peername")
            log.info("client %s connected", peer)
            self.clients.add(writer)
            try:
                await reader.read()  # wait for the client to go away
            finally:
                self.clients.discard(writer)
                writer.close()
                log.info("client %s left", peer)

        server = await asyncio.start_server(client, host, port)
        log.info("serving raw Mode S on %s:%d", host, port)
        async with server:
            await server.serve_forever()

    async def push(self, host: str, port: int):
        while True:
            writer = None
            try:
                reader, writer = await asyncio.open_connection(host, port)
                log.info("pushing to %s:%d", host, port)
                self.clients.add(writer)
                await reader.read()
            except OSError as err:
                log.warning("upstream %s:%d: %s", host, port, err)
            finally:
                # EOF from upstream does not close our side: drop it ourselves
                # so reconnects do not pile up half-open writers.
                if writer is not None:
                    self.clients.discard(writer)
                    writer.close()
            await asyncio.sleep(5)


class LineSplitter:
    def __init__(self, hub: Hub):
        self.hub, self.buf = hub, b""

    def feed(self, data: bytes):
        self.buf += data
        *lines, self.buf = self.buf.split(b"\n")
        for line in lines:
            self.hub.publish(line)
        if len(self.buf) > 4096:
            self.buf = b""


async def read_serial(port: str, hub: Hub):
    import serial  # pyserial

    splitter = LineSplitter(hub)
    loop = asyncio.get_running_loop()
    while True:
        try:
            dev = serial.Serial(port, 115200, timeout=0.2)
            log.info("reading %s", port)
            while True:
                data = await loop.run_in_executor(None, dev.read, 512)
                if data:
                    splitter.feed(data)
        except (OSError, serial.SerialException) as err:
            log.warning("serial %s: %s", port, err)
            await asyncio.sleep(3)


async def read_ble(name: str, hub: Hub):
    from bleak import BleakClient, BleakScanner

    splitter = LineSplitter(hub)
    while True:
        device = await BleakScanner.find_device_by_filter(
            lambda d, ad: bool(d.name) and (d.name == name if name else d.name.startswith("ADSB-")),
            timeout=15,
        )
        if not device:
            log.info("no ADSB-* board advertising yet")
            continue
        try:
            async with BleakClient(device) as client:
                log.info("connected to %s (%s)", device.name, device.address)
                await client.start_notify(NUS_TX, lambda _, data: splitter.feed(bytes(data)))
                await client.write_gatt_char(NUS_RX, b"status\n", response=False)
                while client.is_connected:
                    await asyncio.sleep(1)
        except Exception as err:  # bleak raises platform-specific errors
            log.warning("bluetooth %s: %s", device.name, err)
        await asyncio.sleep(3)


async def report(hub: Hub, every: int):
    while True:
        await asyncio.sleep(every)
        log.info("%d aircraft words so far, %d clients", hub.frames, len(hub.clients))


async def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--serial", metavar="PORT", help="USB serial port of the board")
    src.add_argument("--ble", nargs="?", const="", metavar="NAME", help="Bluetooth name (default: any ADSB-*)")
    p.add_argument("--listen", type=int, default=30002, metavar="PORT", help="raw TCP port to serve (0 = off)")
    p.add_argument("--bind", default="0.0.0.0")
    p.add_argument("--connect", metavar="HOST:PORT", help="also push to a readsb raw input")
    p.add_argument("-v", "--verbose", action="store_true")
    a = p.parse_args()
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    hub = Hub()
    tasks = [report(hub, 60)]
    tasks.append(read_serial(a.serial, hub) if a.serial else read_ble(a.ble, hub))
    if a.listen:
        tasks.append(hub.serve(a.bind, a.listen))
    if a.connect:
        host, _, port = a.connect.rpartition(":")
        tasks.append(hub.push(host or "127.0.0.1", int(port)))
    await asyncio.gather(*tasks)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        sys.exit(0)

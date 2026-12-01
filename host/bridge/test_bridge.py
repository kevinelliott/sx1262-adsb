import asyncio
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import adsb_bridge  # noqa: E402


class BridgeTest(unittest.TestCase):
    def test_only_aircraft_words_are_served(self):
        async def run():
            hub = adsb_bridge.Hub()
            server = asyncio.create_task(hub.serve("127.0.0.1", 39123))
            await asyncio.sleep(0.1)
            reader, writer = await asyncio.open_connection("127.0.0.1", 39123)
            await asyncio.sleep(0.1)
            split = adsb_bridge.LineSplitter(hub)
            split.feed(b"SXSTATUS abc ready=1\r\n*8D4BAA79580DB4913FE0A3BE306B;\r")
            split.feed(b"\n*5d4baa79580db4;\n*zz;\n*8d4baa;\n")
            got = [await asyncio.wait_for(reader.readline(), 1) for _ in range(2)]
            writer.close()
            server.cancel()
            return got, hub.frames

        got, frames = asyncio.run(run())
        self.assertEqual(got, [b"*8d4baa79580db4913fe0a3be306b;\n", b"*5d4baa79580db4;\n"])
        self.assertEqual(frames, 2)


if __name__ == "__main__":
    unittest.main()

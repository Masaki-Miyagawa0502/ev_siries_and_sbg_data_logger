import math
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from device_parsers import SbgStreamParser, EvStreamParser, sbg_crc, ev_series_crc


def ev_series_frame(command, payload):
    body = bytes((0xAA, 0x55, 1 + len(payload) + 2, command)) + payload
    return body + struct.pack("<H", ev_series_crc(body))


def sbg_frame(message_id, payload, message_class=0):
    body = bytes((message_id, message_class)) + struct.pack("<H", len(payload)) + payload
    return b"\xff\x5a" + body + struct.pack("<H", sbg_crc(body)) + b"\x33"


class EvParserTests(unittest.TestCase):
    def setUp(self):
        self.frames = {
            0x10: ev_series_frame(0x10, struct.pack("<Ifff", 123, 10.0, -2.0, 3.0)),
            0x11: ev_series_frame(0x11, struct.pack("<Iffff", 124, 1.0, 0.0, 0.0, 0.0)),
            0x12: ev_series_frame(0x12, struct.pack("<Iffffffh", 125, 1, 2, 3, 4, 5, 6, -123)),
            0x13: ev_series_frame(0x13, struct.pack("<ffiiffBBHffffBBBBffhHBBBBBBI", 7, 8, 350000000, 1390000000, 9, 10, 1, 2, 3, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, -21, 2026, 8, 18, 1, 2, 3, 4, 126)),
            0x14: ev_series_frame(0x14, struct.pack("<IiifffBB", 127, 350000000, 1390000000, 22, 23, 24, 25, 26)),
        }

    def test_all_messages_decode(self):
        parser = EvStreamParser()
        result = parser.feed(b"".join(self.frames.values()), 999)
        self.assertEqual([x.kind for x in result], ["euler", "quaternion", "imu", "gnss", "fusion"])
        self.assertEqual(result[0].values["device_timestamp_ms"], 123)
        self.assertEqual(result[2].values["temperature_raw"], -123)
        self.assertEqual(result[3].values["latitude_raw"], 350000000)
        self.assertEqual(result[4].values["confidence_raw"], 25)
        self.assertTrue(all(x.rx_stamp_ns == 999 for x in result))

    def test_partial_uses_completing_read_stamp(self):
        parser = EvStreamParser()
        frame = self.frames[0x10]
        self.assertEqual(parser.feed(frame[:-1], 100), [])
        result = parser.feed(frame[-1:], 200)
        self.assertEqual(result[0].rx_stamp_ns, 200)

    def test_garbage_and_two_frames(self):
        parser = EvStreamParser()
        result = parser.feed(b"garbage" + self.frames[0x10] + self.frames[0x11], 300)
        self.assertEqual(len(result), 2)
        self.assertEqual(parser.discarded_bytes, 7)

    def test_crc_failure_resynchronizes(self):
        parser = EvStreamParser()
        bad = bytearray(self.frames[0x12]); bad[10] ^= 1
        result = parser.feed(bytes(bad) + self.frames[0x10], 400)
        self.assertEqual([x.kind for x in result], ["euler"])
        self.assertEqual(parser.crc_errors, 1)

    def test_unknown_command_is_nonfatal(self):
        parser = EvStreamParser()
        unknown = ev_series_frame(0x17, b"abc")
        result = parser.feed(unknown + self.frames[0x10], 500)
        self.assertEqual([x.kind for x in result], ["euler"])
        self.assertEqual(parser.unknown_commands, 1)

    def test_real_capture_crc_when_available(self):
        capture = Path(__file__).resolve().parents[2] / "ev_series_capture.bin"
        if not capture.exists():
            self.skipTest("ev_series_capture.bin is not present")
        parser = EvStreamParser()
        result = parser.feed(capture.read_bytes(), 600)
        self.assertGreater(len(result), 12_000)
        self.assertEqual(parser.crc_errors, 0)
        self.assertEqual({x.kind for x in result}, {"euler", "quaternion", "imu", "gnss", "fusion"})


class SbgParserTests(unittest.TestCase):
    def test_required_logs_and_completing_stamp(self):
        imu = sbg_frame(3, struct.pack("<IHfffffffffffff", 1, 2, *range(3, 16)))
        quat = sbg_frame(7, struct.pack("<IfffffffI", 2, 1, 0, 0, 0, 0, 0, 0, 3))
        nav_payload = struct.pack("<IffffffdddffffI", 3, 1, 2, 3, 0, 0, 0, 35, 139, 10, 0, 0, 0, 0, 4)
        nav = sbg_frame(8, nav_payload)
        parser = SbgStreamParser()
        self.assertEqual(parser.feed(imu[:-2], 10), [])
        first = parser.feed(imu[-2:], 20)
        rest = parser.feed(quat + nav, 30)
        self.assertEqual(first[0].rx_stamp_ns, 20)
        self.assertEqual([x.kind for x in first + rest], ["imu", "quaternion", "fusion"])
        self.assertEqual(parser.crc_errors, 0)


if __name__ == "__main__":
    unittest.main()

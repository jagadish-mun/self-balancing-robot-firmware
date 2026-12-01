"""Unit tests for tools/protocol.py. Run: python3 -m unittest discover -s tools"""
import random
import struct
import unittest

import protocol as p


class ProtocolTest(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(p.crc16(b"123456789"), 0x29B1)

    def test_golden_drive_frame_matches_firmware(self):
        # Same bytes are asserted in tests/test_protocol.cpp (GoldenDriveFrameMatchesPythonTool).
        self.assertEqual(p.encode_drive(0.25, -0.5).hex(" ").upper(),
                         "A5 5A 15 08 00 00 80 3E 00 00 00 BF 72 DF")

    def test_roundtrip_gains(self):
        gains = [14.0, 0.0, 0.25, 0.35, 0.06, 0.0, 0.05, 0.0, 0.0, 0.97]
        frames = p.Parser().feed(p.encode_set_gains(gains))
        self.assertEqual(len(frames), 1)
        msg_id, payload = frames[0]
        self.assertEqual(msg_id, p.SET_GAINS)
        self.assertEqual([round(x, 5) for x in p.decode_gains(payload)], gains)

    def test_decode_state_layout(self):
        payload = struct.pack("<IBII10f", 1234, 4, 0x1, 0x8, *[float(i) for i in range(10)])
        self.assertEqual(len(payload), 53)
        s = p.decode_state(payload)
        self.assertEqual(s["state"], 4)
        self.assertEqual(s["pitch_rad"], 0.0)
        self.assertEqual(s["battery_v"], 9.0)
        self.assertEqual(p.fault_names(s["latched_faults"]), ["deadline"])

    def test_decode_imu_raw_layout(self):
        payload = struct.pack("<IBBII8f", 1000, 0, 0x68, 5000, 2,
                              0.0, 0.0, 9.8, 0.1, 0.2, 0.3, 30.0, 0.05)
        self.assertEqual(len(payload), 46)
        m = p.decode_imu_raw(payload)
        self.assertEqual(m["who_am_i"], 0x68)
        self.assertEqual(m["sample_count"], 5000)
        self.assertAlmostEqual(m["accel_mps2"][2], 9.8, places=5)
        self.assertAlmostEqual(m["gyro_rad_s"][2], 0.3, places=5)
        self.assertAlmostEqual(m["accel_pitch_rad"], 0.05, places=6)

    def test_crc_error_rejected(self):
        frame = bytearray(p.encode_drive(0.1, 0.2))
        frame[6] ^= 0x01
        parser = p.Parser()
        self.assertEqual(parser.feed(bytes(frame)), [])
        self.assertEqual(parser.crc_errors, 1)

    def test_resync_after_noise_and_split_feeds(self):
        rng = random.Random(3)
        frame = p.encode(p.ARM)
        parser = p.Parser()
        got = 0
        for _ in range(100):
            parser.feed(bytes(rng.randrange(256) for _ in range(300)))
            parser.feed(bytes(p.MAX_PAYLOAD + 4))  # flush any half-parsed "frame"
            got += len(parser.feed(frame[:3])) + len(parser.feed(frame[3:]))
        self.assertEqual(got, 100)


if __name__ == "__main__":
    unittest.main()

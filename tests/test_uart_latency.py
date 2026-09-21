import unittest

from tools.test_uart_latency import LatencyStats, build_probe_packet, parse_echoes


class UartLatencyTest(unittest.TestCase):
    def test_build_probe_packet_is_safe_and_contains_little_endian_timestamp(self):
        packet = build_probe_packet(0x01020304)

        self.assertEqual(len(packet), 16)
        self.assertEqual(packet[:3], bytes((0x43, 0x00, 0x00)))
        self.assertEqual(packet[3:11], bytes(8))
        self.assertEqual(packet[11:15], bytes((0x04, 0x03, 0x02, 0x01)))
        self.assertEqual(packet[15], 0xFF)

    def test_parse_echoes_handles_noise_fragmentation_and_invalid_frames(self):
        buffer = bytearray(b"\x99\xAC\x01\x04\x03")
        self.assertEqual(parse_echoes(buffer), [])

        buffer.extend(b"\x02\x01" + bytes(9) + b"\xCA")
        buffer.extend(b"\xAC\x02" + bytes(13) + b"\xCA")
        buffer.extend(b"\xAC\x01\xD4\xC3\xB2\xA1" + bytes(9) + b"\xCA")

        self.assertEqual(parse_echoes(buffer), [0x01020304, 0xA1B2C3D4])
        self.assertEqual(buffer, bytearray())

    def test_latency_stats_uses_uint32_wraparound_and_half_rtt(self):
        stats = LatencyStats()

        sample = stats.add(timestamp_ms=0xFFFFFFFE, receive_ms=3)

        self.assertIsNotNone(sample)
        self.assertEqual(sample.round_trip_ms, 5)
        self.assertEqual(sample.half_rtt_ms, 2.5)

    def test_latency_stats_handles_sentinel_duplicates_and_window_boundaries(self):
        stats = LatencyStats(max_round_trip_ms=2000)

        self.assertIsNone(stats.add(timestamp_ms=0, receive_ms=100))
        self.assertIsNone(stats.add(timestamp_ms=500, receive_ms=500))
        self.assertIsNotNone(stats.add(timestamp_ms=1000, receive_ms=1010))
        self.assertIsNone(stats.add(timestamp_ms=1000, receive_ms=1020))
        self.assertIsNotNone(stats.add(timestamp_ms=2000, receive_ms=3999))
        self.assertIsNone(stats.add(timestamp_ms=3000, receive_ms=5000))
        self.assertIsNone(stats.add(timestamp_ms=4000, receive_ms=6001))

    def test_summary_distinguishes_latest_value_from_maximum(self):
        stats = LatencyStats()
        stats.add(timestamp_ms=1000, receive_ms=1020)
        stats.add(timestamp_ms=2000, receive_ms=2008)

        summary = stats.summary()

        self.assertIn("最新=4.00ms", summary)
        self.assertIn("最大=10.00ms", summary)


if __name__ == "__main__":
    unittest.main()


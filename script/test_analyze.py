"""Offline regression tests: python -m unittest discover -s script -v."""
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import analyze
from device_parsers import ev_series_crc, sbg_crc


def sbg_frame(mid, payload):
    body = struct.pack('<BBH', mid, 0, len(payload)) + payload
    return b'\xff\x5a' + body + struct.pack('<H', sbg_crc(body)) + b'\x33'


def ev_frame(timestamp, lat=350000000, lon=1390000000):
    payload = struct.pack('<IiifffBB', timestamp, lat, lon, 12., 30., 1., 1, 2)
    body = b'\xaa\x55' + bytes([len(payload) + 3, 0x14]) + payload
    return body + struct.pack('<H', ev_series_crc(body))


class AnalyzeTests(unittest.TestCase):
    def test_old_and_new_names_and_legacy_sbg_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for name in ('sbg_base.bin', 'wow_wow_main.bin', 'ev_series_second.bin'):
                (folder / name).touch()
            (folder / 'session.json').write_text(json.dumps({'sbg_devices': [
                {'name': 'base', 'file': 'sbg_base.bin'}]}))
            devices = analyze.devices_in(folder)
            self.assertEqual({(d.name, d.type) for d in devices},
                             {('base', 'sbg'), ('ev_series', 'ev_series'), ('second', 'ev_series')})

    def test_clock_wrap_and_reset(self):
        clock = analyze.Timeline(.001)
        self.assertEqual(clock.advance(2**32 - 5), 0)
        self.assertAlmostEqual(clock.advance(5), .010)
        self.assertAlmostEqual(clock.advance(1005), 1.010)
        self.assertAlmostEqual(clock.advance(0), 1.010)
        self.assertEqual((clock.wraps, clock.resets, clock.segment), (1, 1, 1))

    def test_partial_crc_and_json_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'ev_series_main.bin'
            good = ev_frame(100)
            corrupt = bytearray(good)
            corrupt[8] ^= 1
            path.write_bytes(b'noise' + good + corrupt + ev_frame(200) + good[:7])
            target = Path(tmp) / 'out.json'
            summary, kind, points = analyze.export_json(analyze.Device('main', 'ev_series', path), target)
            data = json.loads(target.read_text())
            self.assertEqual(summary['records'], 2)
            self.assertEqual(summary['crc_errors'], 1)
            self.assertEqual(summary['trailing_bytes'], 7)
            self.assertFalse(data['host_rx_timestamp_available'])
            self.assertEqual(kind, 'fusion')
            self.assertEqual(points[0][1:3], (35., 139.))
            self.assertAlmostEqual(points[-1][0], .1)

    def test_unknown_sbg_payload_is_preserved(self):
        parser = analyze.ExportSbgParser()
        payload = b'\x00\x01\x02\x03'
        frame = sbg_frame(250, payload)
        self.assertEqual(parser.feed(frame[:6], 0), [])
        records = parser.feed(frame[6:], 0)
        self.assertEqual(records[0].values['payload_hex'], payload.hex())
        self.assertFalse(records[0].values['decoded'])

    def test_invalid_positions_are_not_drawn(self):
        track = analyze.NavTrack(1e-6)
        values = dict(device_timestamp_us=0, latitude=48.4, longitude=-4.4, status=0)
        track.add(values, 'fusion')
        self.assertEqual(track.invalid_fix, 1)
        self.assertEqual(track.finish(), [])
        track.add(dict(values, status=0x80, device_timestamp_us=1000), 'fusion')
        self.assertEqual(len(track.finish()), 1)
        track.add(dict(values, status=0x80, latitude=float('nan')), 'fusion')
        self.assertEqual(track.rejected, 1)

    def test_json_nonfinite_and_nav_thinning(self):
        self.assertEqual(analyze.finite_json({'a': float('inf'), 'b': float('nan')}), {'a': None, 'b': None})
        track = analyze.NavTrack(.001)
        for i in range(45000):
            track.add(dict(device_timestamp_ms=i, latitude_raw=350000000,
                           longitude_raw=1390000000 + i), 'fusion')
        points = track.finish()
        self.assertLessEqual(len(points), 20002)
        self.assertEqual(points[0][0], 0)
        self.assertAlmostEqual(points[-1][0], 44.999)
        self.assertEqual(track.count, 45000)

    def test_gap_boundaries_survive_thinning_and_hold_until_resumption(self):
        track = analyze.NavTrack(.001)
        for i in range(40002):
            track.add(dict(device_timestamp_ms=i, latitude_raw=350000000,
                           longitude_raw=1390000000 + i), 'fusion')
        before = track.last
        track.add(dict(device_timestamp_ms=60000, latitude_raw=350000000,
                       longitude_raw=1390100000), 'fusion')
        after = track.last
        for i in range(60001, 100010):
            track.add(dict(device_timestamp_ms=i, latitude_raw=350000000,
                           longitude_raw=1390100000 + i), 'fusion')
        points = track.finish()
        self.assertIn(before, points)
        self.assertIn(after, points)
        self.assertNotEqual(before[3], after[3])
        holds = track.hold_intervals()
        self.assertEqual(len(holds), 1)
        times = [p[0] for p in points]
        starts = [h[0] for h in holds]
        for elapsed in (before[0] + .1, after[0] - .001):
            index, holding = analyze.navigation_at(times, holds, starts, elapsed)
            self.assertTrue(holding)
            self.assertEqual(points[index], before)
        index, holding = analyze.navigation_at(times, holds, starts, after[0])
        self.assertFalse(holding)
        self.assertEqual(points[index], after)

    def test_invalid_nav_keeps_leading_trailing_time(self):
        track = analyze.NavTrack(.001)
        def add(t, lat):
            track.add(dict(device_timestamp_ms=t, latitude_raw=lat,
                           longitude_raw=1390000000 if lat else 0), 'fusion')
        add(0, 0)
        add(2000, 350000000)
        add(3000, 0)
        add(8000, 0)
        points = track.finish()
        self.assertEqual(track.clock.elapsed, 8)
        self.assertEqual(track.hold_intervals(), [(2., 8.)])
        self.assertEqual(analyze.navigation_at([2.], [(2., 8.)], [2.], 1), (-1, False))
        self.assertEqual(analyze.navigation_at([2.], [(2., 8.)], [2.], 7), (0, True))

    def test_encoded_video_holds_marker_during_dropout(self):
        import cv2
        import numpy as np
        points = [(0., 35., 139., 0), (2., 35., 139.001, 0),
                  (12., 35., 139.002, 1), (20., 35., 139.003, 1)]
        pixels = np.array([[30, 75], [70, 75], [150, 75], [250, 75]], dtype=np.int32)
        with tempfile.TemporaryDirectory() as tmp, patch.multiple(
                analyze, WIDTH=320, HEIGHT=240, MAP_WIDTH=320, MAP_HEIGHT=100), patch.object(
                analyze, 'map_background', return_value=(np.full((100, 320, 3), 230, np.uint8), pixels, 'test')):
            path = Path(tmp) / 'hold.mp4'
            result = analyze.make_video(analyze.Device('main', 'ev_series', Path(tmp)),
                                        'fusion', points, path, Path(tmp), True, [(2., 12.)], 20.)
            self.assertEqual(result['duration_seconds'], 30.)
            cap = cv2.VideoCapture(str(path))
            try:
                for elapsed, expected_x in [(5., 70), (10., 70), (11.9, 70), (12.1, 150)]:
                    cap.set(cv2.CAP_PROP_POS_FRAMES, int(elapsed / 20 * 899))
                    ok, frame = cap.read()
                    self.assertTrue(ok)
                    crop = frame[150:185]
                    red = (crop[:, :, 2] > 200) & (crop[:, :, 1] < 100) & (crop[:, :, 0] < 100)
                    _, xs = np.where(red)
                    self.assertGreater(len(xs), 20)
                    self.assertAlmostEqual(float(xs.mean()), expected_x, delta=2.)
            finally:
                cap.release()

    def test_number_selection_retries(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / 'log_01'
            folder.mkdir()
            (folder / 'sbg_base.bin').touch()
            with patch('builtins.input', side_effect=['bad', '2', '1']):
                self.assertEqual(analyze.select_log(Path(tmp)), folder)

    def test_map_tiles_are_cached_and_projection_matches_coordinates(self):
        import cv2
        import io
        import numpy as np
        tile = np.full((256, 256, 3), (100, 150, 200), np.uint8)
        _, encoded = cv2.imencode('.png', tile)
        points = [(0, 35., 139., 0), (1, 35.0001, 139.0001, 0)]
        with tempfile.TemporaryDirectory() as tmp:
            with patch('urllib.request.urlopen', side_effect=lambda *a, **k: io.BytesIO(encoded.tobytes())) as fetch:
                bg, pixels, label = analyze.map_background(points, Path(tmp), False, cv2, np)
                self.assertTrue(fetch.called)
                self.assertEqual(label.split()[-1].split('/')[0], label.split()[-1].split('/')[1])
                self.assertTrue(np.all(bg == tile[0, 0]))
                self.assertGreater(pixels[1, 0], pixels[0, 0])
                self.assertLess(pixels[1, 1], pixels[0, 1])
            with patch('urllib.request.urlopen', side_effect=AssertionError('cache must prevent network')):
                cached, _, _ = analyze.map_background(points, Path(tmp), False, cv2, np)
                self.assertTrue(np.array_equal(bg, cached))
        # The inverse longitude calculation must not be displaced by 180 degrees.
        labels = []
        put_text = cv2.putText
        def capture_text(image, text, *args, **kwargs):
            labels.append(text)
            return put_text(image, text, *args, **kwargs)
        with tempfile.TemporaryDirectory() as tmp, patch.object(cv2, 'putText', side_effect=capture_text):
            analyze.map_background(points, Path(tmp), True, cv2, np)
        self.assertTrue(all(138 < float(label.split()[0]) < 140 for label in labels if label.endswith(' E')))

    def test_video_has_30_seconds_for_short_long_and_missing_nav(self):
        import cv2
        # Small canvas in this regression test; production uses 1280x720.
        with tempfile.TemporaryDirectory() as tmp, patch.multiple(
                analyze, WIDTH=320, HEIGHT=240, MAP_WIDTH=320, MAP_HEIGHT=100):
            device = analyze.Device('main', 'ev_series', Path(tmp) / 'input.bin')
            for label, points in [('short', [(0, 35., 139., 0), (.1, 35.001, 139.001, 0)]),
                                  ('long', [(0, 35., 139., 0), (10000., 35.001, 139.001, 0)]),
                                  ('missing', [])]:
                target = Path(tmp) / f'{label}.mp4'
                result = analyze.make_video(device, 'fusion', points, target, Path(tmp), True)
                self.assertEqual(result['duration_seconds'], 30)
                self.assertEqual(result['frames'], 900)
                capture = cv2.VideoCapture(str(target))
                count = 0
                while True:
                    ok, frame = capture.read()
                    if not ok:
                        break
                    self.assertEqual(frame.shape[:2], (240, 320))
                    count += 1
                capture.release()
                self.assertEqual(count, 900)


if __name__ == '__main__':
    unittest.main()

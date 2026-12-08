#!/usr/bin/env python3
"""Select serial logs, export per-device JSON and 30-second navigation MP4s.

Run with the workspace venv; ROS and Qt are not required. See script/README.md.
"""
from __future__ import annotations

import argparse
from bisect import bisect_right
from collections import Counter
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import re
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sbg_logger" / "src"))
from device_parsers import EvStreamParser, SbgStreamParser  # noqa: E402

DURATION = 30
FPS = 30
WIDTH, HEIGHT = 1280, 720
MAP_WIDTH, MAP_HEIGHT = 1280, 568
TILE_URL = "https://cyberjapandata.gsi.go.jp/xyz/pale/{z}/{x}/{y}.png"


class ExportSbgParser(SbgStreamParser):
    """Keep all CRC-valid eCom payloads, including logs not decoded by the UI."""

    @staticmethod
    def _decode(message_id, message_class, payload):
        parsed = SbgStreamParser._decode(message_id, message_class, payload)
        kind, values = parsed if parsed else (f"ecom_{message_class}_{message_id}", {})
        return kind, dict(values, message_id=message_id, message_class=message_class,
                          payload_hex=payload.hex(), decoded=parsed is not None)


@dataclass
class Device:
    name: str
    type: str
    path: Path


def devices_in(folder: Path) -> list[Device]:
    metadata = folder / "session.json"
    entries = []
    if metadata.exists():
        values = json.loads(metadata.read_text(encoding="utf-8"))
        entries = values.get("serial_devices", values.get("sbg_devices", []))
    result, seen = [], set()
    for item in entries:
        kind = item.get("type", "sbg")
        kind = "ev_series" if kind in ("wow", "ev", "ev_series") else kind
        filename = item.get("file", "")
        path = (folder / filename).resolve()
        if kind not in ("sbg", "ev_series") or not filename:
            continue
        if path.parent != folder.resolve():
            raise ValueError(f"ログフォルダ外のfile指定: {filename}")
        if not path.is_file():
            print(f"注意: シリアルファイルがありません: {path}", file=sys.stderr)
            continue
        name = item.get("name", path.stem)
        name = "ev_series" if name == "wow_main" else name.replace("wow", "ev_series")
        if path not in seen:
            result.append(Device(name, kind, path))
            seen.add(path)
    # Also support directories without session.json and unlisted serial files.
    for path in sorted(folder.glob("*.bin")):
        if path.resolve() in seen:
            continue
        for prefix, kind in (("sbg_", "sbg"), ("ev_series_", "ev_series"),
                             ("ev_", "ev_series"), ("wow_", "ev_series")):
            if path.stem.startswith(prefix):
                name = path.stem[len(prefix):]
                name = "ev_series" if name == "wow_main" else name.replace("wow", "ev_series")
                result.append(Device(name, kind, path.resolve()))
                break
    return result


def select_log(root: Path) -> Path:
    if not root.is_dir():
        raise ValueError(f"ログルートがありません: {root}")
    folders = sorted(p for p in root.iterdir() if p.is_dir() and any(p.glob("*.bin")))
    if not folders:
        raise ValueError(f".binを含むログフォルダがありません: {root}")
    print(f"\nログ一覧: {root}")
    for index, folder in enumerate(folders, 1):
        size = sum(p.stat().st_size for p in folder.glob("*.bin")) / 1024**2
        print(f"  {index:2d}: {folder.name}  ({size:.1f} MiB)")
    while True:
        answer = input("番号を入力してEnter（qで終了）: ").strip()
        if answer.lower() == "q":
            raise KeyboardInterrupt
        if answer.isdecimal() and 1 <= int(answer) <= len(folders):
            return folders[int(answer) - 1]
        print("一覧にある番号を指定してください。")


def finite_json(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: finite_json(v) for k, v in value.items()}
    return value


class Timeline:
    """Unwrap a single message stream's uint32 device clock without sorting it."""

    def __init__(self, scale):
        self.scale = scale
        self.previous = None
        self.elapsed = 0.0
        self.resets = 0
        self.wraps = 0
        self.segment = 0

    def advance(self, raw):
        if self.previous is not None:
            delta = raw - self.previous
            if delta < -(2**31):
                delta += 2**32
                self.wraps += 1
            elif delta < 0:
                # Unknown real downtime: do not invent it or connect across a reset.
                delta = 0
                self.resets += 1
                self.segment += 1
            self.elapsed += delta * self.scale
        self.previous = raw
        return self.elapsed


class NavTrack:
    """Bound video memory; JSON always retains every decoded sample."""

    def __init__(self, scale, gap_seconds=1.0):
        self.gap_seconds = gap_seconds
        self.holds = []
        self.protected_points = []
        self.clock = Timeline(scale)
        self.points = []
        self.count = 0
        self.rejected = 0
        self.invalid_fix = 0
        self.gap = False
        self.stride = 1
        self.last = None

    def add(self, values, kind):
        raw = values.get("device_timestamp_us", values.get("device_timestamp_ms"))
        if raw is None:
            return
        elapsed = self.clock.advance(raw)
        lat = values.get("latitude", values.get("latitude_raw", 0) / 1e7)
        lon = values.get("longitude", values.get("longitude_raw", 0) / 1e7)
        if not (math.isfinite(lat) and math.isfinite(lon) and -85.05112878 <= lat <= 85.05112878
                and -180 <= lon <= 180 and (lat != 0 or lon != 0)):
            self.rejected += 1
            self.gap = True
            return
        status = values.get("status", 0)
        if ((kind == "fusion" and "device_timestamp_us" in values and not status & 0x80)
                or (kind == "gps_position" and ((status & 0x3F) != 0 or ((status >> 6) & 0x3F) == 0))):
            self.invalid_fix += 1
            self.gap = True
            return
        interrupted = self.last is not None and (
            self.gap or elapsed - self.last[0] > self.gap_seconds
            or self.clock.segment != self.last[3])
        if interrupted:
            self.protected_points.append(self.last)
            if elapsed > self.last[0]:
                self.holds.append((self.last[0], elapsed))
            self.clock.segment += 1
        self.gap = False
        point = (elapsed, lat, lon, self.clock.segment)
        if interrupted:
            self.protected_points.append(point)
        self.last = point
        if self.count % self.stride == 0:
            self.points.append(point)
        self.count += 1
        if len(self.points) > 20000:
            self.points = self.points[::2]
            self.stride *= 2

    def hold_intervals(self):
        intervals = list(self.holds)
        if self.last is not None and self.gap and self.clock.elapsed > self.last[0]:
            intervals.append((self.last[0], self.clock.elapsed))
        return intervals

    def finish(self):
        # Never thin the samples bordering a dropout: that would hold an older
        # position, or delay the switch to the first sample after resumption.
        points = self.points + self.protected_points
        if self.last is not None:
            points = points + [self.last]
        return sorted(set(points), key=lambda p: (p[0], p[3]))


def export_json(device: Device, target: Path, gap_seconds=1.0):
    parser = ExportSbgParser() if device.type == "sbg" else EvStreamParser()
    counts = Counter()
    tracks = {k: NavTrack(1e-6 if device.type == "sbg" else 1e-3, gap_seconds)
              for k in ("fusion", "gps_position", "gnss")}
    partial = target.with_suffix(".json.partial")
    size = device.path.stat().st_size
    info = {
        "schema_version": 1, "device_name": device.name, "device_type": device.type,
        "source_file": str(device.path), "source_bytes": size,
        "host_rx_timestamp_available": False,
        "notes": ["Raw serial files contain no host RX timestamps; original device clocks are retained.",
                  "NaN and Infinity are represented by null.",
                  "SBG payload_hex retains all fields, including unimplemented message types.",
                  "EV unknown commands are counted but not decoded.",
                  "Video filters SBG invalid position flags and invalid coordinates. EV confidence/reliability flags are preserved without an assumed threshold."],
        "units": {
            "sbg": "timestamps: us; angles: rad; GPS course: deg; gyro: rad/s; acceleration: m/s^2; lat/lon: deg; altitude: m; vn/ve/vd: m/s",
            "ev_series": "timestamps: ms; angles/course/gyro: deg, deg/s; acceleration: m/s^2; latitude_raw/longitude_raw: 1e-7 deg; altitude: m; gnss velocity: km/h; fusion velocity: m/s; temperature_raw: 0.01 degC",
        },
    }
    last_report = time.monotonic()
    with device.path.open("rb") as source, partial.open("w", encoding="utf-8") as output:
        output.write(json.dumps(info, ensure_ascii=False, indent=2)[:-2] + ',\n  "records": [\n')
        first = True
        while chunk := source.read(64 * 1024):
            for frame in parser.feed(chunk, 0):
                counts[frame.kind] += 1
                record = {"kind": frame.kind, "values": finite_json(frame.values)}
                output.write(("" if first else ",\n") + json.dumps(record, ensure_ascii=False, allow_nan=False))
                first = False
                if frame.kind in tracks:
                    tracks[frame.kind].add(frame.values, frame.kind)
            if time.monotonic() - last_report > 3:
                print(f"  JSON {100 * source.tell() / max(size, 1):.0f}% / {sum(counts.values()):,} records", flush=True)
                last_report = time.monotonic()
        summary = {
            "records": sum(counts.values()), "counts_by_kind": dict(counts),
            "crc_errors": parser.crc_errors, "length_errors": parser.length_errors,
            "discarded_bytes": parser.discarded_bytes,
            "unknown_commands": getattr(parser, "unknown_commands", 0),
            "trailing_bytes": len(parser.buffer),
            "navigation": {k: {"coordinate_samples": t.count, "rejected_coordinates": t.rejected,
                               "invalid_fix_samples": t.invalid_fix, "clock_resets": t.clock.resets, "clock_wraps": t.clock.wraps,
                               "video_sample_stride": t.stride,
                               "timeline_end_seconds": t.clock.elapsed,
                               "gap_threshold_seconds": t.gap_seconds,
                               "hold_intervals_seconds": t.hold_intervals()} for k, t in tracks.items()},
        }
        output.write('\n  ],\n  "summary": ' + json.dumps(summary, indent=2) + '\n}\n')
    partial.replace(target)
    print(f"  JSON完了: {target.name}: {dict(counts)}", flush=True)
    for key in ("crc_errors", "length_errors", "discarded_bytes", "unknown_commands", "trailing_bytes"):
        if summary[key]:
            print(f"  注意: {key}={summary[key]}", flush=True)
    # Prefer integrated navigation; never interleave different navigation solutions.
    kind = next((k for k in ("fusion", "gps_position", "gnss") if tracks[k].count >= 2), None)
    if kind is None:
        kind = next((k for k, t in tracks.items() if t.count), "fusion")
    holds = tracks[kind].hold_intervals()
    if holds:
        print(f"  nav欠測: {len(holds)}区間 / 直前位置の保持時間合計 "
              f"{sum(end - start for start, end in holds):.3f}秒（デバイス時間）", flush=True)
    return summary, kind, tracks[kind].finish()


def project(latitudes, longitudes, np):
    lat = np.radians(latitudes)
    return np.column_stack(((longitudes + 180) / 360,
                            (1 - np.arcsinh(np.tan(lat)) / np.pi) / 2))


def map_background(points, cache: Path, offline: bool, cv2, np):
    coords = np.array(points, dtype=float)
    world = project(coords[:, 1], coords[:, 2], np)
    # Follow the short path across the international date line.
    world[:, 0] = np.unwrap(world[:, 0] * 2 * np.pi) / (2 * np.pi)
    low, high = world.min(axis=0), world.max(axis=0)
    zoom = 2
    for candidate in range(18, 1, -1):
        span = (high - low) * (256 * 2**candidate)
        if span[0] <= MAP_WIDTH - 140 and span[1] <= MAP_HEIGHT - 140:
            zoom = candidate
            break
    scale = 256 * 2**zoom
    origin = np.floor((low + high) * scale / 2 - np.array([MAP_WIDTH, MAP_HEIGHT]) / 2).astype(int)
    pixels = np.rint(world * scale - origin).astype(np.int32)
    background = np.full((MAP_HEIGHT, MAP_WIDTH, 3), (236, 239, 241), np.uint8)
    loaded = total = 0
    network_failed = offline
    last_report = time.monotonic()
    for ty in range(origin[1] // 256, (origin[1] + MAP_HEIGHT - 1) // 256 + 1):
        for tx in range(origin[0] // 256, (origin[0] + MAP_WIDTH - 1) // 256 + 1):
            total += 1
            if time.monotonic() - last_report > 3:
                print(f"  地図タイル: {total}枚目", flush=True)
                last_report = time.monotonic()
            if not 0 <= ty < 2**zoom:
                continue
            tile_path = cache / str(zoom) / str(tx % 2**zoom) / f"{ty}.png"
            tile = cv2.imread(str(tile_path)) if tile_path.exists() else None
            if tile is None and not network_failed:
                url = TILE_URL.format(z=zoom, x=tx % 2**zoom, y=ty)
                try:
                    request = urllib.request.Request(url, headers={"User-Agent": "SBG-EV-Serial-Analyzer/1.0"})
                    with urllib.request.urlopen(request, timeout=5) as response:
                        data = response.read(2 * 1024 * 1024)
                    tile = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                    if tile is None or tile.shape[:2] != (256, 256):
                        raise ValueError("invalid tile image")
                    tile_path.parent.mkdir(parents=True, exist_ok=True)
                    tile_path.write_bytes(data)
                except (OSError, ValueError) as exc:
                    print(f"  地図取得不可、未取得部分は座標グリッドを使用: {exc}", flush=True)
                    network_failed = True
            if tile is None or tile.shape[:2] != (256, 256):
                continue
            loaded += 1
            x, y = int(tx * 256 - origin[0]), int(ty * 256 - origin[1])
            x0, y0 = max(0, x), max(0, y)
            x1, y1 = min(MAP_WIDTH, x + 256), min(MAP_HEIGHT, y + 256)
            background[y0:y1, x0:x1] = tile[y0-y:y1-y, x0-x:x1-x]
    if loaded < total:
        for x in range(0, MAP_WIDTH, 160):
            cv2.line(background, (x, 0), (x, MAP_HEIGHT), (180, 185, 190), 1)
            lon = ((origin[0] + x) / scale * 360) % 360 - 180
            cv2.putText(background, f"{lon:.5f} E", (x + 3, 18), cv2.FONT_HERSHEY_SIMPLEX, .4, (80, 80, 80), 1)
        for y in range(70, MAP_HEIGHT, 100):
            cv2.line(background, (0, y), (MAP_WIDTH, y), (180, 185, 190), 1)
            lat = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * (origin[1] + y) / scale))))
            cv2.putText(background, f"{lat:.5f} N", (4, y - 4), cv2.FONT_HERSHEY_SIMPLEX, .4, (80, 80, 80), 1)
    return background, pixels, f"GSI pale tiles {loaded}/{total}" if loaded else "Coordinate grid (no map tiles)"


def navigation_at(times, hold_intervals, hold_starts, elapsed):
    """Zero-order hold: never expose a future position before its timestamp."""
    index = bisect_right(times, elapsed) - 1
    gap_index = bisect_right(hold_starts, elapsed) - 1
    holding = gap_index >= 0 and elapsed < hold_intervals[gap_index][1]
    return index, holding


def make_video(device, kind, points, target, cache, offline,
               hold_intervals=(), timeline_end=None):
    import cv2
    import numpy as np

    no_navigation = not points
    if no_navigation:
        print("  注意: 有効なnav座標がありません。30秒の診断動画を出力します。")
    print(f"  動画作成: {kind}, 描画{len(points):,}点, 30秒 / 900 frames", flush=True)
    if no_navigation:
        background = np.full((MAP_HEIGHT, MAP_WIDTH, 3), (45, 40, 38), np.uint8)
        cv2.putText(background, "NO VALID NAVIGATION DATA", (120, 230),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.4, (80, 140, 255), 3)
        cv2.putText(background, "Check JSON: nav records, coordinates, SBG position status and CRC errors.",
                    (110, 290), cv2.FONT_HERSHEY_SIMPLEX, .65, (230, 230, 230), 1)
        pixels, map_label = None, "No navigation; see JSON summary"
    else:
        background, pixels, map_label = map_background(points, cache, offline, cv2, np)
    times = np.array([p[0] for p in points])
    segments = np.array([p[3] for p in points])
    start, end = (float(times[0]), float(times[-1])) if len(times) else (0.0, 0.0)
    if timeline_end is not None:
        start, end = 0.0, max(end, timeline_end)
    hold_starts = [interval[0] for interval in hold_intervals]
    # Start with a faint full route; draw the elapsed route incrementally in orange.
    for i in range(1, len(points)):
        if segments[i] == segments[i-1]:
            cv2.line(background, tuple(pixels[i-1]), tuple(pixels[i]), (155, 150, 145), 2, cv2.LINE_AA)
    partial = target.with_name(target.stem + ".partial.mp4")
    writer = cv2.VideoWriter(str(partial), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (WIDTH, HEIGHT))
    if not writer.isOpened():
        raise RuntimeError("MP4 writerを開けません。opencv-pythonのMP4エンコーダを確認してください。")
    previous = -1
    try:
        for frame_index in range(DURATION * FPS):
            elapsed = start + (end - start) * frame_index / (DURATION * FPS - 1)
            index, holding = navigation_at(times, hold_intervals, hold_starts, elapsed)
            for i in range(max(1, previous + 1), index + 1):
                if segments[i] == segments[i-1]:
                    cv2.line(background, tuple(pixels[i-1]), tuple(pixels[i]), (20, 110, 240), 3, cv2.LINE_AA)
            previous = index
            canvas = np.full((HEIGHT, WIDTH, 3), (29, 25, 23), np.uint8)
            canvas[92:92+MAP_HEIGHT] = background
            if index >= 0:
                cv2.circle(canvas, (int(pixels[0, 0]), int(pixels[0, 1]) + 92), 7, (80, 200, 90), -1)
                cv2.circle(canvas, (int(pixels[index, 0]), int(pixels[index, 1]) + 92), 8, (30, 70, 255), -1)
            title = f"{device.type} / {device.name} | {kind} | serial navigation"
            cv2.putText(canvas, title, (22, 32), cv2.FONT_HERSHEY_SIMPLEX, .75, (250, 250, 250), 2)
            cv2.putText(canvas, f"Device elapsed {elapsed-start:.2f} / {end-start:.2f} s   |   video 30 s   |   coordinates only; inspect fix/status in JSON",
                        (22, 65), cv2.FONT_HERSHEY_SIMPLEX, .48, (220, 220, 220), 1)
            if holding and index >= 0:
                age = elapsed - points[index][0]
                cv2.rectangle(canvas, (16, 102), (730, 143), (35, 35, 35), -1)
                cv2.putText(canvas, f"NAV GAP: holding last position ({age:.2f} s)",
                            (25, 130), cv2.FONT_HERSHEY_SIMPLEX, .65, (80, 200, 255), 2)
            elif index < 0 and not no_navigation:
                cv2.putText(canvas, "WAITING FOR FIRST VALID NAV", (25, 130),
                            cv2.FONT_HERSHEY_SIMPLEX, .65, (30, 90, 240), 2)
            lat, lon = points[index][1:3] if index >= 0 else (float("nan"), float("nan"))
            cv2.putText(canvas, f"Lat {lat:.7f}  Lon {lon:.7f}  |  {map_label}",
                        (22, 683), cv2.FONT_HERSHEY_SIMPLEX, .5, (240, 240, 240), 1)
            cv2.putText(canvas, "Map source: Geospatial Information Authority of Japan (GSI) | maps.gsi.go.jp/development/ichiran.html",
                        (22, 708), cv2.FONT_HERSHEY_SIMPLEX, .42, (210, 210, 210), 1)
            writer.write(canvas)
    finally:
        writer.release()
    capture = cv2.VideoCapture(str(partial))
    try:
        count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        fps = capture.get(cv2.CAP_PROP_FPS)
        ok, _ = capture.read()
        capture.set(cv2.CAP_PROP_POS_FRAMES, DURATION * FPS - 1)
        last_ok, _ = capture.read()
        if not ok or not last_ok or count != DURATION * FPS or abs(fps - FPS) > .01:
            raise RuntimeError(f"動画検証失敗: frames={count}, fps={fps}")
    finally:
        capture.release()
    partial.replace(target)
    return {"status": "no_navigation" if no_navigation else "ok", "file": target.name, "frames": count, "fps": fps,
            "duration_seconds": count / fps, "navigation_kind": kind,
            "device_span_seconds": end-start, "map": map_label, "drawn_samples": len(points),
            "hold_intervals_seconds": list(hold_intervals), "gap_count": len(hold_intervals)}


def main(argv=None):
    cli = argparse.ArgumentParser(description="シリアルログを個別JSONと30秒の航跡MP4に変換")
    cli.add_argument("--log-root", type=Path, default=ROOT / "sbg_logger" / "logs", help="一覧表示するログルート")
    cli.add_argument("--log", type=Path, help="番号選択を省略してログフォルダを直接指定")
    cli.add_argument("--output", type=Path, help="新規出力フォルダ（既存フォルダは上書きしない）")
    cli.add_argument("--offline", action="store_true", help="地図通信をせず、キャッシュまたは座標グリッドで描画")
    cli.add_argument("--json-only", action="store_true", help="JSONのみ作成")
    cli.add_argument("--nav-gap-sec", type=float, default=1.0,
                     help="navの欠測表示・航跡分割の閾値（秒、既定1）。位置は常に次のnav時刻まで保持")
    args = cli.parse_args(argv)
    if not math.isfinite(args.nav_gap_sec) or args.nav_gap_sec <= 0:
        cli.error("--nav-gap-secは正の有限値で指定してください")
    folder = args.log.resolve() if args.log else select_log(args.log_root.resolve())
    devices = devices_in(folder)
    if not devices:
        raise ValueError(f"SBG/EVのシリアルログがありません: {folder}")
    if not args.json_only:
        try:
            import cv2  # noqa: F401
            import numpy  # noqa: F401
        except ImportError as exc:
            raise RuntimeError("動画依存が不足しています。.venv/bin/pythonで実行するか、numpy opencv-pythonをinstallしてください。") from exc
    output = args.output or folder / ("analysis_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    output.mkdir(parents=True, exist_ok=False)
    print(f"\n対象: {folder}\n出力: {output}", flush=True)
    results = []
    used = set()
    for device in devices:
        stem = re.sub(r"[^\w.-]", "_", f"{device.type}_{device.name}")
        base, suffix = stem, 2
        while stem in used:
            stem = f"{base}_{suffix}"
            suffix += 1
        used.add(stem)
        print(f"\n[{device.type}/{device.name}] {device.path.name}", flush=True)
        result = {"device": device.name, "type": device.type, "source": str(device.path)}
        try:
            summary, kind, points = export_json(device, output / f"{stem}.json", args.nav_gap_sec)
            result.update(json=f"{stem}.json", summary=summary)
            if summary["records"] == 0:
                result["error"] = "CRC-valid decoded records are absent"
            if not args.json_only:
                result["video"] = make_video(device, kind, points, output / f"{stem}_trajectory.mp4",
                                              ROOT / "script" / ".map_cache", args.offline,
                                              summary["navigation"][kind]["hold_intervals_seconds"],
                                              summary["navigation"][kind]["timeline_end_seconds"])
        except (OSError, ValueError, RuntimeError) as exc:
            result["error"] = str(exc)
            print(f"  エラー: {exc}", file=sys.stderr)
        results.append(result)
    (output / "summary.json").write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n完了: {output}\n取得件数・CRC・動画検証結果: summary.json", flush=True)
    return int(any("error" in r or r.get("video", {}).get("status") == "no_navigation" for r in results))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (KeyboardInterrupt, EOFError):
        print("\n中止しました。未完了ファイルは.partialとして残ります。", file=sys.stderr)
        sys.exit(130)
    except (OSError, ValueError, RuntimeError) as error:
        print(f"エラー: {error}", file=sys.stderr)
        sys.exit(1)

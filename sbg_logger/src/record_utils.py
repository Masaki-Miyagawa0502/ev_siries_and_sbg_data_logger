#!/usr/bin/env python3

"""SBG、ROS 2 bag、動画などのログ記録処理。"""

import os
import json
import select
import signal
import struct
import subprocess
import sys
import threading
import time
import tty
import queue
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import serial
from PyQt5.QtCore import QThread, pyqtSignal

from device_parsers import SbgStreamParser, EvStreamParser

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10以前
    import tomli as tomllib


SYNC1 = 0xFF
SYNC2 = 0x5A
ETX = 0x33
@dataclass(frozen=True)
class SbgDeviceConfig:
    """1台のSBGシリアル設定。"""

    name: str
    device: str
    baudrate: int = 115200
    virtual_device: str = ""


@dataclass(frozen=True)
class SerialDeviceConfig:
    """SBGまたはEV seriesの物理シリアル設定。"""

    name: str
    type: str
    device: str
    baudrate: int
    virtual_device: str = ""
    dtr: bool = True
    rts: bool = True
    rx_timeout_sec: float = 2.0
    startup_timeout_sec: float = 15.0
    driver_configuration_grace_sec: float = 15.0
    pty_write_timeout_sec: float = 1.0
    frame_id: str = ""


@dataclass(frozen=True)
class AppConfig:
    """config.tomlから読み込むアプリケーション設定。"""

    log_root: Path
    serial_devices: tuple[SerialDeviceConfig, ...]

    @property
    def sbg_devices(self) -> tuple[SerialDeviceConfig, ...]:
        return tuple(item for item in self.serial_devices if item.type == "sbg")


@dataclass(frozen=True)
class LogSessionConfig:
    """1回のログ取得に必要な設定。"""

    log_name: str
    log_root: Path
    serial_devices: tuple[SerialDeviceConfig, ...]
    include_rosbag: bool = True
    include_mp4: bool = True
    image_topic: str = ""


def load_app_config(path: str | Path) -> AppConfig:
    """TOMLからログ保存先と任意個数のSBG設定を読み込む。"""
    config_path = Path(path)
    with config_path.open("rb") as config_file:
        values = tomllib.load(config_file)

    log_root = Path(values.get("logging", {}).get("root", "../logs")).expanduser()
    if not log_root.is_absolute():
        log_root = (config_path.resolve().parent / log_root).resolve()
    devices = []
    names = set()
    configured = values.get("serial_devices")
    if configured is None:
        configured = [dict(item, type="sbg") for item in values.get("sbg_devices", [])]
    for index, item in enumerate(configured, start=1):
        if not item.get("enabled", True):
            continue
        name = str(item.get("name", "")).strip()
        device = str(item.get("device", "")).strip()
        baudrate = int(item.get("baudrate", 115200))
        device_type = str(item.get("type", "")).strip().lower()
        virtual_device = str(item.get("virtual_device", "")).strip()
        if not name or any(c not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for c in name):
            raise ValueError(
                f"serial_devices[{index}].nameは英数字、_、-で指定してください"
            )
        if name in names:
            raise ValueError(f"SBG名が重複しています: {name}")
        if not device:
            raise ValueError(f"sbg_devices[{index}].deviceが空です")
        if baudrate <= 0:
            raise ValueError(f"serial_devices[{index}].baudrateが不正です")
        if device_type not in {"sbg", "ev_series"}:
            raise ValueError(f"serial_devices[{index}].typeはsbgまたはev_seriesです")
        if device_type == "sbg" and not virtual_device:
            virtual_device = f"/tmp/sbg_logger_{name}"
        names.add(name)
        devices.append(SerialDeviceConfig(
            name=name, type=device_type, device=device, baudrate=baudrate,
            virtual_device=virtual_device,
            dtr=bool(item.get("dtr", True)), rts=bool(item.get("rts", True)),
            rx_timeout_sec=float(item.get("rx_timeout_sec", 2.0)),
            startup_timeout_sec=float(item.get("startup_timeout_sec", 15.0)),
            driver_configuration_grace_sec=float(
                item.get("driver_configuration_grace_sec", 15.0)
            ),
            pty_write_timeout_sec=float(item.get("pty_write_timeout_sec", 1.0)),
            frame_id=str(item.get("frame_id", f"{name}_link_ned")),
        ))

    if not devices:
        raise ValueError("有効な[[serial_devices]]を1台以上設定してください")
    return AppConfig(log_root, tuple(devices))


def sbg_crc(data: bytes) -> int:
    poly = 0x8408
    crc = 0

    for b in data:
        crc ^= b

        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ poly
            else:
                crc >>= 1

    return crc & 0xFFFF


def create_log_directory(root: Path, log_name: str) -> Path:
    """安全なログ名を検証して新規ログフォルダを作成する。"""
    name = log_name.strip()
    if not name:
        raise ValueError("ログ名を入力してください")
    if name in {".", ".."} or "/" in name or "\\" in name or "\0" in name:
        raise ValueError("ログ名にパス区切り文字は使用できません")

    root = Path(root).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    output = root / name
    output.mkdir(exist_ok=False)
    return output


class SerialReceiver:
    """物理RXをtimestamp付きでparseし、SBGのみPTYへ双方向中継する。"""

    def __init__(self, config: SerialDeviceConfig) -> None:
        self.config = config
        self._stop_requested = threading.Event()
        self._thread: threading.Thread | None = None
        self._dispatch_thread: threading.Thread | None = None
        self._serial = None
        self._master_fd: int | None = None
        self._slave_fd: int | None = None
        self._slave_path = ""
        self._error: Exception | None = None
        self._record_lock = threading.Lock()
        self._record_file = None
        self._parser = SbgStreamParser() if config.type == "sbg" else EvStreamParser()
        self._stamp_provider = time.time_ns
        self._frame_handler = None
        self._last_rx_monotonic = time.monotonic()
        self._started_monotonic = self._last_rx_monotonic
        self._has_received = False
        self.processing_errors = 0
        self._pty_client_seen = False
        self._pty_configuration_grace_until = 0.0
        self.pty_startup_dropped_bytes = 0
        self._frame_queue: queue.Queue = queue.Queue(maxsize=100_000)
        self.dropped_publish_frames = 0
        self._rx_bytes = 0
        self._parsed_frames = 0
        self._published_frames = 0
        self._last_debug_monotonic = self._started_monotonic

    def _debug(self, message: str) -> None:
        timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        print(f"[{timestamp}] [serial:{self.config.name}] {message}", file=sys.stderr, flush=True)

    def set_ros_handlers(self, stamp_provider, frame_handler) -> None:
        self._stamp_provider = stamp_provider
        self._frame_handler = frame_handler

    def start(self) -> None:
        try:
            self._debug(
                f"open開始 device={self.config.device} type={self.config.type} "
                f"baudrate={self.config.baudrate} dtr={self.config.dtr} rts={self.config.rts}"
            )
            self._serial = serial.Serial()
            self._serial.port = self.config.device
            self._serial.baudrate = self.config.baudrate
            self._serial.timeout = 0
            self._serial.write_timeout = self.config.pty_write_timeout_sec
            self._serial.rtscts = False
            self._serial.dsrdtr = False
            self._serial.exclusive = True
            self._serial.open()
            # CP2102Nではopen後に制御線を明示する。実機監視で受信できた順序と揃える。
            self._serial.dtr = self.config.dtr
            self._serial.rts = self.config.rts
            self._debug(
                f"open成功 fd={self._serial.fileno()} "
                f"realpath={os.path.realpath(self.config.device)} "
                f"dtr={self._serial.dtr} rts={self._serial.rts}"
            )
            if self.config.type == "sbg":
                self._master_fd, self._slave_fd = os.openpty()
                tty.setraw(self._slave_fd)
                os.set_blocking(self._master_fd, False)
                self._slave_path = os.ttyname(self._slave_fd)
                virtual_path = Path(self.config.virtual_device)
                virtual_path.parent.mkdir(parents=True, exist_ok=True)
                if virtual_path.is_symlink():
                    old_target = os.readlink(virtual_path)
                    virtual_path.unlink()
                    self._debug(f"既存PTYリンクを更新 old_target={old_target}")
                elif virtual_path.exists():
                    raise FileExistsError(f"仮想シリアルのパスが既に存在します: {virtual_path}")
                virtual_path.symlink_to(self._slave_path)
                self._debug(
                    f"PTY作成 virtual={self.config.virtual_device} slave={self._slave_path}"
                )
            self._thread = threading.Thread(
                target=self._forward,
                name=f"serial-receiver-{self.config.name}",
                daemon=True,
            )
            self._dispatch_thread = threading.Thread(
                target=self._dispatch_frames,
                name=f"ros-publisher-{self.config.name}",
                daemon=True,
            )
            self._thread.start()
            self._dispatch_thread.start()
            self._debug("受信・publishスレッド開始")
        except Exception as exc:
            self._debug(f"起動失敗: {type(exc).__name__}: {exc}")
            self.stop()
            raise

    def _forward(self) -> None:
        try:
            while not self._stop_requested.is_set():
                # CP2102Nではfdを直接select + os.readすると、初回RX後にreadable通知が
                # 来なくなる個体がある。PySerialの非ブロッキングreadを短周期でpollする。
                data = self._serial.read(65536)
                if data:
                    # 最重要: physical readの直後、他のI/Oやparseより先に取得する。
                    rx_stamp_ns = int(self._stamp_provider())
                    first_rx = not self._has_received
                    self._last_rx_monotonic = time.monotonic()
                    self._has_received = True
                    self._rx_bytes += len(data)
                    if first_rx:
                        self._debug(
                            f"初回RX bytes={len(data)} 起動後="
                            f"{self._last_rx_monotonic - self._started_monotonic:.3f}s"
                        )
                    with self._record_lock:
                        if self._record_file is not None:
                            self._record_file.write(data)
                    if self._master_fd is not None:
                        if self._pty_client_seen:
                            self._write_fd(self._master_fd, data, self.config.pty_write_timeout_sec)
                        else:
                            self.pty_startup_dropped_bytes += self._write_fd_nowait(
                                self._master_fd, data
                            )
                    try:
                        frames = self._parser.feed(data, rx_stamp_ns)
                        self._parsed_frames += len(frames)
                        if self._frame_handler is not None:
                            for frame in frames:
                                try:
                                    self._frame_queue.put_nowait(frame)
                                except queue.Full:
                                    self.dropped_publish_frames += 1
                    except Exception as exc:
                        self.processing_errors += 1
                        if self.processing_errors <= 3:
                            self._debug(f"parse/enqueue失敗: {type(exc).__name__}: {exc}")

                readable = []
                if self._master_fd is not None:
                    readable, _, _ = select.select([self._master_fd], [], [], 0.001)
                else:
                    time.sleep(0.001)
                if self._master_fd is not None and self._master_fd in readable:
                    try:
                        data = os.read(self._master_fd, 65536)
                    except BlockingIOError:
                        data = b""
                    if data:
                        first_pty_client = not self._pty_client_seen
                        self._pty_client_seen = True
                        self._pty_configuration_grace_until = (
                            time.monotonic()
                            + self.config.driver_configuration_grace_sec
                        )
                        self._serial.write(data)
                        if first_pty_client:
                            self._debug(f"PTY client接続、初回TX bytes={len(data)}")
                now = time.monotonic()
                if now - self._last_debug_monotonic >= 5.0:
                    rx_age = now - self._last_rx_monotonic
                    self._debug(
                        f"status rx_bytes={self._rx_bytes} parsed={self._parsed_frames} "
                        f"published={self._published_frames} queue={self._frame_queue.qsize()} "
                        f"rx_age={rx_age:.3f}s errors={self.processing_errors} "
                        f"pty_client={self._pty_client_seen}"
                    )
                    self._last_debug_monotonic = now
                if self.config.type == "sbg" and not self._pty_client_seen:
                    # The device may emit a short boot burst and then stay quiet
                    # until sbg_driver opens the PTY and configures its outputs.
                    timeout = self.config.startup_timeout_sec
                    reference = self._started_monotonic
                elif now < self._pty_configuration_grace_until:
                    continue
                elif self._has_received:
                    timeout = self.config.rx_timeout_sec
                    reference = self._last_rx_monotonic
                else:
                    timeout = self.config.startup_timeout_sec
                    reference = self._started_monotonic
                if now - reference > timeout:
                    raise TimeoutError(f"{self.config.name}: serial RXが{timeout:g}秒停止しました")
        except Exception as exc:
            self._error = exc
            self._debug(f"受信停止: {type(exc).__name__}: {exc}")

    def _dispatch_frames(self) -> None:
        """Publish outside the physical RX thread so DDS cannot delay serial reads."""
        while not self._stop_requested.is_set() or not self._frame_queue.empty():
            try:
                frame = self._frame_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                handler = self._frame_handler
                if handler is not None:
                    handler(self.config, frame)
                self._published_frames += 1
            except Exception as exc:
                self.processing_errors += 1
                if self.processing_errors <= 3:
                    self._debug(f"ROS publish失敗: {type(exc).__name__}: {exc}")
            finally:
                self._frame_queue.task_done()

    @staticmethod
    def _write_fd(fd: int, data: bytes, timeout_sec: float) -> None:
        view = memoryview(data)
        deadline = time.monotonic() + timeout_sec
        while view:
            try:
                written = os.write(fd, view)
                view = view[written:]
            except BlockingIOError:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("SBG PTY write timeout")
                select.select([], [fd], [], min(0.2, remaining))

    @staticmethod
    def _write_fd_nowait(fd: int, data: bytes) -> int:
        """Write before the PTY client connects; return the dropped byte count."""
        try:
            written = os.write(fd, data)
        except BlockingIOError:
            written = 0
        return len(data) - written

    def start_recording(self, output_path: Path) -> None:
        self.raise_if_failed()
        with self._record_lock:
            if self._record_file is not None:
                raise RuntimeError(f"{self.config.name}は既に記録中です")
            self._record_file = output_path.open("wb")

    def stop_recording(self) -> None:
        with self._record_lock:
            if self._record_file is not None:
                self._record_file.flush()
                os.fsync(self._record_file.fileno())
                self._record_file.close()
                self._record_file = None
        self.raise_if_failed()

    def stop(self) -> None:
        self._debug("停止処理開始")
        self._stop_requested.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._dispatch_thread is not None:
            self._dispatch_thread.join(timeout=2.0)
        try:
            self.stop_recording()
        except Exception:
            pass
        if self._serial is not None and self._serial.is_open:
            self._serial.close()
        for fd_name in ("_master_fd", "_slave_fd"):
            fd = getattr(self, fd_name)
            if fd is not None:
                os.close(fd)
                setattr(self, fd_name, None)
        if self.config.virtual_device:
            virtual_path = Path(self.config.virtual_device)
            if virtual_path.is_symlink() and os.readlink(virtual_path) == self._slave_path:
                virtual_path.unlink()
        self._debug(
            f"停止完了 rx_bytes={self._rx_bytes} parsed={self._parsed_frames} "
            f"published={self._published_frames} errors={self.processing_errors}"
        )

    def raise_if_failed(self) -> None:
        if self._error is not None:
            raise RuntimeError(
                f"シリアルreceiver({self.config.name})に失敗しました: {self._error}"
            )
        if self.dropped_publish_frames:
            raise RuntimeError(
                f"シリアルreceiver({self.config.name})のROS publish queueがoverflowしました "
                f"(dropped={self.dropped_publish_frames})"
            )


SbgSerialProxy = SerialReceiver


class RosbagRecorder:
    """ros2 bag recordプロセスを管理する。"""

    def __init__(self, output_path: Path, log_path: Path) -> None:
        self._output_path = output_path
        self._log_path = log_path
        self._process: subprocess.Popen | None = None
        self._log_file = None

    def start(self) -> None:
        self._log_file = self._log_path.open("wb")
        ros_log_dir = self._log_path.parent / "ros_logs"
        ros_log_dir.mkdir(parents=True, exist_ok=True)
        environment = os.environ.copy()
        environment["ROS_LOG_DIR"] = str(ros_log_dir)
        self._process = subprocess.Popen(
            ["ros2", "bag", "record", "-a", "-o", str(self._output_path)],
            stdout=self._log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=environment,
        )
        time.sleep(0.3)
        self.raise_if_failed()

    def stop(self) -> None:
        unexpected_return_code = None
        if self._process is not None and self._process.poll() is not None:
            unexpected_return_code = self._process.returncode
        elif self._process is not None:
            os.killpg(self._process.pid, signal.SIGINT)
            try:
                self._process.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                os.killpg(self._process.pid, signal.SIGTERM)
                try:
                    self._process.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    os.killpg(self._process.pid, signal.SIGKILL)
                    self._process.wait(timeout=2.0)
        if self._log_file is not None:
            self._log_file.close()
        if unexpected_return_code is not None:
            raise RuntimeError(
                "ros2 bag recordが保存要求前に終了しました "
                f"(code={unexpected_return_code})。詳細: {self._log_path}"
            )

    def raise_if_failed(self) -> None:
        if self._process is not None:
            return_code = self._process.poll()
            if return_code is not None:
                raise RuntimeError(
                    f"ros2 bag recordが終了しました (code={return_code})。"
                    f"詳細: {self._log_path}"
                )


class LogSessionThread(QThread):
    """ログ取得と終了後処理をUI外で実行する。"""

    progress_changed = pyqtSignal(str)
    session_started = pyqtSignal(str)
    warning_occurred = pyqtSignal(str)
    session_finished = pyqtSignal(bool, str, str)

    def __init__(
        self,
        config: LogSessionConfig,
        serial_receivers: tuple[SerialReceiver, ...],
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.config = config
        self.serial_receivers = serial_receivers
        self._stop_requested = threading.Event()
        self._stop_error = ""

    def request_stop(self, error: str = "") -> None:
        if error:
            self._stop_error = error
        self._stop_requested.set()

    def run(self) -> None:
        output_dir: Path | None = None
        recording_proxies: list[SbgSerialProxy] = []
        rosbag: RosbagRecorder | None = None
        error_message = ""
        success = False
        started_at = datetime.now(timezone.utc)

        try:
            output_dir = create_log_directory(
                self.config.log_root, self.config.log_name
            )
            self._write_metadata(output_dir, started_at, None, "recording")

            if len(self.serial_receivers) != len(self.config.serial_devices):
                raise RuntimeError("シリアルreceiver設定が一致していません")
            for proxy in self.serial_receivers:
                proxy.start_recording(
                    output_dir / f"{proxy.config.type}_{proxy.config.name}.bin"
                )
                recording_proxies.append(proxy)

            if self.config.include_rosbag:
                rosbag = RosbagRecorder(
                    output_dir / "rosbag",
                    output_dir / "rosbag_record.log",
                )
                rosbag.start()

            self.session_started.emit(str(output_dir))
            self.progress_changed.emit("ログ取得中")

            while not self._stop_requested.wait(0.2):
                for proxy in recording_proxies:
                    proxy.raise_if_failed()
                if rosbag is not None:
                    rosbag.raise_if_failed()

            if self._stop_error:
                raise RuntimeError(self._stop_error)

            self.progress_changed.emit("保存中")
            if rosbag is not None:
                rosbag.stop()
                rosbag = None
            while recording_proxies:
                recording_proxies.pop().stop_recording()

            self._write_metadata(
                output_dir,
                started_at,
                datetime.now(timezone.utc),
                "completed",
            )
            success = True
        except Exception as exc:
            error_message = str(exc)
        finally:
            cleanup_errors = []
            if rosbag is not None:
                try:
                    rosbag.stop()
                except Exception as exc:
                    cleanup_errors.append(str(exc))
            while recording_proxies:
                try:
                    recording_proxies.pop().stop_recording()
                except Exception as exc:
                    cleanup_errors.append(str(exc))
            if cleanup_errors:
                error_message = "; ".join(
                    filter(None, [error_message, *cleanup_errors])
                )
                success = False
            if output_dir is not None and not success:
                try:
                    self._write_metadata(
                        output_dir,
                        started_at,
                        datetime.now(timezone.utc),
                        "failed",
                        error_message,
                    )
                except Exception:
                    pass
            self.session_finished.emit(
                success,
                str(output_dir) if output_dir is not None else "",
                error_message,
            )

    def _write_metadata(
        self,
        output_dir: Path,
        started_at: datetime,
        finished_at: datetime | None,
        state: str,
        error: str = "",
    ) -> None:
        metadata = {
            "log_name": self.config.log_name,
            "state": state,
            "started_at": started_at.isoformat(),
            "finished_at": finished_at.isoformat() if finished_at else None,
            "serial_devices": [
                {
                    "name": item.name,
                    "type": item.type,
                    "device": item.device,
                    "virtual_device": item.virtual_device,
                    "baudrate": item.baudrate,
                    "file": f"{item.type}_{item.name}.bin",
                }
                for item in self.config.serial_devices
            ],
            # 従来のsession.json consumer向け互換フィールド。
            "sbg_devices": [
                {
                    "name": item.name,
                    "device": item.device,
                    "virtual_device": item.virtual_device,
                    "baudrate": item.baudrate,
                    "file": f"sbg_{item.name}.bin",
                }
                for item in self.config.serial_devices
                if item.type == "sbg"
            ],
            "image_topic": self.config.image_topic,
            "include_mp4": self.config.include_mp4,
            "include_rosbag": self.config.include_rosbag,
            "error": error or None,
        }
        (output_dir / "session.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )


def capture_binary(
    device="/dev/ttyUSB0",
    baudrate=921600,
    duration_sec=5,
    output_file="sbg.bin",
):
    subprocess.run(
        [
            "stty",
            "-F",
            device,
            str(baudrate),
            "raw",
            "-echo",
        ],
        check=True,
    )

    with open(output_file, "wb") as f:
        proc = subprocess.Popen(
            ["cat", device],
            stdout=f,
        )

        time.sleep(duration_sec)

        proc.send_signal(signal.SIGINT)

        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.kill()

    print(
        f"captured {os.path.getsize(output_file)} bytes "
        f"-> {output_file}"
    )


def decode_file(path):
    blob = Path(path).read_bytes()

    pos = 0
    count = 0

    while pos < len(blob) - 8:

        if (
            blob[pos] != SYNC1
            or blob[pos + 1] != SYNC2
        ):
            pos += 1
            continue

        try:
            msg = blob[pos + 2]
            msg_class = blob[pos + 3]

            payload_len = struct.unpack_from(
                "<H",
                blob,
                pos + 4,
            )[0]

            frame_size = (
                2
                + 1
                + 1
                + 2
                + payload_len
                + 2
                + 1
            )

            if pos + frame_size > len(blob):
                break

            frame = blob[pos : pos + frame_size]

            if frame[-1] != ETX:
                pos += 1
                continue

            payload = frame[6 : 6 + payload_len]

            crc_rx = struct.unpack_from(
                "<H",
                frame,
                6 + payload_len,
            )[0]

            crc_calc = sbg_crc(
                frame[2 : 6 + payload_len]
            )

            print(
                f"[{count:05d}] "
                f"class=0x{msg_class:02X} "
                f"msg=0x{msg:02X} "
                f"len={payload_len} "
                f"crc={'OK' if crc_rx == crc_calc else 'BAD'}"
            )

            count += 1
            pos += frame_size

        except Exception:
            pos += 1

    print(f"decoded {count} frames")


if __name__ == "__main__":

    capture_binary(
        device="/dev/ttyUSB0",
        baudrate=115200,
        duration_sec=5,
        output_file="sbg.bin",
    )

    decode_file("sbg.bin")

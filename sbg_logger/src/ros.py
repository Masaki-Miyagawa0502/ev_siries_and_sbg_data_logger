"""ROS 2 topic購読とQt UIスレッド外でのexecutor制御。"""

from __future__ import annotations

import threading
import time
import math
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from PyQt5.QtCore import QThread, pyqtSignal
from PyQt5.QtGui import QImage
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from sbg_compare_msgs.msg import (
    CompareEuler, CompareFusion, CompareGnss, CompareImu, CompareQuaternion,
    EvEuler, EvFusion, EvGnss, EvImu, EvQuaternion,
)

from device_parsers import quaternion_to_zyx


IMAGE_MESSAGE_TYPE = "sensor_msgs/msg/Image"
VIDEO_FPS = 30.0


class TimestampVideoWriter:
    """Timestampを固定fpsのフレーム位置へ対応させるMP4 writer。"""

    def __init__(self, output_path: Path, fps: float = VIDEO_FPS) -> None:
        self.output_path = output_path
        self.fps = fps
        self._writer = None
        self._size = None
        self._first_timestamp_ns: int | None = None
        self._last_frame_index = -1
        self._last_frame = None

    def write(self, frame, timestamp_ns: int) -> None:
        height, width = frame.shape[:2]
        if self._writer is None:
            self._size = (width, height)
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self._writer = cv2.VideoWriter(
                str(self.output_path), fourcc, self.fps, self._size
            )
            if not self._writer.isOpened():
                self._writer.release()
                self._writer = None
                raise RuntimeError(f"MP4を作成できません: {self.output_path}")

        if (width, height) != self._size:
            frame = cv2.resize(frame, self._size)

        if self._first_timestamp_ns is None:
            self._first_timestamp_ns = timestamp_ns
            target_index = 0
        else:
            elapsed_ns = timestamp_ns - self._first_timestamp_ns
            target_index = round(max(0, elapsed_ns) * self.fps / 1_000_000_000)

        # 同じ動画フレーム区間に複数画像が来た場合は最新画像を保持し、
        # 次の区間まで欠けた分は直前の最新画像で埋める。
        if target_index <= self._last_frame_index:
            self._last_frame = frame.copy()
            return

        while self._last_frame_index + 1 < target_index:
            self._writer.write(self._last_frame)
            self._last_frame_index += 1

        self._writer.write(frame)
        self._last_frame_index = target_index
        self._last_frame = frame.copy()

    def close(self) -> None:
        if self._writer is not None:
            self._writer.release()
            self._writer = None


class RosWorkerThread(QThread):
    """ROS 2 nodeとexecutorを所有するバックグラウンドスレッド。"""

    image_topics_updated = pyqtSignal(list)
    preview_updated = pyqtSignal(object)
    map_position_updated = pyqtSignal(str, float, float, float, object)
    error_occurred = pyqtSignal(str)

    def __init__(self, serial_receivers=(), parent=None) -> None:
        super().__init__(parent)
        self._serial_receivers = tuple(serial_receivers)
        self._refresh_requested = threading.Event()
        self._command_lock = threading.Lock()
        self._requested_topic = ""
        self._requested_video_path: Path | None = None

    def request_image_topics(self) -> None:
        """次のROSループでImage topic一覧を取得する。"""
        self._refresh_requested.set()

    def select_image_topic(self, topic: str) -> None:
        """プレビュー対象topicの変更を要求する。"""
        with self._command_lock:
            self._requested_topic = topic

    def start_video_recording(self, output_path: str | Path) -> None:
        """選択中Image topicのMP4記録開始を要求する。"""
        with self._command_lock:
            self._requested_video_path = Path(output_path)

    def stop_video_recording(self) -> None:
        """MP4記録停止とファイルflushを要求する。"""
        with self._command_lock:
            self._requested_video_path = None

    def stop(self) -> None:
        """ROSループの停止を要求する。"""
        self.requestInterruption()

    def run(self) -> None:
        """ROS 2 nodeを生成し、停止要求までcallbackを処理する。"""
        context = Context()
        node = None
        executor = None
        subscription = None
        subscribed_topic = ""
        video_writer: TimestampVideoWriter | None = None
        video_path = None
        failed_video_path = None
        video_uses_header_timestamp: bool | None = None
        bridge = CvBridge()
        last_preview_time = 0.0
        publishers = {}
        gps_cache = {}
        heading_cache = {}
        last_map_emit = {}

        def update_heading(config, yaw_rad: float) -> None:
            if math.isfinite(yaw_rad):
                heading_cache[config.name] = math.degrees(yaw_rad) % 360.0

        def emit_map_position(config, message, stamp_ns: int) -> None:
            if (message.valid_mask & 0x03) != 0x03:
                return
            if not (
                math.isfinite(message.latitude_deg)
                and math.isfinite(message.longitude_deg)
                and (message.latitude_deg != 0.0 or message.longitude_deg != 0.0)
            ):
                return
            now = time.monotonic()
            if now - last_map_emit.get(config.name, 0.0) < 0.1:
                return
            heading_deg = heading_cache.get(
                config.name, math.degrees(message.course_rad) % 360.0
            )
            last_map_emit[config.name] = now
            self.map_position_updated.emit(
                config.name,
                float(message.latitude_deg),
                float(message.longitude_deg),
                float(heading_deg),
                int(stamp_ns // 1_000_000),
            )

        def set_header(message, config, stamp_ns: int) -> None:
            message.header.stamp.sec = stamp_ns // 1_000_000_000
            message.header.stamp.nanosec = stamp_ns % 1_000_000_000
            message.header.frame_id = config.frame_id

        def publisher(config, kind, message_type, native=False):
            prefix = "ev_series" if native else "compare"
            key = (prefix, config.name, kind)
            return publishers[key]

        def publish_frame(config, frame) -> None:
            v = frame.values
            stamp = frame.rx_stamp_ns
            if config.type == "ev_series":
                native_types = {"euler": EvEuler, "quaternion": EvQuaternion, "imu": EvImu, "gnss": EvGnss, "fusion": EvFusion}
                native = native_types[frame.kind]()
                set_header(native, config, stamp)
                native.device_timestamp_ms = v["device_timestamp_ms"]
                if frame.kind == "euler":
                    native.yaw_deg_raw, native.pitch_deg_raw, native.roll_deg_raw = v["yaw_deg"], v["pitch_deg"], v["roll_deg"]
                    msg = CompareEuler(); set_header(msg, config, stamp)
                    msg.device_timestamp_ns = v["device_timestamp_ms"] * 1_000_000; msg.device_timestamp_valid = True
                    msg.yaw_rad, msg.pitch_rad, msg.roll_rad = [math.radians(v[x]) for x in ("yaw_deg", "pitch_deg", "roll_deg")]
                    update_heading(config, msg.yaw_rad)
                    msg.valid_mask = 0x7
                elif frame.kind == "quaternion":
                    native.w_raw, native.x_raw, native.y_raw, native.z_raw = v["w"], v["x"], v["y"], v["z"]
                    msg = CompareQuaternion(); set_header(msg, config, stamp)
                    msg.device_timestamp_ns = v["device_timestamp_ms"] * 1_000_000; msg.device_timestamp_valid = True
                    msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = v["w"], v["x"], v["y"], v["z"]
                    msg.valid_mask = 1
                elif frame.kind == "imu":
                    for name in ("gx", "gy", "gz", "ax", "ay", "az"):
                        setattr(native, f"{name}_{'deg_s' if name.startswith('g') else 'm_s2'}_raw", v[name])
                    native.temperature_centi_c_raw = v["temperature_raw"]
                    msg = CompareImu(); set_header(msg, config, stamp)
                    msg.device_timestamp_ns = v["device_timestamp_ms"] * 1_000_000; msg.device_timestamp_valid = True
                    # EV series axes -> configured vehicle FRD: forward=-Y, right=-Z, down=+X.
                    msg.angular_velocity_rad_s.x, msg.angular_velocity_rad_s.y, msg.angular_velocity_rad_s.z = math.radians(-v["gy"]), math.radians(-v["gz"]), math.radians(v["gx"])
                    msg.linear_acceleration_m_s2.x, msg.linear_acceleration_m_s2.y, msg.linear_acceleration_m_s2.z = -v["ay"], -v["az"], v["ax"]
                    msg.temperature_c = v["temperature_raw"] * 0.01; msg.valid_mask = 0x7
                elif frame.kind == "gnss":
                    mapping = {
                        "velocity_kmh_raw":"velocity", "up_velocity_kmh_raw":"up_velocity", "latitude_1e7_deg_raw":"latitude_raw", "longitude_1e7_deg_raw":"longitude_raw", "altitude_m_raw":"altitude", "course_deg_raw":"course", "data_exist_raw":"data_exist", "fix_mode_raw":"fix_mode", "sv_type_raw":"sv_type", "hvar_raw":"hvar", "vvar_raw":"vvar", "hvar_speed_raw":"hvar_speed", "vver_speed_raw":"vver_speed", "pdop_tenths_raw":"pdop_raw", "hdop_tenths_raw":"hdop_raw", "vdop_tenths_raw":"vdop_raw", "svnum_raw":"svnum", "major_axis_m_raw":"major_axis", "minor_axis_m_raw":"minor_axis", "orient_centi_deg_raw":"orient_raw", "year_raw":"year", "month_raw":"month", "day_raw":"day", "hour_raw":"hour", "minute_raw":"minute", "second_raw":"second", "subsec_tenths_raw":"subsec_raw"}
                    for target, source in mapping.items(): setattr(native, target, v[source])
                    msg = CompareGnss(); set_header(msg, config, stamp)
                    msg.device_timestamp_ns = v["device_timestamp_ms"] * 1_000_000; msg.device_timestamp_valid = True
                    msg.latitude_deg, msg.longitude_deg, msg.altitude_m = v["latitude_raw"]*1e-7, v["longitude_raw"]*1e-7, v["altitude"]
                    msg.ground_speed_m_s, msg.vertical_speed_m_s, msg.course_rad = v["velocity"]/3.6, v["up_velocity"]/3.6, math.radians(v["course"])
                    msg.valid_mask = 0x3F if (v["latitude_raw"] or v["longitude_raw"]) else 0
                else:
                    mapping = {"latitude_1e7_deg_raw":"latitude_raw", "longitude_1e7_deg_raw":"longitude_raw", "altitude_m_raw":"altitude", "course_deg_raw":"course", "velocity_m_s_raw":"velocity", "confidence_raw":"confidence_raw", "reliability_raw":"reliability_raw"}
                    for target, source in mapping.items(): setattr(native, target, v[source])
                    msg = CompareFusion(); set_header(msg, config, stamp)
                    msg.device_timestamp_ns = v["device_timestamp_ms"]*1_000_000; msg.device_timestamp_valid = True
                    msg.latitude_deg, msg.longitude_deg, msg.altitude_m = v["latitude_raw"]*1e-7, v["longitude_raw"]*1e-7, v["altitude"]
                    msg.ground_speed_m_s, msg.course_rad = v["velocity"], math.radians(v["course"])
                    msg.valid_mask = 0x1F if (v["latitude_raw"] or v["longitude_raw"]) else 0
                publisher(config, frame.kind, native_types[frame.kind], True).publish(native)
                publisher(config, frame.kind, type(msg)).publish(msg)
                if frame.kind == "fusion":
                    emit_map_position(config, msg, stamp)
                return

            timestamp_ns = v.get("device_timestamp_us", 0) * 1000
            if frame.kind == "quaternion":
                msg = CompareQuaternion(); set_header(msg, config, stamp)
                msg.device_timestamp_ns = timestamp_ns; msg.device_timestamp_valid = True
                msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = v["w"], v["x"], v["y"], v["z"]
                msg.valid_mask = 1 if (v["status"] & 0x30) == 0x30 else 0
                publisher(config, "quaternion", CompareQuaternion).publish(msg)
                yaw, pitch, roll = quaternion_to_zyx(v["w"], v["x"], v["y"], v["z"])
                euler = CompareEuler(); set_header(euler, config, stamp)
                euler.device_timestamp_ns = timestamp_ns; euler.device_timestamp_valid = True
                euler.yaw_rad, euler.pitch_rad, euler.roll_rad = yaw, pitch, roll
                update_heading(config, yaw)
                euler.valid_mask = (0x1 if v["status"] & 0x20 else 0) | (0x6 if v["status"] & 0x10 else 0)
                publisher(config, "euler", CompareEuler).publish(euler)
            elif frame.kind == "euler":
                msg = CompareEuler(); set_header(msg, config, stamp)
                msg.device_timestamp_ns = timestamp_ns; msg.device_timestamp_valid = True
                msg.yaw_rad, msg.pitch_rad, msg.roll_rad = v["yaw_rad"], v["pitch_rad"], v["roll_rad"]
                update_heading(config, msg.yaw_rad)
                msg.valid_mask = (0x1 if v["status"] & 0x20 else 0) | (0x6 if v["status"] & 0x10 else 0)
                publisher(config, "euler", CompareEuler).publish(msg)
            elif frame.kind == "imu":
                msg = CompareImu(); set_header(msg, config, stamp)
                msg.device_timestamp_ns = timestamp_ns; msg.device_timestamp_valid = True
                msg.angular_velocity_rad_s.x, msg.angular_velocity_rad_s.y, msg.angular_velocity_rad_s.z = v["gx"], v["gy"], v["gz"]
                msg.linear_acceleration_m_s2.x, msg.linear_acceleration_m_s2.y, msg.linear_acceleration_m_s2.z = v["ax"], v["ay"], v["az"]
                imu_ok = (v["status"] & 0x3FF) == 0x3FF
                msg.temperature_c, msg.valid_mask = v["temperature"], (0x7 if imu_ok else 0)
                publisher(config, "imu", CompareImu).publish(msg)
            elif frame.kind == "fusion":
                msg = CompareFusion(); set_header(msg, config, stamp)
                msg.device_timestamp_ns = timestamp_ns; msg.device_timestamp_valid = True
                msg.latitude_deg, msg.longitude_deg, msg.altitude_m = v["latitude"], v["longitude"], v["altitude"]
                msg.ground_speed_m_s = math.hypot(v["vn"], v["ve"]); msg.course_rad = math.atan2(v["ve"], v["vn"])
                msg.valid_mask = (0x07 if v["status"] & 0x80 else 0) | (0x18 if v["status"] & 0x40 else 0)
                publisher(config, "fusion", CompareFusion).publish(msg)
                emit_map_position(config, msg, stamp)
            elif frame.kind.startswith("gps_"):
                cache = gps_cache.setdefault(config.name, {})
                cache[frame.kind] = v
                if "gps_position" in cache and "gps_velocity" in cache:
                    p, vel = cache["gps_position"], cache["gps_velocity"]
                    msg = CompareGnss(); set_header(msg, config, stamp)
                    msg.device_timestamp_ns = v["device_timestamp_us"]*1000; msg.device_timestamp_valid = True
                    msg.latitude_deg, msg.longitude_deg, msg.altitude_m = p["latitude"], p["longitude"], p["altitude"]
                    msg.ground_speed_m_s, msg.vertical_speed_m_s, msg.course_rad = math.hypot(vel["vn"], vel["ve"]), -vel["vd"], math.radians(vel["course"])
                    pos_valid = (p["status"] & 0x3F) == 0 and ((p["status"] >> 6) & 0x3F) != 0
                    vel_valid = (vel["status"] & 0x3F) == 0 and ((vel["status"] >> 6) & 0x3F) != 0
                    msg.valid_mask = (0x07 if pos_valid else 0) | (0x38 if vel_valid else 0)
                    publisher(config, "gnss", CompareGnss).publish(msg)

        def image_callback(message: Image) -> None:
            nonlocal video_writer, last_preview_time, failed_video_path
            nonlocal video_uses_header_timestamp
            try:
                frame = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
                now = time.monotonic()
                if now - last_preview_time >= 1.0 / 15.0:
                    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    height, width, channels = rgb.shape
                    image = QImage(
                        rgb.data,
                        width,
                        height,
                        channels * width,
                        QImage.Format_RGB888,
                    ).copy()
                    self.preview_updated.emit(image)
                    last_preview_time = now

                if video_path is not None and video_path != failed_video_path:
                    if video_writer is None:
                        video_writer = TimestampVideoWriter(video_path)

                    header_timestamp_ns = (
                        int(message.header.stamp.sec) * 1_000_000_000
                        + int(message.header.stamp.nanosec)
                    )
                    if video_uses_header_timestamp is None:
                        video_uses_header_timestamp = header_timestamp_ns > 0
                    timestamp_ns = (
                        header_timestamp_ns
                        if video_uses_header_timestamp
                        else time.monotonic_ns()
                    )
                    try:
                        video_writer.write(frame, timestamp_ns)
                    except Exception:
                        video_writer.close()
                        video_writer = None
                        failed_video_path = video_path
                        raise
            except Exception as exc:
                self.error_occurred.emit(f"Image処理: {exc}")

        try:
            rclpy.init(context=context)
            node = rclpy.create_node("sbg_logger_ui", context=context)
            if node.get_parameter("use_sim_time").value:
                self.error_occurred.emit("use_sim_time=trueです。physical serial比較にはROS system timeを推奨します")
            compare_types = {"euler": CompareEuler, "quaternion": CompareQuaternion, "imu": CompareImu, "gnss": CompareGnss, "fusion": CompareFusion}
            native_types = {"euler": EvEuler, "quaternion": EvQuaternion, "imu": EvImu, "gnss": EvGnss, "fusion": EvFusion}
            for receiver in self._serial_receivers:
                for kind, message_type in compare_types.items():
                    publishers[("compare", receiver.config.name, kind)] = node.create_publisher(
                        message_type, f"/compare/{receiver.config.name}/{kind}", qos_profile_sensor_data
                    )
                if receiver.config.type == "ev_series":
                    for kind, message_type in native_types.items():
                        publishers[("ev_series", receiver.config.name, kind)] = node.create_publisher(
                            message_type, f"/ev_series/{receiver.config.name}/{kind}", qos_profile_sensor_data
                        )
                receiver.set_ros_handlers(lambda n=node: n.get_clock().now().nanoseconds, publish_frame)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            self._refresh_requested.set()

            while not self.isInterruptionRequested() and context.ok():
                with self._command_lock:
                    requested_topic = self._requested_topic
                    requested_video_path = self._requested_video_path

                if requested_topic != subscribed_topic:
                    if subscription is not None:
                        node.destroy_subscription(subscription)
                        subscription = None
                    subscribed_topic = requested_topic
                    if subscribed_topic:
                        subscription = node.create_subscription(
                            Image,
                            subscribed_topic,
                            image_callback,
                            qos_profile_sensor_data,
                        )

                if requested_video_path != video_path:
                    if video_writer is not None:
                        video_writer.close()
                        video_writer = None
                    video_path = requested_video_path
                    failed_video_path = None
                    video_uses_header_timestamp = None
                    if video_path is not None:
                        video_path.parent.mkdir(parents=True, exist_ok=True)

                if self._refresh_requested.is_set():
                    self._refresh_requested.clear()
                    topics = self._get_image_topics(node)
                    self.image_topics_updated.emit(topics)

                executor.spin_once(timeout_sec=0.1)
        except Exception as exc:
            self.error_occurred.emit(str(exc))
        finally:
            for receiver in self._serial_receivers:
                receiver.set_ros_handlers(time.time_ns, None)
            if video_writer is not None:
                video_writer.close()
            if executor is not None:
                executor.shutdown(timeout_sec=1.0)
            if node is not None:
                node.destroy_node()
            if context.ok():
                rclpy.shutdown(context=context)

    @staticmethod
    def _get_image_topics(node) -> list[str]:
        """ROSグラフからsensor_msgs/msg/Imageのtopic名を抽出する。"""
        topics = (
            name
            for name, types in node.get_topic_names_and_types()
            if IMAGE_MESSAGE_TYPE in types
        )
        return sorted(topics)

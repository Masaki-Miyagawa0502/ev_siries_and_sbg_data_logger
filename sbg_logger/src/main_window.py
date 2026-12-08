"""Qtメイン画面とUIイベント処理。"""

from __future__ import annotations

import os
from datetime import datetime
from pathlib import Path

from PyQt5 import uic
from PyQt5.QtCore import Qt, QTimer, QUrl, pyqtSlot
from PyQt5.QtGui import QDesktopServices, QImage, QPixmap
from PyQt5.QtWidgets import QMainWindow, QMessageBox, QSizePolicy, QStyle, QTabWidget

from map_widget import TrajectoryMapWidget

from record_utils import (
    LogSessionConfig,
    LogSessionThread,
    SbgSerialProxy,
    load_app_config,
)
from ros import RosWorkerThread


PROJECT_ROOT = Path(__file__).resolve().parent.parent
UI_PATH = PROJECT_ROOT / "ui" / "sbg_logger.ui"
DEFAULT_CONFIG_PATH = PROJECT_ROOT / "config" / "config.toml"


class MainWindow(QMainWindow):
    """SBG Loggerのメイン画面。"""

    def __init__(self) -> None:
        super().__init__()
        uic.loadUi(str(UI_PATH), self)
        self.imagePreviewLabel.setSizePolicy(
            QSizePolicy.Ignored,
            QSizePolicy.Ignored,
        )
        self.refreshImageTopicsButton.setIcon(
            self.style().standardIcon(QStyle.SP_BrowserReload)
        )
        self.logNameLineEdit.setText(datetime.now().strftime("%Y%m%d_%H%M%S"))

        self._config_path = Path(
            os.environ.get("SBG_LOGGER_CONFIG", str(DEFAULT_CONFIG_PATH))
        ).expanduser()
        self._app_config = None
        self._log_root = PROJECT_ROOT / "logs"
        self._session_thread: LogSessionThread | None = None
        self._current_log_dir: Path | None = None
        self._preview_pixmap: QPixmap | None = None
        self._recording_active = False
        self._shutdown_requested = False
        self._sbg_proxies: list[SbgSerialProxy] = []
        self._proxy_error = ""
        self._reload_config(show_error=False)
        self._start_sbg_proxies()
        self._install_visualization_tabs()

        self._ros_thread = RosWorkerThread(tuple(self._sbg_proxies), self)
        self._ros_thread.image_topics_updated.connect(
            self._update_image_topics
        )
        self._ros_thread.preview_updated.connect(self._update_preview)
        self._ros_thread.map_position_updated.connect(self.mapWidget.update_sensor)
        self._ros_thread.error_occurred.connect(self._show_ros_error)
        self._ros_thread.finished.connect(self._ros_thread_finished)

        self.refreshImageTopicsButton.clicked.connect(
            self._request_image_topics
        )
        self.imageTopicComboBox.currentTextChanged.connect(
            self._ros_thread.select_image_topic
        )
        self.startLoggingButton.clicked.connect(self._start_logging)
        self.stopLoggingButton.clicked.connect(self._stop_logging)
        self.openLogFolderButton.clicked.connect(self._open_log_folder)

        self.imageTopicComboBox.setEnabled(False)
        self._set_progress("スタンバイ")
        self.statusbar.showMessage("ROS 2を起動しています...")
        self._ros_thread.start()
        self._device_health_timer = QTimer(self)
        self._device_health_timer.timeout.connect(self._check_serial_devices)
        self._device_health_timer.start(200)

    def _install_visualization_tabs(self) -> None:
        """Replace the image group with Image/trajectory tabs."""
        index = self.mainLayout.indexOf(self.imageGroupBox)
        self.mainLayout.removeWidget(self.imageGroupBox)
        tabs = QTabWidget(self.centralwidget)
        tabs.setObjectName("visualizationTabs")
        self.imageGroupBox.setTitle("")
        tabs.addTab(self.imageGroupBox, "Imageプレビュー")
        sensor_names = (
            [item.name for item in self._app_config.serial_devices]
            if self._app_config is not None else []
        )
        self.mapWidget = TrajectoryMapWidget(sensor_names, tabs)
        tabs.addTab(self.mapWidget, "走行軌跡")
        self.mainLayout.insertWidget(max(index, 0), tabs, 1)

    @pyqtSlot()
    def _request_image_topics(self) -> None:
        self.refreshImageTopicsButton.setEnabled(False)
        self.statusbar.showMessage("Image topicを取得しています...")
        self._ros_thread.request_image_topics()

    @pyqtSlot(list)
    def _update_image_topics(self, topics: list[str]) -> None:
        current_topic = self.imageTopicComboBox.currentText()

        self.imageTopicComboBox.blockSignals(True)
        self.imageTopicComboBox.clear()
        self.imageTopicComboBox.addItems(topics)

        if current_topic in topics:
            self.imageTopicComboBox.setCurrentText(current_topic)
        elif topics:
            self.imageTopicComboBox.setCurrentIndex(0)
        else:
            self.imageTopicComboBox.setCurrentIndex(-1)

        self.imageTopicComboBox.blockSignals(False)
        self.imageTopicComboBox.setEnabled(bool(topics))
        self.refreshImageTopicsButton.setEnabled(True)
        self._ros_thread.select_image_topic(
            self.imageTopicComboBox.currentText()
        )

        if topics:
            self.statusbar.showMessage(
                f"Image topicを{len(topics)}件取得しました", 5000
            )
        else:
            self.statusbar.showMessage(
                "sensor_msgs/msg/Image のtopicが見つかりません", 5000
            )

    @pyqtSlot(object)
    def _update_preview(self, image: QImage) -> None:
        self._preview_pixmap = QPixmap.fromImage(image)
        self._render_preview()

    def _render_preview(self) -> None:
        if self._preview_pixmap is None:
            return

        target_size = self.imagePreviewLabel.contentsRect().size()
        if target_size.isEmpty():
            return

        self.imagePreviewLabel.setPixmap(
            self._preview_pixmap.scaled(
                target_size,
                aspectRatioMode=Qt.KeepAspectRatio,
                transformMode=Qt.SmoothTransformation,
            )
        )

    @pyqtSlot()
    def _start_logging(self) -> None:
        if self._session_thread is not None and self._session_thread.isRunning():
            return

        log_name = self.logNameLineEdit.text().strip()
        image_topic = self.imageTopicComboBox.currentText()
        if not log_name:
            QMessageBox.warning(self, "ログ名", "ログ名を入力してください。")
            self.logNameLineEdit.setFocus()
            return
        if self.includeMp4CheckBox.isChecked() and not image_topic:
            QMessageBox.warning(
                self,
                "Image topic",
                "MP4を保存する場合はImage topicを選択してください。",
            )
            return

        if self._app_config is None:
            self._reload_config(show_error=True)
            return
        if self._proxy_error:
            QMessageBox.critical(self, "シリアルエラー", self._proxy_error)
            return

        config = LogSessionConfig(
            log_name=log_name,
            log_root=self._log_root,
            serial_devices=self._app_config.serial_devices,
            include_rosbag=self.includeRosbagCheckBox.isChecked(),
            include_mp4=self.includeMp4CheckBox.isChecked(),
            image_topic=image_topic,
        )
        thread = LogSessionThread(config, tuple(self._sbg_proxies), self)
        thread.progress_changed.connect(self._set_progress)
        thread.session_started.connect(self._logging_started)
        thread.warning_occurred.connect(self._show_logging_warning)
        thread.session_finished.connect(self._logging_finished)
        thread.finished.connect(self._log_thread_stopped)
        self._session_thread = thread

        self._set_logging_controls(True)
        self._set_progress("ログ取得中")
        self.statusbar.showMessage("ログ取得を開始しています...")
        thread.start()

    def _reload_config(self, *, show_error: bool) -> bool:
        try:
            self._app_config = load_app_config(self._config_path)
            self._log_root = self._app_config.log_root
            return True
        except Exception as exc:
            self._app_config = None
            if show_error:
                QMessageBox.critical(
                    self,
                    "config.toml エラー",
                    f"{self._config_path}\n\n{exc}",
                )
            else:
                self.statusbar.showMessage(f"設定エラー: {exc}")
            return False

    def _start_sbg_proxies(self) -> None:
        if self._app_config is None:
            return
        try:
            for device_config in self._app_config.serial_devices:
                proxy = SbgSerialProxy(device_config)
                proxy.start()
                self._sbg_proxies.append(proxy)
        except Exception as exc:
            self._proxy_error = str(exc)
            while self._sbg_proxies:
                self._sbg_proxies.pop().stop()

    def _check_serial_devices(self) -> None:
        if self._proxy_error:
            return
        for receiver in self._sbg_proxies:
            try:
                receiver.raise_if_failed()
            except Exception as exc:
                self._proxy_error = str(exc)
                self.statusbar.showMessage(f"シリアルエラー: {exc}")
                QMessageBox.warning(self, "シリアルエラー", str(exc))
                if self._session_thread is not None and self._session_thread.isRunning():
                    self._ros_thread.stop_video_recording()
                    self._session_thread.request_stop(str(exc))
                break

    @pyqtSlot()
    def _stop_logging(self) -> None:
        if self._session_thread is None:
            return
        self.stopLoggingButton.setEnabled(False)
        self._set_progress("保存中")
        self.statusbar.showMessage("ログを保存しています...")
        self._ros_thread.stop_video_recording()
        self._session_thread.request_stop()

    @pyqtSlot(str)
    def _logging_started(self, output_dir: str) -> None:
        self._recording_active = True
        self._current_log_dir = Path(output_dir)
        self.mapWidget.set_save_directory(self._current_log_dir)
        if (
            self._session_thread is not None
            and self._session_thread.config.include_mp4
        ):
            self._ros_thread.start_video_recording(
                self._current_log_dir / "image.mp4"
            )
        self.statusbar.showMessage(f"ログ取得中: {output_dir}")

    @pyqtSlot(bool, str, str)
    def _logging_finished(
        self, success: bool, output_dir: str, error_message: str
    ) -> None:
        self._recording_active = False
        self._ros_thread.stop_video_recording()
        if output_dir:
            self._current_log_dir = Path(output_dir)
        self._set_progress("スタンバイ")
        self._set_logging_controls(False)

        if success:
            self.statusbar.showMessage(
                f"保存完了: {self._current_log_dir}", 10000
            )
            self.logNameLineEdit.setText(
                datetime.now().strftime("%Y%m%d_%H%M%S")
            )
        else:
            self.statusbar.showMessage("ログ取得に失敗しました")
            if not self._shutdown_requested:
                QMessageBox.critical(
                    self,
                    "ログ取得エラー",
                    error_message or "不明なエラーが発生しました。",
                )

    @pyqtSlot(str)
    def _show_logging_warning(self, message: str) -> None:
        self.statusbar.showMessage(f"警告: {message}", 10000)

    @pyqtSlot()
    def _log_thread_stopped(self) -> None:
        if self.sender() is self._session_thread:
            self._session_thread.deleteLater()
            self._session_thread = None
            if self._shutdown_requested:
                QTimer.singleShot(0, self.close)

    @pyqtSlot()
    def request_shutdown(self) -> None:
        """signalや外部要求から安全なアプリ終了を開始する。"""
        self._shutdown_requested = True
        self.close()

    @pyqtSlot()
    def _open_log_folder(self) -> None:
        folder = self._current_log_dir or self._log_root
        try:
            folder.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            QMessageBox.critical(self, "フォルダ", str(exc))
            return
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(folder))):
            QMessageBox.warning(self, "フォルダ", "フォルダを開けませんでした。")

    @pyqtSlot(str)
    def _set_progress(self, state: str) -> None:
        colors = {
            "スタンバイ": ("#e8f5e9", "#1b5e20"),
            "ログ取得中": ("#e3f2fd", "#0d47a1"),
            "保存中": ("#fff8e1", "#e65100"),
            "後処理中": ("#f3e5f5", "#4a148c"),
        }
        background, foreground = colors.get(state, ("#eeeeee", "#212121"))
        self.progressMessageLabel.setText(state)
        self.progressFrame.setStyleSheet(
            f"QFrame#progressFrame {{ background: {background}; "
            f"color: {foreground}; border: 1px solid {foreground}; "
            "border-radius: 4px; }"
        )

    def _set_logging_controls(self, logging: bool) -> None:
        self.startLoggingButton.setEnabled(not logging)
        self.stopLoggingButton.setEnabled(logging)
        self.logNameLineEdit.setEnabled(not logging)
        self.includeMp4CheckBox.setEnabled(not logging)
        self.includeRosbagCheckBox.setEnabled(not logging)
        self.imageTopicComboBox.setEnabled(
            not logging and self.imageTopicComboBox.count() > 0
        )
        self.refreshImageTopicsButton.setEnabled(not logging)

    @pyqtSlot(str)
    def _show_ros_error(self, message: str) -> None:
        self.refreshImageTopicsButton.setEnabled(True)
        self.imageTopicComboBox.setEnabled(False)
        self.statusbar.showMessage(f"ROS 2エラー: {message}")

    @pyqtSlot()
    def _ros_thread_finished(self) -> None:
        self.refreshImageTopicsButton.setEnabled(False)

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._render_preview()

    def closeEvent(self, event) -> None:
        """ウィンドウ終了前にROSスレッドを安全に停止する。"""
        if self._session_thread is not None and self._session_thread.isRunning():
            self._shutdown_requested = True
            self._ros_thread.stop_video_recording()
            self._session_thread.request_stop()
            event.ignore()
            self._set_progress("保存中")
            self.statusbar.showMessage("ログ保存の完了を待っています...")
            return
        self._ros_thread.stop()
        if not self._ros_thread.wait(3000):
            event.ignore()
            self.statusbar.showMessage("ROS 2の終了を待っています...")
            return
        while self._sbg_proxies:
            self._sbg_proxies.pop().stop()
        event.accept()

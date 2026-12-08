"""Interactive sensor trajectory map embedded in the PyQt logger GUI."""

from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path

from PyQt5.QtCore import QStandardPaths, QUrl, pyqtSlot
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

try:
    from PyQt5.QtWebEngineWidgets import QWebEngineProfile, QWebEngineSettings, QWebEngineView
except ImportError as exc:  # pragma: no cover - environment-dependent dependency
    raise ImportError("地図表示にはPyQtWebEngineが必要です") from exc


PROJECT_ROOT = Path(__file__).resolve().parent.parent
MAP_HTML = PROJECT_ROOT / "web" / "map.html"
SENSOR_COLORS = (
    "#1976d2", "#d32f2f", "#388e3c", "#f57c00",
    "#7b1fa2", "#00796b", "#c2185b", "#455a64",
)


class TrajectoryMapWidget(QWidget):
    """Map, sensor visibility controls, track reset, and PNG export."""

    def __init__(self, sensor_names: list[str], parent=None) -> None:
        super().__init__(parent)
        self._loaded = False
        self._save_directory = PROJECT_ROOT / "logs"
        self._colors = {
            name: SENSOR_COLORS[index % len(SENSOR_COLORS)]
            for index, name in enumerate(sensor_names)
        }
        self._primary_sensor = sensor_names[0] if sensor_names else ""
        self._pending_updates: dict[str, tuple[float, float, float, int]] = {}

        cache_root = Path(QStandardPaths.writableLocation(QStandardPaths.CacheLocation))
        profile = QWebEngineProfile.defaultProfile()
        profile.setCachePath(str(cache_root / "map_http_cache"))
        profile.setPersistentStoragePath(str(cache_root / "map_storage"))
        profile.setHttpUserAgent("SBG-EV-Series-Logger/1.0 (trajectory debug map)")

        self.web_view = QWebEngineView(self)
        self.web_view.settings().setAttribute(
            QWebEngineSettings.LocalContentCanAccessRemoteUrls, True
        )
        self.web_view.loadFinished.connect(self._map_loaded)

        side = QWidget(self)
        side.setMaximumWidth(230)
        side_layout = QVBoxLayout(side)
        side_layout.addWidget(QLabel("表示センサ"))

        sensor_container = QWidget(side)
        sensor_layout = QVBoxLayout(sensor_container)
        sensor_layout.setContentsMargins(0, 0, 0, 0)
        for name, color in self._colors.items():
            row = QWidget(sensor_container)
            row_layout = QHBoxLayout(row)
            row_layout.setContentsMargins(0, 0, 0, 0)
            checkbox = QCheckBox(name, row)
            checkbox.setChecked(True)
            checkbox.setStyleSheet(f"QCheckBox {{ color: {color}; font-weight: bold; }}")
            checkbox.toggled.connect(
                lambda checked, sensor=name: self._set_sensor_visible(sensor, checked)
            )
            reset_button = QPushButton("リセット", row)
            reset_button.clicked.connect(
                lambda _checked=False, sensor=name: self.reset_sensor(sensor)
            )
            row_layout.addWidget(checkbox, 1)
            row_layout.addWidget(reset_button)
            sensor_layout.addWidget(row)
        sensor_layout.addStretch(1)

        scroll = QScrollArea(side)
        scroll.setWidgetResizable(True)
        scroll.setWidget(sensor_container)
        side_layout.addWidget(scroll, 1)

        side_layout.addWidget(QLabel("背景地図"))
        self.layer_combo = QComboBox(side)
        self.layer_combo.addItem("OpenStreetMap", "osm")
        self.layer_combo.addItem("衛星写真 (Esri)", "satellite")
        self.layer_combo.currentIndexChanged.connect(self._change_layer)
        side_layout.addWidget(self.layer_combo)

        self.follow_checkbox = QCheckBox("基準センサを自動追尾", side)
        self.follow_checkbox.setChecked(True)
        self.follow_checkbox.setEnabled(bool(self._primary_sensor))
        self.follow_checkbox.setToolTip(
            "config.tomlで最初に有効化されているセンサを地図中心へ追尾します"
        )
        self.follow_checkbox.toggled.connect(self._set_auto_follow)
        side_layout.addWidget(self.follow_checkbox)

        fit_button = QPushButton("全軌跡を表示", side)
        fit_button.clicked.connect(lambda: self._run_js("fitAllTracks()"))
        side_layout.addWidget(fit_button)
        reset_all_button = QPushButton("全軌跡をリセット", side)
        reset_all_button.clicked.connect(self.reset_all)
        side_layout.addWidget(reset_all_button)
        save_button = QPushButton("地図をPNG保存", side)
        save_button.clicked.connect(self.save_png)
        side_layout.addWidget(save_button)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.web_view, 1)
        layout.addWidget(side)
        self.web_view.load(QUrl.fromLocalFile(str(MAP_HTML)))

    def set_save_directory(self, directory: str | Path) -> None:
        self._save_directory = Path(directory)

    @pyqtSlot(bool)
    def _map_loaded(self, success: bool) -> None:
        if not success:
            QMessageBox.warning(self, "地図", f"地図画面を読み込めません: {MAP_HTML}")
            return
        self._loaded = True
        for name, color in self._colors.items():
            self._run_js(f"addSensor({json.dumps(name)}, {json.dumps(color)})")
        if self._primary_sensor:
            self._run_js(f"setPrimarySensor({json.dumps(self._primary_sensor)})")
        self._set_auto_follow(self.follow_checkbox.isChecked())
        pending = self._pending_updates
        self._pending_updates = {}
        for name, values in pending.items():
            self.update_sensor(name, *values)

    def _run_js(self, script: str) -> None:
        if self._loaded:
            self.web_view.page().runJavaScript(script)

    @pyqtSlot(str, float, float, float, object)
    def update_sensor(
        self, name: str, latitude: float, longitude: float,
        heading_deg: float, timestamp_ms: int,
    ) -> None:
        if name not in self._colors:
            return
        if not self._loaded:
            self._pending_updates[name] = (latitude, longitude, heading_deg, timestamp_ms)
            return
        args = ", ".join((
            json.dumps(name), json.dumps(self._colors[name]),
            repr(float(latitude)), repr(float(longitude)),
            repr(float(heading_deg)), str(int(timestamp_ms)),
        ))
        self._run_js(f"updateSensor({args})")

    def _set_sensor_visible(self, name: str, visible: bool) -> None:
        self._run_js(f"setSensorVisible({json.dumps(name)}, {str(visible).lower()})")

    def _set_auto_follow(self, enabled: bool) -> None:
        self._run_js(f"setAutoFollow({str(enabled).lower()})")

    def reset_sensor(self, name: str) -> None:
        self._run_js(f"resetSensorTrack({json.dumps(name)})")

    def reset_all(self) -> None:
        self._run_js("resetAllTracks()")

    def _change_layer(self) -> None:
        layer = self.layer_combo.currentData()
        self._run_js(f"setBaseLayer({json.dumps(layer)})")

    @pyqtSlot()
    def save_png(self) -> None:
        self._save_directory.mkdir(parents=True, exist_ok=True)
        default_path = self._save_directory / (
            "trajectory_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".png"
        )
        path, _ = QFileDialog.getSaveFileName(
            self, "地図を保存", str(default_path), "PNG image (*.png)"
        )
        if not path:
            return
        if not path.lower().endswith(".png"):
            path += ".png"
        if not self.web_view.grab().save(path, "PNG"):
            QMessageBox.critical(self, "地図保存", f"画像を保存できません: {path}")

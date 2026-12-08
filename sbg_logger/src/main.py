#!/usr/bin/env python3
"""SBG Logger application entry point."""

import os
import signal
import sys

from PyQt5.QtCore import QLibraryInfo, QTimer
from PyQt5.QtWidgets import QApplication

from main_window import MainWindow


def main() -> int:
    """Start the logger application."""
    # opencv-python sets this to cv2/qt/plugins during import.  That directory
    # contains an xcb plugin built for OpenCV's Qt and is incompatible with
    # the PyQt5 QApplication used here.
    plugin_path = os.environ.get("QT_QPA_PLATFORM_PLUGIN_PATH", "")
    if "/cv2/qt/plugins" in plugin_path:
        os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = os.path.join(
            QLibraryInfo.location(QLibraryInfo.PluginsPath), "platforms"
        )
        font_path = os.environ.get("QT_QPA_FONTDIR", "")
        if "/cv2/qt/fonts" in font_path:
            os.environ.pop("QT_QPA_FONTDIR", None)

    app = QApplication(sys.argv)
    window = MainWindow()
    received_signal = 0

    def handle_shutdown_signal(signum, _frame) -> None:
        nonlocal received_signal
        if received_signal:
            # 2回目は、保存処理自体が停止している場合の緊急終了とする。
            os._exit(128 + signum)
        received_signal = signum
        print("\n終了要求を受信しました。ログを保存して終了します...", flush=True)
        QTimer.singleShot(0, window.request_shutdown)

    signal.signal(signal.SIGINT, handle_shutdown_signal)
    signal.signal(signal.SIGTERM, handle_shutdown_signal)

    # PythonがQtイベントループ中にもsignal handlerを定期実行できるようにする。
    signal_timer = QTimer(app)
    signal_timer.timeout.connect(lambda: None)
    signal_timer.start(200)

    window.show()
    exit_code = app.exec_()
    return 128 + received_signal if received_signal else exit_code


if __name__ == "__main__":
    raise SystemExit(main())

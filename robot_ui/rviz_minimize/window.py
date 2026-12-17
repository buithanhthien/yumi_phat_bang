"""Standalone PyQt6 window and CLI entrypoint for rviz_minimize."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
from typing import Optional

from PyQt6.QtWidgets import QApplication, QMainWindow

from .config import RvizConfig
from .widget import RvizMinimizeWidget


class RvizMinimizeWindow(QMainWindow):
    """Standalone window hosting RvizMinimizeWidget."""

    def __init__(
        self,
        config: Optional[RvizConfig] = None,
        demo_mode: bool = False,
        fullscreen: bool = False,
    ) -> None:
        super().__init__()
        self.setWindowTitle("RViz Minimize — Nav2 2D")
        self.resize(1280, 800)
        self.rviz_widget = RvizMinimizeWidget(
            config=config,
            demo_mode=demo_mode,
            on_log=print,
            parent=self,
        )
        self.setCentralWidget(self.rviz_widget)
        if fullscreen:
            self.showFullScreen()

    def closeEvent(self, event) -> None:
        self.rviz_widget.shutdown()
        event.accept()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Lightweight 2D Nav2 RViz replacement (PyQt6).")
    parser.add_argument(
        "--demo",
        action="store_true",
        help="Chạy chế độ mô phỏng không cần ROS 2 để kiểm tra giao diện & cảm ứng.",
    )
    parser.add_argument(
        "--config",
        type=str,
        default="",
        help="Đường dẫn tới robot_config.json của yumi_phat_bang (tùy chọn).",
    )
    parser.add_argument(
        "--domain-id",
        type=str,
        default="",
        help="Ghi đè ROS_DOMAIN_ID (mặc định giữ nguyên môi trường hiện tại).",
    )
    parser.add_argument(
        "--fullscreen",
        action="store_true",
        help="Mở toàn màn hình (phù hợp màn hình cảm ứng robot).",
    )
    args = parser.parse_args(argv)

    if args.domain_id:
        os.environ["ROS_DOMAIN_ID"] = args.domain_id

    config = RvizConfig()
    if args.config:
        settings = json.loads(Path(args.config).read_text(encoding="utf-8"))
        config = RvizConfig.from_robot_config(settings)

    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    window = RvizMinimizeWindow(config=config, demo_mode=args.demo, fullscreen=args.fullscreen)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())

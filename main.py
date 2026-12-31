import os
import sys
from pathlib import Path

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication, QMessageBox
from isim.engine import ROOT, config
from isim.window import Window


def create_window(app):
    app.setStyle("Fusion")
    app.setFont(QFont("Microsoft YaHei UI" if sys.platform=="win32" else "Noto Sans CJK SC"))
    theme = (ROOT / "isim/theme.qss").read_text(encoding="utf-8")
    app.setStyleSheet(theme.replace("@UI@", (ROOT / "isim").as_posix()))
    window = Window(config())
    size = app.primaryScreen().availableGeometry().size()
    window.resize(min(1440,size.width()-24),min(900,size.height()-60))
    return window


def main():
    app = QApplication(sys.argv)
    try:
        win = create_window(app)
    except Exception as exc:
        QMessageBox.critical(None,"i-Sim 启动失败",str(exc))
        return 1
    initial = next(s for s in win.cfg["scenes"] if s["id"]==win.cfg["initial"])
    win.show()
    app.processEvents()
    if not win.load(initial):
        return 1
    args = sys.argv[1:]
    if args and args[0]!="--demo":
        win.external(Path(args[0]))
    if "--demo" in args:
        win.robot_demo()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())

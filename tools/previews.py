"""Re-render the model list after changing scene geometry or home poses."""
import os
import sys
if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from PySide6.QtGui import QImage
from isim.engine import ROOT, Simulation, View, config


def main():
    cfg = config()
    dest = ROOT / "models/previews"
    dest.mkdir(exist_ok=True)
    for spec in cfg["scenes"]:
        view = View(Simulation(spec),cfg)
        try:
            rgb = view.render(400,300)
            img = QImage(rgb.data,400,300,1200,QImage.Format_RGB888)
            if not img.save(str(dest / (spec["id"]+".png"))):
                raise OSError(spec["name"])
        finally:
            view.close()


if __name__ == "__main__":
    main()

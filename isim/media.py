"""Qt viewport MP4 frames use the simulation clock, independent of GUI stalls."""
from fractions import Fraction
from time import monotonic

import av
import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPixmap, QPainter
from PySide6.QtWidgets import QDialog, QHBoxLayout, QLabel, QPushButton, QSlider, QVBoxLayout

from .engine import output_file


class Video:
    def __init__(self, cfg, image, t):
        self.path = output_file(cfg, "mp4")
        self.start = t
        self.output = av.open(str(self.path), "w")
        try:
            self.stream = self.output.add_stream("mpeg4", rate=cfg["fps"])
            self.stream.width = image.width() // 2 * 2
            self.stream.height = image.height() // 2 * 2
            self.stream.pix_fmt = "yuv420p"
            self.stream.bit_rate = 4_000_000
            self.stream.codec_context.time_base = Fraction(1,10000)
            self.pts = -1
            self.write(image,t)
        except Exception:
            self.output.close()
            raise

    def write(self, image, t):
        pts = round((t-self.start)*10000)
        if pts <= self.pts:
            return
        w, h = self.stream.width, self.stream.height
        img = image.scaled(w,h,Qt.KeepAspectRatio,Qt.SmoothTransformation)
        frame = QImage(w,h,QImage.Format_RGB888)
        frame.fill(Qt.black)
        painter = QPainter(frame)
        painter.drawImage((w-img.width())//2,(h-img.height())//2,img)
        painter.end()
        arr = np.frombuffer(frame.constBits(),dtype=np.uint8).reshape(h,-1)[:,:w*3].reshape(h,w,3)
        raw = av.VideoFrame.from_ndarray(arr, format="rgb24")
        raw.pts = pts
        raw.time_base = Fraction(1,10000)
        for packet in self.stream.encode(raw):
            self.output.mux(packet)
        self.pts = pts

    def close(self):
        try:
            for packet in self.stream.encode():
                self.output.mux(packet)
        finally:
            self.output.close()


class Playback(QDialog):
    def __init__(self, parent, path):
        super().__init__(parent)
        self.setWindowTitle("录像回放  ·  " + path.name)
        self.resize(880,570)
        box = QVBoxLayout(self)
        self.screen = QLabel()
        self.screen.setAlignment(Qt.AlignCenter)
        self.screen.setMinimumSize(320,200)
        self.screen.setSizePolicy(self.screen.sizePolicy().Policy.Ignored,
                                  self.screen.sizePolicy().Policy.Ignored)
        box.addWidget(self.screen,1)
        bar = QHBoxLayout()
        box.addLayout(bar)
        self.play = QPushButton("暂停")
        self.play.clicked.connect(self.toggle)
        bar.addWidget(self.play)
        self.slider = QSlider(Qt.Horizontal)
        bar.addWidget(self.slider,1)
        self.clock = QLabel()
        bar.addWidget(self.clock)
        self.slider.sliderPressed.connect(self.pause)
        self.slider.sliderReleased.connect(self.seek)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.source = av.open(str(path))
        try:
            self.stream = self.source.streams.video[0]
            self.length = max(1,round((self.source.duration or 0)/1000))
            self.slider.setRange(0,self.length)
            self.seek()
        except Exception:
            self.source.close()
            raise

    def seek(self):
        t = self.slider.value()/1000
        self.source.seek(int(t/self.stream.time_base),stream=self.stream,backward=True)
        self.frames = self.source.decode(self.stream)
        self.pending = next(self.frames,None)
        if self.pending is None:
            self.pause()
            return
        self.origin = monotonic()-t
        self.timer.start(12)
        self.play.setText("暂停")
        self.tick()

    def pause(self):
        self.timer.stop()
        self.play.setText("播放")

    def toggle(self):
        if self.timer.isActive():
            self.pause()
        elif self.pending is None:
            self.slider.setValue(0)
            self.seek()
        else:
            self.origin = monotonic()-self.slider.value()/1000
            self.timer.start(12)
            self.play.setText("暂停")

    def tick(self):
        t = monotonic()-self.origin
        show = None
        while self.pending is not None and (self.pending.time or 0) <= t+.001:
            show = self.pending
            self.pending = next(self.frames,None)
        if show is not None:
            rgb = show.to_ndarray(format="rgb24")
            image = QImage(rgb.data,show.width,show.height,rgb.strides[0],QImage.Format_RGB888)
            self.screen.setPixmap(QPixmap.fromImage(image).scaled(self.screen.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))
        self.slider.setValue(round(t*1000))
        self.clock.setText(f"{self.slider.value()/1000:.2f} / {self.length/1000:.2f} s")
        if self.pending is None:
            self.pause()

    def done(self, result):
        self.timer.stop()
        self.source.close()
        super().done(result)

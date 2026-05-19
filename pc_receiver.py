"""
ESP32 Photodiode ADC - Preview Only
Real-time waveform display to verify sensor is working.
For recording use pc_recorder.py, for analysis use analyze_marks.py.
"""
import sys
import time
import threading

import serial
import serial.tools.list_ports
import numpy as np
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QComboBox, QPushButton, QGroupBox
)
from PyQt5.QtCore import QTimer
import pyqtgraph as pg

SYNC_DATA = 0xAA
BAUD = 921600
PLOT_POINTS = 5000


class SerialReader(threading.Thread):
    def __init__(self, port, baud):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.ser.reset_input_buffer()
        self.lock = threading.Lock()
        self._samples = []
        self.running = True
        self.count = 0
        self.errors = 0
        self.t0 = time.time()

    def run(self):
        buf = bytearray()
        ser = self.ser
        while self.running:
            try:
                waiting = ser.in_waiting
            except OSError:
                break
            if waiting < 1:
                raw = ser.read(1)
            else:
                raw = ser.read(min(waiting, 4096))
            if not raw:
                continue
            buf.extend(raw)
            batch = []
            while len(buf) >= 4:
                if buf[0] == SYNC_DATA:
                    hi, lo, chk = buf[1], buf[2], buf[3]
                    if (SYNC_DATA ^ hi ^ lo) == chk:
                        batch.append((hi << 4) | (lo >> 4))
                        self.count += 1
                    else:
                        self.errors += 1
                    del buf[:4]
                elif buf[0] == 0xBB:
                    if len(buf) < 5:
                        break
                    del buf[:5]
                else:
                    del buf[:1]
            if batch:
                with self.lock:
                    self._samples.extend(batch)

    def stop(self):
        self.running = False
        try:
            self.ser.close()
        except Exception:
            pass

    def drain(self):
        with self.lock:
            items = self._samples
            self._samples = []
        return items

    @property
    def rate(self):
        dt = time.time() - self.t0
        return self.count / dt if dt > 0 else 0


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ESP32 ADC Preview")
        self.resize(800, 400)
        self.reader = None
        self.plot_buf = np.zeros(PLOT_POINTS, dtype=np.float32)
        self.buf_idx = 0
        self.buf_filled = False

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        ctrl = QHBoxLayout()
        root.addLayout(ctrl)
        ctrl.addWidget(QLabel("COM:"))
        self.combo_port = QComboBox()
        self.combo_port.setMinimumWidth(100)
        ctrl.addWidget(self.combo_port)
        btn_refresh = QPushButton("Refresh")
        btn_refresh.clicked.connect(self.refresh_ports)
        ctrl.addWidget(btn_refresh)
        self.btn_start = QPushButton("Start")
        self.btn_start.clicked.connect(self.toggle)
        ctrl.addWidget(self.btn_start)
        ctrl.addStretch()

        stats = QGroupBox("Stats")
        sl = QHBoxLayout(stats)
        self.lbl_val = QLabel("ADC: --")
        self.lbl_val.setStyleSheet("font-size: 18px; font-weight: bold;")
        self.lbl_min = QLabel("Min: --")
        self.lbl_max = QLabel("Max: --")
        self.lbl_rate = QLabel("Rate: --")
        self.lbl_err = QLabel("Err: 0")
        for w in (self.lbl_val, self.lbl_min, self.lbl_max, self.lbl_rate, self.lbl_err):
            sl.addWidget(w)
        root.addWidget(stats)

        pg.setConfigOptions(antialias=False)
        self.pw = pg.PlotWidget()
        self.pw.setLabel("left", "ADC")
        self.pw.setLabel("bottom", "Sample")
        self.pw.setYRange(0, 4095)
        self.pw.showGrid(x=True, y=True, alpha=0.3)
        self.pw.setDownsampling(auto=True, mode="peak")
        self.pw.setClipToView(True)
        self.curve = self.pw.plot(pen=pg.mkPen("y", width=1))
        root.addWidget(self.pw)

        self.timer = QTimer()
        self.timer.timeout.connect(self.update_ui)
        self.refresh_ports()

    def refresh_ports(self):
        self.combo_port.clear()
        for p in serial.tools.list_ports.comports():
            self.combo_port.addItem(p.device)

    def toggle(self):
        if self.reader is None:
            port = self.combo_port.currentText()
            if not port:
                return
            try:
                self.reader = SerialReader(port, BAUD)
                self.reader.start()
            except serial.SerialException as e:
                self.lbl_val.setText(str(e))
                return
            self.btn_start.setText("Stop")
            self.combo_port.setEnabled(False)
            self.plot_buf[:] = 0
            self.buf_idx = 0
            self.buf_filled = False
            self.timer.start(50)
        else:
            self.timer.stop()
            self.reader.stop()
            self.reader = None
            self.btn_start.setText("Start")
            self.combo_port.setEnabled(True)

    def update_ui(self):
        if not self.reader:
            return
        samples = self.reader.drain()
        if samples:
            arr = np.array(samples, dtype=np.float32)
            n = len(arr)
            if n >= PLOT_POINTS:
                self.plot_buf[:] = arr[-PLOT_POINTS:]
                self.buf_idx = 0
                self.buf_filled = True
            else:
                end = self.buf_idx + n
                if end <= PLOT_POINTS:
                    self.plot_buf[self.buf_idx:end] = arr
                else:
                    first = PLOT_POINTS - self.buf_idx
                    self.plot_buf[self.buf_idx:] = arr[:first]
                    self.plot_buf[:n - first] = arr[first:]
                    self.buf_filled = True
                self.buf_idx = end % PLOT_POINTS
            if self.buf_filled:
                display = np.concatenate([
                    self.plot_buf[self.buf_idx:],
                    self.plot_buf[:self.buf_idx]
                ])
            else:
                display = self.plot_buf[:self.buf_idx]
            self.curve.setData(display)
            self.lbl_val.setText(f"ADC: {samples[-1]}")
            valid = display if len(display) > 0 else self.plot_buf
            self.lbl_min.setText(f"Min: {int(valid.min())}")
            self.lbl_max.setText(f"Max: {int(valid.max())}")
        self.lbl_rate.setText(f"Rate: {self.reader.rate:.0f} Hz")
        self.lbl_err.setText(f"Err: {self.reader.errors}")

    def closeEvent(self, ev):
        if self.reader:
            self.reader.stop()
        ev.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())

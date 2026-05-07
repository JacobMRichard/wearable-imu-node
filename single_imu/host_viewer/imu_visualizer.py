#!/usr/bin/env python3
"""
IMU Lab  —  PySide6 + pyqtgraph GL visualizer for single_imu node
==================================================================
Run from this directory:
    python imu_visualizer.py

Requires (already in .venv):
    PySide6  pyqtgraph  pyserial  numpy
"""

import sys, json, queue, threading, time, datetime, csv, math
import numpy as np
import serial
import serial.tools.list_ports

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QHBoxLayout, QVBoxLayout,
    QLabel, QPushButton, QComboBox, QFrame, QSizePolicy,
)

import pyqtgraph as pg
import pyqtgraph.opengl as gl

# ─── Config ───────────────────────────────────────────────────────────────────
BAUD         = 230400
POLL_MS      = 8            # drain queue at ~120 Hz (faster than 50 Hz data rate)
QUEUE_MAX    = 400
PORT_SCAN_MS = 2000

# ─── PCB-board geometry  (half-extents → 3 × 2 × 0.5 board) ─────────────────
HX, HY, HZ = 1.5, 1.0, 0.25

#   7─────6          +Z up
#  /|    /|          +Y front
# 4─────5 |          +X right
# | 3───|─2
# |/    |/
# 0─────1
_V = np.array([
    [-HX, -HY, -HZ],   # 0
    [ HX, -HY, -HZ],   # 1
    [ HX,  HY, -HZ],   # 2
    [-HX,  HY, -HZ],   # 3
    [-HX, -HY,  HZ],   # 4
    [ HX, -HY,  HZ],   # 5
    [ HX,  HY,  HZ],   # 6
    [-HX,  HY,  HZ],   # 7
], dtype=np.float32)

# (tri_a, tri_b, RGBA)  — winding gives outward normals for the shaded shader
_FACE_DEFS = [
    ((4,5,6), (4,6,7), (0.00, 1.00, 0.00, 1.0)),  # top    +Z  green
    ((0,2,1), (0,3,2), (0.00, 1.00, 1.00, 1.0)),  # bottom -Z  cyan
    ((2,3,7), (2,7,6), (1.00, 0.00, 1.00, 1.0)),  # front  +Y  magenta
    ((0,1,5), (0,5,4), (1.00, 1.00, 0.00, 1.0)),  # back   -Y  yellow
    ((1,2,6), (1,6,5), (0.10, 0.40, 1.00, 1.0)),  # right  +X  blue
    ((0,4,7), (0,7,3), (1.00, 0.40, 0.00, 1.0)),  # left   -X  orange
]
_FACES  = np.array([t for a, b, c in _FACE_DEFS for t in [a, b]], dtype=np.uint32)
_COLORS = np.array([c for a, b, c in _FACE_DEFS for _ in range(2)],  dtype=np.float32)


# ─── Math ─────────────────────────────────────────────────────────────────────
def quat_to_axis_angle(qw, qx, qy, qz):
    """Unit quaternion → (angle_deg, ax, ay, az) for GLMeshItem.rotate()."""
    n = math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz)
    if n < 1e-9:
        return 0.0, 0.0, 0.0, 1.0
    qw, qx, qy, qz = qw/n, qx/n, qy/n, qz/n
    if qw < 0:                          # ensure positive scalar (q ≡ −q)
        qw, qx, qy, qz = -qw, -qx, -qy, -qz
    qw = min(1.0, qw)
    half = math.acos(qw)
    s    = math.sin(half)
    if s < 1e-8:
        return 0.0, 0.0, 0.0, 1.0
    return math.degrees(2.0 * half), qx/s, qy/s, qz/s


# ─── Serial reader ────────────────────────────────────────────────────────────
class SerialReader(threading.Thread):
    def __init__(self, port: str, baud: int, rx_q: queue.Queue):
        super().__init__(daemon=True)
        self.port  = port
        self.baud  = baud
        self._rx   = rx_q
        self._tx   : queue.Queue[str] = queue.Queue()
        self._stop = threading.Event()
        self.error : str | None = None

    def send(self, cmd: str):
        self._tx.put_nowait(cmd if cmd.endswith('\n') else cmd + '\n')

    def stop(self):
        self._stop.set()

    def run(self):
        try:
            with serial.Serial(self.port, self.baud, timeout=0.01) as ser:
                while not self._stop.is_set():
                    while not self._tx.empty():
                        try:
                            ser.write(self._tx.get_nowait().encode('ascii'))
                        except queue.Empty:
                            break
                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode('ascii', errors='ignore').strip()
                    if not line.startswith('{'):
                        continue            # skip Q: lines, banner text, etc.
                    try:
                        obj = json.loads(line)
                        if self._rx.qsize() < QUEUE_MAX:
                            self._rx.put_nowait(obj)
                    except json.JSONDecodeError:
                        pass
        except serial.SerialException as e:
            self.error = str(e)


# ─── CSV logger ───────────────────────────────────────────────────────────────
class DiagLogger:
    def __init__(self):
        ts   = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        base = f'imu_session_{ts}'
        self._pf = open(f'{base}_packets.csv', 'w', newline='')
        self._ef = open(f'{base}_events.csv',  'w', newline='')
        self._pw = csv.writer(self._pf)
        self._ew = csv.writer(self._ef)
        self._pw.writerow(['t_s', 'seq', 'qw', 'qx', 'qy', 'qz',
                           'gx_dps', 'gy_dps', 'gz_dps',
                           'roll', 'pitch', 'yaw',
                           'fusion_converged', 'gyro_cal', 'mag_cal', 'temp_c'])
        self._ew.writerow(['t_s', 'event'])
        self._t0 = time.monotonic()

    def log_packet(self, obj: dict, roll: float, pitch: float, yaw: float):
        t = time.monotonic() - self._t0
        q = obj.get('quat', {})
        g = obj.get('gyro_dps', {})
        self._pw.writerow([
            f'{t:.4f}', obj.get('seq', ''),
            q.get('w',''), q.get('x',''), q.get('y',''), q.get('z',''),
            g.get('x',''), g.get('y',''), g.get('z',''),
            f'{roll:.2f}', f'{pitch:.2f}', f'{yaw:.2f}',
            obj.get('fusion_converged',''), obj.get('gyro_calibrated',''),
            obj.get('mag_calibrated',''), obj.get('temp_c',''),
        ])

    def log_event(self, msg: str):
        self._ew.writerow([f'{time.monotonic()-self._t0:.4f}', msg])

    def close(self):
        self._pf.close()
        self._ef.close()


# ─── Stylesheet ───────────────────────────────────────────────────────────────
_SS = """
QMainWindow, QWidget { background:#111118; color:#cccccc; }
QLabel                { color:#cccccc; }
QPushButton {
    background:#1c1c2a; color:#aaaaaa;
    border:1px solid #2a2a44; border-radius:4px; padding:4px 10px;
}
QPushButton:hover   { background:#22223a; }
QPushButton:checked { background:#003366; color:#00aaff; border-color:#004488; }
QPushButton:disabled{ color:#444455; border-color:#1a1a28; }
QComboBox {
    background:#1c1c2a; color:#999999;
    border:1px solid #2a2a44; border-radius:4px; padding:2px 6px; min-width:130px;
}
QComboBox QAbstractItemView {
    background:#1c1c2a; color:#cccccc;
    selection-background-color:#003366;
}
"""


# ─── Widget helpers ───────────────────────────────────────────────────────────
def _lbl(text='', color='#cccccc', size=12, bold=False,
         align=Qt.AlignLeft) -> QLabel:
    w = QLabel(text)
    w.setStyleSheet(f'color:{color};font-size:{size}px;'
                    + ('font-weight:bold;' if bold else ''))
    w.setAlignment(align)
    return w


def _val(text='—', color='#00bbdd', size=13) -> QLabel:
    return _lbl(text, color, size, bold=True)


def _section(text: str) -> QLabel:
    w = QLabel(text.upper())
    w.setStyleSheet('color:#334455;font-size:9px;font-weight:bold;'
                    'letter-spacing:2px;margin-top:8px;margin-bottom:1px;')
    return w


def _hr() -> QFrame:
    ln = QFrame()
    ln.setFrameShape(QFrame.HLine)
    ln.setStyleSheet('color:#1a1a2e;')
    ln.setFixedHeight(1)
    return ln


def _kv_row(key: str, val_widget: QLabel) -> QHBoxLayout:
    h = QHBoxLayout()
    h.setContentsMargins(0, 0, 0, 0)
    h.setSpacing(4)
    h.addWidget(_lbl(key, '#445566', 11), 1)
    h.addWidget(val_widget, 2)
    return h


def _panel(bg='#0d0d1a') -> QFrame:
    fr = QFrame()
    fr.setStyleSheet(f'QFrame{{background:{bg};border:1px solid #1a1a2e;border-radius:6px;}}')
    return fr


# ─── Main window ──────────────────────────────────────────────────────────────
class IMULabWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('IMU Lab  —  single_imu node')
        self.resize(1300, 740)
        self.setMinimumSize(900, 580)

        self._q         = queue.Queue()
        self._reader    : SerialReader | None = None
        self._logger    : DiagLogger   | None = None
        self._connected = False
        self._pkt_count = 0
        self._t_last    : float | None = None
        self._hz_ring   : list[float]  = []

        self._build_ui()
        self.setStyleSheet(_SS)

        self._port_timer = QTimer(self)
        self._port_timer.setInterval(PORT_SCAN_MS)
        self._port_timer.timeout.connect(self._refresh_ports)
        self._port_timer.start()
        self._refresh_ports()

        self._poll = QTimer(self)
        self._poll.setInterval(POLL_MS)
        self._poll.timeout.connect(self._drain)
        self._poll.start()

    # ── Layout ────────────────────────────────────────────────────────────────
    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(8, 8, 8, 8)
        outer.setSpacing(5)
        outer.addWidget(self._mk_topbar())

        body = QHBoxLayout()
        body.setSpacing(5)
        body.addWidget(self._mk_left(),   2)
        body.addWidget(self._mk_center(), 5)
        body.addWidget(self._mk_right(),  2)
        outer.addLayout(body, 1)

    # ── Top bar ───────────────────────────────────────────────────────────────
    def _mk_topbar(self) -> QFrame:
        bar = QFrame()
        bar.setFixedHeight(46)
        bar.setStyleSheet(
            'QFrame{background:#0c0c18;border:1px solid #1a1a2e;border-radius:5px;}')
        h = QHBoxLayout(bar)
        h.setContentsMargins(12, 4, 12, 4)
        h.setSpacing(8)

        self._dot      = QLabel('●')
        self._dot.setStyleSheet('color:#cc2222;font-size:18px;')
        self._conn_lbl = _lbl('Disconnected', '#777777', 12)
        h.addWidget(self._dot)
        h.addWidget(self._conn_lbl)
        h.addSpacing(12)

        h.addWidget(_lbl('Port:', '#445566', 11))
        self._port_cb = QComboBox()
        h.addWidget(self._port_cb)

        self._btn_con = QPushButton('Connect')
        self._btn_con.setFixedWidth(90)
        self._btn_con.clicked.connect(self._toggle_connect)
        h.addWidget(self._btn_con)

        h.addSpacing(24)
        h.addWidget(_lbl('Filter:', '#445566', 11))

        self._btn_madg = QPushButton('Madgwick')
        self._btn_madg.setCheckable(True)
        self._btn_madg.setChecked(True)
        self._btn_madg.setFixedWidth(86)
        self._btn_madg.clicked.connect(lambda: self._set_algo('madgwick'))
        h.addWidget(self._btn_madg)

        self._btn_mahn = QPushButton('Mahony')
        self._btn_mahn.setCheckable(True)
        self._btn_mahn.setFixedWidth(80)
        self._btn_mahn.clicked.connect(lambda: self._set_algo('mahony'))
        h.addWidget(self._btn_mahn)

        h.addStretch()

        self._topbar_info = _lbl('IMU v0.4', '#2a3a4a', 11)
        h.addWidget(self._topbar_info)
        h.addSpacing(20)

        btn_exit = QPushButton('✕  Exit')
        btn_exit.setFixedWidth(72)
        btn_exit.setStyleSheet(
            'QPushButton{background:#220000;color:#ff5555;'
            'border:1px solid #440000;border-radius:4px;padding:4px 10px;}'
            'QPushButton:hover{background:#330000;}')
        btn_exit.clicked.connect(self.close)
        h.addWidget(btn_exit)
        return bar

    # ── Left panel ────────────────────────────────────────────────────────────
    def _mk_left(self) -> QFrame:
        fr = _panel()
        v  = QVBoxLayout(fr)
        v.setContentsMargins(12, 10, 12, 10)
        v.setSpacing(3)

        v.addWidget(_lbl('HEALTH', '#334455', 10, bold=True))
        v.addWidget(_hr())

        self._v_imu_ok  = _val('—', '#888888')
        self._v_fusion  = _val('—', '#888888')
        self._v_mag_st  = _val('—', '#888888')
        self._v_magdist = _val('—', '#888888')
        self._v_timing  = _val('—', '#888888')
        self._v_fails   = _val('—', '#888888')

        for k, w in [('IMU',      self._v_imu_ok),
                     ('Fusion',   self._v_fusion),
                     ('Mag',      self._v_mag_st),
                     ('Mag dist', self._v_magdist),
                     ('Timing',   self._v_timing),
                     ('Rd fails', self._v_fails)]:
            v.addLayout(_kv_row(k, w))

        v.addWidget(_section('Calibration'))
        v.addWidget(_hr())

        self._v_gyro_cal = _val('—', '#888888')
        self._v_mag_cal  = _val('—', '#888888')
        self._v_tmp_warn = _val('—', '#888888')
        self._v_temp     = _val('—', '#888888')
        self._v_zero     = _val('—', '#888888')

        for k, w in [('Gyro',     self._v_gyro_cal),
                     ('Mag',      self._v_mag_cal),
                     ('Tmp warn', self._v_tmp_warn),
                     ('Temp °C',  self._v_temp),
                     ('Zero set', self._v_zero)]:
            v.addLayout(_kv_row(k, w))

        v.addWidget(_section('Stream'))
        v.addWidget(_hr())

        self._v_hz     = _val('—', '#888888')
        self._v_pkts   = _val('—', '#888888')
        self._v_seq    = _val('—', '#888888')
        self._v_dt     = _val('—', '#888888')
        self._v_overrn = _val('—', '#888888')

        for k, w in [('Rate Hz',  self._v_hz),
                     ('Packets',  self._v_pkts),
                     ('Seq',      self._v_seq),
                     ('dt µs',    self._v_dt),
                     ('Overruns', self._v_overrn)]:
            v.addLayout(_kv_row(k, w))

        v.addStretch()
        return fr

    # ── Center (3-D GL) ───────────────────────────────────────────────────────
    def _mk_center(self) -> QFrame:
        fr = _panel('#080812')
        v  = QVBoxLayout(fr)
        v.setContentsMargins(4, 4, 4, 4)
        v.setSpacing(3)

        v.addWidget(
            _lbl('3D ORIENTATION', '#2a3a4a', 10, bold=True, align=Qt.AlignCenter))

        self._gl = gl.GLViewWidget()
        self._gl.setBackgroundColor('#0e0e20')
        self._gl.setCameraPosition(distance=7, elevation=27, azimuth=180)
        self._gl.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        v.addWidget(self._gl, 1)

        self._build_scene()

        legend = QHBoxLayout()
        legend.addStretch()
        for txt, col in [('■ +Z top green',     '#009900'),
                         ('■ +Y front magenta',  '#bb00bb'),
                         ('■ +X right blue',     '#3355cc')]:
            legend.addWidget(_lbl(txt, col, 10))
            legend.addSpacing(14)
        legend.addStretch()
        v.addLayout(legend)
        return fr

    def _build_scene(self):
        grid = gl.GLGridItem()
        grid.setSize(8, 8)
        grid.setSpacing(1, 1)
        grid.setColor((60, 60, 100, 120))
        self._gl.addItem(grid)

        axes = gl.GLAxisItem()
        axes.setSize(2.0, 2.0, 2.0)
        self._gl.addItem(axes)

        md = gl.MeshData(vertexes=_V, faces=_FACES, faceColors=_COLORS)
        self._mesh = gl.GLMeshItem(
            meshdata=md,
            smooth=False,
            drawEdges=True,
            edgeColor=(0.0, 0.0, 0.0, 1.0),
        )
        self._gl.addItem(self._mesh)

    # ── Right panel ───────────────────────────────────────────────────────────
    def _mk_right(self) -> QFrame:
        fr = _panel()
        v  = QVBoxLayout(fr)
        v.setContentsMargins(12, 10, 12, 10)
        v.setSpacing(3)

        v.addWidget(_lbl('EULER ANGLES', '#334455', 10, bold=True))
        v.addWidget(_hr())

        self._v_roll  = _val('—°', '#ee7733', 24)
        self._v_pitch = _val('—°', '#33ee77', 24)
        self._v_yaw   = _val('—°', '#3377ee', 24)

        for name, w, col in [('Roll  (X)', self._v_roll,  '#cc5522'),
                              ('Pitch (Y)', self._v_pitch, '#22aa55'),
                              ('Yaw   (Z)', self._v_yaw,   '#2255aa')]:
            v.addWidget(_lbl(name, col, 10))
            v.addWidget(w)

        v.addWidget(_section('Quaternion'))
        v.addWidget(_hr())

        self._v_qw = _val('—', '#00bbdd', 12)
        self._v_qx = _val('—', '#00bbdd', 12)
        self._v_qy = _val('—', '#00bbdd', 12)
        self._v_qz = _val('—', '#00bbdd', 12)

        for lk, w in [('W', self._v_qw), ('X', self._v_qx),
                      ('Y', self._v_qy), ('Z', self._v_qz)]:
            v.addLayout(_kv_row(lk, w))

        v.addWidget(_section('Gyro  (°/s)'))
        v.addWidget(_hr())

        self._v_gx = _val('—', '#dd5544', 12)
        self._v_gy = _val('—', '#44dd66', 12)
        self._v_gz = _val('—', '#4466dd', 12)

        for lk, w in [('GX', self._v_gx), ('GY', self._v_gy), ('GZ', self._v_gz)]:
            v.addLayout(_kv_row(lk, w))

        v.addWidget(_section('Relative  (zeroed)'))
        v.addWidget(_hr())

        self._v_rroll  = _val('—°', '#ee7733', 12)
        self._v_rpitch = _val('—°', '#33ee77', 12)
        self._v_ryaw   = _val('—°', '#3377ee', 12)

        for lk, w in [('Rel Roll',  self._v_rroll),
                      ('Rel Pitch', self._v_rpitch),
                      ('Rel Yaw',   self._v_ryaw)]:
            v.addLayout(_kv_row(lk, w))

        v.addStretch()
        v.addWidget(_hr())
        self._v_fw = _lbl('—', '#223344', 10)
        v.addWidget(self._v_fw)
        return fr

    # ── Port scanning ─────────────────────────────────────────────────────────
    def _refresh_ports(self):
        if self._connected:
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        prev  = self._port_cb.currentText()
        self._port_cb.blockSignals(True)
        self._port_cb.clear()
        self._port_cb.addItems(ports)
        if prev in ports:
            self._port_cb.setCurrentText(prev)
        self._port_cb.blockSignals(False)

    # ── Connect / disconnect ──────────────────────────────────────────────────
    def _toggle_connect(self):
        if self._connected:
            self._disconnect()
        else:
            self._do_connect()

    def _do_connect(self):
        port = self._port_cb.currentText().strip()
        if not port:
            return
        self._q      = queue.Queue()
        self._reader = SerialReader(port, BAUD, self._q)
        self._reader.start()
        self._logger = DiagLogger()
        self._logger.log_event(f'connected {port}')
        self._connected = True
        self._btn_con.setText('Disconnect')
        self._dot.setStyleSheet('color:#00dd44;font-size:18px;')
        self._conn_lbl.setText(f'Connected  {port}')
        self._conn_lbl.setStyleSheet('color:#00bb33;font-size:12px;')
        self._port_timer.stop()

    def _disconnect(self, reason: str = ''):
        if self._reader:
            self._reader.stop()
            self._reader = None
        if self._logger:
            if reason:
                self._logger.log_event(reason)
            self._logger.close()
            self._logger = None
        self._connected = False
        self._btn_con.setText('Connect')
        self._dot.setStyleSheet('color:#cc2222;font-size:18px;')
        msg = f'Lost: {reason}' if reason else 'Disconnected'
        self._conn_lbl.setText(msg)
        self._conn_lbl.setStyleSheet('color:#888888;font-size:12px;')
        self._port_timer.start()

    # ── Algo toggle ───────────────────────────────────────────────────────────
    def _set_algo(self, algo: str):
        self._btn_madg.setChecked(algo == 'madgwick')
        self._btn_mahn.setChecked(algo == 'mahony')
        if self._reader:
            self._reader.send('fusion madgwick' if algo == 'madgwick'
                              else 'fusion mahony')

    # ── Queue drain (QTimer callback) ─────────────────────────────────────────
    def _drain(self):
        if self._reader and self._reader.error:
            self._disconnect(self._reader.error)
            return
        obj, n = None, 0
        while n < 80:
            try:
                obj = self._q.get_nowait()
                n  += 1
            except queue.Empty:
                break
        if obj is not None:
            self._process(obj)

    # ── Packet processing ─────────────────────────────────────────────────────
    def _process(self, obj: dict):
        # — Quaternion —
        try:
            q   = obj['quat']
            qw  = float(q['w'])
            qx  = float(q['x'])
            qy  = float(q['y'])
            qz  = float(q['z'])
        except (KeyError, TypeError, ValueError):
            return

        # rotate mesh
        angle, ax, ay, az = quat_to_axis_angle(qw, qx, qy, qz)
        self._mesh.resetTransform()
        if angle > 0.001:
            self._mesh.rotate(angle, ax, ay, az)
        self._gl.update()

        # — Euler (use firmware's pre-computed values) —
        ed    = obj.get('euler_deg', {})
        roll  = float(ed.get('roll',  0.0))
        pitch = float(ed.get('pitch', 0.0))
        yaw   = float(ed.get('yaw',   0.0))
        self._v_roll.setText(f'{roll:+.1f}°')
        self._v_pitch.setText(f'{pitch:+.1f}°')
        self._v_yaw.setText(f'{yaw:+.1f}°')

        # — Relative Euler —
        er = obj.get('euler_rel_deg', {})
        self._v_rroll.setText(f'{float(er.get("roll",  0)):+.1f}°')
        self._v_rpitch.setText(f'{float(er.get("pitch", 0)):+.1f}°')
        self._v_ryaw.setText(f'{float(er.get("yaw",   0)):+.1f}°')

        # — Quaternion display —
        self._v_qw.setText(f'{qw:+.5f}')
        self._v_qx.setText(f'{qx:+.5f}')
        self._v_qy.setText(f'{qy:+.5f}')
        self._v_qz.setText(f'{qz:+.5f}')

        # — Gyro —
        g  = obj.get('gyro_dps', {})
        self._v_gx.setText(f'{float(g.get("x", 0)):+.2f}')
        self._v_gy.setText(f'{float(g.get("y", 0)):+.2f}')
        self._v_gz.setText(f'{float(g.get("z", 0)):+.2f}')

        # — Health helpers —
        def _set_ok(lbl, val, yes='OK', no='FAIL',
                    yes_col='#00cc44', no_col='#dd3333'):
            if val is None:
                lbl.setText('—')
                lbl.setStyleSheet('color:#667788;font-size:13px;font-weight:bold;')
                return
            b = val if isinstance(val, bool) else str(val).lower() in ('true', '1', 'ok')
            lbl.setText(yes if b else no)
            lbl.setStyleSheet(f'color:{yes_col if b else no_col};'
                              'font-size:13px;font-weight:bold;')

        def _set_inv(lbl, val, bad='WARN', good='OK'):
            # val=True is the bad condition (e.g. gyro_temp_warn)
            _set_ok(lbl, val, yes=bad, no=good, yes_col='#ffaa00', no_col='#00cc44')

        # — Health —
        _set_ok(self._v_imu_ok,  obj.get('imu_ok'), 'OK', 'FAIL')

        conv = obj.get('fusion_converged')
        if conv is None:
            self._v_fusion.setText('—')
            self._v_fusion.setStyleSheet('color:#667788;font-size:13px;font-weight:bold;')
        elif conv:
            self._v_fusion.setText('converged')
            self._v_fusion.setStyleSheet('color:#00cc44;font-size:13px;font-weight:bold;')
        else:
            self._v_fusion.setText('converging…')
            self._v_fusion.setStyleSheet('color:#ffaa00;font-size:13px;font-weight:bold;')

        mag_uT  = obj.get('mag_uT', {})
        _set_ok(self._v_mag_st,  mag_uT.get('valid'),          'valid',  'no mag')
        _set_inv(self._v_magdist, obj.get('mag_disturbed'),    'disturb', 'clean')
        _set_ok(self._v_timing,  not bool(obj.get('timing_overrun_count', 0)),
                'OK', 'overrun')

        fails = int(obj.get('read_fail_count', 0))
        self._v_fails.setText(str(fails))
        self._v_fails.setStyleSheet(
            f'color:{"#dd3333" if fails else "#00cc44"};font-size:13px;font-weight:bold;')

        # — Calibration —
        _set_ok(self._v_gyro_cal, obj.get('gyro_calibrated'), 'done', 'needed')
        _set_ok(self._v_mag_cal,  obj.get('mag_calibrated'),  'done', 'needed')
        _set_inv(self._v_tmp_warn, obj.get('gyro_temp_warn'), 'WARN', 'OK')
        _set_ok(self._v_zero,     obj.get('zero_set'),        'set',  'clear')

        temp = obj.get('temp_c')
        if temp is not None:
            self._v_temp.setText(f'{float(temp):.1f}')
            self._v_temp.setStyleSheet('color:#00bbdd;font-size:13px;font-weight:bold;')

        # — Stream stats —
        overrun = int(obj.get('timing_overrun_count', 0))
        self._v_overrn.setText(str(overrun))
        self._v_overrn.setStyleSheet(
            f'color:{"#ffaa00" if overrun else "#00cc44"};font-size:13px;font-weight:bold;')

        self._v_seq.setText(str(obj.get('seq', '—')))
        self._v_dt.setText(str(obj.get('dt_us', '—')))

        self._pkt_count += 1
        now = time.monotonic()
        if self._t_last is not None:
            dt = now - self._t_last
            if 0.0 < dt < 1.0:
                self._hz_ring.append(1.0 / dt)
                if len(self._hz_ring) > 40:
                    self._hz_ring.pop(0)
        self._t_last = now
        hz = sum(self._hz_ring) / len(self._hz_ring) if self._hz_ring else 0.0
        self._v_hz.setText(f'{hz:.1f}')
        self._v_pkts.setText(str(self._pkt_count))

        # — Footer / topbar labels —
        seq = obj.get('seq', '?')
        t_s = obj.get('t_us', 0)
        self._v_fw.setText(f'seq={seq}  t={t_s} µs  pkts={self._pkt_count}')
        self._topbar_info.setText(f'IMU v0.4   seq={seq}')

        # — Log —
        if self._logger:
            self._logger.log_packet(obj, roll, pitch, yaw)

    # ── Cleanup ───────────────────────────────────────────────────────────────
    def closeEvent(self, event):
        self._poll.stop()
        self._port_timer.stop()
        self._disconnect()
        event.accept()


# ─── Entry point ──────────────────────────────────────────────────────────────
def main():
    pg.setConfigOptions(antialias=True)
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    win = IMULabWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()

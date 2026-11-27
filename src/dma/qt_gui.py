"""成熟版 PySide6 GUI（对标 Sunone 架构）。

左侧：实时画面（框 + 准星 + 瞄准点）
右侧：分组折叠参数（滑块 + 数字框，全部参数）
底部：状态栏 + 模式切换

运行:
    PYTHONPATH=src python src/dma/qt_gui.py
"""
import os
os.environ["ORT_DISABLE_TELEMETRY"] = "1"
import sys
import time
import math
import glob
import threading
import queue

import cv2
import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal, QObject
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QVBoxLayout, QHBoxLayout,
    QScrollArea, QGroupBox, QPushButton, QDoubleSpinBox, QSlider, QComboBox,
    QStatusBar, QSplitter, QFrame, QFormLayout, QSizePolicy, QTabWidget, QPlainTextEdit,
    QTextEdit,
)

from dma.config import load as load_cfg, save as save_cfg, DEFAULT
from dma.vision import VisionDetector
from dma.aim import AimController
from dma.predict import LeadPredictor
from dma.logic import compute_aim_point, select_target
from dma.sinks.serial_sink import SerialSink
from dma.params_spec import SPECS

class HotkeyBridge(QObject):
    aim = Signal(); fire = Signal(); save = Signal(); reset = Signal()


TABS = {
    "瞄准": ["SINK_GAIN","max_step","kp_far","kp_mid","kp_near","kp_touch","kd","ki",
             "integral_limit","integral_gate","HEAD_RATIO","deadzone",
             "ema_alpha_near","ema_alpha_far","far_alpha_th","alpha_band","accel"],
    "开火": ["FIRE_RADIUS","FIRE_COOLDOWN","FIRE_TAP_S","LOCK_RADIUS","COAST_FRAMES",
             "SWITCH_JUMP","FOV_RADIUS","TOP_MASK","BOTTOM_MASK"],
    "采集": ["capture_w","capture_h","capture_fps","model_conf"],
    "高级": ["PREDICT_FRAMES","PREDICT_ALPHA","PREDICT_CLAMP"],
}


DARK_QSS = """
QWidget { background:#1e1e22; color:#d8d8d8; font-size:12px; }
QGroupBox { border:1px solid #333; border-radius:4px; margin-top:6px; }
QGroupBox::title { subcontrol-origin: margin; left:8px; padding:0 4px; color:#7fd6ff; }
QPushButton { background:#2b2b31; border:1px solid #3a3a42; border-radius:3px; padding:4px 8px; }
QPushButton:hover { background:#34343c; }
QPushButton:checked { background:#2f5d7a; border-color:#4a8ab0; }
QSlider::groove:horizontal { height:4px; background:#333; border-radius:2px; }
QSlider::handle:horizontal { width:12px; margin:-5px 0; border-radius:6px; background:#4a9ecc; }
QSlider::sub-page:horizontal { background:#2f5d7a; }
QDoubleSpinBox { background:#26262c; border:1px solid #3a3a42; border-radius:3px; padding:1px 4px; }
QComboBox { background:#26262c; border:1px solid #3a3a42; border-radius:3px; padding:2px 6px; }
QScrollArea { border:none; }
QLabel#preview { background:#000; }
QLabel#status { color:#6fd66f; }
"""


class ParamRow(QWidget):
    valueChanged = Signal(str, float)

    def __init__(self, key, name, lo, hi, step, is_int, value):
        super().__init__()
        self.key = key
        self.lo, self.hi, self.is_int = lo, hi, is_int
        lay = QHBoxLayout(self)
        lay.setContentsMargins(8, 1, 8, 1)
        lay.setSpacing(6)
        lbl = QLabel(name)
        lbl.setMinimumWidth(128)
        lbl.setMaximumWidth(128)
        lay.addWidget(lbl)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 1000)
        self.slider.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        lay.addWidget(self.slider, 1)

        self.spin = QDoubleSpinBox()
        self.spin.setRange(lo, hi)
        self.spin.setSingleStep(step)
        self.spin.setDecimals(0 if is_int else 2)
        self.spin.setFixedWidth(78)
        lay.addWidget(self.spin)

        self._sync_from_value(value)
        self.slider.valueChanged.connect(self._slider_changed)
        self.spin.valueChanged.connect(self._spin_changed)

    def _v2s(self, v):
        return int(round((v - self.lo) / (self.hi - self.lo) * 1000)) if self.hi > self.lo else 0

    def _s2v(self, s):
        v = self.lo + (self.hi - self.lo) * s / 1000.0
        return round(v) if self.is_int else v

    def _sync_from_value(self, v):
        self.slider.blockSignals(True); self.spin.blockSignals(True)
        self.spin.setValue(float(v))
        self.slider.setValue(self._v2s(v))
        self.slider.blockSignals(False); self.spin.blockSignals(False)

    def _slider_changed(self, s):
        v = self._s2v(s)
        self.spin.blockSignals(True); self.spin.setValue(float(v)); self.spin.blockSignals(False)
        self.valueChanged.emit(self.key, float(v))

    def _spin_changed(self, v):
        if self.is_int:
            v = float(int(round(v)))
        self.slider.blockSignals(True); self.slider.setValue(self._v2s(v)); self.slider.blockSignals(False)
        self.valueChanged.emit(self.key, float(v))

    def set_value(self, v):
        self._sync_from_value(v)
        self.valueChanged.emit(self.key, float(v))


class CollapsibleBox(QWidget):
    def __init__(self, title, expanded=True):
        super().__init__()
        self._title = title
        self.btn = QPushButton()
        self.btn.setCheckable(True)
        self.btn.setChecked(expanded)
        self.btn.setStyleSheet("text-align:left; font-weight:bold; padding:5px 8px; background:#26262c;")
        self.btn.clicked.connect(self._on_toggle)
        self.body = QWidget()
        self.body.setVisible(expanded)
        self.bl = QVBoxLayout(self.body)
        self.bl.setContentsMargins(0, 0, 0, 2); self.bl.setSpacing(1)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(2, 2, 2, 2); lay.setSpacing(0)
        lay.addWidget(self.btn)
        lay.addWidget(self.body)
        self._update_text()

    def _update_text(self):
        self.btn.setText(("▼ " if self.btn.isChecked() else "▶ ") + self._title)

    def _on_toggle(self, checked):
        self.body.setVisible(checked)
        self._update_text()

    def set_expanded(self, e):
        self.btn.setChecked(e); self._on_toggle(e)


# -------------------------- 采集 --------------------------
class FrameGrabber:
    def __init__(self, cap, target_fps=120):
        self.cap = cap
        self.target_fps = target_fps
        self._lock = threading.Lock()
        self._frame = None
        self._stop = threading.Event()
        self._n = 0; self._t0 = time.time(); self._fps = 0.0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self._stop.is_set():
            ret, frame = self.cap.read()
            if not ret or frame is None:
                time.sleep(0.005); continue
            now = time.time()
            with self._lock:
                self._frame = frame; self._n += 1
                dt = now - self._t0
                if dt >= 0.5:
                    self._fps = self._n / dt; self._n = 0; self._t0 = now

    def latest(self):
        with self._lock:
            return self._frame

    def fps(self):
        with self._lock:
            return self._fps

    def close(self):
        self._stop.set()


class DemoCap:
    def __init__(self): self.n = 0
    def set(self, *a, **k): return True
    def isOpened(self): return True
    def read(self):
        self.n += 1
        f = np.zeros((720, 1280, 3), np.uint8)
        x = 640 + int(200 * math.sin(self.n / 20))
        cv2.rectangle(f, (x-40, 300), (x+40, 500), (0, 80, 0), -1)
        return True, f
    def release(self): pass


class Worker(threading.Thread):
    """采集→检测→瞄准→绘制，结果放 latest 供 GUI 读取。"""
    def __init__(self, get_params, get_flags, detector, sink):
        super().__init__(daemon=True)
        self.get_params = get_params
        self.get_flags = get_flags
        self.detector = detector
        self.sink = sink
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        self.latest_frame = None
        self.status = {}
        self.ctrl = AimController()
        self.predictor = LeadPredictor(2, 0.4, adaptive=True)
        self.delay_est = LeadPredictor(2, 0.4, adaptive=True)
        self.log_q = queue.Queue()
        self._predict_base = -1
        self.grabber = None
        self.cap = None

    def open_capture(self, demo=False):
        if demo:
            self.cap = DemoCap()
        else:
            cfg = load_cfg()
            self.cap = cv2.VideoCapture(0, cv2.CAP_AVFOUNDATION)
            if not self.cap.isOpened():
                return False
            try:
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            except Exception:
                pass
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(cfg.get("capture_w", 1280)))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(cfg.get("capture_h", 720)))
            self.cap.set(cv2.CAP_PROP_FPS, int(cfg.get("capture_fps", 120)))
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            t0 = time.time()
            while time.time() - t0 < 3.0:
                ret, f = self.cap.read()
                if ret and f is not None:
                    break
                time.sleep(0.02)
        self.grabber = FrameGrabber(self.cap)
        return True

    def _apply(self, P):
        c = self.ctrl
        c.ema_alpha_near = P["ema_alpha_near"]; c.ema_alpha_far = P["ema_alpha_far"]
        c.alpha_lo = P["far_alpha_th"] - P["alpha_band"]; c.alpha_hi = P["far_alpha_th"] + P["alpha_band"]
        c.kp_far = P["kp_far"]; c.kp_mid = P["kp_mid"]; c.kp_near = P["kp_near"]; c.kp_touch = P["kp_touch"]
        c.kd = P["kd"]; c.ki = P["ki"]
        c.integral_limit = P["integral_limit"]; c.integral_gate = P["integral_gate"]
        c.deadzone = P["deadzone"]; c.max_step = P["max_step"]
        c.accel = P["accel"] if P["accel"] > 0 else None

    def _render(self, frame, dets, sel, lock, P):
        h, w = frame.shape[:2]; cx, cy = w/2, h/2
        for d in dets:
            x1, y1, x2, y2 = d["box"]
            col = (0, 220, 255) if d.get("cls_name") == "head" else (80, 220, 80)
            cv2.rectangle(frame, (x1, y1), (x2, y2), col, 2)
            cv2.putText(frame, f'{d["cls_name"]} {d["conf"]:.2f}', (x1, max(12, y1-4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        cv2.circle(frame, (int(cx), int(cy)), int(P["FOV_RADIUS"]), (80, 80, 80), 1)
        cv2.circle(frame, (int(cx), int(cy)), 6, (255, 255, 255), 1)
        if sel is not None:
            ax, ay = int(sel[0]), int(sel[1])
            cv2.drawMarker(frame, (ax, ay), (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
            cv2.line(frame, (int(cx), int(cy)), (ax, ay), (0, 200, 255), 1)
        if lock is not None:
            cv2.circle(frame, (int(lock[0]), int(lock[1])), 3, (0, 140, 255), -1)
        return frame

    def run(self):
        state = dict(lock=None, lock_miss=0, prev_aim=None, last_seen=0.0,
                     last_fire=0.0, last_fire_err=float("nan"), clicking=False,
                     click_t=0.0, first_shot=False, clicks=0, fps=0.0,
                     prev_t=time.time(), est_delay=0, model="")
        last_processed = None
        while not self.stop_evt.is_set():
            frame = self.grabber.latest()
            if frame is None or frame is last_processed:
                time.sleep(0.003); continue
            last_processed = frame
            now = time.time()
            P = self.get_params()
            aim_on, fire_on, fire_mode = self.get_flags()
            if self.sink is not None:
                self.sink.gain = float(P.get("SINK_GAIN", 1.0))
            dt = max(1.0/240.0, min(now - state["prev_t"], 1.0/15.0))
            state["fps"] = 0.9*state["fps"] + 0.1*(1.0/dt)
            state["prev_t"] = now
            self._apply(P)
            h, w = frame.shape[:2]; cx, cy = w/2, h/2

            if state["clicking"] and now - state["click_t"] > P["FIRE_TAP_S"]:
                if self.sink: self.sink.release("left")
                state["clicking"] = False

            t0 = time.perf_counter()
            dets = self.detector.detect(frame)
            infer_ms = (time.perf_counter() - t0)*1000

            cands = []
            for d in dets:
                if not self.detector.is_targetable(d): continue
                if d["box"][1] < h*P["TOP_MASK"]: continue
                if d["box"][3] > h*(1.0 - P.get("BOTTOM_MASK", 0.0)): continue
                ax, ay = compute_aim_point(d, P["HEAD_RATIO"])
                cands.append((ax, ay, self.detector.is_head(d)))
            cand_n = len(cands)
            in_fov = sum(1 for c in cands if math.hypot(c[0]-cx, c[1]-cy) <= P["FOV_RADIUS"])

            sel = None
            if state["lock"] is not None:
                lx, ly = state["lock"]; best, bd = None, P["LOCK_RADIUS"]
                for c in cands:
                    dd = math.hypot(c[0]-lx, c[1]-ly)
                    if dd < bd: bd = dd; best = c
                if best is not None:
                    sel = best; state["lock_miss"] = 0
                else:
                    state["lock_miss"] += 1
                    if state["lock_miss"] <= P["COAST_FRAMES"]: sel = (lx, ly, False)
                    else: state["lock"] = None
            if sel is None:
                sel = select_target(cands, None, cx, cy, P["FOV_RADIUS"], 0.0)

            err = float("nan"); dx_sent = dy_sent = 0.0
            if sel is None:
                if now - state["last_seen"] > 0.3:
                    self.ctrl.reset(); self.predictor.reset(); state["first_shot"] = False
            else:
                ax, ay, _ = sel
                if state["prev_aim"] is not None and math.hypot(ax-state["prev_aim"][0], ay-state["prev_aim"][1]) > P["SWITCH_JUMP"]:
                    self.ctrl.reset_integral(); self.predictor.reset()
                    self.log_q.put(f"换人 → 新目标")
                state["prev_aim"] = (ax, ay); state["last_seen"] = now; state["lock"] = (ax, ay)
                nom = int(P.get("PREDICT_FRAMES", 0))
                if nom != self._predict_base:
                    self._predict_base = nom
                    self.predictor = LeadPredictor(max(1, nom), P.get("PREDICT_ALPHA", 0.4),
                                                   max_lead=P.get("PREDICT_CLAMP", 10.0), adaptive=(nom > 0))
                self.predictor.alpha = P.get("PREDICT_ALPHA", 0.4)
                self.predictor.max_lead = P.get("PREDICT_CLAMP", 10.0)
                if nom > 0:
                    pax, pay = self.predictor.predict(ax, ay, cx, cy)
                    dx, dy = self.ctrl.update(pax, pay, cx, cy, dt); self.predictor.commit(dx, dy)
                else:
                    dx, dy = self.ctrl.update(ax, ay, cx, cy, dt)
                if aim_on and self.sink and (dx != 0.0 or dy != 0.0):
                    self.sink.clear_queue(); self.sink.move_rel(dx, dy)
                    dx_sent, dy_sent = dx, dy
                err = math.hypot(ax-cx, ay-cy)
                try:
                    self.delay_est.predict(ax, ay, cx, cy); self.delay_est.commit(dx, dy)
                    state["est_delay"] = self.delay_est.nom
                except Exception:
                    pass
                can_fire = True if fire_mode == "auto" else (not state["first_shot"])
                if not fire_on: state["_reason"] = "开火关"
                elif not self.sink: state["_reason"] = "无串口"
                elif not can_fire: state["_reason"] = "已开过(切连发?)"
                elif err >= P["FIRE_RADIUS"]: state["_reason"] = f"误差{err:.0f}>{P['FIRE_RADIUS']:.0f}"
                elif state["clicking"]: state["_reason"] = "点击中"
                else: state["_reason"] = "可开火"
                if fire_on and self.sink and can_fire and err < P["FIRE_RADIUS"] \
                        and not state["clicking"] and (now - state["last_fire"] > P["FIRE_COOLDOWN"]):
                    self.sink.click("left")
                    state["clicking"] = True; state["click_t"] = now
                    state["last_fire"] = now; state["last_fire_err"] = err
                    if fire_mode == "single": state["first_shot"] = True
                    state["clicks"] += 1
                    self.log_q.put(f"开火 误差{err:.0f}px 模式{fire_mode}")

            out = self._render(frame.copy(), dets, sel, state["lock"], P)
            status = dict(fps=state["fps"], cap_fps=self.grabber.fps(), infer_ms=infer_ms,
                          err=err, cand=cand_n, fov=in_fov, sel=(sel is not None),
                          dx=dx_sent, dy=dy_sent, aim=aim_on, fire=fire_on,
                          sink=self.sink is not None, clicks=state["clicks"],
                          mode=fire_mode, delay=state["est_delay"], reason=state.get("_reason", ""))
            if now - state.get("_save_t", 0) > 2.0:
                state["_save_t"] = now
                try:
                    import json as _json
                    cv2.imwrite("out/live_diag.jpg", out)
                    _json.dump({k: (None if isinstance(v, float) and v != v else v) for k, v in status.items()},
                               open("out/live_diag.json", "w"), ensure_ascii=False, default=str)
                except Exception:
                    pass
            with self.lock:
                self.latest_frame = out
                self.status = status


class MainWindow(QMainWindow):
    def __init__(self, demo=False):
        super().__init__()
        self.cfg = load_cfg()
        self.params = {k: self.cfg.get(k, DEFAULT.get(k, 0.0)) for (_, k, *_ ) in SPECS}
        self.fire_on = True
        self.aim_on = True
        self.fire_mode = self.cfg.get("FIRE_MODE", "single")
        self.model_path = self.cfg["model_path"]
        self.models = sorted(glob.glob("models/*.onnx")) or [self.model_path]
        self.setWindowTitle("红瓦 7-wa · 瞄准调参台 (PySide6)")
        self.resize(1180, 760)
        self.setStyleSheet(DARK_QSS)

        self.rows = {}
        self.sections = []
        self._build_ui()

        # 检测/串口
        self.detector = VisionDetector(self.model_path, conf_thres=self.params["model_conf"])
        try:
            self.sink = SerialSink(port="auto", gain=1.0)
        except Exception as e:
            print("串口未连接（仅预览）:", e); self.sink = None

        self.worker = Worker(self.get_params, self.get_flags, self.detector, self.sink)
        if not self.worker.open_capture(demo=demo):
            self.statusBar().showMessage("采集卡打不开：检查摄像头权限/信号")
        self.worker.start()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(30)
        self._start_hotkeys()

    # ---------- UI ----------
    def _build_ui(self):
        central = QWidget(); self.setCentralWidget(central)
        outer = QVBoxLayout(central); outer.setContentsMargins(5, 5, 5, 5); outer.setSpacing(4)

        # ---------------- 顶栏 ----------------
        top = QWidget(); th = QHBoxLayout(top); th.setContentsMargins(0, 0, 0, 0); th.setSpacing(6)
        title = QLabel("红瓦 7-wa 瞄准台"); title.setStyleSheet("font-size:16px;font-weight:bold;color:#6fd6ff;")
        th.addWidget(title); th.addSpacing(10)
        th.addWidget(QLabel("模型"))
        self.combo = QComboBox(); self.combo.addItems(self.models); self.combo.setCurrentText(self.model_path)
        self.combo.currentTextChanged.connect(self._on_model); th.addWidget(self.combo)
        th.addSpacing(8)
        th.addWidget(QPushButton("保存档", clicked=self.save))
        th.addWidget(QPushButton("读档", clicked=self.reload))
        th.addWidget(QPushButton("重置", clicked=self.reset))
        th.addStretch(1)
        self.lbl_conn = QLabel("●串口 ●采集"); self.lbl_conn.setStyleSheet("color:#00dd88;")
        th.addWidget(self.lbl_conn); th.addSpacing(6)
        self.btn_aim = QPushButton("瞄准：开"); self.btn_aim.setCheckable(True); self.btn_aim.setChecked(True)
        self.btn_aim.clicked.connect(self._toggle_aim); th.addWidget(self.btn_aim)
        self.btn_fire = QPushButton("开火：开"); self.btn_fire.setCheckable(True); self.btn_fire.setChecked(True)
        self.btn_fire.clicked.connect(self._toggle_fire); th.addWidget(self.btn_fire)
        self.btn_mode = QPushButton("单发"); self.btn_mode.clicked.connect(self._toggle_mode); th.addWidget(self.btn_mode)
        outer.addWidget(top)

        # ---------------- 中间: 预览 | 标签页 ----------------
        mid = QSplitter(Qt.Horizontal)
        self.preview = QLabel("正在启动..."); self.preview.setObjectName("preview")
        self.preview.setAlignment(Qt.AlignCenter); self.preview.setMinimumSize(480, 270)
        mid.addWidget(self.preview)

        self.tabs = QTabWidget()
        self.rows = {}
        spec_by_key = {k: (name, lo, hi, step, is_int)
                       for (_, k, name, lo, hi, step, is_int) in SPECS}
        for tab_name, keys in TABS.items():
            page = QWidget(); pv = QVBoxLayout(page); pv.setContentsMargins(4, 4, 4, 4); pv.setSpacing(2)
            for key in keys:
                if key not in spec_by_key:
                    continue
                name, lo, hi, step, is_int = spec_by_key[key]
                row = ParamRow(key, name, lo, hi, step, is_int, self.params.get(key, (lo + hi) / 2))
                row.valueChanged.connect(self._on_param)
                pv.addWidget(row); self.rows[key] = row
            pv.addStretch(1)
            scroll = QScrollArea(); scroll.setWidgetResizable(True); scroll.setWidget(page)
            self.tabs.addTab(scroll, tab_name)
        mid.addWidget(self.tabs)
        mid.setSizes([780, 400])
        outer.addWidget(mid, 1)

        # ---------------- 底部日志 ----------------
        self.log = QPlainTextEdit(); self.log.setReadOnly(True); self.log.setMaximumHeight(90)
        self.log.setStyleSheet("background:#141418;color:#9fdcae;font-size:11px;")
        self.log.appendPlainText("就绪。空格=瞄准  F=开火  S=保存  R=重置")
        outer.addWidget(self.log)

        self.lbl_status = QLabel("初始化..."); self.lbl_status.setObjectName("status")
        self.statusBar().addPermanentWidget(self.lbl_status)

    def _start_hotkeys(self):
        self.hk = HotkeyBridge()
        self.hk.aim.connect(self._hk_aim)
        self.hk.fire.connect(self._hk_fire)
        self.hk.save.connect(self.save)
        self.hk.reset.connect(self.reset)
        try:
            from pynput import keyboard as kb
            def on_press(key):
                try:
                    if key == kb.Key.space:
                        self.hk.aim.emit()
                    else:
                        ch = getattr(key, "char", None)
                        if ch == "f": self.hk.fire.emit()
                        elif ch == "s": self.hk.save.emit()
                        elif ch == "r": self.hk.reset.emit()
                except Exception:
                    pass
            self._hk = kb.Listener(on_press=on_press)
            self._hk.daemon = True
            self._hk.start()
            print("✅ 全局热键：空格=瞄准 F=开火 S=保存 R=重置", flush=True)
        except Exception as e:
            print("⚠️ 全局热键失败（用按钮）:", e, flush=True)

    def _hk_aim(self):
        self.aim_on = not self.aim_on
        self.btn_aim.setChecked(self.aim_on)
        self.btn_aim.setText(f"瞄准：{'开' if self.aim_on else '关'}")

    def _hk_fire(self):
        self.fire_on = not self.fire_on
        self.btn_fire.setChecked(self.fire_on)
        self.btn_fire.setText(f"开火：{'开' if self.fire_on else '关'}")

    def _on_param(self, key, val):
        self.params[key] = int(val) if key in ("capture_w", "capture_h", "capture_fps", "COAST_FRAMES", "PREDICT_FRAMES") else val

    def _toggle_aim(self):
        self.aim_on = self.btn_aim.isChecked()
        self.btn_aim.setText(f"瞄准：{'开' if self.aim_on else '关'}")

    def _toggle_fire(self):
        self.fire_on = self.btn_fire.isChecked()
        self.btn_fire.setText(f"开火：{'开' if self.fire_on else '关'}")

    def _toggle_mode(self):
        self.fire_mode = "auto" if self.fire_mode == "single" else "single"
        self.btn_mode.setText("连发" if self.fire_mode == "auto" else "单发")

    def _on_model(self, path):
        try:
            self.detector = VisionDetector(path, conf_thres=self.params["model_conf"])
            self.model_path = path
        except Exception as e:
            self.statusBar().showMessage(f"模型切换失败: {e}")

    def get_params(self):
        return dict(self.params)

    def get_flags(self):
        return self.aim_on, self.fire_on, self.fire_mode

    # ---------- 存读 ----------
    def save(self):
        cfg = dict(self.cfg); cfg.update(self.params)
        cfg["model_path"] = self.model_path; cfg["FIRE_MODE"] = self.fire_mode
        save_cfg(cfg); self.statusBar().showMessage("已保存 config.json", 2000)

    def reload(self):
        cfg = load_cfg()
        for k, row in self.rows.items():
            if k in cfg: row.set_value(cfg[k])
        self.fire_mode = cfg.get("FIRE_MODE", "single")
        self.btn_mode.setText("连发" if self.fire_mode == "auto" else "单发")
        self.statusBar().showMessage("已读取 config", 2000)

    def reset(self):
        for k, row in self.rows.items():
            if k in DEFAULT: row.set_value(DEFAULT[k])
        self.statusBar().showMessage("已重置默认", 2000)

    # ---------- 刷新 ----------
    def _tick(self):
        try:
            while True:
                msg = self.worker.log_q.get_nowait()
                self.log.appendPlainText(msg)
                self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())
        except queue.Empty:
            pass
        with self.worker.lock:
            frame = self.worker.latest_frame
            st = dict(self.worker.status)
        if frame is not None:
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            h, w = rgb.shape[:2]
            img = QImage(rgb.data, w, h, 3*w, QImage.Format_RGB888)
            pw = max(1, self.preview.width()); ph = max(1, self.preview.height())
            self.preview.setPixmap(QPixmap.fromImage(img).scaled(pw, ph, Qt.KeepAspectRatio, Qt.SmoothTransformation))
        if st:
            err = st.get("err", float("nan"))
            es = "无目标" if (err != err) else f"{err:.0f}px"
            self.lbl_status.setText(
                f'处理{st.get("fps",0):.0f} 采集{st.get("cap_fps",0):.0f} 推理{st.get("infer_ms",0):.1f}ms | '
                f'误差{es} 候选{st.get("cand",0)} FOV{st.get("fov",0)} | '
                f'点击{st.get("clicks",0)} 延迟D{st.get("delay",0)}帧 开火:{st.get("reason","")}'
            )

    def closeEvent(self, e):
        try: self.worker.stop_evt.set()
        except Exception: pass
        try: self.worker.grabber.close()
        except Exception: pass
        try: self.worker.cap.release()
        except Exception: pass
        if self.sink: self.sink.close()
        super().closeEvent(e)


def main():
    demo = "--demo" in sys.argv
    app = QApplication(sys.argv)
    win = MainWindow(demo=demo)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()

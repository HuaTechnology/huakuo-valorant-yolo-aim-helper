"""全中文实时调参 GUI（tkinter 单窗口）。

运行:
    PYTHONPATH=src python src/dma/gui.py
或直接 `aim`（见 ~/.zshrc 别名）

左：实时游戏画面 + 敌人框 + 瞄准点 + 准星 + 锁定线
右：全部参数中文滑块（拖动即时生效）
底：FPS/状态，按钮：瞄准开关、开火开关、保存、读取、重置、换模型
"""
import os
os.environ["ORT_DISABLE_TELEMETRY"] = "1"
import sys
import time
import math
import glob
import threading
import tkinter as tk
from tkinter import ttk, messagebox

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageTk

from dma.config import load as load_cfg, save as save_cfg, DEFAULT
from dma.vision import VisionDetector
from dma.aim import AimController
from dma.sinks.serial_sink import SerialSink
from dma.logic import compute_aim_point, select_target
from dma.predict import LeadPredictor

FONT_PATH = "/System/Library/Fonts/STHeiti Light.ttc"
_font_cache = {}


def cfont(size):
    if size not in _font_cache:
        try:
            _font_cache[size] = ImageFont.truetype(FONT_PATH, size)
        except Exception:
            _font_cache[size] = ImageFont.load_default()
    return _font_cache[size]


# 参数规格: (分组, 键, 中文名, 最小值, 最大值, 步长, 是否整数)
from dma.params_spec import SPECS


class FrameGrabber:
    def __init__(self, cap):
        self.cap = cap
        self._lock = threading.Lock()
        self._frame = None
        self._stop = threading.Event()
        self._n = 0
        self._t0 = time.time()
        self._fps = 0.0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self._stop.is_set():
            ret, frame = self.cap.read()
            if not ret or frame is None:
                time.sleep(0.005)
                continue
            now = time.time()
            with self._lock:
                self._frame = frame
                self._n += 1
                dt = now - self._t0
                if dt >= 0.5:
                    self._fps = self._n / dt
                    self._n = 0
                    self._t0 = now
    def measured_fps(self):
        with self._lock:
            return self._fps

    def latest(self):
        with self._lock:
            return self._frame

    def close(self):
        self._stop.set()


class TunerApp:
    def __init__(self, root, demo=False):
        self.root = root
        self.demo = demo
        self.cfg = load_cfg()
        root.title("红瓦 7-wa · 实时调参面板")
        root.geometry("1180x740")

        self.lock = threading.Lock()
        self.params = {k: self.cfg.get(k, DEFAULT.get(k, 0.0)) for (_, k, *_ ) in SPECS}
        self.status = {}
        self.preview_img = None

        self.aim_on = True   # 默认开启，打开即锁
        self.fire_on = True
        self.fire_mode = self.cfg.get("FIRE_MODE", "single")
        self.model_path = self.cfg["model_path"]
        self.models = sorted(glob.glob("models/*.onnx")) or [self.model_path]

        self.detector = None
        self.sink = None
        self.cap = None

        self._calib_pending = None
        self._start_time = time.time()
        self._last_img_time = None
        self._build_ui()
        self._start_threads()
        self._tick()
        # 置顶一下再取消，确保窗口弹到最前面（macOS 上常被终端挡住）
        try:
            root.lift()
            root.attributes("-topmost", True)
            root.after(600, lambda: root.attributes("-topmost", False))
            root.focus_force()
        except Exception:
            pass

    # ---------------- UI ----------------
    def _build_ui(self):
        root = self.root
        left = ttk.Frame(root); left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        right = ttk.Frame(root, width=470); right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        self.preview = ttk.Label(left, text="正在启动...", anchor="center",
                                 background="#101010", foreground="#888")
        self.preview.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        bar = ttk.Frame(left); bar.pack(fill=tk.X, side=tk.BOTTOM, padx=6, pady=4)
        self.lbl_status = ttk.Label(bar, text="初始化...", font=("Helvetica", 11))
        self.lbl_status.pack(side=tk.LEFT)
        self.btn_aim = ttk.Button(bar, text="瞄准：开", command=self.toggle_aim, width=9)
        self.btn_aim.pack(side=tk.RIGHT, padx=2)
        self.btn_fire = ttk.Button(bar, text="开火：开", command=self.toggle_fire, width=9)
        self.btn_fire.pack(side=tk.RIGHT, padx=2)
        self.btn_mode = ttk.Button(bar, text=("单发" if self.fire_mode == "single" else "连发"),
                                   command=self.toggle_mode, width=7)
        self.btn_mode.pack(side=tk.RIGHT, padx=2)
        ttk.Button(bar, text="保存", command=self.save, width=6).pack(side=tk.RIGHT, padx=2)
        ttk.Button(bar, text="读取", command=self.reload, width=6).pack(side=tk.RIGHT, padx=2)
        ttk.Button(bar, text="重置", command=self.reset, width=6).pack(side=tk.RIGHT, padx=2)
        ttk.Button(bar, text="换模型", command=self.cycle_model, width=7).pack(side=tk.RIGHT, padx=2)

        # 右侧：先建 canvas/scrollbar 对象，再放顶部工具栏(置顶)，再 pack 滚动条和画布
        canvas = tk.Canvas(right, highlightthickness=0)
        vsb = ttk.Scrollbar(right, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=vsb.set)

        nav = ttk.Frame(right); nav.pack(side=tk.TOP, fill=tk.X)
        ttk.Button(nav, text="▲ 上翻", command=lambda: canvas.yview_scroll(-3, "units")).pack(side=tk.LEFT, padx=2, pady=3)
        ttk.Button(nav, text="▼ 下翻", command=lambda: canvas.yview_scroll(3, "units")).pack(side=tk.LEFT, padx=2, pady=3)
        ttk.Button(nav, text="全展开", command=lambda: self._set_all_sections(True)).pack(side=tk.LEFT, padx=2)
        ttk.Button(nav, text="全折叠", command=lambda: self._set_all_sections(False)).pack(side=tk.LEFT, padx=2)

        vsb.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        inner = ttk.Frame(canvas)
        canvas.create_window((0, 0), window=inner, anchor="nw")
        inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        def _wheel(e):
            canvas.yview_scroll(int(-1 * e.delta), "units")
        self.root.bind_all("<MouseWheel>", _wheel)

        self.vars = {}
        self.val_labels = {}
        self._sections = []
        cur_body = inner
        cur_group = None
        for (group, key, cn, lo, hi, step, is_int) in SPECS:
            if group != cur_group:
                cur_group = group
                cur_body = self._make_section(inner, group, expanded=group.startswith("①"))
            row = ttk.Frame(cur_body); row.pack(fill=tk.X, padx=6, pady=1)
            ttk.Label(row, text=cn, width=16).pack(side=tk.LEFT)
            var = tk.DoubleVar(value=float(self.params.get(key, (lo + hi) / 2)))
            ttk.Scale(row, from_=lo, to=hi, variable=var, orient="horizontal").pack(
                side=tk.LEFT, fill=tk.X, expand=True)
            vl = ttk.Label(row, text=f"{var.get():.2f}", width=7)
            vl.pack(side=tk.LEFT)
            var.trace_add("write",
                          lambda *_a, k=key, v=var, l=vl, ii=is_int:
                          self._on_slider(k, v, l, 0, ii))
            self.vars[key] = var
            self.val_labels[key] = vl

        body = self._make_section(inner, "⑦ 模型文件", expanded=True)
        self.var_model = tk.StringVar(value=self.model_path)
        ttk.OptionMenu(body, self.var_model, self.model_path, *self.models,
                       command=self.on_model_select).pack(fill=tk.X, padx=6, pady=4)
        ttk.Label(body, text="空格=瞄准  F=开火  S=保存  R=重置", foreground="#777").pack(
            anchor="w", padx=6, pady=4)

    def _make_section(self, parent, title, expanded=True):
        box = ttk.Frame(parent); box.pack(fill=tk.X, padx=2, pady=(5, 0))
        btn = ttk.Button(box, text=("▼ " + title) if expanded else ("▶ " + title))
        btn.pack(fill=tk.X)
        body = ttk.Frame(parent)
        if expanded:
            body.pack(fill=tk.X)
        def toggle(btn=btn, body=body, title=title):
            if body.winfo_ismapped():
                body.pack_forget(); btn.configure(text="▶ " + title)
            else:
                body.pack(fill=tk.X); btn.configure(text="▼ " + title)
        btn.configure(command=toggle)
        self._sections.append((title, btn, body))
        return body

    def _set_all_sections(self, expand):
        for title, btn, body in self._sections:
            if expand:
                body.pack(fill=tk.X); btn.configure(text="▼ " + title)
            else:
                body.pack_forget(); btn.configure(text="▶ " + title)

    def _on_slider(self, key, var, lbl, step, is_int):
        v = var.get()
        if is_int:
            v = float(int(round(v)))
        self.params[key] = v
        lbl.configure(text=(f"{int(v)}" if is_int else f"{v:.2f}"))

    # ---------------- 线程 ----------------
    def _start_threads(self):
        try:
            self.detector = VisionDetector(self.model_path, conf_thres=self.params["model_conf"])
        except Exception as e:
            messagebox.showerror("模型加载失败", str(e)); sys.exit(1)
        try:
            self.sink = SerialSink(port="auto", gain=1.0)
        except Exception as e:
            print("串口未连接（仅预览）:", e)
            self.sink = None

        self.cap = self._open_capture()
        if self.cap is None:
            messagebox.showerror("采集卡打不开",
                                 "请确认 macOS 摄像头权限已授予运行本程序的终端 App\n"
                                 "（系统设置 → 隐私与安全性 → 摄像头）")
            sys.exit(1)
        self.grabber = FrameGrabber(self.cap)
        self.ctrl = AimController()
        self.delay_est = LeadPredictor(2, 0.4, adaptive=True)
        self.predictor = LeadPredictor(int(self.params.get("PREDICT_FRAMES", 2)),
                                       float(self.params.get("PREDICT_ALPHA", 0.40)))
        self._predict_base = -1
        self.worker_stop = threading.Event()
        threading.Thread(target=self._worker, daemon=True).start()
        self._start_hotkeys()

    def _open_capture(self, index=0, warmup_s=3.0):
        if self.demo:
            return DemoCap()
        cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
        if not cap.isOpened():
            return None
        # 很多 USB 采集卡只有 MJPG 编码才能在 720p 跑 60/120fps（YUYV 常被限 30fps）
        try:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        except Exception:
            pass
        _cw = int(self.cfg.get("capture_w", 1280))
        _ch = int(self.cfg.get("capture_h", 720))
        _cfps = int(self.cfg.get("capture_fps", 120))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, _cw)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, _ch)
        cap.set(cv2.CAP_PROP_FPS, _cfps)
        for fps in (_cfps, 60, 30):
            cap.set(cv2.CAP_PROP_FPS, fps)
            got = cap.get(cv2.CAP_PROP_FPS)
            if got and got >= fps * 0.85:
                break
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        t0 = time.time()
        while time.time() - t0 < warmup_s:
            ret, f = cap.read()
            if ret and f is not None:
                rw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                rh = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                rf = cap.get(cv2.CAP_PROP_FPS) or 0.0
                print(f"📷 采集卡实际: {rw}x{rh} @ {rf:.0f}fps "
                      f"(若<55fps 延迟会很高，检查卡/线/是否支持 MJPG)", flush=True)
                return cap
            time.sleep(0.02)
        return cap

    def _worker(self):
        ctrl = self.ctrl
        state = dict(lock=None, lock_miss=0, prev_aim=None, last_seen=0.0, last_fire_err=float("nan"),
                     last_fire=0.0, clicking=False, click_t=0.0, first_shot=False,
                     clicks=0, fps=0.0, prev_t=time.time(), model=None)
        state["model"] = os.path.basename(self.model_path)
        last_processed = None
        got_first = False
        last_warn = time.time()
        while not self.worker_stop.is_set():
            frame = self.grabber.latest()
            if frame is None or frame is last_processed:
                if not got_first and time.time() - last_warn > 3.0:
                    print("⚠️ 还没有画面：检查采集卡 HDMI 信号 / 摄像头权限 / 是否被占用", flush=True)
                    last_warn = time.time()
                time.sleep(0.003)
                continue
            if not got_first:
                got_first = True
                print(f"✅ 收到第一帧画面：{frame.shape[1]}x{frame.shape[0]}，开始检测", flush=True)
                state["_t_start"] = time.time()
            if not state.get("_warned_fps") and time.time() - state.get("_t_start", time.time()) > 2.0:
                _f = self.grabber.measured_fps()
                if _f and _f < 45:
                    print(f"⚠️ 采集卡实测只有 {_f:.0f}fps！延迟会很高。建议：开 MJPG / 降到 960x540 / 换 USB3.0 采集卡", flush=True)
                else:
                    print(f"✅ 采集卡实测 {_f:.0f}fps", flush=True)
                state["_warned_fps"] = True
            last_processed = frame
            now = time.time()
            with self.lock:
                P = dict(self.params)
                aim_on = self.aim_on
                fire_on = self.fire_on
                fire_mode = self.fire_mode
            if self.sink is not None:
                self.sink.gain = float(P.get("SINK_GAIN", 1.0))
            # 采集帧率掉下去时自动重新申请目标帧率（游戏切分辨率可能让采集卡降级）
            if now - state.get("_reneg_t", 0) > 5.0:
                state["_reneg_t"] = now
                _cf = self.grabber.measured_fps()
                _want = int(self.cfg.get("capture_fps", 120))
                if _cf and _cf < 50 and _want > _cf:
                    try:
                        self.cap.set(cv2.CAP_PROP_FPS, _want)
                        print(f"🔁 采集 {_cf:.0f}fps < {_want}，尝试重新申请 {_want}fps", flush=True)
                    except Exception:
                        pass
            dt = max(1.0 / 240.0, min(now - state["prev_t"], 1.0 / 15.0))
            state["fps"] = 0.9 * state["fps"] + 0.1 * (1.0 / max(dt, 1e-3))
            state["prev_t"] = now
            self._apply(ctrl, P)

            h, w = frame.shape[:2]
            cx, cy = w / 2, h / 2
            if state["clicking"] and now - state["click_t"] > P["FIRE_TAP_S"]:
                if self.sink:
                    self.sink.release("left")
                state["clicking"] = False

            _t_inf = time.perf_counter()
            dets = self.detector.detect(frame)
            infer_ms = (time.perf_counter() - _t_inf) * 1000.0
            cands = []
            for d in dets:
                if not self.detector.is_targetable(d):
                    continue
                if d["box"][1] < h * P["TOP_MASK"]:
                    continue
                if d["box"][3] > h * (1.0 - P.get("BOTTOM_MASK", 0.0)):
                    continue
                ax, ay = compute_aim_point(d, P["HEAD_RATIO"])
                cands.append((ax, ay, self.detector.is_head(d)))

            sel = None
            if state["lock"] is not None:
                lx, ly = state["lock"]
                best, bd = None, P["LOCK_RADIUS"]
                for c in cands:
                    dd = math.hypot(c[0] - lx, c[1] - ly)
                    if dd < bd:
                        bd = dd; best = c
                if best is not None:
                    sel = best; state["lock_miss"] = 0
                else:
                    state["lock_miss"] += 1
                    if state["lock_miss"] <= P["COAST_FRAMES"]:
                        sel = (lx, ly, False)
                    else:
                        state["lock"] = None
            if sel is None:
                sel = select_target(cands, None, cx, cy, P["FOV_RADIUS"], 0.0)

            cand_n = len(cands)
            in_fov_n = sum(1 for c in cands if math.hypot(c[0]-cx, c[1]-cy) <= P["FOV_RADIUS"])
            dx_sent = dy_sent = 0.0
            err = float("nan")
            if sel is None:
                if now - state["last_seen"] > 0.3:
                    ctrl.reset(); self.predictor.reset(); state["first_shot"] = False
            else:
                ax, ay, _ = sel
                if state["prev_aim"] is not None and \
                        math.hypot(ax - state["prev_aim"][0], ay - state["prev_aim"][1]) > P["SWITCH_JUMP"]:
                    ctrl.reset_integral(); self.predictor.reset()
                state["prev_aim"] = (ax, ay)
                state["last_seen"] = now
                state["lock"] = (ax, ay)
                _nom = int(P.get("PREDICT_FRAMES", 0))
                _alpha = float(P.get("PREDICT_ALPHA", 0.40))
                if _nom != getattr(self, "_predict_base", -1):
                    self._predict_base = _nom
                    self.predictor = LeadPredictor(max(1, _nom), _alpha, max_lead=float(P.get("PREDICT_CLAMP", 10.0)), adaptive=(_nom > 0))
                self.predictor.alpha = _alpha
                self.predictor.max_lead = float(P.get("PREDICT_CLAMP", 10.0))
                if _nom > 0:
                    pax, pay = self.predictor.predict(ax, ay, cx, cy)
                    dx, dy = ctrl.update(pax, pay, cx, cy, dt)
                    self.predictor.commit(dx, dy)
                else:
                    dx, dy = ctrl.update(ax, ay, cx, cy, dt)
                if aim_on and self.sink and (dx != 0.0 or dy != 0.0):
                    self.sink.clear_queue(); self.sink.move_rel(dx, dy)
                    dx_sent, dy_sent = dx, dy
                err = math.hypot(ax - cx, ay - cy)
                try:
                    self.delay_est.predict(ax, ay, cx, cy)
                    self.delay_est.commit(dx, dy)
                    state["est_delay"] = self.delay_est.nom
                except Exception:
                    pass
                can_fire = True if fire_mode == "auto" else (not state["first_shot"])
                if not fire_on:
                    state["fire_reason"] = "开火关"
                elif not self.sink:
                    state["fire_reason"] = "无串口"
                elif not can_fire:
                    state["fire_reason"] = "已开过(切连发?)"
                elif err >= P["FIRE_RADIUS"]:
                    state["fire_reason"] = f"误差{err:.0f}>{P['FIRE_RADIUS']:.0f}"
                elif state["clicking"]:
                    state["fire_reason"] = "点击中"
                else:
                    state["fire_reason"] = "可开火"
                if fire_on and self.sink and can_fire and err < P["FIRE_RADIUS"] \
                        and not state["clicking"] and (now - state["last_fire"] > P["FIRE_COOLDOWN"]):
                    self.sink.click("left")
                    state["clicking"] = True; state["click_t"] = now
                    state["last_fire"] = now
                    state["last_fire_err"] = err
                    if fire_mode == "single":
                        state["first_shot"] = True
                    state["clicks"] += 1

            status = dict(fps=state["fps"], err=err, clicks=state["clicks"],
                          aim=aim_on, fire=fire_on, sink=self.sink is not None,
                          model=state["model"], n=len(dets),
                          fire_mode=fire_mode, fire_err=state.get("last_fire_err", float("nan")),
                          cand_n=cand_n, in_fov_n=in_fov_n, sel_ok=(sel is not None),
                          dx=dx_sent, dy=dy_sent,
                          cap_fps=self.grabber.measured_fps(), infer_ms=infer_ms,
                          predict_nom=(self.predictor.nom if int(P.get("PREDICT_FRAMES", 0)) > 0 else 0),
                          fire_reason=state.get("fire_reason", ""),
                          est_delay=state.get("est_delay", 0))
            img = self._render(frame, dets, sel, state["lock"], P, status)
            if now - state.get("_save_t", 0) > 2.0:
                state["_save_t"] = now
                try:
                    import json as _json
                    img.save("out/live_diag.jpg")
                    cv2.imwrite("out/live_raw.jpg", frame)
                    _json.dump({"err": (None if err != err else err), "cands": cand_n,
                                "fov_in": in_fov_n, "sel": (sel is not None),
                                "dx": dx_sent, "dy": dy_sent, "params": P,
                                "status": {k: (None if isinstance(v, float) and v != v else v)
                                           for k, v in status.items() if k != "params"}},
                               open("out/live_diag.json", "w"), ensure_ascii=False, default=str)
                except Exception as _e:
                    print("存诊断失败:", _e, flush=True)
            with self.lock:
                self.preview_img = img
                self.status = status

    def _start_hotkeys(self):
        """全局热键（pynput）：不依赖 GUI 窗口焦点，玩游戏时也能按。"""
        try:
            from pynput import keyboard as kb
            def on_press(key):
                try:
                    if key == kb.Key.space:
                        self.root.after(0, self.toggle_aim)
                    else:
                        ch = getattr(key, "char", None)
                        if ch == "f":
                            self.root.after(0, self.toggle_fire)
                        elif ch == "s":
                            self.root.after(0, self.save)
                        elif ch == "r":
                            self.root.after(0, self.reset)
                except Exception:
                    pass
            self._hk = kb.Listener(on_press=on_press)
            self._hk.daemon = True
            self._hk.start()
            print("✅ 全局热键已启用：空格=瞄准开关  F=开火开关  S=保存  R=重置", flush=True)
        except Exception as e:
            print("⚠️ 全局热键启动失败（请用底部按钮）:", e, flush=True)

    def _apply(self, ctrl, P):
        ctrl.ema_alpha_near = P["ema_alpha_near"]
        ctrl.ema_alpha_far = P["ema_alpha_far"]
        ctrl.alpha_lo = P["far_alpha_th"] - P["alpha_band"]
        ctrl.alpha_hi = P["far_alpha_th"] + P["alpha_band"]
        ctrl.kp_far = P["kp_far"]; ctrl.kp_mid = P["kp_mid"]
        ctrl.kp_near = P["kp_near"]; ctrl.kp_touch = P["kp_touch"]
        ctrl.kd = P["kd"]; ctrl.ki = P["ki"]
        ctrl.integral_limit = P["integral_limit"]; ctrl.integral_gate = P["integral_gate"]
        ctrl.deadzone = P["deadzone"]; ctrl.max_step = P["max_step"]
        ctrl.accel = P["accel"] if P["accel"] > 0 else None

    def _render(self, frame, dets, sel, lock, P, st):
        h, w = frame.shape[:2]
        cx, cy = w / 2, h / 2
        for d in dets:
            x1, y1, x2, y2 = d["box"]
            col = (0, 220, 255) if d.get("cls_name") == "head" else (80, 220, 80)
            cv2.rectangle(frame, (x1, y1), (x2, y2), col, 2)
            cv2.putText(frame, f'{d["cls_name"]} {d["conf"]:.2f}', (x1, max(12, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
        cv2.circle(frame, (int(cx), int(cy)), int(P["FOV_RADIUS"]), (90, 90, 90), 1)
        cv2.circle(frame, (int(cx), int(cy)), 6, (255, 255, 255), 1)
        cv2.line(frame, (int(cx) - 12, int(cy)), (int(cx) - 4, int(cy)), (255, 255, 255), 1)
        cv2.line(frame, (int(cx) + 4, int(cy)), (int(cx) + 12, int(cy)), (255, 255, 255), 1)
        if sel is not None:
            ax, ay = int(sel[0]), int(sel[1])
            cv2.drawMarker(frame, (ax, ay), (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
            cv2.line(frame, (int(cx), int(cy)), (ax, ay), (0, 200, 255), 1)
        if lock is not None:
            cv2.circle(frame, (int(lock[0]), int(lock[1])), 3, (0, 140, 255), -1)

        img = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        dr = ImageDraw.Draw(img)
        err = st["err"]
        err_s = "无目标" if (err != err) else f"{err:.1f}px"
        fe = st.get("fire_err", float("nan"))
        fe_s = "无" if (fe != fe) else f"{fe:.0f}px"
        mode_s = "单发" if st.get("fire_mode") == "single" else "连发"
        lines = [
            f'处理 {st["fps"]:.0f}fps   采集 {st.get("cap_fps",0):.0f}fps   '
            f'推理 {st.get("infer_ms",0):.1f}ms   检出 {st["n"]}',
            f'瞄准 {"开" if st["aim"] else "关"}   开火 {"开" if st["fire"] else "关"}   '
            f'串口 {"已连接" if st["sink"] else "未连接"}',
            f'误差 {err_s}   开火误差 {fe_s}   点击 {st["clicks"]}   模式 {mode_s}',
            f'候选 {st.get("cand_n",0)}   FOV内 {st.get("in_fov_n",0)}   '
            f'选中 {"是" if st.get("sel_ok") else "否"}   输出 '
            f'({st.get("dx",0):.1f},{st.get("dy",0):.1f})   实测延迟D={st.get("est_delay",0)}帧   开火: {st.get("fire_reason","")}',
        ]
        y = 8
        for i, t in enumerate(lines):
            col = (0, 255, 0) if i == 0 else (230, 230, 230)
            dr.text((10, y), t, font=cfont(18), fill=col)
            y += 26
        if st["aim"]:
            dr.text((img.width - 90, 8), "瞄准中", font=cfont(22), fill=(0, 255, 0))
        else:
            msg = "⚠ 瞄准已关闭：按【空格】或点底部按钮开启"
            tw = dr.textlength(msg, font=cfont(26))
            dr.text(((img.width - tw) / 2, 70), msg, font=cfont(26), fill=(255, 60, 60))
        return img.convert("RGB")

    # ---------------- Tk 循环 ----------------
    def _tick(self):
        if self._calib_pending is not None:
            r = self._calib_pending; self._calib_pending = None
            try:
                self.vars["HEAD_RATIO"].set(r)
            except Exception:
                pass
        with self.lock:
            img = self.preview_img
            st = dict(self.status)
        if img is not None:
            self._last_img_time = time.time()
            # 缩放到预览区
            pw = max(400, self.preview.winfo_width() - 12)
            ph = max(300, self.preview.winfo_height() - 12)
            ratio = min(pw / img.width, ph / img.height)
            nw, nh = max(1, int(img.width * ratio)), max(1, int(img.height * ratio))
            disp = img.resize((nw, nh), Image.BILINEAR)
            self._photo = ImageTk.PhotoImage(disp)
            self.preview.configure(image=self._photo, text="")
        else:
            waited = time.time() - self._start_time
            if waited > 2.0:
                self.preview.configure(
                    image="", text=(
                        f"⚠️ 已经 {waited:.0f} 秒没收到画面\n\n"
                        "请依次检查：\n"
                        "1. 采集卡是否接到游戏主机、HDMI 是否有信号（游戏/桌面要开着）\n"
                        "2. macOS 摄像头权限：系统设置 → 隐私与安全性 → 摄像头\n"
                        "    勾选你运行 aim 的终端 App（Terminal / iTerm）\n"
                        "3. 采集卡是否被别的程序（OBS/相机/录屏）占用\n"
                        "4. 换个终端运行 ./run_mac.sh check 体检"))
        if st:
            err = st.get("err", float("nan"))
            err_s = "无目标" if (err != err) else f"{err:.1f}px"
            self.lbl_status.configure(
                text=f'帧率 {st.get("fps",0):.0f}  |  误差 {err_s}  |  点击 {st.get("clicks",0)}  |  '
                     f'瞄准 {"开" if st.get("aim") else "关"}  开火 {"开" if st.get("fire") else "关"}  |  '
                     f'串口 {"已连接" if st.get("sink") else "未连接"}')
        self.root.after(30, self._tick)

    # ---------------- 交互 ----------------
    def toggle_aim(self):
        self.aim_on = not self.aim_on
        self.btn_aim.configure(text=f"瞄准：{'开' if self.aim_on else '关'}")

    def toggle_fire(self):
        self.fire_on = not self.fire_on
        self.btn_fire.configure(text=f"开火：{'开' if self.fire_on else '关'}")

    def toggle_mode(self):
        self.fire_mode = "auto" if self.fire_mode == "single" else "single"
        self.btn_mode.configure(text=("开火模式：单发" if self.fire_mode == "single" else "开火模式：连发"))

    def save(self):
        cfg = dict(self.cfg)
        cfg.update(self.params)
        cfg["model_path"] = self.model_path
        cfg["FIRE_MODE"] = self.fire_mode
        save_cfg(cfg)
        print("💾 已保存 config.json")

    def reload(self):
        cfg = load_cfg()
        for k in self.vars:
            if k in cfg:
                self.vars[k].set(cfg[k])
        self.fire_mode = cfg.get("FIRE_MODE", "single")
        self.btn_mode.configure(text=("开火模式：单发" if self.fire_mode == "single" else "开火模式：连发"))
        print("📂 已读取 config")

    def reset(self):
        for k in self.vars:
            if k in DEFAULT:
                self.vars[k].set(DEFAULT[k])
        print("↩️ 已重置默认")

    def cycle_model(self):
        if len(self.models) <= 1:
            return
        i = self.models.index(self.model_path) if self.model_path in self.models else 0
        self.on_model_select(self.models[(i + 1) % len(self.models)])

    def on_model_select(self, path):
        try:
            self.detector = VisionDetector(path, conf_thres=self.params["model_conf"])
            self.model_path = path
            self.var_model.set(path)
            print("🖼 模型切换:", path)
        except Exception as e:
            messagebox.showerror("切换失败", str(e))

    def on_close(self):
        self.worker_stop.set()
        try:
            self._hk.stop()
        except Exception:
            pass
        try:
            self.grabber.close()
        except Exception:
            pass
        try:
            self.cap.release()
        except Exception:
            pass
        if self.sink:
            self.sink.close()
        self.root.destroy()


class DemoCap:
    def __init__(self):
        self.n = 0

    def set(self, *a, **k):
        return True

    def isOpened(self):
        return True

    def read(self):
        self.n += 1
        f = np.zeros((720, 1280, 3), np.uint8)
        x = 640 + int(200 * math.sin(self.n / 20))
        cv2.rectangle(f, (x - 40, 300), (x + 40, 500), (0, 80, 0), -1)
        return True, f

    def release(self):
        pass


def main():
    demo = "--demo" in sys.argv
    root = tk.Tk()
    app = TunerApp(root, demo=demo)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    if "--snapshot" in sys.argv:
        def _snap():
            with app.lock:
                img = app.preview_img
            if img is not None:
                img.save("out/gui_preview.jpg")
                print("saved out/gui_preview.jpg", img.size)
            app.on_close()
        root.after(2500, _snap)
    root.mainloop()


if __name__ == "__main__":
    main()

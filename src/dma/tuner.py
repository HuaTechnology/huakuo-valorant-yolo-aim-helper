"""实时调参 GUI（OpenCV highgui 实现，无需 tkinter）。

用法:
    PYTHONPATH=src python src/dma/tuner.py

窗口:
    - 预览窗: 实时游戏画面 + 敌人框 + 瞄准点 + 准星 + 锁定线 + 参数/状态 HUD
    - A/B/C 三个参数窗: 所有参数的可调滑块（拖动即时生效）
    - 预览窗热键:  SPACE=开关瞄准  F=开关开火  S=保存config  L=读取  R=重置默认
                   M=切换模型(需重载)  Q/ESC=退出
调好的参数用 S 保存到 config.json，main.py 启动会自动读取。
"""
import os
os.environ["ORT_DISABLE_TELEMETRY"] = "1"
import cv2
import numpy as np
import time
import math
import threading

from dma.config import load as load_cfg, save as save_cfg, DEFAULT, CONFIG_PATH
from dma.vision import VisionDetector
from dma.aim import AimController
from dma.sinks.serial_sink import SerialSink
from dma.logic import compute_aim_point, select_target

PREVIEW = "预览 - SPACE瞄准 F开火 S保存 R重置 Q退出"
WINS = ["A 瞄准增益", "B 平滑/速度", "C 开火/锁定"]

# (窗口, 键, 标签, 滑块上限, 除数)   实际值 = 滑块值 / 除数
SPECS = [
    # A 瞄准增益
    ("A 瞄准增益", "kp_far",   "kp_far", 100, 100),
    ("A 瞄准增益", "kp_mid",   "kp_mid", 100, 100),
    ("A 瞄准增益", "kp_near",  "kp_near", 100, 100),
    ("A 瞄准增益", "kp_touch", "kp_touch", 100, 100),
    ("A 瞄准增益", "kd",       "kd", 200, 100),
    ("A 瞄准增益", "ki",       "ki", 100, 100),
    ("A 瞄准增益", "integral_limit", "int_lim", 300, 1),
    ("A 瞄准增益", "integral_gate",  "int_gate", 150, 1),
    # B 平滑/速度
    ("B 平滑/速度", "ema_alpha_near", "alpha_near", 99, 100),
    ("B 平滑/速度", "ema_alpha_far",  "alpha_far", 99, 100),
    ("B 平滑/速度", "far_alpha_th",   "alpha_th", 300, 1),
    ("B 平滑/速度", "alpha_band",     "alpha_band", 150, 1),
    ("B 平滑/速度", "deadzone",       "deadzone", 30, 1),
    ("B 平滑/速度", "max_step",       "max_step", 300, 1),
    ("B 平滑/速度", "accel",          "accel", 100, 1),
    # C 开火/锁定
    ("C 开火/锁定", "FIRE_RADIUS",   "fire_radius", 60, 1),
    ("C 开火/锁定", "FIRE_COOLDOWN", "fire_cd_ms", 1000, 1000),
    ("C 开火/锁定", "FIRE_TAP_S",    "fire_tap_ms", 200, 1000),
    ("C 开火/锁定", "LOCK_RADIUS",   "lock_radius", 400, 1),
    ("C 开火/锁定", "COAST_FRAMES",  "coast", 30, 1),
    ("C 开火/锁定", "SWITCH_JUMP",   "switch_jump", 200, 1),
    ("C 开火/锁定", "HEAD_RATIO",    "head_ratio", 60, 100),
    ("C 开火/锁定", "FOV_RADIUS",    "fov_radius", 800, 1),
    ("C 开火/锁定", "TOP_MASK",      "top_mask", 40, 100),
]


def build_ui(cfg):
    for w in WINS:
        cv2.namedWindow(w, cv2.WINDOW_NORMAL)
    cv2.namedWindow(PREVIEW, cv2.WINDOW_NORMAL)
    for (w, key, label, mx, div) in SPECS:
        cv2.createTrackbar(label, w, int(round(cfg[key] * div)), mx, lambda v: None)


def sync_ui(cfg):
    for (w, key, label, mx, div) in SPECS:
        cv2.setTrackbarPos(label, w, int(round(cfg[key] * div)))


def read_params():
    P = {}
    for (w, key, label, mx, div) in SPECS:
        P[key] = cv2.getTrackbarPos(label, w) / div
    return P


def apply_params(ctrl, P):
    ctrl.ema_alpha_near = P["ema_alpha_near"]
    ctrl.ema_alpha_far = P["ema_alpha_far"]
    ctrl.alpha_lo = P["far_alpha_th"] - P["alpha_band"]
    ctrl.alpha_hi = P["far_alpha_th"] + P["alpha_band"]
    ctrl.kp_far = P["kp_far"]
    ctrl.kp_mid = P["kp_mid"]
    ctrl.kp_near = P["kp_near"]
    ctrl.kp_touch = P["kp_touch"]
    ctrl.kd = P["kd"]
    ctrl.ki = P["ki"]
    ctrl.integral_limit = P["integral_limit"]
    ctrl.integral_gate = P["integral_gate"]
    ctrl.deadzone = P["deadzone"]
    ctrl.max_step = P["max_step"]
    ctrl.accel = P["accel"] if P["accel"] > 0 else None


def open_capture(index=0, warmup_s=3.0):
    cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
    if not cap.isOpened():
        print("❌ 采集卡未打开。检查 macOS 摄像头权限（系统设置→隐私与安全性→摄像头，"
              "勾选运行本程序的终端 App）")
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_FPS, 60)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    t0 = time.time()
    while time.time() - t0 < warmup_s:
        ret, frame = cap.read()
        if ret and frame is not None:
            print(f"✅ 采集卡就绪（预热 {time.time()-t0:.2f}s）")
            return cap
        time.sleep(0.02)
    print("⚠️ 预热无帧，继续在主循环尝试")
    return cap


class FrameGrabber:
    def __init__(self, cap):
        self.cap = cap
        self._lock = threading.Lock()
        self._frame = None
        self._stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self._stop.is_set():
            ret, frame = self.cap.read()
            if not ret or frame is None:
                time.sleep(0.005)
                continue
            with self._lock:
                self._frame = frame

    def latest(self):
        with self._lock:
            return self._frame

    def close(self):
        self._stop.set()


def draw_overlay(frame, dets, sel, lock, P, st):
    h, w = frame.shape[:2]
    cx, cy = w / 2, h / 2
    # 检测框
    for d in dets:
        x1, y1, x2, y2 = d["box"]
        color = (0, 220, 255) if d.get("cls_name") == "head" else (80, 220, 80)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        cv2.putText(frame, f'{d["cls_name"]} {d["conf"]:.2f}', (x1, max(12, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    # FOV 圈
    cv2.circle(frame, (int(cx), int(cy)), int(P["FOV_RADIUS"]), (70, 70, 70), 1)
    # 准星
    cv2.circle(frame, (int(cx), int(cy)), 6, (255, 255, 255), 1)
    cv2.line(frame, (int(cx) - 12, int(cy)), (int(cx) - 4, int(cy)), (255, 255, 255), 1)
    cv2.line(frame, (int(cx) + 4, int(cy)), (int(cx) + 12, int(cy)), (255, 255, 255), 1)
    # 瞄准点 + 锁定线
    if sel is not None:
        ax, ay = sel[0], sel[1]
        cv2.drawMarker(frame, (int(ax), int(ay)), (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
        cv2.line(frame, (int(cx), int(cy)), (int(ax), int(ay)), (0, 200, 255), 1)
    if lock is not None:
        cv2.circle(frame, (int(lock[0]), int(lock[1])), 3, (0, 140, 255), -1)
    # HUD
    lines = [
        f'FPS {st["fps"]:.0f} | 模型 {os.path.basename(st["model"])} ({st["fmt"]})',
        f'瞄准 {"ON" if st["aim"] else "OFF"}  开火 {"ON" if st["fire"] else "OFF"}  '
        f'串口 {"OK" if st["sink"] else "无"}',
        f'误差 {st["err"]:.1f}px  锁定 {"是" if lock else "否"}  点击 {st["clicks"]}',
        f'kp {P["kp_far"]:.2f}/{P["kp_mid"]:.2f}/{P["kp_near"]:.2f}/{P["kp_touch"]:.2f}  '
        f'kd {P["kd"]:.2f} ki {P["ki"]:.2f}',
        f'alpha {P["ema_alpha_near"]:.2f}~{P["ema_alpha_far"]:.2f}  max_step {P["max_step"]:.0f}  '
        f'accel {P["accel"]:.0f}  dz {P["deadzone"]:.0f}',
        f'fire_r {P["FIRE_RADIUS"]:.0f}  cd {P["FIRE_COOLDOWN"]*1000:.0f}ms  '
        f'coast {int(P["COAST_FRAMES"])}  lock_r {P["LOCK_RADIUS"]:.0f}',
        "SPACE瞄准 F开火 S保存 R重置 M换模型 Q退出",
    ]
    y = 18
    for i, t in enumerate(lines):
        col = (0, 255, 0) if i == 0 else (200, 200, 200)
        if i == 6:
            col = (255, 220, 0)
        cv2.putText(frame, t, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
        y += 18
    # boss 状态大字
    if st["aim"]:
        cv2.putText(frame, "AIM ON", (w - 120, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    return frame


class DemoCap:
    """--demo 模式：合成画面，不需要采集卡，用于验证 GUI 循环。"""
    def __init__(self):
        self.n = 0

    def set(self, *a, **k):
        return True

    def isOpened(self):
        return True

    def read(self):
        import numpy as np
        self.n += 1
        f = np.zeros((720, 1280, 3), np.uint8)
        x = 640 + int(200 * math.sin(self.n / 20))
        cv2.rectangle(f, (x - 40, 300), (x + 40, 500), (0, 80, 0), -1)
        cv2.putText(f, "DEMO (no camera)", (20, 700), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
        return True, f

    def release(self):
        pass


def main():
    import sys
    demo = "--demo" in sys.argv
    cfg = load_cfg()
    model_path_holder["p"] = cfg["model_path"]
    models = sorted(__import__("glob").glob("models/*.onnx"))
    model_idx = models.index(cfg["model_path"]) if cfg["model_path"] in models else 0
    detector = VisionDetector(cfg["model_path"], conf_thres=cfg["model_conf"])
    ctrl = AimController()
    apply_params(ctrl, cfg)

    sink = None
    try:
        sink = SerialSink(port="auto", gain=1.0)
        print("✅ 串口连接成功（拖动参数可实时体验；默认瞄准关闭）")
    except Exception as e:
        print(f"⚠️ 串口未连接（仅预览，不会移动鼠标）: {e}")

    cap = DemoCap() if demo else open_capture(0)
    if cap is None:
        return
    grabber = FrameGrabber(cap)
    build_ui(cfg)

    aim_on = False
    fire_on = True
    lock = None
    lock_miss = 0
    prev_aim = None
    last_seen = 0.0
    last_fire = 0.0
    is_clicking = False
    click_t = 0.0
    first_shot = False
    last_processed = None
    prev_t = time.time()
    fps = 0.0
    clicks = 0
    err = 0.0

    print(f"✅ GUI 就绪，参数可实时拖。config: {CONFIG_PATH}")
    try:
        while True:
            frame = grabber.latest()
            if frame is None or frame is last_processed:
                time.sleep(0.002)
                # 仍需处理窗口事件
                k = cv2.waitKey(1) & 0xFF
                if k in (27, ord("q")):
                    break
                continue
            last_processed = frame
            now = time.time()
            dt = max(1.0 / 240.0, min(now - prev_t, 1.0 / 15.0))
            fps = 0.9 * fps + 0.1 * (1.0 / max(dt, 1e-3))
            prev_t = now
            P = read_params()
            apply_params(ctrl, P)
            h, w = frame.shape[:2]
            cx, cy = w / 2, h / 2

            if is_clicking and now - click_t > P["FIRE_TAP_S"]:
                if sink:
                    sink.release("left")
                is_clicking = False

            dets = detector.detect(frame)
            candidates = []
            for d in dets:
                if not detector.is_targetable(d):
                    continue
                if d["box"][1] < h * P["TOP_MASK"]:
                    continue
                ax, ay = compute_aim_point(d, P["HEAD_RATIO"])
                candidates.append((ax, ay, detector.is_head(d)))

            # coast 选目标
            sel = None
            if lock is not None:
                lx, ly = lock
                best, bd = None, P["LOCK_RADIUS"]
                for c in candidates:
                    dd = math.hypot(c[0] - lx, c[1] - ly)
                    if dd < bd:
                        bd = dd
                        best = c
                if best is not None:
                    sel = best
                    lock_miss = 0
                else:
                    lock_miss += 1
                    if lock_miss <= P["COAST_FRAMES"]:
                        sel = (lx, ly, False)
                    else:
                        lock = None
            if sel is None:
                sel = select_target(candidates, None, cx, cy, P["FOV_RADIUS"], 0.0)

            if sel is None:
                if now - last_seen > 0.3:
                    ctrl.reset()
                    first_shot = False
                err = float("nan")
            else:
                ax, ay, _ = sel
                if prev_aim is not None and math.hypot(ax - prev_aim[0], ay - prev_aim[1]) > P["SWITCH_JUMP"]:
                    ctrl.reset_integral()
                prev_aim = (ax, ay)
                last_seen = now
                lock = (ax, ay)
                dx, dy = ctrl.update(ax, ay, cx, cy, dt)
                if aim_on and sink and (dx != 0.0 or dy != 0.0):
                    sink.clear_queue()
                    sink.move_rel(dx, dy)
                err = math.hypot(ax - cx, ay - cy)
                if fire_on and sink and (not first_shot) and err < P["FIRE_RADIUS"] \
                        and not is_clicking and (now - last_fire > P["FIRE_COOLDOWN"]):
                    sink.click("left")
                    is_clicking = True
                    click_t = now
                    last_fire = now
                    first_shot = True
                    clicks += 1

            st = dict(fps=fps, model=model_path_holder["p"], fmt=detector.format,
                      aim=aim_on, fire=fire_on, sink=sink is not None, err=err, clicks=clicks)
            view = draw_overlay(frame.copy(), dets, sel, lock, P, st)
            cv2.imshow(PREVIEW, view)
            k = cv2.waitKey(1) & 0xFF
            if k in (27, ord("q")):
                break
            elif k == ord(" "):
                aim_on = not aim_on
                print("瞄准:", "ON" if aim_on else "OFF")
            elif k == ord("f"):
                fire_on = not fire_on
                print("开火:", "ON" if fire_on else "OFF")
            elif k == ord("s"):
                save_cfg({**cfg, **P})
                print("💾 已保存 config.json")
            elif k == ord("l"):
                cfg = load_cfg()
                sync_ui(cfg)
                print("📂 已读取 config")
            elif k == ord("r"):
                cfg = load_cfg()
                sync_ui(cfg)
                print("↩️ 重置为默认")
            elif k == ord("m") and models:
                model_idx = (model_idx + 1) % len(models)
                try:
                    detector = VisionDetector(models[model_idx], conf_thres=cfg["model_conf"])
                    model_path_holder["p"] = models[model_idx]
                    print("🖼 模型切换:", models[model_idx])
                except Exception as e:
                    print("模型切换失败:", e)
    finally:
        grabber.close()
        cap.release()
        cv2.destroyAllWindows()
        if sink:
            sink.close()


model_path_holder = {"p": ""}

if __name__ == "__main__":
    model_path_holder["p"] = load_cfg()["model_path"]
    main()

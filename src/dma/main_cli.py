import os
os.environ["ORT_DISABLE_TELEMETRY"] = "1"
import cv2
import time
import math
import threading
from pynput import keyboard
from dma.vision import VisionDetector
from dma.aim import AimController
from dma.sinks.serial_sink import SerialSink
from dma.config import load as load_config
from dma.logic import compute_aim_point, select_target
from dma.predict import LeadPredictor

# 从 config.json 读取参数（tuner.py 调好的参数会保存在这里；无文件则用默认值）
_CFG = load_config()

# ===================== 模型（红瓦 = 7-wa 系列） =====================
MODEL_PATH = _CFG["model_path"]
MODEL_CONF = _CFG["model_conf"]

# ===================== 控制参数 =====================
FOV_RADIUS  = _CFG["FOV_RADIUS"]
TOP_MASK    = _CFG["TOP_MASK"]
HEAD_RATIO  = _CFG["HEAD_RATIO"]
LOCK_RADIUS = _CFG["LOCK_RADIUS"]
COAST_FRAMES = int(_CFG["COAST_FRAMES"])
SWITCH_JUMP  = _CFG["SWITCH_JUMP"]

# ===================== 开火 =====================
FIRE_RADIUS   = _CFG["FIRE_RADIUS"]
FIRE_COOLDOWN = _CFG["FIRE_COOLDOWN"]
FIRE_TAP_S    = _CFG["FIRE_TAP_S"]
FIRE_MODE     = _CFG.get("FIRE_MODE", "single")

# AimController 参数
AIM = dict(
    ema_alpha_near = _CFG["ema_alpha_near"],
    ema_alpha_far  = _CFG["ema_alpha_far"],
    far_alpha_th   = _CFG["far_alpha_th"],
    alpha_band     = _CFG["alpha_band"],
    kp_far    = _CFG["kp_far"],
    kp_mid    = _CFG["kp_mid"],
    kp_near   = _CFG["kp_near"],
    kp_touch  = _CFG["kp_touch"],
    kd        = _CFG["kd"],
    ki        = _CFG["ki"],
    integral_limit = _CFG["integral_limit"],
    integral_gate  = _CFG["integral_gate"],
    deadzone  = _CFG["deadzone"],
    max_step  = _CFG["max_step"],
    accel     = _CFG["accel"],
)

aim_enabled = True


def on_press(key):
    global aim_enabled
    try:
        if key == keyboard.Key.space:
            aim_enabled = not aim_enabled
            print(f"\n>>> 状态: 【{'开启' if aim_enabled else '关闭'}】 <<<\n")
    except AttributeError:
        pass


# 空格键开关瞄准（需要在主线程之前启动监听）
keyboard.Listener(on_press=on_press).start()


def open_capture(index=0, warmup_s=3.0):
    """打开采集卡并等待首帧。

    USB 采集卡打开句柄后通常要 0.5~2 秒才真正出帧，直接进入主循环会读到 False
    而被 `if not ret` 误判退出（就是『启动后直接关了』的根因）。
    这里先预热等一帧，读不到也不退出，交给主循环继续重试。
    """
    cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
    if not cap.isOpened():
        print("❌ 摄像头/采集卡未打开。若在 macOS 上：系统设置 → 隐私与安全性 → 摄像头，"
              "勾选你运行 aim 的终端 App（Terminal / iTerm / VS Code 等）。")
        return None
    try:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    except Exception:
        pass
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(_CFG.get("capture_w", 1280)))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(_CFG.get("capture_h", 720)))
    cap.set(cv2.CAP_PROP_FPS, int(_CFG.get("capture_fps", 120)))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # 降低缓冲延迟，也有利于减震荡

    t0 = time.time()
    while time.time() - t0 < warmup_s:
        ret, frame = cap.read()
        if ret and frame is not None:
            print(f"✅ 采集卡就绪（预热 {time.time() - t0:.2f}s，分辨率 {frame.shape[1]}x{frame.shape[0]}）")
            return cap
        time.sleep(0.02)
    print(f"⚠️ 预热 {warmup_s:.0f}s 仍无帧，继续进主循环重试"
          "（检查采集卡供电 / USB 线 / 是否被其它程序占用）")
    return cap


class FrameGrabber:
    """独立采集线程：始终只保留最新一帧。

    主循环不再直接 cap.read()，避免采集卡驱动缓冲导致的『旧帧』被反复处理，
    可砍掉 1~2 帧延迟（延迟越小，控制器越能开高增益）。"""

    def __init__(self, cap):
        self.cap = cap
        self._lock = threading.Lock()
        self._frame = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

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


def main():
    detector = VisionDetector(model_path=MODEL_PATH, conf_thres=MODEL_CONF)
    try:
        sink = SerialSink(port="auto", gain=1.0)   # gain 为全局灵敏度，1.0 = 保持像素换算
        print("✅ 串口连接成功！")
    except Exception as e:
        print(f"❌ 串口连接失败: {e}")
        return

    cap = open_capture(0)
    if cap is None:
        return

    ctrl = AimController(**AIM)
    _pnom = int(_CFG.get("PREDICT_FRAMES", 0))
    predictor = LeadPredictor(max(1,_pnom), float(_CFG.get("PREDICT_ALPHA",0.4)), max_lead=float(_CFG.get("PREDICT_CLAMP",10.0)), adaptive=(_pnom>0))
    grabber = FrameGrabber(cap)

    print("=== 🧲 红瓦(7-wa) 稳定版 启动 ===")

    lock = None                  # (lx, ly) 锁定的瞄准点
    lock_miss = 0                # 锁定目标连续丢失帧数（用于 coast）
    prev_aim = None              # 上一帧瞄准点（用于切换检测）
    last_seen_time = 0.0
    last_fire_time = 0.0
    is_clicking = False
    click_start_time = 0.0
    first_shot_fired = False     # 本次锁定是否已开过枪（只自动开一枪）
    last_processed = None
    prev_time = time.time()

    try:
        last_warn = time.time()
        while True:
            frame = grabber.latest()
            if frame is None or frame is last_processed:
                # 等新帧（采集卡未就绪/无信号时不退出，持续等待）
                now = time.time()
                if frame is None and now - last_warn > 3.0:
                    print("⚠️ 仍读不到画面，继续等待信号……"
                          "（确认采集卡有 HDMI 输入、未被其它程序占用；Ctrl+C 退出）")
                    last_warn = now
                time.sleep(0.002)
                continue
            last_processed = frame

            now_time = time.time()
            dt = max(1.0 / 240.0, min(now_time - prev_time, 1.0 / 15.0))
            prev_time = now_time

            h, w = frame.shape[:2]
            cx, cy = w / 2.0, h / 2.0

            # 松开鼠标（点击持续 FIRE_TAP_S 后自动释放）
            if is_clicking and (now_time - click_start_time > FIRE_TAP_S):
                sink.release("left")
                is_clicking = False

            if not aim_enabled:
                lock = None
                ctrl.reset(); predictor.reset()
                first_shot_fired = False
                continue

            # 超过 1 秒没看到目标 → 清锁、清状态
            if now_time - last_seen_time > 1.0:
                lock = None
                ctrl.reset(); predictor.reset()
                first_shot_fired = False

            dets = detector.detect(frame)

            # 组装候选瞄准点（过滤不可射击目标、顶部 HUD）
            candidates = []
            for d in dets:
                if not detector.is_targetable(d):
                    continue
                if d["box"][1] < h * TOP_MASK:
                    continue
                if d["box"][3] > h * (1.0 - _CFG.get("BOTTOM_MASK", 0.0)):
                    continue
                ax, ay = compute_aim_point(d, HEAD_RATIO)
                candidates.append((ax, ay, detector.is_head(d)))

            # 目标选择：带 coast（目标短暂丢失不切人，防多目标来回摇摆）
            sel = None
            if lock is not None:
                lx, ly = lock
                best, best_d = None, LOCK_RADIUS
                for c in candidates:
                    d = math.hypot(c[0] - lx, c[1] - ly)
                    if d < best_d:
                        best_d = d
                        best = c
                if best is not None:
                    sel = best
                    lock_miss = 0
                else:
                    lock_miss += 1
                    if lock_miss <= COAST_FRAMES:
                        sel = (lx, ly, False)      # 扫旧锁点"续命"，保持不动摇
                    else:
                        lock = None
            if sel is None:
                sel = select_target(candidates, None, cx, cy, FOV_RADIUS, 0.0)

            if sel is None:
                # 没目标：不动。丢失超过 0.3s 就复位，重新锁定后可再次自动开火
                if now_time - last_seen_time > 0.3:
                    ctrl.reset(); predictor.reset()
                    first_shot_fired = False
                continue

            aim_x, aim_y, is_head = sel

            # 目标切换检测：aim 点一帧内大幅跳变 => 换人了，清积分/微分，防朝旧目标回头拽
            if prev_aim is not None and math.hypot(aim_x - prev_aim[0], aim_y - prev_aim[1]) > SWITCH_JUMP:
                ctrl.reset_integral()
            prev_aim = (aim_x, aim_y)

            last_seen_time = now_time
            lock = (aim_x, aim_y)

            # PID 控制器输出相对位移
            if _pnom > 0:
                pax, pay = predictor.predict(aim_x, aim_y, cx, cy)
                dx, dy = ctrl.update(pax, pay, cx, cy, dt)
                predictor.commit(dx, dy)
            else:
                dx, dy = ctrl.update(aim_x, aim_y, cx, cy, dt)

            if dx != 0.0 or dy != 0.0:
                sink.clear_queue()
                sink.move_rel(dx, dy)

            # 自动开火：single=每次锁定一枪 / auto=连发
            raw_dist = math.hypot(aim_x - cx, aim_y - cy)
            can_fire = True if FIRE_MODE == "auto" else (not first_shot_fired)
            if can_fire and raw_dist < FIRE_RADIUS and not is_clicking \
                    and (now_time - last_fire_time > FIRE_COOLDOWN):
                sink.click("left")
                is_clicking = True
                click_start_time = now_time
                last_fire_time = now_time
                if FIRE_MODE == "single":
                    first_shot_fired = True

    except KeyboardInterrupt:
        pass
    finally:
        grabber.close()
        cap.release()
        sink.close()


if __name__ == "__main__":
    main()

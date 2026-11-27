"""集中配置：所有可调参数都在这里，tuner.py 的 GUI 与 main.py 共用。

tuner 调节后保存到 config.json；main.py 启动时自动读取（若不存在则用默认值）。
"""
import json
import os

CONFIG_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "config.json")

DEFAULT = {
    # ---- 模型 ----
    "model_path": "models/7-wa-v26s-320x.onnx",
    "model_conf": 0.25,
    "SINK_GAIN": 1.0,   # 鼠标增益(放大每帧移动量，越大越跟手但越易过冲)

    # ---- 采集卡（帧率越高延迟越低；很多卡 720p 只有 30fps，可降 960x540 冲 60/120fps）----
    "capture_w": 1280,
    "capture_h": 720,
    "capture_fps": 120,


    # ---- 平滑 alpha（距离自适应）----
    "ema_alpha_near": 0.55,
    "ema_alpha_far": 0.92,
    "far_alpha_th": 100.0,
    "alpha_band": 55.0,

    # ---- 比例/微分/积分 ----
    "kp_far": 0.45,
    "kp_mid": 0.45,
    "kp_near": 0.42,
    "kp_touch": 0.32,
    "kd": 0.65,
    "ki": 0.20,
    "integral_limit": 100.0,
    "integral_gate": 80.0,

    # ---- 预判（Smith 延迟补偿）----
    "PREDICT_FRAMES": 0,     # 名义延迟帧数（0=关闭）。估高了反而变差，先从 2 试
    "PREDICT_ALPHA": 0.40,   # 目标速度平滑系数
    "PREDICT_CLAMP": 10.0,   # 前馈位移限幅(px)，越小越不抖越大预判越足

    # ---- 死区/限幅/加速度 ----
    "deadzone": 4.0,
    "max_step": 150.0,
    "accel": 0.0,

    # ---- 开火 ----
    "FIRE_RADIUS": 16.0,
    "FIRE_COOLDOWN": 0.05,
    "FIRE_TAP_S": 0.03,
    "FIRE_MODE": "single",   # single=每次锁定一枪 / auto=连发

    # ---- 锁定/视野 ----
    "FOV_RADIUS": 550.0,
    "TOP_MASK": 0.08,
    "BOTTOM_MASK": 0.12,   # 忽略画面底部(武器/手)
    "HEAD_RATIO": 0.10,
    "LOCK_RADIUS": 150.0,
    "COAST_FRAMES": 6,
    "SWITCH_JUMP": 70.0,
}


def load(path: str = CONFIG_PATH) -> dict:
    cfg = dict(DEFAULT)
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        for k, v in data.items():
            if k in cfg:
                cfg[k] = v
    except Exception:
        pass
    return cfg


def save(cfg: dict, path: str = CONFIG_PATH) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)

"""Versioned configuration (schema v2) with validation, migration and atomic save.

v1 was a flat dict of 33 magic numbers loaded with ``cfg[k] = v if k in cfg``.
The failure mode of that design is well known: a typo silently keeps the old
value, a value out of range silently poisons the control loop, and rolling back
a bad tuning session is impossible.  v2 therefore splits the flat namespace into
sections, keeps **one** registry of field metadata that drives both validation
and the generated UI, and upgrades old files instead of ignoring them.

    settings.json
    ├── schema_version: 2
    ├── capture   … device / resolution / fps
    ├── vision    … model, thresholds, ROI, class mapping
    ├── tracker   … Kalman + association
    ├── aim       … control law
    ├── policy    … target selection
    ├── fire      … trigger discipline
    ├── output    … protocol, report rate, gain
    └── runtime   … rates, watchdogs, logging, recording

Anything unknown in the file is reported (``Settings.warnings``) rather than
dropped silently, so operators can see that they are editing a stale profile.
"""
from __future__ import annotations

import json
import os
import tempfile
import typing
from dataclasses import dataclass, field, fields, replace
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Tuple

SCHEMA_VERSION = 2

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_PATH = REPO_ROOT / "configs" / "settings.json"
LEGACY_PATH = REPO_ROOT / "config.json"


class ConfigError(ValueError):
    """Raised when a configuration file or a runtime patch is not acceptable."""


# ---------------------------------------------------------------------------
# sections
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class CaptureCfg:
    device: int = 0
    width: int = 1280
    height: int = 720
    fps: int = 120
    fourcc: str = "MJPG"
    buffer_size: int = 1
    warmup_s: float = 2.0
    reconnect_s: float = 1.0


@dataclass(frozen=True, slots=True)
class VisionCfg:
    model: str = "models/sjz320v8_kenny.onnx"
    conf: float = 0.35
    iou: float = 0.45
    max_det: int = 32
    letterbox: str = "auto"          # auto | on | off
    providers: Tuple[str, ...] = ("CoreML", "CPU")
    intra_threads: int = 2
    roi: str = "off"                 # off | center | target
    head_mode: str = "auto"          # auto | class | ratio
    roi_size: int = 512
    target_classes: Tuple[str, ...] = ("body", "head", "st", "person", "enemy", "target")
    ignore_classes: Tuple[str, ...] = ("teammate", "ai", "crosshair")


@dataclass(frozen=True, slots=True)
class TrackerCfg:
    enabled: bool = True
    iou_thr: float = 0.25
    max_age: int = 12
    accel_noise: float = 3000.0      # sigma_a in px/s^2 (manoeuvre capability)
    meas_noise: float = 3.5          # px, detector position sigma
    size_noise: float = 6.0


@dataclass(frozen=True, slots=True)
class AimCfg:
    controller: str = "predictive"   # predictive | legacy
    kp_near: float = 0.50
    kp_far: float = 0.85
    near_px: float = 26.0
    far_px: float = 260.0
    ki: float = 0.05
    kd: float = 0.10
    integral_limit: float = 60.0
    integral_gate: float = 70.0
    lead_gain: float = 0.9
    lead_max: float = 70.0
    latency_prior_s: float = 0.033     # 60fps 采集 + 显示 + 输入 ≈ 2 帧
    latency_split: float = 0.5
    latency_window: int = 45
    latency_min_conf: float = 0.5     # 低置信度的估计一律拒绝（塌到 2ms 会让准星极限环）
    max_step: float = 140.0
    max_accel: float = 0.0
    deadzone: float = 1.5
    deadzone_exit: float = 5.0
    output_ema: float = 0.9
    settle_px: float = 7.0


@dataclass(frozen=True, slots=True)
class PolicyCfg:
    fov_radius: float = 550.0
    lock_radius: float = 160.0
    switch_margin: float = 55.0
    coast_s: float = 0.18
    head_bonus: float = 28.0
    top_mask: float = 0.08
    bottom_mask: float = 0.12
    head_ratio: float = 0.11
    head_bias_px: float = 4.0         # 纯像素头点：瞄准点 = 框顶下方 N 像素
    prefer_head: bool = True
    min_hits: int = 1
    sticky_lock: bool = True         # 锁定后不换靶：先打完当前目标
    relock_iou: float = 0.25         # track id 变了但框重叠 >= 此值 → 视作同一目标


@dataclass(frozen=True, slots=True)
class FireCfg:
    mode: str = "single"             # off | single | cadence | auto
    radius: float = 9.0
    inset: float = 0.06
    dwell_s: float = 0.04
    cooldown_s: float = 0.12
    followup_cooldown_s: float = 0.45   # 同一目标后续枪的最小间隔（cadence）
    followup_dwell_s: float = 0.10      # 后续枪要求的稳定时间（瞄准了再打）
    max_shots_per_target: int = 0       # 每个目标最多自动开几枪（0=不限；single 模式恒为 1）
    tap_s: float = 0.03
    max_sigma: float = 80.0


@dataclass(frozen=True, slots=True)
class RecoilCfg:
    enabled: bool = False
    pull_px: float = 14.0            # 每枪总共往下补多少屏幕像素
    window_s: float = 0.22           # 补枪窗口
    growth: float = 2.5              # 第 4 发起压枪量的倍数（悍狼：前 3 发稳、之后快速上扬）
    stable_shots: int = 3            # 前 N 发按 base 量补偿
    max_per_tick_px: float = 0.6     # 单 tick 上限，防止一帧抖一下
    # -- 弹道补偿（参考公开的 Valorant 武器数据 + 常见 bot 做法） --
    # 每发子弹的"垂直后坐力"（度）。默认值取 悍狼（Warden）13.09 调整后的数据。
    pattern_deg: str = "0.45,0.9,1.8,3.2,4.6,6.0,6.5,7.028,7.539,7.905,7.963,7.725,7.596,7.899,8.144,8.002,7.86,7.877"
    pattern_comp: float = 0.0        # 补偿比例 0..1（0=关闭）
    pattern_reset_s: float = 0.60    # 停火超过多久算新的一梭子
    vfov_deg: float = 70.5           # 垂直 FOV，用于把度换算成屏幕像素（16:9，103°水平）


@dataclass(frozen=True, slots=True)
class OutputCfg:
    protocol: str = "v2"             # v1 | v2
    port: str = "auto"
    baud: int = 921600
    report_hz: int = 500
    gain: float = 1.0
    max_per_report: int = 127
    heartbeat_ms: int = 100
    write_timeout_s: float = 0.02
    reconnect_s: float = 1.0          # 串口打不开时的重试间隔（serial_link 使用）
    dry_run: bool = False


@dataclass(frozen=True, slots=True)
class RuntimeCfg:
    control_hz: int = 240
    preview_fps: int = 30        # 界面预览帧率，0 = 关闭画面只留数字
    watchdog_ms: float = 400.0
    max_infer_age_s: float = 0.25    # 一帧慢不代表故障；0.12 会让状态灯随负载闪
    log_level: str = "INFO"
    log_dir: str = "out/logs"
    record: bool = True      # 会话默认录制：出问题时有据可查（~100KB/分钟）
    record_dir: str = "out/telemetry"
    metrics_interval_s: float = 1.0


@dataclass(frozen=True, slots=True)
class Settings:
    schema_version: int = SCHEMA_VERSION
    profile: str = "default"
    capture: CaptureCfg = field(default_factory=CaptureCfg)
    vision: VisionCfg = field(default_factory=VisionCfg)
    tracker: TrackerCfg = field(default_factory=TrackerCfg)
    aim: AimCfg = field(default_factory=AimCfg)
    policy: PolicyCfg = field(default_factory=PolicyCfg)
    fire: FireCfg = field(default_factory=FireCfg)
    recoil: RecoilCfg = field(default_factory=RecoilCfg)
    output: OutputCfg = field(default_factory=OutputCfg)
    runtime: RuntimeCfg = field(default_factory=RuntimeCfg)

    # not part of the file; filled by the loader
    warnings: Tuple[str, ...] = ()

    # -- helpers -----------------------------------------------------------
    def clone(self, **patches: Any) -> "Settings":
        return set_fields(self, patches)

    def section(self, name: str) -> Any:
        if not hasattr(self, name) or name in ("warnings", "schema_version", "profile"):
            raise ConfigError(f"未知配置段: {name}")
        return getattr(self, name)


SECTIONS = ("capture", "vision", "tracker", "aim", "policy", "fire", "output", "runtime", "recoil")


# ---------------------------------------------------------------------------
# field registry — single source of truth for validation + generated UI
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class FieldMeta:
    group: str
    label: str
    lo: float
    hi: float
    step: float
    unit: str = ""
    help: str = ""


FIELDS: Dict[str, FieldMeta] = {}


def _f(group, key, label, lo, hi, step, unit="", help=""):
    FIELDS[key] = FieldMeta(group, label, lo, hi, step, unit, help)


_f("采集", "capture.device", "采集设备号", 0, 8, 1)
_f("采集", "capture.width", "采集宽度", 320, 1920, 16, "px")
_f("采集", "capture.height", "采集高度", 240, 1080, 16, "px")
_f("采集", "capture.fps", "请求帧率", 30, 240, 10, "Hz", "采集卡协商值，实际以 HUD 显示为准")
_f("采集", "capture.buffer_size", "驱动缓冲帧", 1, 8, 1, "", "1 = 最低延迟")
_f("采集", "capture.warmup_s", "预热时间", 0.0, 8.0, 0.5, "s")
_f("采集", "capture.reconnect_s", "断流重连间隔", 0.2, 10.0, 0.2, "s")

_f("模型", "vision.conf", "置信度阈值", 0.05, 0.90, 0.01)
_f("模型", "vision.iou", "NMS IoU", 0.10, 0.90, 0.01)
_f("模型", "vision.max_det", "最大检测数", 1, 300, 1)
_f("模型", "vision.intra_threads", "推理线程数", 1, 8, 1)
_f("模型", "vision.roi_size", "ROI 边长", 256, 1280, 32, "px", "中心裁剪推理，提升远处目标分辨率")

_f("跟踪", "tracker.iou_thr", "关联 IoU 阈值", 0.05, 0.80, 0.01)
_f("跟踪", "tracker.max_age", "丢失容忍帧", 1, 40, 1, "帧")
_f("跟踪", "tracker.accel_noise", "机动能力 σa", 100.0, 12000.0, 50.0, "px/s²",
   "目标可能的加速度上限，越大跟得越快也越抖")
_f("跟踪", "tracker.meas_noise", "测量噪声", 0.5, 20.0, 0.5, "px")
_f("跟踪", "tracker.size_noise", "尺寸噪声", 0.5, 30.0, 0.5, "px")

_f("瞄准", "aim.kp_near", "近距比例增益", 0.0, 1.5, 0.01, "", "贴脸微调，越低越稳")
_f("瞄准", "aim.kp_far", "远距比例增益", 0.0, 1.5, 0.01, "", "甩枪，越高越快，过高会抖")
_f("瞄准", "aim.near_px", "近距带宽起点", 2.0, 120.0, 1.0, "px")
_f("瞄准", "aim.far_px", "远距带宽终点", 40.0, 600.0, 5.0, "px")
_f("瞄准", "aim.ki", "积分系数", 0.0, 0.8, 0.01, "", "消除跟枪稳态误差")
_f("瞄准", "aim.kd", "微分阻尼", 0.0, 1.0, 0.01)
_f("瞄准", "aim.integral_limit", "积分上限", 0.0, 300.0, 5.0, "px")
_f("瞄准", "aim.integral_gate", "积分门限", 0.0, 200.0, 5.0, "px", "误差小于此值才积分")
_f("瞄准", "aim.lead_gain", "预判强度", 0.0, 1.5, 0.05, "×", "1.0 = 完全补偿链路延迟")
_f("瞄准", "aim.lead_max", "预判限幅", 0.0, 250.0, 5.0, "px", "单次预判最大前馈量，压制冲刺/瞬移误判")
_f("瞄准", "aim.latency_prior_s", "延迟先验", 0.0, 0.20, 0.002, "s", "在线辨识收敛前的默认值")
_f("瞄准", "aim.latency_split", "延迟拆分(测量侧)", 0.2, 0.8, 0.05, "×", "总延迟中「画面陈旧」所占比例")
_f("瞄准", "aim.latency_window", "延迟辨识窗口", 10, 200, 5, "tick")
_f("瞄准", "aim.latency_min_conf", "延迟辨识置信门限", 0.0, 1.0, 0.05)
_f("瞄准", "aim.max_step", "单帧最大位移", 10.0, 400.0, 5.0, "px")
_f("瞄准", "aim.max_accel", "单帧加速度上限(0=关)", 0.0, 200.0, 2.0, "px/tick")
_f("瞄准", "aim.deadzone", "死区内半径", 0.0, 20.0, 0.5, "px")
_f("瞄准", "aim.deadzone_exit", "死区退出半径", 0.0, 40.0, 0.5, "px")
_f("瞄准", "aim.output_ema", "输出平滑", 0.0, 1.0, 0.01, "", "1.0 = 不平滑")
_f("瞄准", "aim.settle_px", "稳定判据半径", 1.0, 40.0, 0.5, "px")

_f("选靶", "policy.fov_radius", "视野半径", 80.0, 1200.0, 10.0, "px")
_f("选靶", "policy.lock_radius", "外推漂移上限", 20.0, 500.0, 5.0, "px",
   "目标丢失后允许外推的最大距离，超过即放弃，防止追着幻影跑")
_f("选靶", "policy.switch_margin", "换靶迟滞", 0.0, 300.0, 5.0, "px")
_f("选靶", "policy.relock_iou", "同目标重连 IoU", 0.0, 0.9, 0.05, "", "track id 变了但框重叠超过这个值，仍视为同一目标（不换靶）")
_f("选靶", "policy.coast_s", "目标隐身容忍", 0.0, 0.6, 0.01, "s")
_f("选靶", "policy.head_bonus", "头部优先奖励", 0.0, 120.0, 2.0, "px")
_f("选靶", "policy.top_mask", "顶部忽略比例", 0.0, 0.40, 0.01)
_f("选靶", "policy.bottom_mask", "底部忽略比例", 0.0, 0.45, 0.01)
_f("选靶", "policy.head_bias_px", "头点像素偏移", 0.0, 40.0, 0.5, "px", "head_mode=px 时：框顶下方多少像素")
_f("选靶", "policy.head_ratio", "头部比例(无头类时)", 0.0, 0.40, 0.005, "", "用带 head 类的模型可免标定")
_f("选靶", "policy.min_hits", "选靶最少命中帧", 1, 6, 1, "帧")

_f("开火", "fire.radius", "开火半径(回退)", 0.0, 60.0, 0.5, "px")
_f("开火", "fire.inset", "命中框内缩", 0.0, 0.40, 0.01, "×", "越大越保守；与开火半径是「或」关系")
_f("开火", "recoil.enabled", "自动压枪", 0, 0, 0, "", "开火后向下补偿后坐力")
_f("开火", "recoil.pull_px", "压枪总量", 0.0, 60.0, 1.0, "px", "每枪总共往下补多少像素")
_f("开火", "recoil.growth", "第4发起倍数", 1.0, 5.0, 0.1, "×", "悍狼前3发稳、第4发后上扬")
_f("开火", "recoil.stable_shots", "稳定发数", 0, 10, 1, "发")
_f("开火", "recoil.window_s", "压枪窗口", 0.05, 0.60, 0.01, "s")
_f("开火", "recoil.max_per_tick_px", "压枪单tick上限", 0.1, 3.0, 0.1, "px")
_f("开火", "recoil.pattern_comp", "弹道补偿比例", 0.0, 1.0, 0.05, "×", "按悍狼每发垂直后坐力（度）累加，乘这个比例后把吸附中心上移")
_f("开火", "recoil.pattern_reset_s", "弹道重置时间", 0.1, 2.0, 0.05, "s", "停火超过这个时间视为新的一梭子，累计清空")
_f("开火", "recoil.vfov_deg", "垂直FOV", 30.0, 110.0, 0.5, "°", "用于度→像素换算；开镜 2x 时像素值约翻倍")
_f("开火", "fire.dwell_s", "稳定驻留时间", 0.0, 0.30, 0.005, "s")
_f("开火", "fire.cooldown_s", "连发间隔", 0.02, 0.60, 0.005, "s")
_f("开火", "fire.tap_s", "点按时长", 0.005, 0.15, 0.005, "s")
_f("开火", "fire.max_sigma", "状态不确定度上限", 1.0, 300.0, 1.0, "px")

_f("输出", "output.baud", "串口波特率", 115200, 3000000, 1, "bps")
_f("输出", "output.report_hz", "HID 报告率", 60, 1000, 10, "Hz")
_f("输出", "output.gain", "鼠标增益(counts/px)", 0.2, 20.0, 0.05, "×", "1 屏幕像素对应的鼠标计数；必须实测，常见 3~10")
_f("输出", "output.max_per_report", "单报告最大位移", 1, 127, 1, "counts", "HID int8 上限 127")
_f("输出", "output.heartbeat_ms", "心跳周期", 20, 1000, 10, "ms")
_f("输出", "output.reconnect_s", "串口重连间隔", 0.2, 10.0, 0.2, "s")
_f("输出", "output.write_timeout_s", "写超时", 0.002, 0.2, 0.002, "s")

_f("运行时", "runtime.control_hz", "控制频率", 30, 1000, 10, "Hz")
_f("运行时", "runtime.preview_fps", "预览帧率(0=关)", 0, 60, 1, "fps", "只影响界面观感，不影响瞄准")
_f("运行时", "runtime.watchdog_ms", "看门狗超时", 50.0, 3000.0, 50.0, "ms")
_f("运行时", "runtime.max_infer_age_s", "推理结果最大陈旧度", 0.01, 0.5, 0.005, "s")
_f("运行时", "runtime.metrics_interval_s", "指标刷新周期", 0.2, 10.0, 0.2, "s")

ENUMS: Dict[str, Tuple[str, ...]] = {
    "capture.fourcc": ("MJPG", "YUYV"),
    "vision.letterbox": ("auto", "on", "off"),
    "vision.roi": ("off", "center", "target"),
    "vision.head_mode": ("auto", "class", "ratio", "px"),
    "aim.controller": ("predictive", "legacy"),
    "fire.mode": ("off", "single", "cadence", "auto"),
    "output.protocol": ("v1", "v2"),
    "runtime.log_level": ("DEBUG", "INFO", "WARNING", "ERROR"),
}


# ---------------------------------------------------------------------------
# (de)serialisation
# ---------------------------------------------------------------------------
def _hints(cls) -> Dict[str, Any]:
    try:
        return typing.get_type_hints(cls)
    except Exception:  # pragma: no cover - exotic forward refs
        return {}


_HINT_CACHE: Dict[type, Dict[str, Any]] = {}


def _coerce(value: Any, typ: Any, where: str) -> Any:
    origin = typing.get_origin(typ)
    if origin is tuple:  # Tuple[str, ...]
        if isinstance(value, str):
            items = [s.strip() for s in value.split(",") if s.strip()]
        elif isinstance(value, Iterable):
            items = [str(v) for v in value]
        else:
            raise ConfigError(f"{where}: 需要字符串列表, 收到 {value!r}")
        return tuple(items)
    if typ is bool:
        if isinstance(value, bool):
            return value
        if isinstance(value, (int, float)):
            return bool(value)
        text = str(value).strip().lower()
        if text in ("1", "true", "yes", "on"):
            return True
        if text in ("0", "false", "no", "off"):
            return False
        raise ConfigError(f"{where}: 需要布尔值, 收到 {value!r}")
    if typ is int:
        try:
            return int(round(float(value)))
        except (TypeError, ValueError) as exc:
            raise ConfigError(f"{where}: 需要整数, 收到 {value!r}") from exc
    if typ is float:
        try:
            return float(value)
        except (TypeError, ValueError) as exc:
            raise ConfigError(f"{where}: 需要数字, 收到 {value!r}") from exc
    if typ is str:
        return str(value)
    return value


def _defaults_for(cls) -> Dict[str, Any]:
    return {f.name: f.default for f in fields(cls)}


def to_dict(settings: Settings) -> Dict[str, Any]:
    out: Dict[str, Any] = {"schema_version": settings.schema_version, "profile": settings.profile}
    for name in SECTIONS:
        sec = getattr(settings, name)
        out[name] = {
            f.name: (list(v) if isinstance(v, tuple) else v)
            for f, v in ((f, getattr(sec, f.name)) for f in fields(sec))
        }
    return out


def from_dict(raw: Mapping[str, Any], *, strict: bool = False) -> Settings:
    """Build Settings from a possibly partial / older mapping.

    Unknown keys produce a warning (or raise in strict mode) instead of being
    dropped silently: a stale profile that references a removed knob is an
    operator error worth surfacing.
    """
    warnings: list[str] = []
    if int(raw.get("schema_version", 1)) != SCHEMA_VERSION:
        raw = migrate_v1(raw, warnings)

    kwargs: Dict[str, Any] = {}
    if "profile" in raw:
        kwargs["profile"] = str(raw["profile"])

    for name in SECTIONS:
        cls = type(getattr(Settings(), name))
        hints = _HINT_CACHE.setdefault(cls, _hints(cls))
        base = _defaults_for(cls)
        section_raw = raw.get(name, {})
        if not isinstance(section_raw, Mapping):
            raise ConfigError(f"{name}: 需要对象, 收到 {type(section_raw).__name__}")
        values: Dict[str, Any] = {}
        for key, value in section_raw.items():
            if key not in base:
                msg = f"未知参数 {name}.{key} (已忽略)"
                if strict:
                    raise ConfigError(msg)
                warnings.append(msg)
                continue
            values[key] = _coerce(value, hints.get(key, Any), f"{name}.{key}")
        kwargs[name] = cls(**{**base, **values})

    known = {"schema_version", "profile", *SECTIONS}
    for key in raw:
        if key not in known:
            msg = f"未知配置段 {key} (已忽略)"
            if strict:
                raise ConfigError(msg)
            warnings.append(msg)

    settings = Settings(**kwargs)
    settings = replace(settings, warnings=tuple(warnings))
    validate(settings)
    return settings


# ---------------------------------------------------------------------------
# migration
# ---------------------------------------------------------------------------
_V1_MAP = {
    "model_path": "vision.model",
    "model_conf": "vision.conf",
    "capture_w": "capture.width",
    "capture_h": "capture.height",
    "capture_fps": "capture.fps",
    "SINK_GAIN": "output.gain",
    "max_step": "aim.max_step",
    "FIRE_RADIUS": "fire.radius",
    "FIRE_COOLDOWN": "fire.cooldown_s",
    "FIRE_TAP_S": "fire.tap_s",
    "FIRE_MODE": "fire.mode",
    "FOV_RADIUS": "policy.fov_radius",
    "LOCK_RADIUS": "policy.lock_radius",
    "COAST_FRAMES": "policy.coast_s",
    "SWITCH_JUMP": "policy.switch_margin",
    "TOP_MASK": "policy.top_mask",
    "BOTTOM_MASK": "policy.bottom_mask",
    "HEAD_RATIO": "policy.head_ratio",
    # v1 EMA/PID internals have no direct v2 counterpart: the predictive
    # controller replaces them.  Recorded as a warning, never silently used.
}


def migrate_v1(raw: Mapping[str, Any], warnings: list[str] | None = None) -> Dict[str, Any]:
    """Upgrade a flat v1 ``config.json`` into the sectioned v2 layout."""
    warnings = warnings if warnings is not None else []
    if "schema_version" in raw and int(raw["schema_version"]) >= SCHEMA_VERSION:
        return dict(raw)

    out: Dict[str, Any] = {"schema_version": SCHEMA_VERSION, "profile": "migrated-v1"}
    for key, value in raw.items():
        path = _V1_MAP.get(key)
        if path is None:
            if key in _V1_INTERNAL:
                warnings.append(f"v1 参数 {key} 在 v2 中由预测控制器接管 (未迁移)")
            continue
        section, name = path.split(".", 1)
        out.setdefault(section, {})[name] = value

    # v1 recorded coast as frames; convert with the 60 fps the loop ran at.
    if "COAST_FRAMES" in raw:
        try:
            out["policy"]["coast_s"] = round(float(raw["COAST_FRAMES"]) / 60.0, 3)
        except (TypeError, ValueError):
            pass
    # v1 ran 60 Hz and had no delay compensation at all; keep the measured
    # prior instead of trusting its "1 frame" claim.
    out.setdefault("aim", {})["latency_prior_s"] = 0.033
    warnings.append(
        "已从 v1 config.json 迁移；v1 的 PID 增益未导入（与 v2 控制律不可比），aim.* 用 v2 默认值。"
        "SINK_GAIN 已映射为 output.gain（单位换算：counts/屏幕像素），建议用 aim2 calibrate gain 实测"
    )
    return out


_V1_INTERNAL = {
    # v1 PID gains are not comparable with the v2 law (different structure and
    # rate normalisation), so they are reported instead of imported: carrying
    # them over would look like "your tuning was kept" while actually detuning.
    "kp_far", "kp_mid", "kp_near", "kp_touch", "kd", "ki",
    "integral_limit", "integral_gate", "deadzone", "accel",
    "ema_alpha_near",
    "ema_alpha_far",
    "far_alpha_th",
    "alpha_band",
    "PREDICT_FRAMES",
    "PREDICT_ALPHA",
    "PREDICT_CLAMP",
}


# ---------------------------------------------------------------------------
# validation
# ---------------------------------------------------------------------------
def validate(settings: Settings) -> None:
    problems: list[str] = []
    for path, meta in FIELDS.items():
        value = get_field(settings, path)
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            if not (meta.lo <= float(value) <= meta.hi):
                problems.append(f"{path}={value} 超出范围 [{meta.lo}, {meta.hi}]")
    for path, allowed in ENUMS.items():
        value = str(get_field(settings, path))
        if value not in allowed:
            problems.append(f"{path}={value!r} 非法, 可选 {allowed}")
    if settings.aim.near_px >= settings.aim.far_px:
        problems.append("aim.near_px 必须小于 aim.far_px")
    if settings.aim.deadzone_exit < settings.aim.deadzone:
        problems.append("aim.deadzone_exit 不能小于 aim.deadzone")
    if settings.policy.lock_radius < 20:
        problems.append("policy.lock_radius 过小 (<20px)")
    if settings.capture.width % 2 or settings.capture.height % 2:
        problems.append("采集宽高必须为偶数 (编码器要求)")
    if problems:
        raise ConfigError("配置非法:\n  - " + "\n  - ".join(problems))


# ---------------------------------------------------------------------------
# field access
# ---------------------------------------------------------------------------
def get_field(settings: Settings, path: str) -> Any:
    section, _, name = path.partition(".")
    if not name:
        raise ConfigError(f"参数路径必须形如 section.field, 收到 {path!r}")
    sec = getattr(settings, section, None)
    if sec is None or not hasattr(sec, name):
        raise ConfigError(f"未知参数 {path}")
    return getattr(sec, name)


def set_fields(settings: Settings, patches: Mapping[str, Any], *, validate_after: bool = True) -> Settings:
    """Return a new Settings with dotted-path patches applied (atomic)."""
    grouped: Dict[str, Dict[str, Any]] = {}
    for path, value in patches.items():
        section, _, name = path.partition(".")
        sec = getattr(settings, section, None)
        if sec is None or not hasattr(sec, name):
            raise ConfigError(f"未知参数 {path}")
        cls = type(sec)
        hints = _HINT_CACHE.setdefault(cls, _hints(cls))
        grouped.setdefault(section, {})[name] = _coerce(value, hints.get(name, Any), path)

    kwargs: Dict[str, Any] = {"warnings": settings.warnings}
    for section, values in grouped.items():
        kwargs[section] = replace(getattr(settings, section), **values)
    new = replace(settings, **kwargs)
    if validate_after:
        validate(new)
    return new


def public_fields() -> Iterable[Tuple[str, FieldMeta]]:
    return sorted(FIELDS.items())


# ---------------------------------------------------------------------------
# disk IO
# ---------------------------------------------------------------------------
def load(path: os.PathLike | str | None = None) -> Settings:
    """Load settings, upgrading v1 files (including legacy ``config.json``)."""
    p = Path(path) if path else DEFAULT_PATH
    if not p.exists():
        if p == DEFAULT_PATH and LEGACY_PATH.exists():
            raw = json.loads(LEGACY_PATH.read_text(encoding="utf-8"))
            migrated = from_dict(raw)
            return replace(migrated, warnings=migrated.warnings + (f"来源: {LEGACY_PATH.name} (v1)",))
        return Settings()
    raw = json.loads(p.read_text(encoding="utf-8"))
    if not isinstance(raw, Mapping):
        raise ConfigError(f"{p}: 顶层必须是对象")
    return from_dict(raw)


def save(settings: Settings, path: os.PathLike | str | None = None) -> Path:
    """Atomic write: temp file + fsync + rename, so a crash never leaves a
    truncated profile behind."""
    p = Path(path) if path else DEFAULT_PATH
    p.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(to_dict(settings), ensure_ascii=False, indent=2, sort_keys=False)
    fd, tmp = tempfile.mkstemp(dir=str(p.parent), prefix=p.name + ".", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(payload)
            fh.write("\n")
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, p)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    return p


def diff(a: Settings, b: Settings) -> Dict[str, Tuple[Any, Any]]:
    """Field level diff, used for hot-reload audit logs and profile review."""
    out: Dict[str, Tuple[Any, Any]] = {}
    da, db = to_dict(a), to_dict(b)
    for section in SECTIONS:
        for key, old in da[section].items():
            new = db[section].get(key)
            if old != new:
                out[f"{section}.{key}"] = (old, new)
    return out

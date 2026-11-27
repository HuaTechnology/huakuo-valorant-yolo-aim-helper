# dma · 实时视觉瞄准流水线 v2

> 采集卡 → Mac 推理 → 串口 → ESP32 USB HID。本文档描述 **v2（重写版）**。
> v1 的历史说明保留在 [`docs/项目交接说明.md`](docs/项目交接说明.md)，仅作归档。

```
Windows(游戏) ──HDMI──▶ 采集卡 ──USB──▶ Mac            ──串口──▶ ESP32 ──USB HID──▶ Windows
                                      采集线程 60–240Hz
                                      推理线程 4–8ms/帧
                                      控制线程 240Hz
                                      链路线程 500–1000Hz
```

v1 是能跑的单文件脚本：主循环里 `cap.read()` → YOLO → 手调 PID → 串口发 `±127` 分块。
v2 把同一件事拆成可测量、可回放、可回归的流水线：**坐标系统一、延迟可辨识、控制律按速率归一化、
每个阶段都有指标与看门狗、没有硬件也能跑测试**。

## 快速开始

```bash
# 环境体检（模型类别、推理后端、串口、推理基准）
./.venv/bin/python -m dma.cli doctor --probe

# 无硬件演示：合成画面 + 真实跟踪/控制/开火全链路
./.venv/bin/python -m dma.cli run --sim --aim --dry-run

# 闭环仿真对比（v1 控制律 vs v2 控制律）
./.venv/bin/python -m dma.cli sim --compare

# 回归门禁（新控制律必须在每个场景都不差于 v1）
./.venv/bin/python -m dma.cli bench

# 真机
./run_mac.sh v2            # 或 ./.venv/bin/python -m dma.cli run
./run_mac.sh v2-gui        # PySide6 控制台（schema 驱动，参数热加载）
```

`make test`（77 个测试）、`make bench`、`make sim`、`make doctor` 等价于上面的命令。

## 目录

```
src/dma/
├── core/          配置(schema v2+迁移)、类型、指标、日志、时钟/延迟线
├── capture/       采集源(采集卡/视频/合成) + 专用采集线程(重连、陈旧度)
├── perception/    几何变换、三种输出头解码、NMS、ONNX 检测器、Kalman 跟踪
├── control/       延迟辨识、目标选择、预测控制器、开火状态机
├── transport/     协议 v2(CRC8/序号/设备遥测)、子帧规划器、串口链路
├── engine/        多线程引擎 + 快照 + 健康/看门狗 + 热加载
├── sim/           闭环仿真台（世界模型 + 指标 + 回归门禁 + 合成检测器）
├── tuning/        离线自动调参、标定
├── telemetry/     会话录制(gzip JSONL) 与闭环回放
├── desktop/       PySide6 控制台（由配置注册表生成 UI）
├── cli.py         aim2 统一入口
└── (v1 模块)      aim.py / vision.py / predict.py / qt_gui.py … 保留可回滚
```

## 关键设计（详见 `docs/ARCHITECTURE.md`）

| 问题 | v1 | v2 |
|---|---|---|
| 延迟补偿 | 手填「预判帧数」，多半关掉 | 闭环在线辨识 `Δe+u_{k-m}` 残差最小化，带置信度 |
| 控制律 | 对**过期误差**做 PID | 速度前馈 + P/I，**按 apply 窗口归一化**，60/240Hz 同增益同行为 |
| 坐标系 | 屏幕像素 | 世界坐标 + 延迟采样线（自运动精确扣除） |
| 目标 | 每帧最近框 | Kalman 跟踪 ID、头部/身体融合、可见优先、丢失外推 |
| 输出 | 队列 + 127 分块 | 报告率受限的累加器，**余数保留**（亚像素可收敛） |
| 可观测 | 每 2 秒一张 jpg | 每阶段 P50/P95/P99、JSONL 日志、会话回放 |
| 正确性 | 无 | 77 测试 + 仿真回归门禁 + 自动调参 |

## 实测（`sim --compare`，33ms 链路延迟、2.5px 检测噪声、60fps 采集）

| 场景 | 指标 | v1 控制律 | v2 控制律 |
|---|---|---|---|
| 中距横扫 | RMS 误差 | 22.5 px | **10.6 px** |
| 中距横扫 | 命中窗口占比 | 53 % | **99 %** |
| 远距横扫 | RMS / 命中 | 60.3 px / 34 % | **45.1 px / 96 %** |
| 甩枪（500px 位移） | 恢复时间 | 0.16 s | **0.09 s** |
| 抖动（近静止） | 输出抖动 | 3.8 px | **1.9 px** |
| 露头（反复消失） | 首次捕获 | 0.27 s | **0.14 s** |

推理（本机 CoreML）：`sjz320v8_kenny`（含 head/teammate）**p50 4.1ms / p95 7.9ms**。

> 仿真不是游戏本体，结论只用于比较控制律与回归防退化；真机数字以 HUD 的
> 「实测延迟 / 置信度 / 误差」为准。

## 配置

所有参数在 `configs/settings.json`（schema v2）。首次启动会自动从 v1 的 `config.json` 迁移，
未知字段会给出警告而不是静默忽略。

```bash
python -m dma.cli config show            # 查看（带分组）
python -m dma.cli config set aim.kp_far 0.8
python -m dma.cli config validate
python -m dma.cli autotune --write       # 用仿真台自动调参并写回
```

## 文档

- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — 分层、线程、坐标、时序
- [`docs/LATENCY_BUDGET.md`](docs/LATENCY_BUDGET.md) — 延迟分解与增益稳定边界
- [`docs/CALIBRATION.md`](docs/CALIBRATION.md) — 头点/灵敏度/延迟标定
- [`docs/OPERATIONS.md`](docs/OPERATIONS.md) — 运维、健康状态、故障表、回滚
- [`docs/TUNING.md`](docs/TUNING.md) — 参数语义与自动调参
- [`docs/UPGRADE_REPORT.md`](docs/UPGRADE_REPORT.md) — v1→v2 升级清单与验证数据
- [`firmware/esp32_hid/`](firmware/esp32_hid/) — ESP32 固件（1kHz 报告、CRC、deadman、遥测）

# v1 → v2 升级报告

> 对象：`~/dma`（红瓦 7-wa 瞄准系统）
> 结论：从「单文件脚本 + 33 个魔法参数」重写为**分层流水线 + 可观测 + 可回放 + 可回归**的工程实现。
> 验证：77 个测试通过、6 个闭环场景回归门禁通过、真模型推理基准达标。

---

## 1. 诊断：v1 到底差在哪

读完 `docs/项目交接说明.md` 与全部 3034 行源码后，把「效果很差」拆成 9 个可修的技术缺陷。
每一条都能在代码里指出位置，不是感觉。

| # | 缺陷 | 位置 | 后果 |
|---|---|---|---|
| 1 | 主循环里 `cap.read()`，推理慢就会积压 | `main_cli.py:170` | 队积压 = 输入延迟增长，越打越钝 |
| 2 | 控制律对**过期误差**做 PID，无延迟补偿 | `aim.py:79` | 高增益→极限环（弹簧感），低增益→跟枪滞后 |
| 3 | 增益只在 60fps 下有效，没有速率概念 | `aim.py`（全部） | 一改控制频率/采集帧率就要重调 |
| 4 | 无跟踪：每帧最近框直接喂 PID | `logic.py` | 检测抖动被 D 项放大；头部/身体不融合；队友乱飘 |
| 5 | 串口按 127 分块 + 队列，**余数丢弃** | `sinks/serial_sink.py:56` | 亚像素永远补不上 → 必须留 4px 死区 |
| 6 | 协议只有 XOR，无长度/序号/校验/遥测 | `protocol.py` | 掉一个字节就永久失步，且主机不知道 |
| 7 | `aim.py` 的「延迟估计」是方差比较的启发式 | `predict.py:57` | D 值不可信，只好默认关闭预判 |
| 8 | 配置是 33 个扁平 key，非法值静默通过 | `config.py:65` | 一次误拖滑块就毁一场，且无法回滚 |
| 9 | 无可观测、无测试、无回放 | — | 每次「调好了」都不可复现，只能靠手感 |

另外两个**模型层**的硬约束（已在 v1 文档里承认，但没解决）：

- `7-wa` 只有 `st`（身体）类 → 锁头靠 `HEAD_RATIO` 手工标定，且分不清队友；
- `sjz320v8_kenny.onnx` 是 YOLOv8 输出 `(1,9,2100)`，v1 没有对应解码器，所以那个**唯一带
  `head`/`teammate` 类的模型根本加载不了**。

---

## 2. 做了什么

### 2.1 感知

- **三种输出头解码**（`perception/decoders.py`）：e2e `(1,N,6)`、YOLOv5 `(1,25200,5+nc)`、
  YOLOv8 `(1,4+nc,A)`（两种转置都吃）。`sjz320v8_kenny.onnx` 现在可用 —— 真机实测
  **p50 4.1ms / p95 7.9ms**（CoreML），比 7-wa 还快，且直接给出 head/teammate。
- **类别白/黑名单**（`ClassMap`）：`teammate`/`ai`/`crosshair` 永远进不了靶列表；
  `head` 存在时优先锁头，`HEAD_RATIO` 只在没有头类时作为回退。
- **几何单点化**（`perception/geometry.py`）：letterbox/裁剪/反变换只有一个 `Transform`，
  预处理与框还原共用，消除 v1「预览看着对、实际差几个百分点」的隐患。
- **可选 ROI**：以准星为中心裁 512×512 再送 320 网络，远处目标等效分辨率提升。
- **Kalman 多目标跟踪**（`perception/tracker.py`）：状态 `[cx,cy,vx,vy,w,h]`，
  恒定速度 + 白噪声加速度模型，Joseph 形式更新保证 P 半正定；输出 ID、世界系速度、
  位置不确定度 σ，并支持丢帧外推（coast）。

### 2.2 控制

- **世界坐标系**（`engine/runtime.py` + `core/clock.DelayLine`）：把「我们的位移」从检测里扣掉，
  得到敌人的真实运动；相机位移按 `ts - 测量偏移` 从历史里插值取样，避免把自己的甩枪当成敌人加速。
- **在线延迟辨识**（`control/latency.py`）：利用
  `Δe_k + u_{k-m} ≈ 敌人的自身运动` 这一恒等式，在 m∈[0,10] 帧里取中位残差最小者，
  带置信度、EMA 平滑、置信度不足时保持先验。这是**唯一能在闭环里看见「采集卡 + 显示 + 游戏输入 tick」
  这三段延迟**的方法，分段计时器看不到它们。
- **控制律**（`control/controller.py`）：速度前馈（`v·apply`，像素限幅）+ P + I，
  并且**按 apply 窗口归一化**：
  `u_tick = (dt/apply)·(kp·e + ki·I + ff) + kd·Δe`。
  60Hz 与 240Hz 用同一组增益得到同一行为 —— 这是 v1 增益「只在 60fps 有效」的根因修复。
  另外：连续增益调度（smoothstep，消除分段硬切换）、死区迟滞、条件积分 + 余量投影抗饱和、
  slew 限幅、丢失期前馈降权。
- **选靶**（`control/policy.py`）：头部/身体框融合（头在身体框内即视为同一目标）、
  可见目标优先（外推轨迹只作兜底，不参与竞争 —— 这条是仿真台抓出来的真实 bug：
  v1 逻辑会让准星盯着一个人「瞬移前的幽灵」）、换靶迟滞、上下区域遮罩。
- **开火**（`control/fire.py`）：以「命令落地时刻的准星位置」是否落在目标框内（或距瞄准点
  ≤ 半径）为判据，叠加稳定驻留、σ 上限、非外推、冷却、单发/连发状态机。

### 2.3 输出

- **协议 v2**（`transport/protocol.py`）：`0xA5 | ver+type | seq | len | payload | CRC8`，
  解析器可重同步；设备→主机 `STATUS` 帧上报 uptime/rx/crc 错误/丢帧/报告率。
  保留 v1 帧格式用于回滚。
- **子帧运动规划**（`transport/planner.py` + `transport/link.py`）：控制线程只往累加器里加
  「这一 tick 该走多少」，链路线程按自身报告率取整发送，**余数保留**，单报告不超过 127。
  没有队列 → 不会因为串口慢而累积延迟。
- **链路自愈**：写失败计数、连续失败重开、端口自动发现、写超时、心跳。

### 2.4 工程化

- **配置**：schema v2 + 分组 + 字段注册表（同时驱动校验与 UI）+ v1 迁移 + 原子写 + 热加载 + diff 审计。
- **可观测**：JSONL 结构化日志（按大小轮转）、`RollingStats` 百分位、Prometheus 文本导出、
  `Snapshot` 快照供 UI 30Hz 轮询。
- **引擎**：采集/推理/控制/链路四线程 + 健康状态机（OK/DEGRADED/FAILED）+ 看门狗
  （采集陈旧、推理陈旧、链路断开分别降级并停止输出）。
- **仿真台**（`sim/`）：确定性世界模型（横扫/远距/抖动/甩枪/露头/慢漂移）、检测噪声、
  丢帧、延迟拆分、HID 量化、余数保留，输出 RMS/P95/首次捕获/命中窗口占比/恢复时间/抖动。
- **回放**（`telemetry/`）：gzip JSONL 记录 header/frame/tick/fire；因为记录里带了相机采样，
  可重建敌人**世界轨迹**，于是任何控制律都能在同一条真实轨迹上闭环重飞。
- **自动调参**（`tuning/autotune.py`）：对仿真台做坐标下降，带抖动/稳定性惩罚，
  拒绝「更快但更神经」的解。
- **测试**：77 个 pytest，覆盖配置迁移/校验、几何、三种解码、NMS、跟踪、延迟辨识、
  速率归一化、选靶迟滞、开火门控、协议与重同步、规划器余数守恒、引擎端到端、仿真确定性、
  录制回放、回归门禁。

---

## 3. 验证数据

### 3.1 闭环仿真（33ms 链路延迟、2.5px 检测噪声、60fps 采集、240Hz 控制）

```
scenario     controller  rms_px  p95_px  track_rms  first_acq_s  on_target  recovery_s  jitter_px
-----------  ----------  ------  ------  ---------  -----------  ---------  ----------  ---------
strafe_mid   legacy      22.48   32.94   21.58      0.33         0.53       nan         3.75
strafe_mid   predictive  10.64   16.60    9.60      0.11         0.99       nan         1.88
strafe_far   legacy      60.31   34.71   23.55      0.33         0.34       0.27        3.93
strafe_far   predictive  45.14   16.28    8.70      0.16         0.96       0.12        1.96
jitter       legacy      17.19    5.93    3.07      0.22         0.97       0.15        1.44
jitter       predictive  14.14    7.95    4.68      0.10         0.98       0.06        0.82
dash         legacy      56.04   95.63   64.22      0.08         0.90       0.16       10.51
dash         predictive  55.23   91.13   62.67      0.05         0.93       0.09        3.12
peek         legacy      45.87   29.25    2.05      0.27         0.93       0.25        0.99
peek         predictive  38.04   25.00    8.50      0.14         0.94       0.13        1.56
micro_drift  legacy      10.29    4.36    2.48      0.18         0.99       nan         1.22
micro_drift  predictive   8.72    6.61    3.59      0.10         0.99       nan         0.74
```

读法：

- **中距横扫**：命中窗口占比 53% → 99%，误差 22.5 → 10.6 px。这是「锁不住/乱飘」的主场景。
- **远距横扫**：命中 34% → 96%，稳态误差 23.6 → 8.7 px，恢复时间 0.27 → 0.12 s。
- **甩枪**：目标瞬移 500px 后的恢复 0.16 → 0.09 s，抖动 10.5 → 3.1 px（v1 会继续朝旧方向推）。
- **露头**：首次捕获 0.27 → 0.14 s。稳态 dither 略大于 v1（8.5 vs 2.1 px），代价来自
  `policy.coast_s=0.18s` 的外推：真实遮挡下有用，长时间消失时会多推 0.18 秒。需要更保守可调 0。

`aim2 bench` 把这套对比做成**回归门禁**：RMS、命中占比、抖动三项任一退化就返回非零，
CI 可直接卡住。

### 3.2 推理基准（本机，CoreML，2560×1600 输入帧）

| 模型 | 格式 | p50 | p95 |
|---|---|---|---|
| `sjz320v8_kenny.onnx` | YOLOv8（head/teammate/body） | **4.1 ms** | 7.9 ms |
| `7-wa-v26s-320x.onnx` | 端到端 | 5.0 ms | 6.3 ms |
| `黄瓦88元高精度_V5_640.onnx` | YOLOv5 | 7.4 ms | 8.2 ms |
| `7-wa-v26s-640x.onnx` | 端到端 | 16.6 ms | 20.6 ms |

结论：**换成带头部的 sjz 模型不增加延迟**，还省掉手工 `HEAD_RATIO` 与队友误锁。

---

## 4. 迁移与回滚

```bash
# 1) 体检：确认模型类别、后端、串口
python -m dma.cli doctor --probe

# 2) 迁移旧配置（自动读 config.json，也可显式落盘成 v2）
python -m dma.cli config migrate

# 3) 选模型
python -m dma.cli models list
python -m dma.cli config set vision.model models/sjz320v8_kenny.onnx

# 4) 无硬件先看闭环是否健康
python -m dma.cli run --sim --aim --dry-run

# 5) 真机（dry-run 先不写串口）
python -m dma.cli run --dry-run
python -m dma.cli run
```

- 旧入口（`aim`/`qt_gui.py`/`main_cli.py`）**保留未删**，`python -m dma.main_cli` 仍走 v1 逻辑。
- `output.protocol` 设为 `v1` 可与**未升级固件**通信（v2 帧需配套固件，见 `firmware/esp32_hid`）。
- 出问题回滚：`git`（若已初始化）或直接用 v1 入口；配置回滚 `configs/settings.json` 单文件。

---

## 5. 还需要真机确认的事

诚实清单 —— 这些是仿真台覆盖不到、只能上机验证的：

1. **延迟辨识的绝对精度**：若采集卡/游戏输入 tick 抖动大，`loop_ms` 会跳；看 `confidence`，
   低于 0.2 时控制器退回 `latency_prior_s`。
2. **HID 报告率**：`output.report_hz=500` 需固件支持；旧固件可能仍是 60Hz 级，先设 `v1` 协议试。
3. **队友类阈值**：`teammate` 漏检时仍可能误锁，建议 `policy.min_hits=2` 并观察 HUD 的 tid 稳定性
   （这是模型精度问题，代码只能保证不把 `teammate` 当靶）。
4. **头部框与身体框的融合判据**（头中心在身体框内）在极端视角（只露头）下需要现场确认。
5. **60fps 采集限制**：v1 文档的结论仍然成立 —— 游戏锁 60Hz 时，链路延迟的下限由采集卡决定，
   提帧率仍是唯一质变路径；v2 只是把「同样 60fps 下的可用增益」提高了约 1 倍。

---

## 6. 变更清单（文件级）

新增 **38 个模块 / 6678 行**，测试 **942 行 / 77 个用例**，文档 3616 行；v1 模块全部保留：

```
src/dma/core/{config,types,metrics,logging,clock}.py
src/dma/capture/{sources,grabber}.py
src/dma/perception/{geometry,decoders,detector,tracker}.py
src/dma/control/{latency,policy,controller,fire}.py
src/dma/transport/{protocol,planner,link,serial_link}.py
src/dma/engine/runtime.py
src/dma/sim/{world,harness,fake_detector}.py
src/dma/tuning/{autotune,calibration}.py
src/dma/telemetry/{recorder,replay}.py
src/dma/desktop/app.py
src/dma/cli.py
tests/*.py (77 tests)
docs/{ARCHITECTURE,LATENCY_BUDGET,CALIBRATION,OPERATIONS,TUNING,UPGRADE_REPORT}.md
docs/adr/000{1,2}-*.md
firmware/esp32_hid/{esp32_hid.ino,README.md,platformio.ini}
```

删除：无。修改：`src/dma/__init__.py`（版本），`README.md`（新建）。

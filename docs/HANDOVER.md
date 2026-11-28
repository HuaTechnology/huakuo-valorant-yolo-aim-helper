# 交接文档（新会话先读这一份）

> 最后更新：2026-11-28
> 这份文档的目的：**新开一个对话时，只读这一份就能接手，不需要翻历史记录**。

---

## 0. 三十秒速览

| 项 | 内容 |
|---|---|
| 本机运行目录 | `~/dma`（**实际在用的这份**，中文界面） |
| 开源发布目录 | `~/dma-oss`（英文版，与 GitHub 同步） |
| GitHub | https://github.com/HuaTechnology/huakuo-valorant-yolo-aim-helper |
| 启动命令 | `aim`（= 桌面控制台 + 自动开瞄准）；纯终端用 `aim run` |
| 回滚 v1 | `aim-v1` |
| 配置真身 | `~/dma/configs/settings.json`（`config.json` 是 v1 老配置，只剩迁移用途） |
| 模型 | `models/7-wa-v26s-320x.onnx`（红瓦，**只有身体类 `st`，没有头/队友类**） |

---

## 1. 硬件与接线（就四样东西、四根线）

| # | 物料 | 数量 | 接法 |
|---|---|---|---|
| 1 | HDMI 采集卡（UVC） | 1 | HDMI IN ← Windows；USB → Mac |
| 2 | HDMI 线 | 1 | Windows 显卡 → 采集卡 |
| 3 | ESP32-S3 开发板（双口：`USB` + `UART`） | 1 | — |
| 4 | USB Type-C **数据线** | 2 | `UART` 口 → Mac；`USB` 口 → Windows |

```
Windows ──HDMI──▶ 采集卡 ──USB──▶ Mac        画面（Mac 只读）
Mac ──Type-C──▶ ESP32 `UART` 口              控制（协议帧 921600）
ESP32 `USB` 口 ──Type-C──▶ Windows            输出（纯 HID 鼠标）
```

两台机器之间**没有网络/文件通路**，唯一共用的是 ESP32。

固件：`firmware/esp32_hid/`（已在板子上，烧录**不需要换线**：Mac 上 `pio run -t upload`，
或 Windows 上 BOOT+RST 进下载模式）。**协议必须是 v2**，v1 老程序配这块新固件发不出指令。

---

## 2. 常用命令

```bash
aim                     # 桌面控制台 + 开瞄准（日常就用这个）
aim run                 # 纯终端 HUD
aim doctor              # 体检：模型/串口/推理基准
aim selftest --seconds 8# 8 秒自检，直接告诉你卡在哪一环
aim link-test           # 与 ESP32 对话，判断固件代次
aim config show         # 看全部参数
aim config set 参数 值   # 改参数（带校验，别手改 JSON）
aim-v1                  # 回 v1 旧界面（注意：v1 与 v2 固件不通信）
```

---

## 3. 当前参数（关键项 + 为什么是这个值）

| 参数 | 值 | 说明 |
|---|---|---|
| `vision.model` | 7-wa-v26s-320x | 红瓦，只有身体类 |
| `vision.conf` | **0.37** | 高一点少误检；低于 0.25 会把 HUD 头像当人 |
| `vision.head_mode` | ratio | 无 head 类，用比例锁头 |
| `policy.head_ratio` | **0.1386** | 头点位置，靠实时画面红十字标定 |
| `tracker.meas_noise` | **5.0** | 平滑强度。20=很稳但严重滞后；3.5=跟得紧但抖。实测 5 是滞后与抖动的折中 |
| `tracker.iou_thr` | **0.35** | 目标关联阈值。0.6=太严，目标频繁丢、频繁换 ID |
| `aim.kp_far` | **0.42** | 远距/甩枪增益。gain=5 时这是「锁得住不画圈」的值；嫌慢加到 0.5，嫌晃降到 0.35 |
| `aim.deadzone` | 1.0 | 死区，越小越贴但越抖 |
| `aim.lead_gain` | **0.5** | 速度前馈强度。甩枪「冲过头」就调小它（0.5→0.35） |
| `aim.lead_max` | **40** | 前馈限幅（px）。防止一次误判速度把准星甩飞 |
| `aim.kd` | **0.18** | 阻尼。晃动/过冲加大它（0.18→0.25） |
| `aim.latency_split` | **0.5** | 延迟拆分。0.8 会让「命令生效窗口」被当成 6.6ms，等于把输出放大 2.5 倍 → 画圈 |
| `aim.latency_prior_s` | 0.033 | 延迟先验（≈2 帧）。辨识不出来时就用它 |
| `aim.latency_split` | 0.8 | 延迟拆分；改它会影响预判提前量 |
| `aim.max_step` | 112.08 | 单窗口最大位移 |
| `output.gain` | **5.0** | 鼠标计数/屏幕像素换算。**必须实测**（见 §3.6）；它同时决定环路增益 |
| `fire.radius` | **14.0** | 开火半径。9=爆头级但几乎不开枪；14=能打出来 |
| `fire.mode` | single | 一个目标一枪；auto 会连发 |
| `policy.fov_radius` | 570 | 选靶视野 |
| `runtime.control_hz` | 240 | 控制频率 |
| `runtime.max_infer_age_s` | 0.12 | 超过就判「推理陈旧」→ 暂停瞄准（灯会闪，正常） |
| `runtime.record` | true | 每次运行都录制会话，出问题可回放分析 |

**调参铁律**：一次只改一个；改完打一局；用 `aim selftest` 的「误差 p50/p95」判断，
别靠手感猜。

---

## 3.5 模型类别表（红瓦 7-wa，卖家的原话）

| id | 类名 | 是什么 | 我们怎么处理 |
|---|---|---|---|
| 0 | `st` | **身体**（没有单独的头，锁头靠 `head_ratio` 调 Y 轴） | ✅ 唯一可射击目标 |
| 1 | `qiu` | 壹绝球 | 丢弃 |
| 2 | `dj` | 丢丢探测箭 / 飞机 | 丢弃 |
| 3 | `fyb` | **负样本**（尸体之类；卖家说"锁尸体就勾上，不锁别勾"） | 丢弃（不锁尸体） |
| 4 | `sg1` | 火男闪 | 丢弃 |
| 5 | `sg2` | 斯凯/KO 闪 | 丢弃 |
| 6 | `sg3` | 铁壁/维斯 闪 | 丢弃 |
| 7 | `sg4` | 夜露闪 | 丢弃 |

**关键结论：这个模型没有「队友」类。** 队友和敌人在它眼里都是 `st`（身体），
所以"往队友身上飘"是模型能力限制，调任何参数都解决不了。
唯一根治办法：换带 `teammate` 类的模型（`sjz320v8_kenny.onnx` 有 body/head/teammate/ai）。

配置里已经把 `qiu/dj/fyb/sg1..sg4` 全部写进 `vision.ignore_classes` 作为双保险
（即使以后误把它们加进 `target_classes` 也会被挡掉）。

---

## 3.6 换算系数 `output.gain`：为什么它是所有「迟钝」的根源

`output.gain` = **准星移动 1 屏幕像素需要多少个鼠标计数**。它是一个纯物理常数，
只由「游戏内灵敏度 × 鼠标 DPI × 采集分辨率」决定。

它错了会怎样：

| gain 偏小 | gain 偏大 |
|---|---|
| 控制器算「该走 100px」，实际只走了 60px；控制器却以为已经到位 → **准星长期落后目标、迟迟打不到、看起来像在追上一秒的位置** | 实际走得比算的多 → 过冲 → 来回震荡 |

**如何判断偏小**：看会话数据里「真实误差」与「控制器认知误差」的比值。
用回放器可以算出来（本机做过）：真实误差是控制器认知的 1.65 倍 → 说明 gain 需要 ×1.65。
2026-11-28 实测：`3.0 × 1.65 ≈ 5.0`，已设为 5.0。

**如何实测（最准）**：

```bash
aim selftest --seconds 8          # 先确认能锁到人
# 或直接用标定命令（需要画面里有静止的人）
aim calibrate gain                # 打印 counts_per_px，然后照它设：
aim config set output.gain <打印值>
```

> 历史坑：这个参数的可调上限原来是 3.0（滑块拖到头也只有 3.0），所以在需要 5~8 的机器上
> 永远调不到位，只能靠调其它参数硬凑——这正是「怎么调都迟钝」的根因。现已放宽到 20。

**环路增益三件套**（这三个乘在一起才是真实增益，改一个会影响整体）：

```
环路增益 ≈ kp_far × (output.gain / 真实换算系数) × (真实生效延迟 / 假设生效延迟)
                                                          └ 假设值 = loop_s × (1 - latency_split)
```

| 现象 | 说明 | 一次只改这一个 |
|---|---|---|
| 追不上、总是差一截、像在打上一秒的位置 | 环路增益 < 1 | 先 `output.gain` 校准到位 |
| 围着目标画圈 / 来回扫 | 环路增益 > 1（相位滞后 + 过冲） | `aim.kp_far` 每次降 0.1 |
| 画圈且方向固定 | 延迟拆分错，`apply_s` 被低估 | `aim.latency_split` 改回 0.5 |

### 当前基线 = 唯一经过长时间实测验证的配置（2026-11-28 定稿）

```yaml
vision.conf          0.37       tracker.meas_noise  20.0     tracker.iou_thr  0.6
aim.latency_split    0.8        aim.kp_far          0.85     aim.kd           0.1
aim.deadzone         1.0        aim.lead_gain       0.9      aim.lead_max     70
aim.max_step         112.08     output.gain         3.0
policy.fov_radius    570        policy.switch_margin 70      policy.coast_s   0.1
policy.min_hits      1         fire.radius         9.0      fire.dwell_s     0.04
runtime.max_infer_age_s 0.12   vision.intra_threads 2
```

**证据**：这组参数在 2026-11-22 累计运行 **4.6 小时**（7 个会话、16572 秒），
实测 `误差 p50 = 5.0px / p95 = 28.5px`，是所有跑过的配置里最好的。
今天（11-28）试的 6 组，p50 在 6.4~42px 之间，没有一组超过它。

#### 如何从历史会话倒推配置（重要工具）

每个会话文件的**第一行是 `header`，里面完整记录了当时的全部参数**：

```bash
cd ~/dma && python - <<'EOF'
import gzip,json,glob
f=sorted(glob.glob('out/telemetry/*.gz'))[-1]
print(json.loads(gzip.open(f,'rt').readline())['settings'])
EOF
```

所以「记不清当时是什么配置」这类问题**永远可以查证**，不需要猜。

#### 历史 tag

| tag | 含义 |
|---|---|
| `VERIFIED-best` | ★ 当前基线（4.6 小时验证） |
| `state-B-pretoday` | 同上（别名） |
| `flash-version-A` | 我按记忆重建的「闪烁版」，**未经验证，不如基线** |
| `good-2026-11-28`/`b`/`c`/`d` | 今天 4 次实验，实测均不如基线 |

回滚基线：`git checkout VERIFIED-best -- configs/settings.json`

**这套的含义**：单位换算是对的、延迟假设是对的、增益偏保守（宁可稳）。
嫌甩枪慢 → 只加 `kp_far`（+0.05 一档）；嫌晃 → 只降 `kp_far` 或加 `kd`。

---

## 4. 已知坑（都踩过）

1. **模型没有队友类**：`7-wa` 的 8 个类里只有 `st`（身体）是敌人/队友共用的，
   没有 `teammate`。所以"往队友身上飘"是模型能力限制，调参数解决不了（详见 §3.5）。
   唯一根治：换 `models/sjz320v8_kenny.onnx`（有 teammate/head，320 输入实测 4.1ms）。
2. **摄像头权限（macOS TCC）**：Python 进程必须有「摄像头」权限，否则
   `OpenCV: not authorized`。授权给运行它的 App（终端 / DeepSeek Harness），改完要重启 App。
3. **过热降频**：无风扇 Mac 跑一局会降频。看 HUD 的 `inf`：4ms→10ms+ 就是降频，
   不是参数问题。`vision.intra_threads` 从 2 降到 1 可少烧一个核（延迟不变）。
4. **v1/v2 协议不兼容**：新固件只认 `0xA5` 帧。跑 v1 程序 = 板子收不到任何东西（表现为「完全不动」）。
5. **GUI 滑块别拖到头**：`meas_noise`、`iou_thr`、`latency_split` 拖到极端会自相矛盾
   （稳但不开枪 / 丢目标 / 预判算错）。
6. **状态灯闪烁**：`max_infer_age_s=0.12` 时偶尔一帧慢就闪，且闪烁期间瞄准暂停。
   要它稳定就把它调到 0.25（代价：真卡住时报得更晚）。
7. **gain 滑块上限曾是 3.0**：如果你的机器需要 5~8，永远调不到位——这是「怎么调都迟钝」
   的根因，已放宽到 20（见 §3.6）。

---

## 5. 故障排查：看数据，别看感觉

```bash
aim selftest --seconds 8
```

| 输出 | 含义 | 改什么 |
|---|---|---|
| `采集 0.x fps` | 采集卡没信号/权限 | 查 HDMI、摄像头权限 |
| `检测 0 个` | 检测不到人 | `vision.conf` 调低（0.25~0.3）、确认游戏画面 |
| `锁定占比 0%` 但有检测 | 选靶被挡 | `policy.fov_radius`↑、`top/bottom_mask`↓ |
| `锁定 100%` 但 `输出报告 0` | 控制器没输出 | 确认瞄准开了、`output.gain` 不是 0 |
| 开火判定全是 `off-target` | 准星进不了框 | `tracker.meas_noise`↓（8→5）、`fire.radius`↑ |
| 开火判定全是 `coasting` | 目标频繁丢 | `tracker.iou_thr`↓（0.35→0.25）、`coast_s`↑ |
| 开火判定全是 `already-fired` | 正常（single 模式一枪一目标） | — |

会话文件在 `out/telemetry/*.jsonl.gz`，可在**另一个会话**里用
`aim replay <文件> --summary` 读出误差 p50/p95、延迟、开火原因直方图。

---

## 6. 给新会话的开场提示词（直接复制，省 tokens）

```
项目在 ~/dma，是「采集卡 → ONNX 检测 → 卡尔曼跟踪 → 延迟补偿控制 → ESP32 HID」的实时瞄准系统。
先读 ~/dma/docs/HANDOVER.md（唯一权威交接文档），不要翻历史。
本机是中文运行版；~/dma-oss 是英文开源版，与 GitHub 同步，别混用。
默认模型 7-wa-v26s-320x（只有身体类，无头/无队友），协议 v2，固件已烧。
改参数只用 `aim config set 键 值`，一次改一个，然后用 `aim selftest --seconds 8` 的数据判断。
不要碰 output.gain（3.0）和 firmware/，除非我明确要求。
```

---

## 7. 文件地图

```
~/dma/
├── aim2                    统一入口脚本（aim 命令最终调它）
├── configs/settings.json   ★ 实际参数
├── config.json             v1 老配置（仅迁移用）
├── src/dma/                v2 源码（core/capture/perception/control/transport/engine/sim/tuning/telemetry/desktop）
├── firmware/esp32_hid/     ESP32-S3 固件 + 接线烧录说明
├── models/                 模型权重（不入 git）
├── out/telemetry/          会话录制（可回放）
├── out/logs/               JSONL 运行日志
└── docs/HANDOVER.md        ★ 本文件
```

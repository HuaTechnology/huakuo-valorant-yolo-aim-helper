// =============================================================================
//  esp32_hid.ino — 串口二进制帧 → 原生 USB HID 鼠标
//  目标平台: ESP32-S3 / ESP32-S2，Arduino-ESP32 core 3.x，TinyUSB 原生 HID
//
//  数据流（全程无阻塞、无队列堆积）:
//
//    主机 aim2 (Python)                    ESP32
//    ┌────────────────┐   921600 8N1  ┌────────────────────────────────────────┐
//    │ SerialLink     │ ─ USB CDC ───► │ rxTask     : 字节流 → v2 帧 → 分发      │
//    │ StreamParser   │                │   MOVE     → 累加器 (int32)             │
//    │ MotionPlanner  │                │   BUTTON   → 目标按键态 + 任务通知      │
//    │ decode_status  │ ◄── STATUS ─── │   PING     → 喂看门狗                   │
//    └────────────────┘                │ reportTask : 1000 Hz 取累加器 → HID     │
//                                      │ statusTask : 100 ms 遥测                │
//                                      └────────────────────────────────────────┘
//
//  三条硬约束（改动前必须先读）:
//
//   1) Mouse.* 只在 reportTask 里调用。RX 侧绝不直接碰 HID：USB 报告是共享资源，
//      两个任务交叉调用会让报告顺序错乱，表现为光标抖动、按键被吞。
//      MOVE 帧只做「累加」，不在串口回调里发 HID。
//
//   2) 位移不丢余数。单次 HID 报告单轴上限 ±127，超出部分留在累加器里拆到后续
//      报告里发；绝不做「截断即丢弃」——否则近目标时控制器的亚像素误差永远收敛
//      不到 0，会形成死区。
//
//   3) deadman 300 ms。任何合法帧都刷新看门狗；超时立刻松键 + 停止输出，这样
//      主机崩溃、USB 拔线、推理卡死都不会留下「按住左键不放」的粘滞状态。
//
//  线协议 v2（与 src/dma/transport/protocol.py 逐字节一致）:
//
//      off 0 : 0xA5                                     magic
//      off 1 : (2 << 4) | type                          version | type
//      off 2 : seq                                      序号，回绕
//      off 3 : len                                      payload 长度
//      off 4 : payload[len]
//      last  : CRC-8/ATM(poly 0x07, init 0, MSB-first)，覆盖 [0, 4+len)
//
//      1 MOVE   int16 LE dx, int16 LE dy
//      2 BUTTON uint8 mask (bit0 = 左键)
//      3 PING   uint32 LE counter
//      4 STATUS 设备→主机，struct "<IHHHHB" 共 13 字节（见 STATUS 说明）
//      5 CONFIG 保留：校验 CRC 后忽略，计入 unknown
//
//  解析器与主机 StreamParser 行为一致：找不到 0xA5 / len > 128 / 版本不符 /
//  CRC 不符 → 丢 1 字节后继续找，绝不清空整段（除「整段无 magic」外）。
// =============================================================================

#include <Arduino.h>
#include <USB.h>
#include <USBHIDMouse.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// TinyUSB 的 HID 端点就绪查询。core 没有在 sketch 的 include 路径里放 tusb.h，
// 但符号本身已经链进固件（USBHIDMouse 依赖它），所以直接声明即可：
//   tud_hid_n_ready(0) == true 表示「HID 接口 0 上有主机在轮询、端点可写」。
// 这是判断「Windows 到底有没有接上」的唯一可靠信号。
extern "C" bool tud_hid_n_ready(uint8_t instance);

// 可选：若框架带了 TinyUSB 头，就用 tud_mounted() 给 STATUS 上报真实的挂载状态。
#if defined(__has_include)
#  if __has_include("tusb.h")
#    include "tusb.h"
#    define FW_HAS_TINYUSB 1
#  endif
#endif
#ifndef FW_HAS_TINYUSB
#  define FW_HAS_TINYUSB 0
#endif

// 编译期自检：Hardware CDC and JTAG 模式下 TinyUSB 不会被初始化，HID 不会枚举。
#if defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 1)
#  warning "ARDUINO_USB_MODE=1 (Hardware CDC and JTAG) 会禁用 TinyUSB，USBHIDMouse 不会枚举；请改为 ARDUINO_USB_MODE=0"
#endif

// =============================================================================
// 1. 编译期常量（所有可调参数集中在这里，禁止散落到函数体）
// =============================================================================
namespace fw {

// ---- 串口 ---------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD      = 921600;  // 与 OutputCfg.baud 默认值一致（CDC 下被忽略）
constexpr int      SERIAL_RX_BUFSZ  = 2048;    // CDC 接收环缓: 921600 bps ≈ 92 kB/s → 22 ms 余量
constexpr uint32_t RX_POLL_MS       = 1;       // rxTask 空转轮询周期

// ---- HID 输出 -----------------------------------------------------------
constexpr uint32_t REPORT_HZ        = 1000;    // 报告任务节拍
constexpr int32_t  MAX_PER_REPORT   = 127;     // HID 单轴单次上限（int8）
constexpr int32_t  AXIS_CAP         = 4 * MAX_PER_REPORT;  // 累加器上限 508，与主机 planner 同值
constexpr uint32_t DEADMAN_MS       = 300;     // 无合法帧超时 → 松键 + 停止输出
constexpr uint32_t SPIN_ALIGN_US    = 250;     // 周期对齐自旋上限（微秒）

// ---- 协议 ---------------------------------------------------------------
constexpr uint8_t  PROTO_MAGIC      = 0xA5;
constexpr uint8_t  PROTO_VERSION    = 2;
constexpr uint8_t  T_MOVE           = 1;
constexpr uint8_t  T_BUTTON         = 2;
constexpr uint8_t  T_PING           = 3;
constexpr uint8_t  T_STATUS         = 4;
constexpr uint8_t  T_CONFIG         = 5;
constexpr uint16_t MAX_PAYLOAD      = 128;     // 主机同值：len > 128 视为失步
constexpr uint16_t FRAME_HDR        = 4;       // magic + ver|type + seq + len
constexpr uint16_t FRAME_MAX        = FRAME_HDR + MAX_PAYLOAD + 1;  // 133
constexpr uint16_t PARSER_BUF       = 168;     // > FRAME_MAX，留出多帧粘连的余量
constexpr uint32_t CRC_STORM_LIMIT  = 32;      // 连续 CRC 错 32 次 → 清空累加器
constexpr uint8_t  BTN_LEFT         = 0x01;

// ---- 遥测 ---------------------------------------------------------------
// 主机 protocol.decode_status 用 struct "<IHHHHB" 解 13 字节:
//   uptime u32 | rx u16 | crc u16 | drops u16 | report_hz u16 | flags u8
//                        4        2        2        2            2         1   = 13
// 与主机 protocol.STATUS_LEN == 13 严格一致；report_hz 用满 u16，1000 Hz 可如实上报。
// （历史兼容：早期主机用 "<IHHHBB" 12 字节 / hz 为 u8，把 STATUS_HZ_AS_U8 置 true 可回退，
//   仅用于对接旧固件/旧主机，正常构建保持 false。）
constexpr bool     STATUS_HZ_AS_U8  = false;
constexpr uint16_t STATUS_LEN_MAX   = 13;                       // 两种布局取大者
constexpr uint16_t STATUS_LEN       = STATUS_HZ_AS_U8 ? 12 : 13;
constexpr uint32_t STATUS_PERIOD_MS = 100;     // 主动上报周期
constexpr uint8_t  FLAG_DEADMAN     = 0x01;    // flags bit0
constexpr uint8_t  FLAG_USB_READY   = 0x02;    // flags bit1
constexpr uint8_t  FLAG_HID_STALLED = 0x04;    // flags bit2：有位移但一条都没送达

// ---- 任务布局 -----------------------------------------------------------
// ESP32-S3 双核：core0 跑 USB/TinyUSB 与解析，core1 独占报告任务，减少抖动。
constexpr BaseType_t  CORE_USB       = 0;
constexpr BaseType_t  CORE_REPORT    = 1;
constexpr UBaseType_t PRIO_PARSER    = 8;
constexpr UBaseType_t PRIO_REPORT    = 20;     // 高于 Arduino loopTask(1) 与 USB 任务
constexpr UBaseType_t PRIO_STATUS    = 3;
constexpr uint32_t    STACK_PARSER   = 4096;
constexpr uint32_t    STACK_REPORT   = 3072;
constexpr uint32_t    STACK_STATUS   = 3072;

// ---- 调试文本 -----------------------------------------------------------
// 上电横幅走同一条 CDC，是纯 ASCII、不含 0xA5；主机解析器遇到无 magic 的字节会
// 直接丢弃且不计 CRC 错，所以不会污染遥测。量产可置 0。
constexpr bool     FW_BANNER        = true;

}  // namespace fw

using namespace fw;

// =============================================================================
// 2. 全局设备对象（全文件唯一实例）
// =============================================================================
USBHIDMouse Mouse;   // core 3.x 提供的原生 USB HID 鼠标（复合设备里的 HID 接口）

// =============================================================================
// 3. 前向声明（.ino 由构建器生成原型，显式声明让顺序无歧义）
// =============================================================================
static void        rx_task(void *arg);
static void        report_task(void *arg);
static void        status_task(void *arg);
static inline uint8_t crc8_atm(const uint8_t *data, uint16_t n);
static void        parser_feed(uint8_t byte);
static void        parser_dispatch(uint8_t kind, const uint8_t *payload, uint16_t len);
static void        parser_drop_one();
static void        acc_add(int16_t dx, int16_t dy);
static void        acc_take(int32_t *out_x, int32_t *out_y);
static void        acc_clear(bool counted);
static void        buttons_set_target(uint8_t mask);
static void        buttons_apply();
static void        buttons_release_all();
static void        service_motion(int64_t now_us);
static void        send_status();
static void        send_frame(uint8_t kind, const uint8_t *payload, uint16_t len);
static bool        serial_up();
static bool        usb_mounted();

// =============================================================================
// 4. CRC-8/ATM
//    poly 0x07，init 0，不反射，xorout 0，MSB-first —— 与主机 crc8() 相同。
//    逐位实现（约 8 cycle/byte），最坏 92 kB/s → 不到 1% CPU，省掉 256B 查表 RAM。
// =============================================================================
static inline uint8_t crc8_atm(const uint8_t *data, uint16_t n) {
    uint8_t crc = 0x00;
    for (uint16_t i = 0; i < n; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

// =============================================================================
// 5. 跨任务共享状态
//    写者/读者一一对应，32 位对齐访存在 Xtensa 上是原子的，因此计数器用 volatile
//    即可；只有累加器是「读-改-写」，必须进临界区。
// =============================================================================
static portMUX_TYPE g_acc_mux       = portMUX_INITIALIZER_UNLOCKED;
static int32_t      g_acc_x         = 0;   // 待发位移（子帧余数就存在这里）
static int32_t      g_acc_y         = 0;

static volatile uint8_t g_btn_target  = 0; // RX 写入的目标按键态（bit0 左键）
static uint8_t          g_btn_applied = 0; // 报告任务已下发到 HID 的按键态（单写者）

static volatile int64_t g_last_rx_us  = 0; // 最近一个合法帧的时刻（喂看门狗）
static volatile bool    g_deadman     = false;
static volatile bool    g_usb_ready   = false;

static volatile uint32_t g_rx_frames      = 0;  // 合法帧计数
static volatile uint32_t g_crc_errors     = 0;  // CRC/长度/版本错计数（与主机同口径）
static volatile uint32_t g_queue_drops    = 0;  // 丢弃的位移量计数（溢出 / CRC 风暴 / deadman）
static volatile uint32_t g_crc_streak     = 0;  // 连续 CRC 错
static volatile uint32_t g_unknown_frames = 0;  // CONFIG 与未知 type（仅调试文本可见）
static volatile uint32_t g_ping_count     = 0;  // 最近一次 PING 的 counter
static volatile uint32_t g_hid_reports    = 0;  // 累计发出的 HID 报告（含按键变化）
static volatile uint16_t g_report_hz      = 0;  // 最近窗口折算的「已送达」报告率
static volatile uint32_t g_hid_stalls      = 0;  // Mouse.move() 未被接受的次数
static uint8_t           g_tx_seq         = 0;  // 设备侧发送序号

static TaskHandle_t g_task_report = nullptr;

// 解析器状态（只在 rxTask 里用，不需要锁）
static uint8_t  g_pbuf[PARSER_BUF];
static uint16_t g_plen = 0;

// =============================================================================
// 6. 串口辅助
// =============================================================================
// CDC 是否真的挂上了主机。未挂载时写 Serial 会阻塞到 tx timeout，遥测任务会被拖慢，
// 所以由调用方先判断。
static bool serial_up() {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT)
    return (bool)Serial;               // USBCDC / HWCDC：只有真正连接时才为 true
#else
    return true;                       // UART0 直连场景：始终可写
#endif
}

static bool hid_ready() {
    return tud_hid_n_ready(0);         // 主机在轮询 HID 接口 0 且端点可写
}

static bool usb_mounted() {
    return hid_ready();
}

// =============================================================================
// 7. 位移累加器
// =============================================================================
// RX 侧：只累加。上限 AXIS_CAP，超出即饱和——绝不让「链路卡一下」变成一次瞬移。
static void acc_add(int16_t dx, int16_t dy) {
    bool overflow = false;
    portENTER_CRITICAL(&g_acc_mux);
    g_acc_x += (int32_t)dx;
    g_acc_y += (int32_t)dy;
    if (g_acc_x > AXIS_CAP)  { g_acc_x = AXIS_CAP;  overflow = true; }
    if (g_acc_x < -AXIS_CAP) { g_acc_x = -AXIS_CAP; overflow = true; }
    if (g_acc_y > AXIS_CAP)  { g_acc_y = AXIS_CAP;  overflow = true; }
    if (g_acc_y < -AXIS_CAP) { g_acc_y = -AXIS_CAP; overflow = true; }
    portEXIT_CRITICAL(&g_acc_mux);
    if (overflow) {
        g_queue_drops++;               // 饱和丢弃的量对主机可见
    }
}

// 报告侧：取一个 ≤±127 的子帧，余数留在累加器里等下一次报告。
static void acc_take(int32_t *out_x, int32_t *out_y) {
    int32_t sx, sy;
    portENTER_CRITICAL(&g_acc_mux);
    sx = g_acc_x;
    sy = g_acc_y;
    if (sx > MAX_PER_REPORT)       sx = MAX_PER_REPORT;
    else if (sx < -MAX_PER_REPORT) sx = -MAX_PER_REPORT;
    if (sy > MAX_PER_REPORT)       sy = MAX_PER_REPORT;
    else if (sy < -MAX_PER_REPORT) sy = -MAX_PER_REPORT;
    g_acc_x -= sx;
    g_acc_y -= sy;
    portEXIT_CRITICAL(&g_acc_mux);
    *out_x = sx;
    *out_y = sy;
}

// 清空累加器。counted=true 时把丢弃量计入 queue_drops（主机能看到「有东西被丢了」）。
static void acc_clear(bool counted) {
    int32_t leftover_x, leftover_y;
    portENTER_CRITICAL(&g_acc_mux);
    leftover_x = g_acc_x;
    leftover_y = g_acc_y;
    g_acc_x = 0;
    g_acc_y = 0;
    portEXIT_CRITICAL(&g_acc_mux);
    if (counted && (leftover_x || leftover_y)) {
        // 用「报告数」口径记账，避免 500 像素位移被算成 1 次丢弃而失去可比性
        uint32_t units = (uint32_t)(abs(leftover_x) + abs(leftover_y) + MAX_PER_REPORT - 1) / MAX_PER_REPORT;
        g_queue_drops += units;
    }
}

// =============================================================================
// 8. 按键
// =============================================================================
// RX 侧：只写「目标态」，并立刻唤醒报告任务。HID 调用留给报告任务 —— 见文件头约束 1。
static void buttons_set_target(uint8_t mask) {
    uint8_t want = (uint8_t)(mask & BTN_LEFT);
    if (want == g_btn_target) return;              // 无变化不打扰报告任务
    g_btn_target = want;
    if (g_task_report != nullptr) {
        xTaskNotifyGive(g_task_report);            // 报告任务在等周期时被立即唤醒
    }
}

// 报告侧：把目标态落实到 HID。同一任务内串行执行，press/release 不会与 move 交叉。
static void buttons_apply() {
    if (g_deadman) return;                         // deadman 期间禁止任何按键动作
    uint8_t want = g_btn_target;
    if (want == g_btn_applied) return;
    if (want & BTN_LEFT) {
        Mouse.press(MOUSE_LEFT);
    } else {
        Mouse.release(MOUSE_LEFT);
    }
    g_btn_applied = want;
    g_hid_reports++;
}

// 幂等松键：deadman 触发、链路恢复、出错路径都走这里，杜绝「按键粘滞」。
static void buttons_release_all() {
    if (g_btn_applied != 0) {
        Mouse.release(MOUSE_LEFT);
        g_btn_applied = 0;
    }
    g_btn_target = 0;                              // 丢掉可能残留的「按下」意图
}

// =============================================================================
// 9. 帧解析（等价于主机 StreamParser，含重同步）
// =============================================================================
// CRC/长度/版本错：丢 1 字节继续找，并与主机一样计入 crc_errors。
// 连续 CRC_STORM_LIMIT 次仍失败 → 认为链路已脏，清空累加器（避免把噪声当位移）。
static void parser_drop_one() {
    if (g_plen > 0) {
        g_plen--;
        if (g_plen) {
            memmove(g_pbuf, g_pbuf + 1, g_plen);
        }
    }
    g_crc_errors++;
    if (++g_crc_streak >= CRC_STORM_LIMIT) {
        g_crc_streak = 0;
        acc_clear(true);
    }
}

static void parser_feed(uint8_t byte) {
    if (g_plen >= PARSER_BUF) {                    // 理论上不可达（单帧 ≤133），纯保险
        parser_drop_one();
    }
    g_pbuf[g_plen++] = byte;

    for (;;) {
        if (g_plen == 0) {
            return;
        }
        // 1) 找 magic。整段都没有 → 全部是垃圾，直接清空（与主机 find(MAGIC) < 0 一致）
        uint16_t start = 0;
        while (start < g_plen && g_pbuf[start] != PROTO_MAGIC) {
            ++start;
        }
        if (start == g_plen) {
            g_plen = 0;
            return;
        }
        if (start > 0) {
            g_plen -= start;
            memmove(g_pbuf, g_pbuf + start, g_plen);
        }

        // 2) 至少要有 magic+ver/type+seq+len+crc 才谈得上判断
        if (g_plen < FRAME_HDR + 1) {
            return;                                // 等更多字节
        }

        // 3) 长度合法性：> 128 视为失步，丢 1 字节重新找（与主机同）
        uint16_t payload_len = g_pbuf[3];
        if (payload_len > MAX_PAYLOAD) {
            parser_drop_one();
            continue;
        }
        uint16_t total = (uint16_t)(FRAME_HDR + payload_len + 1);
        if (g_plen < total) {
            return;                                // 半帧，等后续字节
        }

        // 4) 版本 + CRC 校验。任一不符都只丢 1 字节，让后续字节有机会重新成帧
        uint8_t version = (uint8_t)(g_pbuf[1] >> 4);
        if (version != PROTO_VERSION || crc8_atm(g_pbuf, (uint16_t)(total - 1)) != g_pbuf[total - 1]) {
            parser_drop_one();
            continue;
        }

        // 5) 成帧：分发，然后把缓冲前移
        parser_dispatch((uint8_t)(g_pbuf[1] & 0x0F), g_pbuf + FRAME_HDR, payload_len);
        g_plen -= total;
        if (g_plen) {
            memmove(g_pbuf, g_pbuf + total, g_plen);
        }
        // 继续尝试解析粘在后面的下一帧
    }
}

static void parser_dispatch(uint8_t kind, const uint8_t *payload, uint16_t len) {
    g_rx_frames++;
    g_crc_streak = 0;
    g_last_rx_us = esp_timer_get_time();           // 任何合法帧都喂看门狗
    g_deadman = false;

    switch (kind) {
        case T_MOVE: {
            if (len < 4) { g_unknown_frames++; return; }
            int16_t dx = (int16_t)(uint16_t)((uint16_t)payload[0] | ((uint16_t)payload[1] << 8));
            int16_t dy = (int16_t)(uint16_t)((uint16_t)payload[2] | ((uint16_t)payload[3] << 8));
            acc_add(dx, dy);                       // 只累加，绝不在这里发 HID
            break;
        }
        case T_BUTTON: {
            if (len < 1) { g_unknown_frames++; return; }
            buttons_set_target(payload[0]);
            break;
        }
        case T_PING: {
            if (len < 4) { g_unknown_frames++; return; }
            g_ping_count = (uint32_t)payload[0] | ((uint32_t)payload[1] << 8) |
                           ((uint32_t)payload[2] << 16) | ((uint32_t)payload[3] << 24);
            break;                                 // PING 只需喂看门狗，无回包
        }
        case T_CONFIG:
        default:
            // 保留/未知类型：CRC 已通过，语义忽略，仅计数（与主机「忽略但计入」一致）
            g_unknown_frames++;
            break;
    }
}

// =============================================================================
// 10. 发送侧（STATUS）
// =============================================================================
static void send_frame(uint8_t kind, const uint8_t *payload, uint16_t len) {
    if (len > MAX_PAYLOAD) {
        return;
    }
    if (!serial_up()) {
        return;                                    // 主机没在听：不发，避免写阻塞
    }
    uint8_t frame[FRAME_MAX];
    frame[0] = PROTO_MAGIC;
    frame[1] = (uint8_t)((PROTO_VERSION << 4) | (kind & 0x0F));
    frame[2] = g_tx_seq++;
    frame[3] = (uint8_t)len;
    if (len) {
        memcpy(frame + FRAME_HDR, payload, len);
    }
    frame[FRAME_HDR + len] = crc8_atm(frame, (uint16_t)(FRAME_HDR + len));
    Serial.write(frame, (size_t)(FRAME_HDR + len + 1));
}

static inline uint16_t sat_u16(uint32_t v) {
    return (uint16_t)(v > 0xFFFFu ? 0xFFFFu : v);
}

static void send_status() {
    uint8_t  p[STATUS_LEN_MAX];
    uint32_t uptime_ms = (uint32_t)(esp_timer_get_time() / 1000);
    uint16_t rx        = sat_u16(g_rx_frames);
    uint16_t crc_err   = sat_u16(g_crc_errors);
    uint16_t drops     = sat_u16(g_queue_drops);
    uint8_t  flags     = 0;
    if (g_deadman)  flags |= FLAG_DEADMAN;
    if (g_usb_ready) flags |= FLAG_USB_READY;
    if (g_hid_stalls > 0 && g_hid_reports == 0) flags |= FLAG_HID_STALLED;

    // 手写小端，不依赖 struct 打包：协议是字节序契约，不是编译器契约
    p[0] = (uint8_t)(uptime_ms);
    p[1] = (uint8_t)(uptime_ms >> 8);
    p[2] = (uint8_t)(uptime_ms >> 16);
    p[3] = (uint8_t)(uptime_ms >> 24);
    p[4] = (uint8_t)(rx);
    p[5] = (uint8_t)(rx >> 8);
    p[6] = (uint8_t)(crc_err);
    p[7] = (uint8_t)(crc_err >> 8);
    p[8] = (uint8_t)(drops);
    p[9] = (uint8_t)(drops >> 8);

    if (STATUS_HZ_AS_U8) {
        // 旧 12 字节布局（"<IHHHBB"）：hz 只有一个字节，会饱和到 255
        p[10] = (uint8_t)(g_report_hz > 255 ? 255 : g_report_hz);
        p[11] = flags;
    } else {
        // 现行 13 字节布局（"<IHHHHB"）：hz 为 u16 LE，1000 Hz 如实上报
        p[10] = (uint8_t)(g_report_hz);
        p[11] = (uint8_t)(g_report_hz >> 8);
        p[12] = flags;
    }
    send_frame(T_STATUS, p, STATUS_LEN);
}

// =============================================================================
// 11. 任务：串口解析
// =============================================================================
// 用轮询而不是 onReceive 回调，是为了把解析全部留在本任务上下文：
// 回调里做 memmove + 分发会把 ISR/事件任务周期拖长，且难以保证与 HID 的时序关系。
// 921600 bps 下 1 ms 最多 92 字节，而 CDC 环缓 2048 字节 → 20 ms 以上的余量。
static void rx_task(void *arg) {
    (void)arg;
    for (;;) {
        int avail = Serial.available();
        if (avail <= 0) {
            vTaskDelay(pdMS_TO_TICKS(RX_POLL_MS));
            continue;
        }
        for (int i = 0; i < avail; ++i) {
            int b = Serial.read();
            if (b < 0) {
                break;
            }
            parser_feed((uint8_t)b);
        }
    }
}

// =============================================================================
// 12. 任务：HID 报告（1000 Hz，唯一调用 Mouse.* 的地方）
// =============================================================================
// 用「截止时刻 + 可被按键通知打断的等待」实现 vTaskDelayUntil 的定速语义，
// 同时让 BUTTON 帧的响应延迟从「最长 1 个周期」降到「微秒级」：
//   - ulTaskNotifyTake 被 buttons_set_target() 唤醒 → 立刻 apply，然后继续等周期；
//   - 周期误差靠最后 SPIN_ALIGN_US 微秒自旋对齐，避免 tick 量化成 1~2 ms 抖动。
static void report_task(void *arg) {
    (void)arg;
    const int64_t period_us = 1000000 / REPORT_HZ;
    int64_t next_us = esp_timer_get_time();

    for (;;) {
        buttons_apply();                           // 任何唤醒都先处理按键（优先级高于位移）

        int64_t now_us = esp_timer_get_time();
        if (now_us < next_us) {
            int64_t wait_us = next_us - now_us;
            if (wait_us > (int64_t)SPIN_ALIGN_US) {
                uint32_t ms = (uint32_t)((wait_us - SPIN_ALIGN_US + 999) / 1000);
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ms ? ms : 1));
                continue;                          // 醒来重新判断：可能只是按键通知
            }
            while (esp_timer_get_time() < next_us) {
                // 短自旋对齐（≤250 µs），让报告时刻贴近名义周期
            }
        }

        service_motion(next_us);

        next_us += period_us;
        int64_t after_us = esp_timer_get_time();
        if (next_us <= after_us) {
            // 被更高优先级任务抢占超过一个周期：重新对时，绝不「补发」爆发式报告
            next_us = after_us + period_us;
        }
    }
}

// 一次报告周期该做的事：deadman 判定 → 取子帧位移 → 发 HID。
static void service_motion(int64_t now_us) {
    // --- deadman：超时即松键并停止输出 ---
    if ((now_us - g_last_rx_us) > (int64_t)DEADMAN_MS * 1000) {
        if (!g_deadman) {
            g_deadman = true;
            buttons_release_all();                 // 关键：不让按键粘住
            acc_clear(true);                       // 陈旧位移作废
        }
        return;                                    // 停止输出
    }
    // 走到这里说明链路存活（dispatch 收到合法帧时通常已先清掉）
    g_deadman = false;

    // --- 位移：取一个 ≤±127 的子帧，余数留在累加器 ---
    int32_t dx = 0, dy = 0;
    acc_take(&dx, &dy);
    if (dx != 0 || dy != 0) {
        // 只有端点就绪才发；否则把位移放回累加器。
        // 这样「主机不在」不会被伪装成「一切正常」：report_hz 保持 0、
        // hid_stalls 持续增长、flags 的 HID_STALLED 位置起 —— 一眼能看出来。
        if (hid_ready()) {
            Mouse.move((int8_t)dx, (int8_t)dy, 0);
            g_hid_reports++;
        } else {
            acc_add((int16_t)dx, (int16_t)dy);
            g_hid_stalls++;
        }
    }
}

// =============================================================================
// 13. 任务：遥测（100 ms）
// =============================================================================
static void status_task(void *arg) {
    (void)arg;
    uint32_t last_reports = 0;
    uint32_t last_ms      = (uint32_t)(esp_timer_get_time() / 1000);

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(STATUS_PERIOD_MS));

        uint32_t now_ms  = (uint32_t)(esp_timer_get_time() / 1000);
        uint32_t reports = g_hid_reports;
        uint32_t dt_ms   = now_ms - last_ms;
        if (dt_ms == 0) {
            dt_ms = 1;
        }
        uint32_t hz = (uint32_t)(((uint64_t)(reports - last_reports) * 1000u) / dt_ms);
        last_reports = reports;
        last_ms      = now_ms;
        g_report_hz  = (uint16_t)(hz > 0xFFFFu ? 0xFFFFu : hz);

        g_usb_ready = usb_mounted();
        send_status();
    }
}

// =============================================================================
// 14. 生命周期
// =============================================================================
void setup() {
    // --- 串口：先设环缓再 begin（core 3.x 要求） ---
    Serial.setRxBufferSize(SERIAL_RX_BUFSZ);
    Serial.begin(SERIAL_BAUD);

    // --- USB 设备栈 + HID 接口 ---
    // 顺序与 core 3.x 官方 USBHIDMouse 示例一致：先起 USB，再注册 HID 接口。
    USB.begin();
    Mouse.begin();                                  // core 3.x 允许在 USB.begin() 之后添加接口
    g_usb_ready = usb_mounted();

    g_last_rx_us = esp_timer_get_time();            // 从上电起算看门狗，300 ms 后才可能进 deadman
    g_acc_x = 0;
    g_acc_y = 0;
    g_btn_target = 0;
    g_btn_applied = 0;

    if (FW_BANNER && serial_up()) {
        Serial.print("\n[esp32-hid] v2 proto, ");
        Serial.print((unsigned)REPORT_HZ);
        Serial.print(" Hz, deadman ");
        Serial.print((unsigned)DEADMAN_MS);
        Serial.println(" ms");
    }

    // --- 三个任务 ---
    TaskHandle_t h;

    h = nullptr;
    if (xTaskCreatePinnedToCore(rx_task, "hid_rx", STACK_PARSER, nullptr,
                                PRIO_PARSER, &h, CORE_USB) != pdPASS) {
        if (serial_up()) Serial.println("[esp32-hid] FATAL: rx_task 创建失败");
    }

    h = nullptr;
    if (xTaskCreatePinnedToCore(report_task, "hid_report", STACK_REPORT, nullptr,
                                PRIO_REPORT, &g_task_report, CORE_REPORT) != pdPASS) {
        g_task_report = nullptr;
        if (serial_up()) Serial.println("[esp32-hid] FATAL: report_task 创建失败");
    }

    h = nullptr;
    if (xTaskCreatePinnedToCore(status_task, "hid_status", STACK_STATUS, nullptr,
                                PRIO_STATUS, &h, CORE_USB) != pdPASS) {
        if (serial_up()) Serial.println("[esp32-hid] FATAL: status_task 创建失败");
    }
}

// loop() 不承担任何实时职责：所有时序都在上面三个任务里。
void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}

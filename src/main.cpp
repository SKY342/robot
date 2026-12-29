/* ============================================================================
 *  轮足机器人 · 舵机调试台
 *
 *  ⚠ 这是 ESP32-S3 固件，必须用 PlatformIO 构建：
 *        pio run
 *    或者 VSCode 里 Ctrl+Shift+B（已配好 .vscode/tasks.json）
 *
 *    不要用 C/C++ 扩展的 "gcc 编译当前文件" —— 那是 Windows 本机 x86 编译器，
 *    既没有 xtensa 工具链也没有 ESP-IDF 头文件，编不出能烧的固件。
 * ========================================================================== */

#if !defined(ESP_PLATFORM)
#error "这是 ESP32 固件，请用 PlatformIO 构建：pio run（不要用 gcc 直接编译 main.c）"
#endif

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_log.h"

#include "console_io.h"
#include "servo_bus.h"
#include "servo_cal.h"
#include "servo_core.h"
#include "leg_cal.h"
#include "ble_link.h"
#include "ble_serial.h"
#include "ble_cmd.h"
#include "leg_motion.h"
#include "app_menu.h"
#include "jump_lab.h"

/* ============================================================
 *  ★ 2026-12-26：入口切换（本次新增）
 *    1 = 旧舵机调试台（app_run）—— 原样保留
 *    2 = 2804 FOC 双电机台架测试（lib/example/foc_bench.cpp 的 foc_bench_run）
 *        编码器自检 → motor_torque 0.10 ×1.5s → motor_speed 2.0rad/s ×8s → 停输出
 * ============================================================ */
#define APP_ROLE   1

/* 定义在 lib/example/foc_bench.cpp（同为 C++，不加 extern "C"） */
void foc_bench_run(void);

/* ============================================================
 *  ★ 一键切换：上电跑哪一页
 *
 *    0 = 跳跃实验台（单舵机台架，当前在用）
 *    1 = 旧调试台 app_run（代码全部保留，切换只需要改这一个数字）
 * ============================================================ */
#define USE_OLD_DEBUG_UI   1

/* ============================================================
 *  蓝牙 → 串口输入 桥接
 *
 *  把手机发来的字符塞进 console_io 的按键队列，
 *  这样**手机连上就能操作同一套菜单**（双通道并存：
 *  串口和蓝牙谁发都能用，同一个队列先到先处理）。
 *
 *  ⚠ 这个回调在 BLE 任务上下文执行，只做入队，不做慢操作。
 * ============================================================ */
/* ============================================================
 *  蓝牙 -> 指令层
 *
 *  ★ 2026-12-02 改：不再把 App 字节直接灌进 console 菜单队列。
 *    旧做法是「手机也能操作调试菜单」，但 App 发 "H 120" 会被拆成
 *    h/e/空格/1/2/0 逐个当按键，菜单立刻乱掉。
 *
 *    现在：
 *      - 收字节 -> 攒成「整行」-> 交给 ble_cmd_handle_line
 *      - 以 T 开头的行由 ble_cmd 转给 console（终端调试台仍能复用菜单）
 *
 *  ⚠ 回调在 BLE 任务上下文，只做攒行 + 轻量分发，不做慢操作。
 * ============================================================ */
#if USE_OLD_DEBUG_UI
static char   s_line_buf[160];
static int    s_line_len = 0;

static void on_ble_data(const char *data, int len)
{
    if (!data || len <= 0) return;

    for (int i = 0; i < len; i++) {
        char c = data[i];

        if (c == '\r' || c == '\n') {
            if (s_line_len > 0) {
                s_line_buf[s_line_len] = 0;
                ble_cmd_handle_line(s_line_buf);
                s_line_len = 0;
            }
            continue;
        }

        if (s_line_len < (int)sizeof(s_line_buf) - 1) {
            s_line_buf[s_line_len++] = c;
        } else {
            /* 行太长：丢弃并清空，等下一个换行重新开始 */
            s_line_len = 0;
        }
    }
}

#endif  /* USE_OLD_DEBUG_UI：下面是旧台的看门狗任务 */

#if USE_OLD_DEBUG_UI
/* ============================================================
 *  心跳看门狗
 *
 *  BLE 连接后，如果 App 300ms 没发 V/H（比如卡死、后台被系统杀掉、
 *  走出蓝牙范围），应该让机器人停下来。
 *
 *  ⚠ 当前固件还没有「运动执行层」（电机/轮子还没接），
 *     所以这里只做**检测 + 打印**，等运动层接上后在这里调停车。
 * ============================================================ */
#define CMD_TIMEOUT_MS   300
#define WDT_PERIOD_MS    50

/* 看门狗：BLE 连着但 300ms 没收到 V/H -> 已经由 ble_cmd 内部把速度清零，
 * 这里只负责在串口上打印告警（真正的停车逻辑在 ble_cmd_status_task 里）。 */
static void cmd_watchdog_task(void *arg)
{
    (void)arg;
    bool warned = false;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(WDT_PERIOD_MS));

        if (!ble_link_is_connected()) { warned = false; continue; }

        bool alive = (ble_cmd_get_mode() == 0) ? ble_cmd_link_alive(CMD_TIMEOUT_MS) : true;

        if (!alive && !warned) {
            printf("[看门狗] 已 %d ms 没收到 V 指令，速度已归零\n", CMD_TIMEOUT_MS);
            warned = true;
        } else if (alive && warned) {
            warned = false;
        }
    }
}

#endif  /* USE_OLD_DEBUG_UI */

/* ⚠ 必须是 extern "C"：ESP-IDF 的启动代码（app_startup.c，C 语言）按 C 符号 `app_main` 调用。
 *    本文件是 .cpp，不加 extern "C" 会被 C++ 改名成 _Z8app_mainv → 链接时报
 *    "undefined reference to app_main"。 */
extern "C" void app_main(void)
{
    /* ---------- 2026-12-28 公共初始化：蓝牙常开 + 蓝牙串口 ---------- */
    console_init();
    /* ★ 2026-12-29：NimBLE 的 INFO 日志（"GATT procedure initiated: notify; att_handle=..."）
     * 每条 FFE3 通知都打一条 → 走 stdout → 被串口镜像 FFE3 再发出去 → 又触发通知 → 自激死循环刷屏。
     * 把 NimBLE 的日志级别降到 WARN，INFO 全部静音。 */
    esp_log_level_set("NimBLE", ESP_LOG_WARN);
    printf("\n[boot] reset reason=%d (1=poweron 3=sw 4=panic 5=intwdt 6=taskwdt 7=wdt 9=brownout 10=sdio 11=usb)\n",
           (int)esp_reset_reason());              /* stdout 无缓冲 + 按键任务（console_inject 依赖它） */
    ble_link_init();             /* NimBLE：WheelFoot_Servo，服务 FFE0 */
    ble_serial_init();           /* ★ FFE3/FFE4 蓝牙串口透传 + stdout 镜像 */

#if APP_ROLE == 2
    /* ===== FOC 双电机台架入口：上电自动开跑 ===== */
    foc_bench_run();
#else
    servo_bus_init();            /* UART2: GPIO11 TX（经1k）/ GPIO12 RX, 115200（2026-12-22 新板） */

#if USE_OLD_DEBUG_UI   /* ======== 旧调试台(app_run)的初始化 ======== */
    servo_cal_init();            /* NVS：调试程序标定（水平/竖直角、上电角度） */
    leg_cal_init();              /* NVS：腿部标定（零位/限位/方向/修正），命名空间 legcal */

    vTaskDelay(pdMS_TO_TICKS(200));

    /* ★ 2026-12-11：开机自检与设置**全部去掉**（按你的要求）。
     *   不再下发 PMOD1、不再归位、不再写启动位(PCSD)。
     *   上电后舵机保持自己 EEPROM 里记录的上电位置，所有动作由主菜单人工触发：
     *     [1] 调零（p 设上电自启位）  [2] 回0位  [3] 模式设定  [4] 跳跃测试 */
    printf("[开机] 无自检 / 无归位 / 无设置：舵机按自己记录的上电位置待机\n");
    /* 运动层：读回两条腿实际姿态，对齐内部缓存（不动作） */
    if (!leg_motion_init()) {
        printf("[运动层] 警告：有舵机读不回位置，腿高/回零会失败\n");
    }

    /* ★ 2026-12-28：ble_link_init() 已挪到公共初始化（蓝牙常开） */
    ble_link_set_rx_callback(on_ble_data);   /* FFE1 手机发来的整行 -> ble_cmd 指令协议 */
    /* ★ v2: 断连回调（之前 ble_cmd_on_disconnect 从未被调用）+ 阻塞动作 worker */
    ble_link_set_disconnect_callback(ble_cmd_on_disconnect);
    ble_cmd_worker_start();

    xTaskCreate(cmd_watchdog_task, "cmdwdt",  3072, NULL, 3, NULL);
    xTaskCreate(ble_cmd_status_task, "bletx", 4096, NULL, 2, NULL);
#endif  /* ============================ 旧调试台初始化结束 ============================ */

    /* ★ 入口也受同一个宏控制 —— 之前这里是无条件 jump_lab_run()，
     *   所以把宏改成 1 只切了初始化、页面还是新的，等于没切。
     *   现在 A/B 两套（初始化 + 主循环）由同一个数字一起切。 */
#if USE_OLD_DEBUG_UI
    app_run();                   /* 旧调试台主循环，永不返回 */
#else
    jump_lab_run();              /* 跳跃实验台主循环，永不返回 */
#endif
#endif  /* APP_ROLE != 2 */
}

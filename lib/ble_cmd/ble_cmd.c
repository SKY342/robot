/* ============================================================
 *  BLE 指令层（实现）
 *
 *  协议见 md/BLE控制协议_v2.md（2026-12-16 v2 改造）
 *
 *  设计要点：
 *    1. V / H / L / S / J / R / M / Q / T 九个指令（v2 新增 L）
 *    2. V 必须 20Hz 持续发，超时 300ms 自动停车
 *    3. 应答走通知（FFE2），不阻塞控制流
 *    4. T 开头的行转发给 console（复用调试菜单）
 * ============================================================ */

#include "ble_cmd.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <ctype.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "ble_link.h"
#include "console_io.h"
#include "leg_motion.h"
#include "drive.h"      /* ★ 2026-12-20 合并：V/S 接到底盘电机 */

/* ---------------- 常量 ---------------- */
#define CMD_TIMEOUT_MS    300     /* V/H 超时就停车 */
#define STATUS_PERIOD_MS  200     /* 状态帧 5Hz */
#define DEADZONE          80      /* 摇杆死区 */

/* ---------------- 状态 ---------------- */

static int      s_mode = 0;              /* 0=平衡，1=腿部独立 */
static int      s_vx = 0, s_wz = 0;      /* 当前速度（−1000~1000） */
static int64_t  s_last_v_us = 0;
static int64_t  s_last_h_us = 0;
static int      s_fault = 0;
static bool     s_jump_busy = false;

/* ---------------- v2 (C9): 异步动作 worker ----------------
 * GATT 写回调绝不能再跑慢动作（H 要 ~1s，会卡死 20Hz 的 V 流）。
 * 回调里只写"最新目标"并唤醒 worker；真正的 leg_motion_* 由 worker 做。
 * H / L 是"最新值覆盖旧值"的邮箱语义；R 是单次动作标志。 */
static TaskHandle_t s_worker = NULL;
static volatile int  s_want_h = -1;      /* mm; -1 = 无待办 */
static volatile int  s_want_l[2] = {0, 0};
static volatile bool s_want_l_valid = false;
static volatile bool s_want_r = false;

/* ---------------- 小工具 ---------------- */

static void reply(const char *fmt, ...)
{
    /* 简单可变参数 -> ble_link_send */
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    ble_link_send(buf);
}

static void fault(int code)
{
    s_fault = code;
}

/* 解析一个十进制整数，失败返回 false */
static bool parse_int(const char *s, int *out)
{
    if (!s || !*s) return false;
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (end == s) return false;
    while (end && *end == ' ') end++;
    if (end && *end != '\0') return false;
    *out = (int)v;
    return true;
}

/* ---------------- 各指令处理 ---------------- */

static void do_V(const char *arg)
{
    if (s_mode != 0) {
        /* ★ v2 (C6)：M1 下 V **不再有腿角含义**（腿角改走 L 指令）。
         *   直接忽略、不置 fault —— 否则看门狗会误报 fault3。 */
        return;
    }

    /* 平衡模式：正常速度 */
    int v = 0, w = 0;
    char a[32] = {0}, b[32] = {0};
    if (sscanf(arg, "%31s %31s", a, b) != 2) { fault(12); reply("E 12 V 需要两个参数"); return; }
    if (!parse_int(a, &v) || !parse_int(b, &w)) { fault(12); reply("E 12 V 参数不是整数"); return; }

    /* 死区 */
    if (v > -DEADZONE && v < DEADZONE) v = 0;
    if (w > -DEADZONE && w < DEADZONE) w = 0;

    if (v < -1000) v = -1000;
    if (v >  1000) v =  1000;
    if (w < -1000) w = -1000;
    if (w >  1000) w =  1000;

    s_vx = v;
    s_wz = w;
    s_last_v_us = esp_timer_get_time();
    fault(0);

    /* ★ 2026-12-20 合并：V 接到 2804 双电机（drive 层负责 V→左右轮 rad/s + 斜坡）。
     *   真正的 PWM 由 1ms FOC 任务周期下发 motor_speed_set_target()。 */
    drive_set_cmd(s_vx, s_wz);
}

static void do_H(const char *arg)
{
    int h = 0;
    if (!parse_int(arg, &h)) { fault(12); reply("E 12 H 参数不是整数"); return; }
    /* ★ v2 (C7)：实际下限是 60（leg_motion 的 LEG_MOTION_H_MIN） */
    if (h < 60 || h > 200) {
        fault(10);
        reply("E 10 腿高超出范围(60~200)");
        return;
    }

    s_last_h_us = esp_timer_get_time();
    s_want_h = h;                      /* 最新值覆盖旧值 */
    if (s_worker) xTaskNotifyGive(s_worker);
    /* 不在这里 reply：做完之后 worker 回 "A H <mm>" */
}

static void do_S(void)
{
    s_vx = 0;
    s_wz = 0;
    s_last_v_us = 0;
    /* ★ v2 (C5)：急停也要中止正在跑的跳跃 */
    leg_motion_jump_abort();
    /* ★ 2026-12-20 合并：急停 -> 电机目标清零（斜坡停） */
    drive_stop();
    reply("A S");
}

static void do_R(void)
{
    /* 动作由 worker 执行（C9）；做完回 "A R" 或 "E 5 ..." */
    s_want_r = true;
    if (s_worker) xTaskNotifyGive(s_worker);
}

/* 跳跃执行任务：整个流程 3~5 秒（含两次模式切换各 450ms），
 * **必须开独立任务**，否则会阻塞 BLE 回调 / 状态帧。
 * 用队列传参，保证同时只有一个跳跃在跑。 */
static void jump_task(void *arg)
{
    (void)arg;

    leg_m_ret_t r = leg_motion_jump();

    if (r == LEG_M_OK) {
        reply("A J");
    } else if (r == LEG_M_ERR_ABORT) {
        /* 被 S 急停中止：do_S 已经回了 A S，这里不要再报 E 20 */
        printf("[BLE] 跳跃被急停中止\n");
    } else {
        reply("E 20 跳跃失败：%s", leg_m_err_name(r));
    }

    s_jump_busy = false;
    vTaskDelete(NULL);   /* 一次性任务，跑完自删 */
}

static void do_J(void)
{
    if (s_jump_busy) { reply("E 13 跳跃进行中"); return; }

    /* ★ 合并：起跳前先把轮速目标清零（不允许边行驶边跳） */
    s_vx = 0;
    s_wz = 0;
    s_last_v_us = 0;
    drive_stop();

    s_jump_busy = true;
    /* 栈 4096 足够（leg_motion_jump 内部最多调 servo_burst，不深） */
    if (xTaskCreate(jump_task, "jump", 4096, NULL, 4, NULL) != pdPASS) {
        s_jump_busy = false;
        reply("E 21 任务创建失败");
        return;
    }
    /* ★ v2：**不再先回 A J**（以前会发两条 A J）。
     *   只有 jump_task 结束时才回一次 A J / E 20。 */
}

static void do_M(const char *arg)
{
    if (!arg || !*arg) { reply("M %d", s_mode); return; }

    int m = 0;
    if (!parse_int(arg, &m)) { fault(12); reply("E 12 M 参数错误"); return; }
    if (m != 0 && m != 1) { fault(12); reply("E 12 M 只能是 0 或 1"); return; }

    if (m == 1) {
        /* ★ v2 (C4)：进独立模式清速度（否则看门狗会误报 fault3） */
        s_vx = 0;
        s_wz = 0;
        s_last_v_us = 0;
        drive_stop();   /* ★ 合并：进腿部独立模式前先停轮 */
    }
    s_mode = m;
    reply("M %d", s_mode);
}

/* ★ v2 (C6) 新增：L <l> <r> —— 仅 M1 独立模式下的左右腿角
 *   l/r ∈ −1000~1000 → −130°~+130°（×0.13°/单位，沿用原 M1 的换算）
 *   正 = 腿向下伸，负 = 向上收；左 = 腿0(舵机1,2)，右 = 腿1(舵机3,4)
 *   语义沿用原实现：set_leg_angles(leg, fa, fa)（同腿两舵机同值）。 */
static void do_L(const char *arg)
{
    if (s_mode != 1) { fault(12); reply("E 12 L 只在 M1 独立模式有效"); return; }

    int l = 0, r = 0;
    char a[32] = {0}, b[32] = {0};
    if (sscanf(arg, "%31s %31s", a, b) != 2) { fault(12); reply("E 12 L 需要两个参数"); return; }
    if (!parse_int(a, &l) || !parse_int(b, &r)) { fault(12); reply("E 12 L 参数不是整数"); return; }

    if (l < -1000) l = -1000;
    if (l >  1000) l =  1000;
    if (r < -1000) r = -1000;
    if (r >  1000) r =  1000;

    s_want_l[0] = l;
    s_want_l[1] = r;
    s_want_l_valid = true;
    if (s_worker) xTaskNotifyGive(s_worker);
}

/* ★ 2026-12-28：T <text> 的转义解码（\r \n \t \\） */
static void inject_escaped(const char *s)
{
    char buf[160];
    int n = 0;

    for (; *s && n < (int)sizeof(buf) - 1; s++) {
        if (*s == '\\' && s[1]) {
            s++;
            if (*s == 'r') buf[n++] = '\r';
            else if (*s == 'n') buf[n++] = '\n';
            else if (*s == 't') buf[n++] = '\t';
            else if (*s == '\\') buf[n++] = '\\';
            else {
                if (n < (int)sizeof(buf) - 2) buf[n++] = '\\';
                buf[n++] = *s;
            }
        } else {
            buf[n++] = *s;
        }
    }
    buf[n] = '\0';
    console_inject(buf);
}

/* ---------------- 分发 ---------------- */

void ble_cmd_handle_line(const char *line)
{
    if (!line || !*line) return;

    /* 跳过前导空格 */
    while (*line == ' ' || *line == '\t') line++;

    char cmd = (char)toupper((unsigned char)line[0]);
    const char *arg = line + 1;
    while (*arg == ' ' || *arg == '\t') arg++;

    switch (cmd) {
    case 'V': do_V(arg); break;
    case 'H': do_H(arg); break;
    case 'L': do_L(arg); break;   /* ★ v2 新增 */
    case 'S': do_S();    break;
    case 'R': do_R();    break;
    case 'J': do_J();    break;
    case 'M': do_M(arg); break;
    case 'Q': {
        /* 心跳：直接回一帧状态
         * ★ v2 (C3)：**不再刷新 s_last_v_us**。以前 Q 给 V 超时"续命"，
         *   让 300ms 看门狗永远不触发。 */
        int h = (int)leg_motion_height(0);
        reply("S 0 %d %d %d %d", h > 0 ? h : 0, s_vx, s_wz, s_fault);
        break;
    }
    case 'T': {
        /* 终端调试：把后面整段转给 console 菜单
         * ★ 2026-12-28：加转义（App 侧约定《ESP32端接口约定-串口镜像FFE3-20261228.md》）
         *   \r \n \t \\ 解成真字符；其它 \x 原样保留。
         *   例：T 120\r → 注入 "120" + 回车 = 串口里打完 120 按回车 */
        inject_escaped(arg);
        break;
    }
    case '?': {
        int h = (int)leg_motion_height(0);
        reply("S 0 %d %d %d %d", h > 0 ? h : 0, s_vx, s_wz, s_fault);
        break;
    }
    default:
        reply("E 11 未知指令 '%c'", cmd);
        break;
    }
}

void ble_cmd_on_disconnect(void)
{
    /* ★ v2：断连复位（以前从没被调用过） */
    s_vx = 0;
    s_wz = 0;
    s_last_v_us = 0;
    s_mode = 0;
    s_want_h = -1;
    s_want_l_valid = false;
    s_want_r = false;
    leg_motion_jump_abort();
    drive_stop();       /* ★ 合并：断连停车 */
    printf("[BLE] 断开：速度清零、模式回 0、挂起动作取消\n");
}

int ble_cmd_get_mode(void)
{
    return s_mode;
}

bool ble_cmd_link_alive(int within_ms)
{
    if (s_last_v_us == 0) return false;
    return ((esp_timer_get_time() - s_last_v_us) / 1000) < within_ms;
}

/* ---------------- v2: 动作 worker (C9) ----------------
 *
 * 由 ble_cmd_worker_start() 创建。GATT 写回调只是把目标写进 s_want_* 并
 * xTaskNotifyGive()；真正耗时的 leg_motion_* 在这里跑。
 *   · H：最新值覆盖旧值（连发 5 个 H 只做最后一个）
 *   · L：同上
 *   · R：单次标志
 * 跳跃进行中时，这些请求会被拒（E 13），避免与 jump 打架。 */

static void ble_cmd_worker(void *arg)
{
    (void)arg;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        for (;;) {
            if (s_jump_busy && (s_want_h >= 0 || s_want_l_valid || s_want_r)) {
                s_want_h = -1;
                s_want_l_valid = false;
                s_want_r = false;
                reply("E 13 跳跃进行中");
                break;
            }

            if (s_want_h >= 0) {
                int h = s_want_h;
                s_want_h = -1;

                leg_m_ret_t r = leg_motion_set_height((float)h);
                if (r == LEG_M_OK) {
                    int hh = (int)leg_motion_height(0);
                    reply("A H %d", hh > 0 ? hh : h);
                } else {
                    fault(5);
                    reply("E 5 腿高动作失败：%s", leg_m_err_name(r));
                }
                continue;
            }

            if (s_want_l_valid) {
                int l = s_want_l[0];
                int rr = s_want_l[1];
                s_want_l_valid = false;

                float fa = (float)l / 1000.0f * 130.0f;
                float fb = (float)rr / 1000.0f * 130.0f;

                leg_m_ret_t r1 = leg_motion_set_leg_angles(0, fa, fa);
                leg_m_ret_t r2 = leg_motion_set_leg_angles(1, fb, fb);

                if (r1 == LEG_M_OK && r2 == LEG_M_OK) {
                    reply("A L %d %d", l, rr);
                } else {
                    fault(5);
                    reply("E 5 腿部独立模式动作被拒绝");
                }
                continue;
            }

            if (s_want_r) {
                s_want_r = false;

                leg_m_ret_t r = leg_motion_home();
                if (r == LEG_M_OK) reply("A R");
                else { fault(5); reply("E 5 回零失败：%s", leg_m_err_name(r)); }
                continue;
            }

            break;
        }
    }
}

void ble_cmd_worker_start(void)
{
    if (s_worker) return;

    if (xTaskCreate(ble_cmd_worker, "blewk", 4096, NULL, 4, &s_worker) != pdPASS) {
        s_worker = NULL;
        printf("[BLE] worker 任务创建失败：H/L/R 不可用\n");
    }
}

/* ---------------- 状态帧任务（5Hz） ---------------- */

void ble_cmd_status_task(void *arg)
{
    (void)arg;
    int64_t last_v_sent = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(STATUS_PERIOD_MS));

        if (!ble_link_is_connected()) continue;

        /* 超时检测：300ms 没收到 V -> 速度归零
         * ★ v2：只在 M0（平衡）模式下看门狗生效；M1 不发 V，不能误报 */
        if (s_mode == 0 && s_last_v_us != 0) {
            int64_t age = (esp_timer_get_time() - s_last_v_us) / 1000;
            if (age > CMD_TIMEOUT_MS) {
                if (s_vx != 0 || s_wz != 0) {
                    s_vx = 0;
                    s_wz = 0;
                    drive_stop();   /* ★ 合并：看门狗 -> 电机目标清零（斜坡停） */
                    fault(3);
                    printf("[看门狗] V 指令超时，速度归零\n");
                }
                /* 超时后清掉时间戳，避免反复触发 */
                s_last_v_us = 0;
            }
        }

        int h = (int)leg_motion_height(0);
        char buf[64];
        snprintf(buf, sizeof(buf), "S 0 %d %d %d %d",
                 h > 0 ? h : 0, s_vx, s_wz, s_fault);
        ble_link_send(buf);

        /* 故障码显示一次后自清（避免一直挂着） */
        if (s_fault == 4 || s_fault == 5) s_fault = 0;

        /* 心跳：1Hz 时顺带重发一次 V 确认（不依赖 App 保活） */
        if (s_last_v_us != 0) last_v_sent = s_last_v_us;
        (void)last_v_sent;
    }
}

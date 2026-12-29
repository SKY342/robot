/* ============================================================
 *  [2] 电机调试 —— 2.1 编码器 / 2.2 陀螺仪 / 2.3 双电机速度闭环
 *
 *  底层：esp_hw_link (FOC + 编码器速度), enc_link_uart (STM32 帧),
 *        6050mpu (MPU6050 姿态), foc_config.h (引脚/参数)
 *
 *  2.1 每 1ms enc_update(0/1) → enc_get_speed() (rad/s，已低通滤波)
 *  2.2 mpu6050_init() 只调一次（内部 100Hz 任务维护 roll/pitch/yaw）
 *  2.3 每 1ms motor_update(0) + motor_update(1)；
 *      motor_speed_set_target() 不重置 PID 积分（除非从别的模式切进来）
 *
 *  ★ 电机编号（人读编号 → FOC id）:
 *      1号电机 = FOC id 0 = FOC0 = 板1 H1 = 右侧通道
 *      2号电机 = FOC id 1 = FOC1 = 板1 H2 = 左侧通道
 *    若实车编号不同，只改下面两个宏 MD_MOTOR1_ID / MD_MOTOR2_ID。
 * ============================================================ */
#include "motor_debug.h"

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

#include "esp_hw_link.h"
#include "foc_config.h"
#include "enc_link_uart.h"
#include "console_io.h"
#include "6050_middle.h"

/* 人读「1号/2号电机」→ FOC id / 编码器路号 (A=0, B=1) */
#define MD_MOTOR1_ID   0
#define MD_MOTOR2_ID   1

static bool s_enc_ready = false;   /* enc_init() 做过没有 */
static bool s_foc_ready = false;   /* motor_foc_init() 做过没有 */

/* 1ms 节拍：与 src/foc_bench.cpp 的 pace_1ms 同一写法（esp_rom_delay_us 忙等）。
 * 不能用 vTaskDelay(1)：tick 10ms，FOC 电流环的时序会散。 */
static void pace_1ms(int64_t *t_next)
{
    *t_next += 1000;
    int64_t now = esp_timer_get_time();
    if (now < *t_next) {
        esp_rom_delay_us((uint32_t)(*t_next - now));
    } else {
        *t_next = now;          /* 落后（比如刚 printf 完）→ 重新对齐，不追帧 */
    }
}

static void wait_q(void)
{
    printf("  按 q 返回 > ");
    for (;;) {
        char k;
        if (console_read_key(&k, 3600000) && k == 'q') break;
    }
    printf("\n");
}

/* 编码器 UART 惰性初始化。ENC_SOURCE_UART=1 时 enc_init 只装 UART1（TX=42 RX=41）。
 * 传的 ENCODER_I2C_* 宏在 UART 模式下被忽略（与 foc_bench.cpp 调用方式一致）。 */
static bool ensure_enc_init(void)
{
    if (s_enc_ready) return true;
    if (!enc_init(0, ENCODER_I2C_SDA_GPIO_0, ENCODER_I2C_SCL_GPIO_0)) {
        printf("  [!] 编码器初始化失败：enc_init(0) 返回 false（UART1 TX=42/RX=41）\n");
        return false;
    }
    s_enc_ready = true;
    return true;
}

/* ---------------------------------------------------------------
 *  2.1 编码器读取（rad/s）
 * --------------------------------------------------------------- */
void motor_debug_page_encoder(void)
{
    printf("\n=== [2.1] 编码器读取（rad/s）===\n");

    if (!ensure_enc_init()) {
        wait_q();
        printf("  -> 返回 [2] 电机调试菜单\n");
        return;
    }

    printf("  UART1 TX=GPIO42 RX=GPIO41 115200（STM32 每 2ms 发一帧，9 字节）\n");
    printf("  电机1 = 编码器A (id0)    电机2 = 编码器B (id1)\n");
    printf("  每 1ms 调一次 enc_update()；速度取 enc_get_speed()（低通后，rad/s）\n");
    printf("  [q] 返回\n");

    int64_t t_next  = esp_timer_get_time();
    int64_t t_print = t_next;
    uint32_t frames_shown = 0;

    for (;;) {
        enc_update(0);
        enc_update(1);

        int64_t now = esp_timer_get_time();
        if (now - t_print >= 200000) {
            t_print = now;

            uint32_t frames = enc_uart_frame_count();
            uint32_t crc_err = enc_uart_crc_error_count();
            int64_t last = enc_uart_last_rx_us();
            int64_t age_ms = (last > 0) ? (now - last) / 1000 : -1;
            uint8_t fl = enc_uart_get_flags();

            printf("  M1(id0) %+8.3f rad/s [%s] | M2(id1) %+8.3f rad/s [%s] | 帧 %lu CRC错 %lu | 末帧 %lld ms 前\n",
                   (double)enc_get_speed(0),
                   (fl & ENC_LINK_FLAG_A_OK) ? "OK" : "BAD",
                   (double)enc_get_speed(1),
                   (fl & ENC_LINK_FLAG_B_OK) ? "OK" : "BAD",
                   (unsigned long)frames, (unsigned long)crc_err, (long long)age_ms);

            if (frames == frames_shown) {
                printf("  [!] 这 200ms 没收到新的编码器帧（检查 STM32 是否在发 / GPIO41 / 共地）\n");
            }
            frames_shown = frames;
        }

        char k;
        if (console_read_key(&k, 0)) {
            if (k == 'q') break;
            if (k == 'h') {
                printf("  [2.1] 键位：q=返回；速度单位 rad/s（正负号 = 转向）\n");
                continue;
            }
            printf("  [!] 本页只认 h / q，你按的是 '%c'\n", k);
        }

        pace_1ms(&t_next);
    }

    printf("  -> 退出编码器读取，返回 [2] 电机调试菜单\n");
}

/* ---------------------------------------------------------------
 *  2.2 陀螺仪读取（MPU6050，三个角度，单位度）
 * --------------------------------------------------------------- */
void motor_debug_page_gyro(void)
{
    static bool s_mpu_inited = false;

    printf("\n=== [2.2] 陀螺仪读取（MPU6050，单位度）===\n");

    if (!s_mpu_inited) {
        printf("  首次进入：mpu6050_init()（约 0.5s：GPIO 8/9 初始化 + 零偏校准）...\n");
        mpu6050_init();
        s_mpu_inited = true;
    }

    printf("  SDA=GPIO8 SCL=GPIO9；后台 100Hz 任务更新；本页只读不阻塞\n");
    printf("  [q] 返回\n");

    int64_t t_print = esp_timer_get_time() - 200000;
    for (;;) {
        int64_t now = esp_timer_get_time();
        if (now - t_print >= 200000) {
            t_print = now;
            float roll = 0, pitch = 0, yaw = 0;
            float gx = 0, gy = 0, gz = 0;
            mpu6050_get_current_data(&roll, &pitch, &yaw);
            mpu6050_get_gyro(&gx, &gy, &gz);
            printf("  roll %+7.2f°  pitch %+7.2f°  yaw %+7.2f°   | 角速度 %+7.1f %+7.1f %+7.1f °/s\n",
                   (double)roll, (double)pitch, (double)yaw,
                   (double)gx, (double)gy, (double)gz);
        }

        char k;
        if (console_read_key(&k, 0)) {
            if (k == 'q') break;
            if (k == 'h') {
                printf("  [2.2] 键位：q=返回；roll/pitch/yaw 单位度\n");
                continue;
            }
            printf("  [!] 本页只认 h / q，你按的是 '%c'\n", k);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    printf("  -> 退出陀螺仪读取，返回 [2] 电机调试菜单\n");
}

/* ---------------------------------------------------------------
 *  2.3 双电机 PID 速度闭环
 * --------------------------------------------------------------- */
#define MD_STEP_DEFAULT  0.5f
#define MD_SPEED_CAP     30.0f    /* 台架保护上限 rad/s（要更大改这里） */

#define MD_SEL_NONE 0x00u
#define MD_SEL_M1   0x01u
#define MD_SEL_M2   0x02u
#define MD_SEL_BOTH 0x03u

static const char *md_sel_name(uint8_t sel)
{
    switch (sel) {
    case MD_SEL_M1:   return "1号电机";
    case MD_SEL_M2:   return "2号电机";
    case MD_SEL_BOTH: return "双电机";
    default:          return "未选择";
    }
}

static void md_apply(uint8_t sel, float target)
{
    if (sel & MD_SEL_M1) motor_speed_set_target(MD_MOTOR1_ID, target);
    if (sel & MD_SEL_M2) motor_speed_set_target(MD_MOTOR2_ID, target);
}

/* 最近一帧是否够新（<300ms） */
static bool md_enc_fresh(void)
{
    int64_t last = enc_uart_last_rx_us();
    if (last <= 0) return false;
    return (esp_timer_get_time() - last) < 300000;
}

/* 选中电机的编码器 flag 是否 OK（最近一帧） */
static bool md_enc_ok(uint8_t sel)
{
    uint8_t fl = enc_uart_get_flags();
    if ((sel & MD_SEL_M1) && !(fl & ENC_LINK_FLAG_A_OK)) return false;
    if ((sel & MD_SEL_M2) && !(fl & ENC_LINK_FLAG_B_OK)) return false;
    return true;
}

static void md_print_help(void)
{
    printf("  a=1号电机(id0)  d=2号电机(id1)  s=双电机  t=加速  r=减速\n");
    printf("  w=换步长（0.1/0.5/1/2/5 rad/s）  x=两路目标清零  h=重印  q=停止并返回\n");
    printf("  目标正负号 = 转向；换选择会把旧电机的目标清零；目标 0 = 停车（速度环刹住）\n");
}

static void md_print_status(uint8_t sel, float target, float step)
{
    int64_t now = esp_timer_get_time();
    int64_t last = enc_uart_last_rx_us();
    int64_t age_ms = (last > 0) ? (now - last) / 1000 : -1;
    printf("  [%s] 目标 %+6.2f | 步长 %.1f | M1(id0) %+7.2f rad/s Uq %+5.2fV | M2(id1) %+7.2f rad/s Uq %+5.2fV | 末帧 %lldms\n",
           md_sel_name(sel), (double)target, (double)step,
           (double)enc_get_speed(MD_MOTOR1_ID), (double)motor_get_uq(MD_MOTOR1_ID),
           (double)enc_get_speed(MD_MOTOR2_ID), (double)motor_get_uq(MD_MOTOR2_ID),
           (long long)age_ms);
}

void motor_debug_page_drive(void)
{
    printf("\n=== [2.3] 双电机 PID 速度闭环 ===\n");

    if (!ensure_enc_init()) {
        wait_q();
        printf("  -> 返回 [2] 电机调试菜单\n");
        return;
    }
    if (!s_foc_ready) {
        motor_foc_init();       /* PWM + 两片 EN + PID 初值；mode = TORQUE, target 0 */
        s_foc_ready = true;
    }

    printf("  1号电机 = FOC id %d (FOC0)    2号电机 = FOC id %d (FOC1)\n",
           MD_MOTOR1_ID, MD_MOTOR2_ID);
    printf("  motor_update() 每 1ms 调一次（两路）；速度环用 motor_speed_set_target()\n");
    md_print_help();

    /* 进入本页先把两路都放进速度环且目标 0 */
    motor_speed_set_target(MD_MOTOR1_ID, 0.0f);
    motor_speed_set_target(MD_MOTOR2_ID, 0.0f);

    uint8_t sel = MD_SEL_NONE;
    float target = 0.0f;
    float step = MD_STEP_DEFAULT;
    int64_t t_next = esp_timer_get_time();
    int64_t t_print = t_next;
    bool leaving = false;
    int64_t stop_at = 0;

    for (;;) {
        motor_update(MD_MOTOR1_ID);
        motor_update(MD_MOTOR2_ID);

        int64_t now = esp_timer_get_time();

        if (leaving) {
            if (now >= stop_at) break;
        } else {
            char k;
            if (console_read_key(&k, 0)) {
                if (k == 'q') {
                    target = 0.0f;
                    md_apply(MD_SEL_BOTH, 0.0f);
                    leaving = true;
                    stop_at = now + 600000;    /* 600ms 速度环减速 */
                    printf("\n  -> 停止：两路目标清零，减速 600ms 后切零力矩...\n");
                } else if (k == 'a' || k == 'd' || k == 's') {
                    uint8_t nsel = (k == 'a') ? MD_SEL_M1 : ((k == 'd') ? MD_SEL_M2 : MD_SEL_BOTH);
                    if (nsel != sel) {
                        md_apply(sel, 0.0f);   /* 旧选择立即清零 */
                        sel = nsel;
                        target = 0.0f;
                        md_apply(sel, 0.0f);
                        printf("\n  -> 选择：%s；目标 0\n", md_sel_name(sel));
                    } else {
                        printf("\n  -> 已是 %s\n", md_sel_name(sel));
                    }
                } else if (k == 't' || k == 'r') {
                    if (sel == MD_SEL_NONE) {
                        printf("\n  [!] 先按 a / d / s 选电机\n");
                    } else if (!md_enc_fresh()) {
                        printf("\n  [!] 没有新的编码器帧（>300ms）→ 速度环没有反馈，拒绝改目标\n");
                    } else if (!md_enc_ok(sel)) {
                        printf("\n  [!] 所选电机的编码器 flag 不是 OK → 拒绝改目标\n");
                    } else {
                        float old = target;
                        target += (k == 't') ? step : -step;
                        if (target >  MD_SPEED_CAP) target =  MD_SPEED_CAP;
                        if (target < -MD_SPEED_CAP) target = -MD_SPEED_CAP;
                        md_apply(sel, target);
                        printf("\n  -> %s 目标 %+.2f rad/s%s\n", md_sel_name(sel), target,
                               (target == old) ? "（已在保护上限）" : "");
                    }
                } else if (k == 'w') {
                    if (step == 0.1f)      step = 0.5f;
                    else if (step == 0.5f) step = 1.0f;
                    else if (step == 1.0f) step = 2.0f;
                    else if (step == 2.0f) step = 5.0f;
                    else                   step = 0.1f;
                    printf("\n  -> 步长改为 %.1f rad/s\n", step);
                } else if (k == 'x') {
                    target = 0.0f;
                    md_apply(MD_SEL_BOTH, 0.0f);
                    printf("\n  -> 两路目标清零\n");
                } else if (k == 'h') {
                    md_print_help();
                } else {
                    printf("\n  [!] 本页只认 a/d/s/t/r/w/x/h/q，你按的是 '%c'\n", k);
                }
            }
        }

        if (now - t_print >= 500000) {
            t_print = now;
            md_print_status(sel, target, step);
        }

        pace_1ms(&t_next);
    }

    /* 退出：切回零力矩（Uq=0 → 三相 50% 零电压矢量），随后不再 motor_update。 */
    motor_torque(MD_MOTOR1_ID, 0.0f);
    motor_torque(MD_MOTOR2_ID, 0.0f);
    motor_update(MD_MOTOR1_ID);
    motor_update(MD_MOTOR2_ID);
    printf("  -> 已切零力矩 / 零电压矢量，退出 [2.3] → 返回 [2] 电机调试菜单\n");
}

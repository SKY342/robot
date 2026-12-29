/* ============================================================
 *  顶层菜单（2026-12-29 重写）
 *
 *  顶层只有三项：
 *    [1] 舵机调试  → 1.1 调零 / 1.2 回零位 / 1.3 模式设定 /
 *                    1.4 改编号 / 1.5 带舵机相对位置模型的运动控制
 *    [2] 电机调试  → 2.1 编码器(rad/s) / 2.2 陀螺仪(三角度) /
 *                    2.3 双电机 PID 速度闭环
 *    [3] 平衡联调  → 占位页（打印「待联调」）
 *
 *  原来的 [2]~[9] / t / f / i 等入口全部删掉（servo_page_* 的函数本体
 *  还在 servo_core.c 里，只是不再挂菜单）。
 * ============================================================ */
#include "app_menu.h"

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "servo_bus.h"
#include "servo_core.h"
#include "console_io.h"
#include "motor_debug.h"
#include "motion_page.h"

#define APP_VER "4.0"

static void print_top_menu(void)
{
    printf("\n================ 轮足机器人调试台  v%s ================\n", APP_VER);
    printf("  [1] 舵机调试\n");
    printf("  [2] 电机调试\n");
    printf("  [3] 平衡联调\n");
    printf("-------------------------------------------------------\n");
    printf("  [h] 重印菜单\n");
    printf("按键 > ");
}

static void print_banner(void)
{
    printf("\n");
    printf("==============================================================\n");
    printf("  轮足机器人 · 调试台  v%s\n", APP_VER);
    printf("  UART2  TX=GPIO%d  RX=GPIO%d  %d 8N1   GND 必须共地\n",
           SERVO_TX_GPIO, SERVO_RX_GPIO, SERVO_BAUD);
    printf("  上电不自检 / 不自动归位 / 不使能电机（动作全部由菜单或 App 触发）\n");
    printf("==============================================================\n");
}

/* ---------------- [1] 舵机调试 ---------------- */

static void servo_debug_menu(void)
{
    for (;;) {
        printf("\n---------------- [1] 舵机调试 ----------------\n");
        printf("  [1] 调零\n");
        printf("  [2] 回零位\n");
        printf("  [3] 模式设定\n");
        printf("  [4] 改编号\n");
        printf("  [5] 带舵机相对位置模型的运动控制\n");
        printf("  [h] 重印菜单   [q] 返回顶层\n");
        printf("按键 > ");

        char c;
        if (!console_read_key(&c, 3600000)) continue;

        switch (c) {
        case '1': servo_page_zero(); break;
        case '2': servo_page_center(); break;
        case '3': servo_page_mode(); break;
        case '4': servo_page_service(); break;
        case '5': motion_page_run(); break;
        case 'q': printf("  -> 返回顶层菜单\n"); return;
        case 'h': break;
        default:
            printf("\n  [!] 舵机调试只认 1~5 / h / q，你按的是 '%c'\n", c);
            break;
        }
    }
}

/* ---------------- [2] 电机调试 ---------------- */

static void motor_debug_menu(void)
{
    for (;;) {
        printf("\n---------------- [2] 电机调试 ----------------\n");
        printf("  [1] 编码器读取（rad/s）\n");
        printf("  [2] 陀螺仪读取（roll/pitch/yaw，度）\n");
        printf("  [3] 双电机 PID 速度闭环\n");
        printf("  [h] 重印菜单   [q] 返回顶层\n");
        printf("按键 > ");

        char c;
        if (!console_read_key(&c, 3600000)) continue;

        switch (c) {
        case '1': motor_debug_page_encoder(); break;
        case '2': motor_debug_page_gyro(); break;
        case '3': motor_debug_page_drive(); break;
        case 'q': printf("  -> 返回顶层菜单\n"); return;
        case 'h': break;
        default:
            printf("\n  [!] 电机调试只认 1~3 / h / q，你按的是 '%c'\n", c);
            break;
        }
    }
}

/* ---------------- [3] 平衡联调（占位） ---------------- */

static void balance_placeholder(void)
{
    printf("\n---------------- [3] 平衡联调 ----------------\n");
    printf("  待联调\n");
    printf("  本轮占位页：平衡 / 速度环 / 转向环尚未接入，本页不发任何控制指令。\n");
    printf("  [q] 返回 > ");

    for (;;) {
        char c;
        if (!console_read_key(&c, 3600000)) continue;
        if (c == 'q') break;
        printf("\n  [!] 占位页暂无功能，按 q 返回 > ");
    }
    printf("\n  -> 返回顶层菜单\n");
}

/* ---------------- 入口 ---------------- */

void app_run(void)
{
    print_banner();
    print_top_menu();

    for (;;) {
        char c;
        if (!console_read_key(&c, 3600000)) continue;

        switch (c) {
        case '1': servo_debug_menu(); break;
        case '2': motor_debug_menu(); break;
        case '3': balance_placeholder(); break;
        case 'h': break;
        default:
            printf("\n  [!] 顶层菜单只认 1 / 2 / 3 / h，你按的是 '%c'\n", c);
            break;
        }
        print_top_menu();
    }
}

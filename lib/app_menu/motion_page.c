/* ============================================================
 *  [1.5] 带舵机相对位置模型的运动控制页
 *
 *  菜单壳只做输入/显示，真正的动作全部走 leg_motion 高层库：
 *      leg_motion_set_height()      双腿同高
 *      leg_motion_set_leg_height()  单腿高度
 *      leg_motion_set_leg_angles()  单腿两个舵机角度
 *      leg_motion_set_sym_angles()  两腿对称角度
 *      leg_motion_set_leg_w()       单腿轮心坐标
 *      leg_motion_center()          双腿轮心 x 归 0（保留各自高度）
 *      leg_motion_home()            回机械零位（两腿 θ=0）
 *      leg_motion_read()            现读实测（角度 / 轮心 / 高度）
 *
 *  ★ 2026-12-29：leg_cal / leg_ik / leg_motion 的软件角度限位、
 *    碰撞拒绝、高度/水平兜底夹紧已全部取消。本页给多少角度就走多少，
 *    只剩舵机 PWM 500~2500 的硬件量程（超出会夹到 500/2500 并报 clamped）。
 * ============================================================ */
#include "motion_page.h"

#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "console_io.h"
#include "leg_motion.h"

#define PAGE_INPUT_TMO_MS  600000

static const uint8_t k_leg_servos[2][2] = { { 1, 2 }, { 3, 4 } };

/* 读一行数字。成功返回 1；不足/多余/看不懂 返回 0 并打印原因。 */
static int ask_nums(const char *prompt, float *out, int need)
{
    printf("\n  %s > ", prompt);

    char line[96];
    if (!console_read_line(line, sizeof(line), PAGE_INPUT_TMO_MS)) {
        printf("  (输入超时，已取消)\n");
        return 0;
    }

    const char *p = line;
    int n = 0;
    for (;;) {
        while (*p == ' ' || *p == '\t' || *p == ',') p++;
        if (*p == '\0') break;
        if (n >= need) {
            printf("  [!] 参数太多（要 %d 个数字）\n", need);
            return 0;
        }
        char *end = NULL;
        float v = strtof(p, &end);
        if (end == p) {
            printf("  [!] 看不懂「%s」\n", p);
            return 0;
        }
        out[n++] = v;
        p = end;
    }
    if (n != need) {
        printf("  [!] 需要 %d 个数字，实际收到 %d 个\n", need, n);
        return 0;
    }
    return 1;
}

/* 现读两条腿的实测并打印。leg_motion_read() 会发 PRAD（慢，每条腿 ~2×80ms）。 */
static void show_measured(const char *when)
{
    printf("\n  ---- 当前实测（%s）----\n", when);

    for (int leg = 0; leg < LEG_MOTION_LEGS; leg++) {
        leg_m_state_t st;
        if (leg_motion_read(leg, &st)) {
            printf("  腿%d (舵机%d,%d): 角A %+8.2f° 角B %+8.2f° | 轮心 x %+7.1f y %+7.1f mm | 高度 %7.1f mm\n",
                   leg, (int)k_leg_servos[leg][0], (int)k_leg_servos[leg][1],
                   (double)st.ang_a, (double)st.ang_b,
                   (double)st.x, (double)st.y, (double)st.h_mm);
        } else {
            printf("  腿%d (舵机%d,%d): 读不回实测（舵机无应答 / 正解不成立）\n",
                   leg, (int)k_leg_servos[leg][0], (int)k_leg_servos[leg][1]);
        }
    }
}

static void report_action(const char *what, leg_m_ret_t r)
{
    if (r == LEG_M_OK) printf("  -> %s：成功\n", what);
    else               printf("  -> %s：失败（%s）\n", what, leg_m_err_name(r));
    show_measured("动作后");
}

static void print_page_menu(void)
{
    printf("\n---------------- [1.5] 带舵机相对位置模型的运动控制 ----------------\n");
    printf("  腿0=舵机1,2   腿1=舵机3,4   |  角度：正=腿向下伸，负=腿向上收，0°=机械零位\n");
    printf("  ★ 软件角度限位/碰撞拒绝已取消；只有舵机 PWM 500~2500 的硬件量程\n");
    printf("  [1] 双腿同高      H(mm)\n");
    printf("  [2] 单腿设高      腿号(0/1) H(mm)\n");
    printf("  [3] 单腿两角度    腿号 角A(°) 角B(°)\n");
    printf("  [4] 两腿对称角度  角(°)（两条腿的 A/B 都用这个角）\n");
    printf("  [5] 单腿轮心坐标  腿号 x(mm) y(mm)\n");
    printf("  [6] 双腿回中      x 归 0（保留各自高度）\n");
    printf("  [7] 回机械零位    θ=0（两腿等高 ≈100.6 mm）\n");
    printf("  [r] 重新现读实测  [h] 重印本页  [q] 返回\n");
}

void motion_page_run(void)
{
    printf("\n================ [1.5] 带舵机相对位置模型的运动控制 ================\n");
    printf("  leg_motion 高层库：逆解 + 标定 + 舵机总线，一条命令到目标姿态\n");

    show_measured("进入页面");

    for (;;) {
        print_page_menu();
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') {
            printf("  -> 返回 [1] 舵机调试菜单\n");
            return;
        }
        if (k == 'h') continue;
        if (k == 'r') { show_measured("重新读取"); continue; }

        float v[3];

        if (k == '1') {
            if (!ask_nums("输入目标车身高度 H(mm)，如 120", v, 1)) continue;
            report_action("leg_motion_set_height", leg_motion_set_height(v[0]));
        } else if (k == '2') {
            if (!ask_nums("输入 腿号(0/1) H(mm)，如 0 120", v, 2)) continue;
            int leg = (int)v[0];
            if ((float)leg != v[0] || (leg != 0 && leg != 1)) {
                printf("  [!] 腿号只能是 0 或 1\n");
                continue;
            }
            report_action("leg_motion_set_leg_height", leg_motion_set_leg_height(leg, v[1]));
        } else if (k == '3') {
            if (!ask_nums("输入 腿号(0/1) 角A(°) 角B(°)，如 0 -30 30", v, 3)) continue;
            int leg = (int)v[0];
            if ((float)leg != v[0] || (leg != 0 && leg != 1)) {
                printf("  [!] 腿号只能是 0 或 1\n");
                continue;
            }
            report_action("leg_motion_set_leg_angles",
                          leg_motion_set_leg_angles(leg, v[1], v[2]));
        } else if (k == '4') {
            if (!ask_nums("输入对称角度（度），如 -90", v, 1)) continue;
            report_action("leg_motion_set_sym_angles", leg_motion_set_sym_angles(v[0]));
        } else if (k == '5') {
            if (!ask_nums("输入 腿号(0/1) x(mm) y(mm)，如 0 0 -68", v, 3)) continue;
            int leg = (int)v[0];
            if ((float)leg != v[0] || (leg != 0 && leg != 1)) {
                printf("  [!] 腿号只能是 0 或 1\n");
                continue;
            }
            report_action("leg_motion_set_leg_w",
                          leg_motion_set_leg_w(leg, v[1], v[2]));
        } else if (k == '6') {
            report_action("leg_motion_center", leg_motion_center());
        } else if (k == '7') {
            report_action("leg_motion_home", leg_motion_home());
        } else {
            printf("  [!] 本页只认 1~7 / r / h / q，你按的是 '%c'\n", k);
        }
    }
}

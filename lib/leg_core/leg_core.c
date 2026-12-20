#include "leg_core.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "servo_bus.h"
#include "console_io.h"
#include "leg_cal.h"

#define LEG_NUDGE_STEP   10     /* 微调步长，10 PWM ≈ 1.35 度 */

/* 同一条腿的两个舵机：1↔2，3↔4 */
static const uint8_t k_pair[2][2] = { { 1, 2 }, { 3, 4 } };

static uint8_t leg_partner_local(uint8_t id)
{
    for (int p = 0; p < 2; p++) {
        if (k_pair[p][0] == id) return k_pair[p][1];
        if (k_pair[p][1] == id) return k_pair[p][0];
    }
    return 0;
}

/* ---------------- 小工具 ---------------- */

static bool read_pos_retry(uint8_t id, uint16_t *pwm)
{
    for (int r = 0; r < 3; r++) {
        if (servo_read_pos(id, pwm) == SERVO_OK) return true;
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    return false;
}

static void show_live(uint8_t id, const char *tag)
{
    uint16_t p = 0;
    if (!read_pos_retry(id, &p)) {
        printf("  %s%u 号：读不到\n", tag, (unsigned)id);
        return;
    }
    leg_cal_t c;
    leg_cal_load(id, &c);
    if (LEG_HAS_ZERO(c.flags)) {
        printf("  %s%u 号：PWM%u（相对零位 %d 度）\n",
               tag, (unsigned)id, (unsigned)p, leg_cal_pwm_to_deg(id, p));
    } else {
        printf("  %s%u 号：PWM%u（还没设零位）\n", tag, (unsigned)id, (unsigned)p);
    }
}

static void nudge(uint8_t id, int delta)
{
    uint16_t cur = 0;
    if (!read_pos_retry(id, &cur)) { printf("  读不到位置，微调跳过\n"); return; }
    int t = (int)cur + delta;
    if (t < 500) t = 500;
    if (t > 2500) t = 2500;
    servo_move(id, (uint16_t)t, 200);
    vTaskDelay(pdMS_TO_TICKS(280));
    printf("  微调到 PWM%d\n", t);
}

/* ---------------- 数据表 ---------------- */

static void print_table(void)
{
    printf("\n  编号 零位   方向   角度下限(向上) 角度上限(向下)  可用范围        向上PWM余量 状态\n");
    printf("  ---- -----  ----   -------------  -------------  --------------  ---------- ----\n");
    printf("  （2026-12-02 软件角度限位已解除，可用范围只由 PWM 500~2500 决定）\n");
    printf("  （「向上余量」= 零位到 PWM 500 的步数；1 号只剩 3 步 → 竖直刚刚够）\n");
    for (uint8_t id = 1; id <= LEG_SERVOS; id++) {
        leg_cal_t c;
        leg_cal_load(id, &c);

        char z[8] = "--";
        if (LEG_HAS_ZERO(c.flags)) snprintf(z, sizeof(z), "%u", (unsigned)c.zero_pwm);

        char lo[12] = "--", hi[12] = "--";
        if (LEG_HAS_LOW(c.flags))  snprintf(lo, sizeof(lo), "%.0f°", c.ang_min);
        if (LEG_HAS_HIGH(c.flags)) snprintf(hi, sizeof(hi), "%.0f°", c.ang_max);

        char st[40];
        if (LEG_READY(c.flags)) {
            snprintf(st, sizeof(st), "可用");
        } else {
            snprintf(st, sizeof(st), "缺 %s%s%s",
                     LEG_HAS_ZERO(c.flags) ? "" : "零位 ",
                     LEG_HAS_LOW(c.flags)  ? "" : "上限 ",
                     LEG_HAS_HIGH(c.flags) ? "" : "下限 ");
        }

        float alo = 0, ahi = 0;
        leg_cal_ang_range(id, &alo, &ahi);

        /* 零位到 PWM 量程端点还剩多少步 —— 到竖直够不够，看这列 */
        int up_pwm = (c.dir > 0) ? (500 - (int)c.zero_pwm)
                                 : (2500 - (int)c.zero_pwm);
        int up_steps = (up_pwm < 0) ? -up_pwm : up_pwm;

        printf("   %u   %-5s  %-4s  %-13s  %-13s  [%6.1f,%6.1f]  向上余%4d步  %s\n",
               (unsigned)id, z,
               (c.dir > 0) ? "+1" : "-1", lo, hi, alo, ahi, up_steps, st);
    }
}

/* 由一条腿推另一条腿：src -> 它的对位舵机 */
static void do_mirror(uint8_t src)
{
    uint8_t dst = leg_mirror_of(src);
    if (dst == 0) { printf("  [!] 没有对位舵机\n"); return; }

    leg_cal_t a, b;
    leg_cal_load(src, &a);
    leg_cal_load(dst, &b);

    if (!LEG_HAS_ZERO(a.flags)) {
        printf("  [!] %u 号还没设零位，先按 z 记一个\n", (unsigned)src);
        return;
    }
    if (!LEG_HAS_ZERO(b.flags)) {
        printf("  [!] %u 号（对位）还没设零位。\n", (unsigned)dst);
        printf("      镜像限位要以各自的零位为基准，所以先把 %u 号掰到水平、按 z 记一次。\n",
               (unsigned)dst);
        return;
    }
    if (!LEG_HAS_LOW(a.flags) || !LEG_HAS_HIGH(a.flags)) {
        printf("  [!] %u 号的腿最低/最高还没记全，先按 l / u 各记一次\n", (unsigned)src);
        return;
    }

    printf("\n  要把 %u 号的标定镜像到 %u 号：\n", (unsigned)src, (unsigned)dst);
    printf("    零位 %u（保留 %u 号自己的零位 %u）\n",
           (unsigned)a.zero_pwm, (unsigned)dst, (unsigned)b.zero_pwm);
    printf("    腿最低 %u -> 腿最高 %u\n", (unsigned)a.pwm_low, (unsigned)a.pwm_high);
    printf("    方向 %+d -> %+d\n", (int)a.dir, (int)(-a.dir));
    printf("    y 确认，其他键取消 > ");

    char y;
    if (!console_read_key(&y, 60000) || y != 'y') { printf("\n  已取消\n"); return; }
    printf("\n");

    if (leg_cal_mirror(src, dst)) {
        leg_cal_t nb;
        leg_cal_load(dst, &nb);
        printf("  -> 完成。%u 号：零位 %u 腿最低 %u 腿最高 %u 方向 %+d\n",
               (unsigned)dst, (unsigned)nb.zero_pwm,
               (unsigned)nb.pwm_low, (unsigned)nb.pwm_high, (int)nb.dir);
    } else {
        printf("  [!] 镜像失败\n");
    }
}

/* ---------------- 页面 ---------------- */

void leg_page_calib(void)
{
    uint8_t sel = 1;

    printf("\n=== [8] 腿部标定 / 软件限位 ===\n");
    printf("  角度约定：正 = 腿向下伸（车身抬高），负 = 腿向上收\n");
    printf("顺序建议：\n");
    printf("  1) 把腿掰到【水平】，按 z 记零位（会同腿两只一起记）\n");
    printf("  2) 按 l 录【向下端点】角度（默认 135°，正数）\n");
    printf("  3) 按 u 录【向上端点】角度（默认 -80°，负数）\n");
    printf("  4) 用 t 输角度验证映射对不对（会读回实际角度）\n");
    printf("  5) 另一条腿：零位记好后按 i 一键镜像限位\n\n");

    for (;;) {
        print_table();
        printf("\n  当前选中 %u 号", (unsigned)sel);
        show_live(sel, "");

        printf("  1~4 换舵机 | z 记零位 | l 录向下端点 | u 录向上端点 | d 翻方向\n");
        printf("  o 一键解除四只角度限位（只留 PWM 量程 + 碰撞）\n");
        printf("  j/k 微调(%d步) | t 角度测试 | i 镜像 | x 清除 | s 重读 | 0 返回\n",
               LEG_NUDGE_STEP);
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == '0') { printf("  -> 退回主菜单\n"); return; }

        if (k >= '1' && k <= '4') {
            sel = (uint8_t)(k - '0');
            continue;
        }

        if (k == 's') { show_live(sel, "  "); continue; }

        if (k == 'j') { nudge(sel, -LEG_NUDGE_STEP); continue; }
        if (k == 'k') { nudge(sel, +LEG_NUDGE_STEP); continue; }

        if (k == 'z') {
            uint16_t p = 0;
            if (!read_pos_retry(sel, &p)) { printf("  [!] 读不到位置\n"); continue; }
            leg_cal_set_zero(sel, p);
            printf("  -> %u 号零位 = PWM%u（以后所有角度都相对这里）\n", (unsigned)sel, (unsigned)p);

            /* 同腿的另一只零位也一起记 —— 成对操作，避免只记一半 */
            uint8_t pb = leg_partner_local(sel);
            uint16_t q = 0;
            bool have_pb = false;
            if (pb && read_pos_retry(pb, &q)) {
                leg_cal_set_zero(pb, q);
                have_pb = true;
                printf("  -> %u 号（同腿）零位 = PWM%u\n", (unsigned)pb, (unsigned)q);
            }

            /* 记完零位立刻把「当前位置」写进舵机内部启动位(PCSD)。
             * 这样**不接 ESP32 单独上电，舵机也会自己回到这个水平位置**，
             * 不会因为停在旧启动位而卡死。 */
            servo_set_boot_pos(sel);
            vTaskDelay(pdMS_TO_TICKS(150));
            servo_boot_on(sel);
            vTaskDelay(pdMS_TO_TICKS(150));
            leg_cal_set_boot_written(sel, p);

            if (have_pb) {
                servo_set_boot_pos(pb);
                vTaskDelay(pdMS_TO_TICKS(150));
                servo_boot_on(pb);
                vTaskDelay(pdMS_TO_TICKS(150));
                leg_cal_set_boot_written(pb, q);
            }
            printf("  -> 启动位已写入（以后单独上电也会回这里）\n");
            continue;
        }

        if (k == 'l' || k == 'u') {
            /* ★ 2026-12-01 改：不再「把当前 PWM 记成限位」。
             *
             * 为什么：当前 PWM 只是「你手掰到这儿」，不代表行程端点；
             * 而且 angle ↔ PWM 的对应关系由零位 + 方向决定，直接录 PWM
             * 很容易搞出「限位把零位排除在外」那种致命错误（2 号卡死就是）。
             *
             * 现在改成：录**角度**，PWM 由 leg_cal 自己按 dir 换算。
             *   l = 向下端点（正角度，默认 135°）
             *   u = 向上端点（负角度，默认 −80°） */
            leg_cal_t c;
            leg_cal_load(sel, &c);
            if (!LEG_HAS_ZERO(c.flags)) {
                printf("  [!] 先按 z 记零位，否则角度没有基准\n");
                continue;
            }

            float def = (k == 'l') ? c.ang_max : c.ang_min;
            printf("\n  输入 %u 号【%s】角度（度，相对零位；直接回车用默认 %.0f）> ",
                   (unsigned)sel, (k == 'l') ? "向下端点" : "向上端点", def);
            char line[24];
            if (!console_read_line(line, sizeof(line), 60000)) { printf("\n  超时，不改\n"); continue; }

            float v = def;
            bool got = (sscanf(line, "%f", &v) == 1);
            if (!got) v = def;

            if (k == 'l') {
                if (v > 0.0f)  v = -v;      /* 向下端点统一存正数 */
                if (v <= c.ang_min) {
                    printf("  [!] 向下端点 %.1f 必须大于向上端点 %.1f，不改\n", v, c.ang_min);
                    continue;
                }
                leg_cal_set_ang_range(sel, c.ang_min, v);
                printf("  -> %u 号向下端点 = %+.1f°（向上端点 %.1f 不变）\n",
                       (unsigned)sel, v, c.ang_min);
            } else {
                if (v > 0.0f) v = -v;       /* 向上端点存负数 */
                if (v >= c.ang_max) {
                    printf("  [!] 向上端点 %.1f 必须小于向下端点 %.1f，不改\n", v, c.ang_max);
                    continue;
                }
                leg_cal_set_ang_range(sel, v, c.ang_max);
                printf("  -> %u 号向上端点 = %+.1f°（向下端点 %.1f 不变）\n",
                       (unsigned)sel, v, c.ang_max);
            }

            /* 顺带把 PWM 端点算出来给人看，确认自洽 */
            bool cl = false;
            uint16_t pl = leg_cal_deg_to_pwm(sel, (int)c.ang_min, &cl);
            uint16_t ph = leg_cal_deg_to_pwm(sel, (int)c.ang_max, &cl);
            printf("     -> 对应 PWM：向上 %u，向下 %u（被夹=%s）\n",
                   (unsigned)pl, (unsigned)ph, cl ? "是" : "否");
            printf("     ⚠ 除非你想人为收紧，一般不用改；用 L 键可一键解除\n");
            continue;
        }

        if (k == 'd') {
            leg_cal_t c;
            leg_cal_load(sel, &c);
            int8_t nd = (int8_t)(-c.dir);
            leg_cal_set_dir(sel, nd);
            printf("  -> %u 号方向改为 %+d\n", (unsigned)sel, (int)nd);
            continue;
        }

        if (k == 't') {
            leg_cal_t c;
            leg_cal_load(sel, &c);
            if (!LEG_READY(c.flags)) {
                printf("  [!] %u 号标定不全，先补齐零位/下限/上限\n", (unsigned)sel);
                continue;
            }
            float alo = 0, ahi = 0;
            leg_cal_ang_range(sel, &alo, &ahi);
            printf("\n  输入目标角度（度，相对零位；负=向上收，正=向下伸；可用 %.0f ~ %.0f）> ", alo, ahi);
            char line[24];
            if (!console_read_line(line, sizeof(line), 120000)) { printf("\n  超时\n"); continue; }

            int deg = 0;
            int sign = 1;
            const char *p = line;
            while (*p == ' ') p++;
            if (*p == '-') { sign = -1; p++; }
            else if (*p == '+') { p++; }
            bool got = false;
            for (; *p; p++) {
                if (*p >= '0' && *p <= '9') { deg = deg * 10 + (*p - '0'); got = true; }
                else if (*p == ' ') continue;
                else break;
            }
            if (!got) { printf("  [!] 看不懂\n"); continue; }
            deg *= sign;

            bool cl = false;
            uint16_t pwm = leg_cal_deg_to_pwm(sel, deg, &cl);
            printf("  -> %d 度 => PWM%u%s\n", deg, (unsigned)pwm,
                   cl ? (deg > 0 ? "（被下限夹住）" : "（被上限夹住）") : "");
            servo_move(sel, pwm, 800);
            vTaskDelay(pdMS_TO_TICKS(900));

            /* 读回实际位置，直接给角度差 —— 一眼能看出映射对不对 */
            uint16_t got_p = 0;
            if (read_pos_retry(sel, &got_p)) {
                float gd = leg_cal_pwm_to_degf(sel, got_p);
                printf("     到位 PWM%u，实测 %.1f 度（目标 %d，差 %+.1f 度）\n",
                       (unsigned)got_p, gd, deg, gd - (float)deg);
            }
            continue;
        }

        if (k == 'o') {
            /* ★ 一键解除四只的软件角度限位（放到 −120~+180，实际等于不起作用）
             * 注：console_read_key 会把大写转小写，所以用 'o' 而不是 'L'。 */
            leg_cal_unlock_all();
            printf("  -> 四只软件角度限位已解除（−120~+180）\n");
            printf("     现在只剩 PWM 500~2500 和碰撞判定两道真实边界\n");
            continue;
        }

        if (k == 'i') {
            do_mirror(sel);
            continue;
        }

        if (k == 'x') {
            leg_cal_clear(sel);
            printf("  -> 已清除 %u 号的零位/限位（方向保留）\n", (unsigned)sel);
            continue;
        }

        printf("  [!] 只认 1~4 / z / l / u / d / o / j / k / t / i / x / s / 0，你按的是 '%c'\n", k);
    }
}

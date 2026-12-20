#include "servo_core.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "servo_bus.h"
#include "servo_cal.h"
#include "console_io.h"
#include "ble_link.h"
#include "leg_cal.h"

/* PWM 步与角度：模式 1/2 下 500~2500 对应 0~270°，即 1° ≈ 7.4 步 */
#define PWM_PER_DEG_NUM   2000
#define PWM_PER_DEG_DEN   270

static int deg_to_pwm(int deg)
{
    return deg * PWM_PER_DEG_NUM / PWM_PER_DEG_DEN;
}

/* 取某只舵机的**权威零位**：
 *   优先用 leg_cal 里实测记过的 zero_pwm（[9] 页按 z 记的）
 *   没有才回退到 servo_bus 的出厂默认常量（1830/1234/1805/1219）
 * 这样按 z 重记零位后，[3] 回零位、角度显示等都会立刻跟着变。 */
static uint16_t mech_zero_of(uint8_t id)
{
    leg_cal_t c;
    leg_cal_load(id, &c);
    if (LEG_HAS_ZERO(c.flags) && c.zero_pwm >= 500 && c.zero_pwm <= 2500) {
        return c.zero_pwm;
    }
    return servo_mech_zero(id);
}

/* 相对**该舵机自己的机械零位**的角度，单位 0.1°。
 * 每只零位不同（出厂 1830/1234/1805/1219，可被实测覆盖），所以必须传 id。 */
static int pwm_to_deg_x10_id(uint8_t id, int pwm)
{
    int zero = (int)mech_zero_of(id);
    return (pwm - zero) * 27 / 20;
}

/* 把 PWM 变成 "PWM1633 +18.0度" 这样的字符串（纯 ASCII，表格好对齐）。
 * id 用来取该舵机自己的零位。 */
static void fmt_angle_id(char *out, size_t sz, uint8_t id, int pwm)
{
    int d = pwm_to_deg_x10_id(id, pwm);
    const char *sign = (d < 0) ? "-" : "+";
    int a = (d < 0) ? -d : d;
    snprintf(out, sz, "PWM%d %s%d.%d度", pwm, sign, a / 10, a % 10);
}


/* 输入解析：支持三种写法
 *   1633      直接当 PWM（500~2500）
 *   -30d      度数（带 d 后缀），0 表示机械零位（现在 1800）
 *   45        500~2500 之外、-135~135 之内的数，按度数理解
 * 成功返回 true 并给出 PWM。 */

/* 读一次实时角度 */
static bool read_live(uint8_t id, uint16_t *pwm, const char *who)
{
    if (servo_read_pos(id, pwm) == SERVO_OK) return true;
    printf("  [!] %s读不到 %u 号的角度（检查 RX 线是否接对、有没有共地）\n",
           who ? who : "", (unsigned)id);
    return false;
}

/* 微调步长（可调）。
 *
 * ★ 为什么必须可调：舵机普遍有 1~2° 的死区，10 步 ≈ 1.35° 正好卡在死区边缘，
 *   表现就是「按了不动 / 时灵时不灵」。用 w 把步长加大到 20/40/80 就能验证
 *   到底是不是死区问题 —— 如果 40 步能动、10 步不动，那就是死区，不是写链路坏。 */
static int s_zero_step = SERVO_CAL_STEP;

/* mode_name 的真正定义在文件中部（[3] 页前面），调零页这里先用 */
static const char *mode_name(uint8_t m);

/* 写指令排查：为什么「读得到、写得下去、但舵机不动」。
 *
 * 顺序按最可能的成因排：模式 -> 暂停(PDPT) -> 力矩被释放(PULK)/限位 -> 编号冲突。
 * 每一步都**重新读位置**做判据，不靠猜。 */
static void diag_write(uint8_t id)
{
    uint8_t  m  = 0;
    uint16_t p0 = 0, p1 = 0;
    uint8_t  buf[64];
    char     cmd[32];
    int      n;
    int      tgt;

    printf("\n--- 写指令排查：%u 号 ---\n", (unsigned)id);

    /* ① 模式：马达模式下 PxxxxTyyyy 是「速度+时间」，不是位置 */
    if (servo_read_mode(id, &m) == SERVO_OK) {
        printf("  ① 当前模式 = %u（%s）\n", (unsigned)m, mode_name(m));
        if (m >= 5) {
            printf("     ⚠ 这是马达模式：位置指令在这里是「速度+时间」，\n");
            printf("       所以它不会「走 10 步」，而是转一段。先去 [3] 设回模式 1 再试。\n");
            return;
        }
    } else {
        printf("  ① 模式读不到（不代表失败，继续）\n");
    }

    /* ② 起点 */
    if (servo_read_pos(id, &p0) != SERVO_OK) {
        printf("  ② [!] 读不到起点，排查中止\n");
        return;
    }
    printf("  ② 起点 PWM = %u\n", (unsigned)p0);

    /* ③ 发一条定位指令，抓原始回包 —— 分辨「它有没有应答」 */
    tgt = ((int)p0 + 40 <= SERVO_PWM_MAX) ? ((int)p0 + 40) : ((int)p0 - 40);
    snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!", id, (unsigned)tgt, 300u);

    n = servo_sniff(cmd, buf, sizeof(buf), 500);
    printf("  ③ 发 %s\n     原始回包 %d 字节：", cmd, n);
    if (n <= 0) {
        printf("（一个字都没有）\n");
    } else {
        for (int i = 0; i < n && i < 48; i++) {
            unsigned char c = (unsigned char)buf[i];
            if (c >= 0x20 && c < 0x7f) putchar((int)c);
            else printf("\\x%02X", (unsigned)c);
        }
        printf("\n");
    }

    vTaskDelay(pdMS_TO_TICKS(600));
    if (servo_read_pos(id, &p1) == SERVO_OK && (int)p1 != (int)p0) {
        printf("     实测 PWM = %u（位移 %+d）\n", (unsigned)p1, (int)p1 - (int)p0);
        printf("  ✓ 动了：写链路本身没问题，之前不动是**暂时状态**（暂停或松力矩）\n");
        return;
    }
    printf("     实测 PWM = %u —— **没动**\n", (unsigned)p1);

    /* ④ 试 PDCT（解除 PDPT 暂停） */
    printf("  ④ 发 PDCT（解除暂停）后重试...\n");
    servo_resume(id);
    vTaskDelay(pdMS_TO_TICKS(300));
    (void)servo_move(id, (uint16_t)tgt, 300u);
    vTaskDelay(pdMS_TO_TICKS(600));
    if (servo_read_pos(id, &p1) == SERVO_OK && (int)p1 != (int)p0) {
        printf("     实测 PWM = %u（位移 %+d）\n", (unsigned)p1, (int)p1 - (int)p0);
        printf("  ✓ 动了 → **原因是 PDPT 暂停**。以后遇到就按 f 急救（它会先发 PDCT）\n");
        return;
    }
    printf("     仍然没动\n");

    /* ⑤ 试 PULR（恢复力矩） */
    printf("  ⑤ 发 PULR（恢复力矩）后重试...\n");
    servo_relock(id);
    vTaskDelay(pdMS_TO_TICKS(300));
    (void)servo_move(id, (uint16_t)tgt, 300u);
    vTaskDelay(pdMS_TO_TICKS(600));
    if (servo_read_pos(id, &p1) == SERVO_OK && (int)p1 != (int)p0) {
        printf("     实测 PWM = %u（位移 %+d）\n", (unsigned)p1, (int)p1 - (int)p0);
        printf("  ✓ 动了 → **原因是力矩被 PULK 释放**，PULR 可以恢复\n");
        return;
    }
    printf("     仍然没动\n");

    /* ⑥ 三种都不是：怀疑编号冲突或限位 */
    printf("\n  ⑥ PDCT / PULR 都试过仍不动。接下来查这两件（都不是软件能修的）：\n");
    printf("     1) **同一 ID 上是不是有两只舵机？**\n");
    printf("        之前出过编号被改的事故。验证：发 #255PID! 广播，数一下回包里\n");
    printf("        出现了几个不同的 #III。多于 1 个不同的号 = 编号冲突。\n");
    printf("     2) **是否设过限位 PSMI/PSMX？** 超出限位的目标会被直接拒绝。\n");
    printf("        验证：用 s 读当前值，然后往相反方向微调试试（一边动一边不动 = 限位）。\n");
    printf("\n");
}

/* 微调：先读当前位置，再按步长挪过去 */
static void nudge(uint8_t id, int delta)
{
    uint16_t cur = 0;
    if (!read_live(id, &cur, "")) return;

    int target = (int)cur + delta;
    if (target < SERVO_PWM_MIN) target = SERVO_PWM_MIN;
    if (target > SERVO_PWM_MAX) target = SERVO_PWM_MAX;

    servo_err_t se = servo_move(id, (uint16_t)target, 200);
    vTaskDelay(pdMS_TO_TICKS(320));

    /* ★ 必须读回：只打目标值等于自欺欺人 —— 之前这里只打目标，
     *   看起来"微调成功"，实际舵机根本没动。 */
    uint16_t after = 0;
    if (servo_read_pos(id, &after) != SERVO_OK) {
        printf("  微调：PWM%u -> 目标 %d（下发 %s），但**读不回位置**，无法确认\n",
               (unsigned)cur, target, servo_err_name(se));
        return;
    }

    int moved = (int)after - (int)cur;
    char b[32];
    fmt_angle_id(b, sizeof(b), id, (uint16_t)target);

    printf("  微调：PWM%u -> 目标 %d（%s）| 实测 PWM%u（相对起点 %+d 步）\n",
           (unsigned)cur, target, b, (unsigned)after, moved);

    if (moved == 0) {
        printf("     ⚠ 指令发出去了但**一步都没动**。按 t 做「写指令排查」，能当场分辨\n");
        printf("       是 PDPT 暂停 / 力矩被释放 / 还是在马达模式\n");
    } else if ((moved > 0 ? moved : -moved) < 5) {
        printf("     ⚠ 只动了 %d 步，远小于目标 %d 步（可能被限位挡住）\n", moved, delta);
    }
}

/* 前向声明：这两个函数的真身定义在文件中部（成对操作 / [7] 测速页），
 * 但调零页在前面就要用，所以这里先声明一次。 */
static bool    read_pos_retry(uint8_t id, uint16_t *pwm);
static uint8_t leg_partner(uint8_t id);
static void    fmt_pair_live(uint8_t id, char *out, size_t sz);
static bool    pair_delta(uint8_t id, uint8_t other, int *delta);

/* 记录当前位置：**先读、再锁、再钉住**。
 *
 * 为什么不能反过来（先 PULR 再读）—— 实测踩过的坑：
 *   松开力矩 -> 手掰到 1479 -> 发 PULR -> 舵机弹回上一条定位指令的目标 1500
 *   -> 这时候再读 PRAD 得到 1500，记下来的就是 1500，等于白掰。
 * 手册说 PULR 是「以当前的位置恢复扭力」，但实测它恢复的是目标寄存器，
 * 不是物理手掰位置。
 *
 * 所以顺序必须是：
 *   1) 力矩释放状态下先读 PRAD（此时读到的就是真实手掰位置）
 *   2) 用**定位指令**停在这个位置 —— 既恢复力矩又钉住，一举两得，不依赖 PULR 语义
 *   3) 复核一次，确认没跑
 */
static bool relock_and_read(uint8_t id, uint16_t *pwm)
{
    uint16_t hand = 0;

    /* ① 力矩释放中读真实位置 */
    if (!read_pos_retry(id, &hand)) {
        printf("  [x] 读不到角度（力矩释放中 PRAD 无应答），本次记录失败\n");
        printf("      先按 r 释放力矩，再用 a/d 微调一下、看状态行的「现在位置」有没有变\n");
        return false;
    }

    /* ② 成对锁定：同腿的另一只也必须一起锁，否则连杆只被一边卡住会别劲 */
    uint8_t  pb    = leg_partner(id);
    uint16_t pb_pw = 0;

    if (pb && read_pos_retry(pb, &pb_pw)) {
        uint8_t  ids[2] = { id, pb };
        uint16_t pws[2] = { hand, pb_pw };
        servo_burst(ids, pws, 2, 500);       /* 一条消息，同时生效 */
        vTaskDelay(pdMS_TO_TICKS(300));
    } else {
        servo_move(id, hand, 500);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    /* ③ 复核：允许 ±8 步（约 1 度）的抖动，超出只警告不改值 */
    uint16_t chk = 0;
    if (read_pos_retry(id, &chk)) {
        int d = (int)chk - (int)hand;
        if (d < 0) d = -d;
        if (d > 8) {
            printf("  [!] 锁定后位置偏了 %d 步（记的是 %u，现在是 %u），建议再按一次重记\n",
                   (int)((int)chk - (int)hand), (unsigned)hand, (unsigned)chk);
        }
    }

    *pwm = hand;      /* 记的一定是手掰时的位置 */
    return true;
}

/* ============================================================ 上电恢复 */



/* ============================================================ 成对操作 */
/*
 * 同一条腿的两个舵机是用小腿连杆耦合在一起的：
 *   1 ↔ 2 同一条腿
 *   3 ↔ 4 同一条腿
 *
 * 只动其中一个，另一个被连杆卡住 —— 会顶死、堵转、甚至崩齿。
 * 所以释放力矩 / 恢复力矩 / 定位 都必须**打包成一条消息同时下发**。
 */

static const uint8_t k_leg_pair[2][2] = { { 1, 2 }, { 3, 4 } };

/* 给定一个舵机号，找出它同腿的另一个 */
static uint8_t leg_partner(uint8_t id)
{
    for (int p = 0; p < 2; p++) {
        if (k_leg_pair[p][0] == id) return k_leg_pair[p][1];
        if (k_leg_pair[p][1] == id) return k_leg_pair[p][0];
    }
    return 0;
}

/* 成对释放力矩：PULK 不是定位指令，不能塞进 {} 打包，只能连发两条。
 * 两条紧挨着发（间隔不到 1ms），两只舵机基本同时松手。
 * 锁定力矩不走这里 —— 锁定是用定位指令 servo_burst() 做的（见 relock_and_read）。 */
static void pair_unlock(uint8_t id)
{
    uint8_t b = leg_partner(id);
    servo_unlock(id);
    if (b) servo_unlock(b);
}

/* 成对读取并算出两只的 PWM 差值（用最后读到的值）。
 * 差值为 0 说明两只完全同步；差值大说明连杆在别劲。 */
static bool pair_delta(uint8_t id, uint8_t other, int *delta)
{
    uint16_t a = 0, b = 0;
    if (!read_pos_retry(id, &a))    return false;
    if (!read_pos_retry(other, &b)) return false;

    *delta = (int)a - (int)b;
    return true;
}

/* 生成「1号 PWM1495 -0.7度 | 2号 PWM1576 +10.3度」这样的一行。
 * 同腿的两只一起读、一起显示 —— 只看一只判断不了连杆有没有别劲。 */
static void fmt_pair_live(uint8_t id, char *out, size_t sz)
{
    uint8_t pb = leg_partner(id);

    char a[44], b[44];

    uint16_t p = 0;
    if (read_pos_retry(id, &p)) {
        char tmp[32];
        fmt_angle_id(tmp, sizeof(tmp), id, p);
        snprintf(a, sizeof(a), "%u号 %s", (unsigned)id, tmp);
    } else {
        snprintf(a, sizeof(a), "%u号 读不到", (unsigned)id);
    }

    if (pb != 0) {
        uint16_t q = 0;
        if (read_pos_retry(pb, &q)) {
            char tmp[32];
            fmt_angle_id(tmp, sizeof(tmp), pb, q);
            snprintf(b, sizeof(b), "%u号 %s", (unsigned)pb, tmp);
        } else {
            snprintf(b, sizeof(b), "%u号 读不到", (unsigned)pb);
        }
    } else {
        snprintf(b, sizeof(b), "--");
    }

    snprintf(out, sz, "%s | %s", a, b);
}

/* ============================================================ 1 调零 */

void servo_page_zero(void)
{
    uint8_t sel = 0;       /* 0 = 未选中 */
    uint8_t phase = 0;     /* 0 已释放 / 1 已记水平 / 2 再释放 / 3 已完成 */

    printf("\n=== [1] 调零（成对模式）===\n");
    printf("1↔2 是同一条腿，3↔4 是同一条腿。\n");
    printf("选一只舵机时，它同腿的另一只会**一起释放力矩**（不然连杆会别劲、顶死）。\n");
    printf("掰到位后再按同一个数字：两只一起锁定 + 记当前角度。\n");
    printf("第一次记的是【水平】，第二次记的是【竖直】。\n");

    for (;;) {
        printf("\n");
        if (sel == 0) {
            printf("  [调零] 还没选舵机。按 1/2/3/4 选，q 返回。\n");
        } else {
            const char *st = "已释放，等掰到【水平】";
            if (phase == 1)      st = "水平已记，再按一次释放，去掰【竖直】";
            else if (phase == 2) st = "已释放，等掰到【竖直】";
            else if (phase == 3) st = "水平+竖直都记好了";

            servo_cal_t c;
            servo_cal_load(sel, &c);

            char h[32] = "--", v[32] = "--";
            if (CAL_HAS_H(c.flags)) fmt_angle_id(h, sizeof(h), sel, c.pos_h);
            if (CAL_HAS_V(c.flags)) fmt_angle_id(v, sizeof(v), sel, c.pos_v);

            /* 每次都实时读**同腿两只**直接显示在状态行。
             * 只读一只是不够的 —— 连杆耦合的另一只必须一起看，
             * 才能判断它们是不是在互相别劲。 */
            char now[128];
            fmt_pair_live(sel, now, sizeof(now));

            printf("  [调零] 选中 %u 号（同腿 %u 号，成对释放）| %s\n",
                   (unsigned)sel, (unsigned)leg_partner(sel), st);
            printf("         现在位置：%s\n", now);
            printf("         已记水平：%s   已记竖直：%s\n", h, v);
            printf("  a/d 微调(%d步)  w 换步长  r 重新释放  s 详细读数  c 清除已记  q 返回\n", s_zero_step);
        printf("  p ★ 把当前位置设为这只舵机的【上电自启位置】\n");
        printf("  t ★ 写指令排查（a/d 按了不动时用）\n");
        }
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') {
            printf("  -> 退回主菜单\n");
            return;
        }

        /* ★ p：把「当前位置」设为这只舵机的【上电自启位置】(PCSD)
         *
         * PCSD 存的是**原始 PWM 数值**，所以：
         *   - 设完之后，这只舵机上电会自己回到这个位置
         *   - 一旦又切了模式（PMOD），必须重新按 p，否则上电会回错位 */
        if (k == 'p') {
            if (sel == 0) {
                printf("  先按 1~4 选一只舵机\n");
                continue;
            }

            uint16_t pwm0 = 0;
            bool have = read_pos_retry(sel, &pwm0);

            printf("\n  把 %u 号的**当前位置**设为上电自启位置？\n", (unsigned)sel);
            if (have) printf("       当前位置 = %u\n", (unsigned)pwm0);
            else      printf("       读不到当前位置（PCSD 仍然会按舵机内部现值写入）\n");
            printf("       y 确认，其它键取消 > ");

            char y;
            if (!console_read_key(&y, 600000) || y != 'y') {
                printf("\n  已取消\n");
                continue;
            }
            printf("\n");

            servo_err_t e = servo_set_boot_pos(sel);
            printf("  PCSD -> %s\n", servo_err_name(e));

            if (have) {
                leg_cal_set_boot_written(sel, pwm0);
                printf("  已记录：%u 号上电自启位置 = %u\n", (unsigned)sel, (unsigned)pwm0);
            }
            printf("  -> 这只舵机上电会自己回到该位置；切过模式要重新按 p\n");
            continue;
        }

        /* s：显示舵机【当前实际角度】，不再显示存档值 */
        if (k == 's') {
            if (sel == 0) {
                printf("  还没选舵机\n");
                continue;
            }
            uint16_t pwm = 0;
            servo_err_t e = SERVO_ERR_TIMEOUT;
            for (int r = 0; r < 3; r++) {
                e = servo_read_pos(sel, &pwm);
                if (e == SERVO_OK) break;
                vTaskDelay(pdMS_TO_TICKS(20));
            }

            if (e != SERVO_OK) {
                printf("  [!] 读不到 %u 号位置（%s）\n", (unsigned)sel, servo_err_name(e));
                /* 兜底：原样抓一次总线，看到底是没回还是格式不认识 */
                char cmd[16];
                uint8_t buf[32];
                snprintf(cmd, sizeof(cmd), "#%03uPRAD!", (unsigned)sel);
                int n = servo_sniff(cmd, buf, sizeof(buf), 250);
                if (n <= 0) {
                    printf("       原始抓包：一个字都没回 —— 这只舵机没响应 PRAD\n");
                    printf("       检查：TX/RX 是否交叉、是否共地、ID 对不对\n");
                } else {
                    printf("       原始抓包 %d 字节：", n);
                    for (int i = 0; i < n; i++) {
                        unsigned char ch = (unsigned char)buf[i];
                        if (ch >= 0x20 && ch < 0x7f) putchar((int)ch);
                        else printf("\\x%02X", (unsigned)ch);
                    }
                    printf("\n");
                }
                continue;
            }

            /* 成对读取：同腿的另一只一起读，两只的数值放在一起才能判断有没有别劲 */
            uint8_t pb = leg_partner(sel);

            char pairbuf[128];
            fmt_pair_live(sel, pairbuf, sizeof(pairbuf));
            printf("  %s\n", pairbuf);

            if (pb != 0) {
                int d = 0;
                if (pair_delta(sel, pb, &d)) {
                    printf("       同腿 PWM 差值：%d 步", d);
                    if (d > 40 || d < -40) printf("  ⚠ 偏大，连杆可能别劲\n");
                    else                    printf("\n");
                }
            }

            uint8_t md = 0;
            if (servo_read_mode(sel, &md) == SERVO_OK) {
                printf("       当前模式：%u%s\n", (unsigned)md, (md >= 5) ? "（马达模式，位置读数含义不同）" : "");
            }

            char vol[40];
            if (servo_read_voltage(sel, vol, sizeof(vol)) == SERVO_OK) {
                printf("       电压回包：%s\n", vol);
            }

            servo_cal_t c;
            servo_cal_load(sel, &c);
            if (CAL_HAS_H(c.flags))
                printf("       与已记水平角相差 %+d 步\n", (int)pwm - (int)c.pos_h);
            if (CAL_HAS_V(c.flags))
                printf("       与已记竖直角相差 %+d 步\n", (int)pwm - (int)c.pos_v);
            if (!CAL_HAS_H(c.flags) && !CAL_HAS_V(c.flags))
                printf("       这只还没记过水平/竖直\n");
            continue;
        }

        /* w：循环切换微调步长 10 -> 20 -> 40 -> 80 -> 10
         *   用来验证「按了不动」是不是舵机死区太小的问题 */
        if (k == 'w') {
            if (s_zero_step == 10)      s_zero_step = 20;
            else if (s_zero_step == 20) s_zero_step = 40;
            else if (s_zero_step == 40) s_zero_step = 80;
            else                        s_zero_step = 10;
            printf("  -> 微调步长改为 %d 步（约 %.2f 度）\n",
                   s_zero_step, (float)s_zero_step / 7.4074f);
            continue;
        }

        /* t：写指令排查 —— a/d 按了不动时用它分辨原因 */
        if (k == 't') {
            if (sel == 0) {
                printf("  先按 1~4 选一只舵机\n");
                continue;
            }
            diag_write(sel);
            continue;
        }

        if (k == 'a' || k == 'd') {
            if (sel == 0) {
                printf("  先按 1~4 选一只舵机\n");
                continue;
            }
            /* 微调只动一只 —— 此时同腿的另一只是锁住的，
             * 连杆会挡路，所以微调前必须先成对松力（按 r） */
            nudge(sel, (k == 'd') ? +s_zero_step : -s_zero_step);
            printf("     注意：微调只动这一只，同腿 %u 号如果锁着会别劲，先按 r\n",
                   (unsigned)leg_partner(sel));
            continue;
        }

        /* r：重新释放力矩（微调之后想继续手掰） */
        if (k == 'r') {
            if (sel == 0) {
                printf("  先按 1~4 选一只舵机\n");
                continue;
            }
            pair_unlock(sel);
            uint8_t pb = leg_partner(sel);
            printf("  已发释放指令（%u 号和 %u 号一起松，它们是同一条腿）\n",
                   (unsigned)sel, (unsigned)pb);
            printf("  「咔」一下、手上没阻力才算松开；没松开再按一次 r（不回包是正常的）\n");
            continue;
        }

        /* c：清掉这只已经记的水平/竖直角，从头再来。
         * 记错了（比如误记成 1500）就靠它擦干净。 */
        if (k == 'c') {
            if (sel == 0) {
                printf("  先按 1~4 选一只舵机\n");
                continue;
            }
            servo_cal_t c;
            servo_cal_load(sel, &c);
            uint8_t keep = (uint8_t)(c.flags & CAL_FLAG_ENABLED);   /* 保留启用位 */
            uint8_t rst  = (uint8_t)(c.restore);
            memset(&c, 0, sizeof(c));
            c.flags   = keep;
            c.restore = rst;
            servo_cal_save(sel, &c);
            phase = 0;
            pair_unlock(sel);
            printf("  -> 已清除 %u 号的水平和竖直角（%u 号一起松力），重新掰到【水平】\n",
                   (unsigned)sel, (unsigned)leg_partner(sel));
            continue;
        }

        if (k < '1' || k > '4') {
            printf("  [!] 本页只认 1~4 / a / d / w / r / s / c / p / t / q，你按的是 '%c'\n", k);
            continue;
        }

        uint8_t id = (uint8_t)(k - '0');

        /* 换舵机 */
        if (sel != id) {
            if (servo_ping(id, 200) != SERVO_OK) {
                printf("  [!] %u 号没有应答（PID 检测失败），仍然切过去试试\n",
                       (unsigned)id);
            }
            sel = id;
            phase = 0;
            pair_unlock(sel);
            printf("  -> 选中 %u 号（同腿的 %u 号一起松力），掰到【水平】位置后按 %c\n",
                   (unsigned)sel, (unsigned)leg_partner(sel), k);
            continue;
        }

        /* 同一个舵机：按相位推进 */
        if (phase == 0) {
            uint16_t pwm = 0;
            if (!relock_and_read(sel, &pwm)) continue;
            servo_cal_set_pos(sel, false, pwm);

            char b[32];
            fmt_angle_id(b, sizeof(b), sel, pwm);
            printf("  -> 已记【水平】：%s\n", b);
            printf("     再按 %c 释放力矩，掰到【竖直】位置\n", k);
            phase = 1;
        } else if (phase == 1) {
            pair_unlock(sel);
            printf("  -> 已发释放指令（成对），掰到【竖直】位置后按 %c\n", k);
            phase = 2;
        } else if (phase == 2) {
            uint16_t pwm = 0;
            if (!relock_and_read(sel, &pwm)) continue;
            servo_cal_set_pos(sel, true, pwm);

            char b[32];
            fmt_angle_id(b, sizeof(b), sel, pwm);
            printf("  -> 已记【竖直】：%s\n", b);
            printf("     %u 号调零完成，水平竖直都存好了\n", (unsigned)sel);
            phase = 3;
        } else {
            /* 已完成，再按一次从头重记 */
            servo_cal_t c;
            servo_cal_load(sel, &c);
            c.flags &= (uint8_t)~(CAL_FLAG_H | CAL_FLAG_V);
            c.pos_h = 0;
            c.pos_v = 0;
            servo_cal_save(sel, &c);
            pair_unlock(sel);
            printf("  -> 已清掉旧角度，重新开始：成对释放力矩，掰到【水平】\n");
            phase = 0;
        }
    }
}

/* ============================================================ 2 上电恢复 */



/* ============================================================ 3 双舵机旋转 */


/* ============================================================ 4 全部回中位 */

void servo_page_center(void)
{
    printf("\n=== [2] 全部回零位（装腿用）===\n");
    printf("⚠ 四只舵机的机械零位**不一样**，因为安装朝向不同：\n");
    printf("     1 号 -> PWM %d\n", SERVO_ZERO_1);
    printf("     2 号 -> PWM %d\n", SERVO_ZERO_2);
    printf("     3 号 -> PWM %d\n", SERVO_ZERO_3);
    printf("     4 号 -> PWM %d\n", SERVO_ZERO_4);
    printf("  这四只除了 1 号以外，都是「向上 PWM 减小」\n\n");
    printf("建议顺序：\n");
    printf("  1) 按 a 让四只各自回自己的零位\n");
    printf("  2) 在这个位置装腿（舵盘齿纹尽量对齐零位）\n");
    printf("  3) 回 [9] 腿部标定页，对每只按 z 记零位（实测值覆盖上面的数）\n");
    printf("注意：装完腿，之前的零位全部作废，必须重新记！\n\n");

    for (;;) {
        printf("  a 全部回零位 | 1~4 单只回零位(同腿成对) | n 输入任意编码全部去该点\n");
        printf("  t 读一次角度 | q 返回\n");
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') {
            printf("  -> 退回主菜单\n");
            return;
        }

        if (k == 'a') {
            /* 四只零位各不相同，不能用广播（广播只能发同一个 PWM）。
             * 按腿成对打包，每条腿一条指令同时生效。 */
            for (int leg = 0; leg < 2; leg++) {
                uint8_t a1 = k_leg_pair[leg][0];
                uint8_t a2 = k_leg_pair[leg][1];

                uint8_t  ids[2] = { a1, a2 };
                uint16_t pws[2] = { mech_zero_of(a1), mech_zero_of(a2) };

                servo_burst(ids, pws, 2, 1000);
                printf("  -> 腿%d：%u 号 -> %u，%u 号 -> %u\n",
                       leg + 1,
                       (unsigned)a1, (unsigned)pws[0],
                       (unsigned)a2, (unsigned)pws[1]);
                vTaskDelay(pdMS_TO_TICKS(120));
            }
            vTaskDelay(pdMS_TO_TICKS(1400));

            for (uint8_t id = 1; id <= SERVO_CAL_SLOTS; id++) {
                uint16_t pwm = 0;
                uint16_t z   = mech_zero_of(id);
                if (servo_read_pos(id, &pwm) == SERVO_OK) {
                    printf("     %u 号现在 PWM %u（目标 %u，差 %d 步）\n",
                           (unsigned)id, (unsigned)pwm, (unsigned)z,
                           (int)pwm - (int)z);
                } else {
                    printf("     %u 号没应答\n", (unsigned)id);
                }
            }
            printf("  现在可以装腿了。装完记得回 [9] 重新记零位。\n");
            continue;
        }

        if (k >= '1' && k <= '4') {
            uint8_t id = (uint8_t)(k - '0');
            uint8_t pb = leg_partner(id);

            /* 同腿两只必须一起动，单只会顶死 */
            uint8_t  ids[2] = { id, pb };
            uint16_t pws[2] = { mech_zero_of(id), mech_zero_of(pb) };
            size_t   n = (pb != 0) ? 2 : 1;

            servo_burst(ids, pws, n, 1000);
            printf("  -> %u 号 -> %u%s\n", (unsigned)id, (unsigned)pws[0],
                   (pb != 0) ? "（连同同腿的另一个）" : "");
            vTaskDelay(pdMS_TO_TICKS(1200));

            uint16_t pwm = 0;
            if (servo_read_pos(id, &pwm) == SERVO_OK) {
                printf("     到位读数 PWM %u\n", (unsigned)pwm);
            }
            continue;
        }

        if (k == 't') {
            for (uint8_t id = 1; id <= SERVO_CAL_SLOTS; id++) {
                uint16_t pwm = 0;
                if (servo_read_pos(id, &pwm) == SERVO_OK) {
                    int z = (int)mech_zero_of(id);
                    printf("     %u 号：PWM%u（零位 %d，偏 %+d 步，约 %+.1f 度）\n",
                           (unsigned)id, (unsigned)pwm, z,
                           (int)pwm - z,
                           (float)((int)pwm - z) / 7.4074f);
                } else {
                    printf("     %u 号没应答\n", (unsigned)id);
                }
            }
            continue;
        }

        /* ★ n：手动输入一个目标编码，四条腿（按腿成对）全部去这个点
         *   你要的「回0位可以自己输入数字跑到哪个点」。 */
        if (k == 'n') {
            printf("\n  输入目标编码（%d~%d），回车结束 > ", SERVO_PWM_MIN, SERVO_PWM_MAX);

            char line[16];
            if (!console_read_line(line, sizeof(line), 600000)) {
                printf("\n  超时\n");
                continue;
            }

            int v = 0;
            bool ok = false;
            for (const char *q = line; *q; q++) {
                if (*q >= '0' && *q <= '9') { v = v * 10 + (*q - '0'); ok = true; }
                else if (*q == ' ') continue;
                else { ok = false; break; }
            }
            if (!ok || v < SERVO_PWM_MIN || v > SERVO_PWM_MAX) {
                printf("  [!] 编码要在 %d~%d\n", SERVO_PWM_MIN, SERVO_PWM_MAX);
                continue;
            }

            printf("  -> 四只全部去 %d（按腿成对下发，避免连杆别劲）\n", v);

            for (int leg = 0; leg < 2; leg++) {
                uint8_t  ids[2] = { k_leg_pair[leg][0], k_leg_pair[leg][1] };
                uint16_t pws[2] = { (uint16_t)v, (uint16_t)v };
                servo_burst(ids, pws, 2, 1000);
                vTaskDelay(pdMS_TO_TICKS(120));
            }
            vTaskDelay(pdMS_TO_TICKS(1200));

            for (uint8_t id = 1; id <= SERVO_CAL_SLOTS; id++) {
                uint16_t pwm = 0;
                if (servo_read_pos(id, &pwm) == SERVO_OK) {
                    printf("     %u 号现在 PWM %u（目标 %d，差 %+d 步）\n",
                           (unsigned)id, (unsigned)pwm, v, (int)pwm - v);
                } else {
                    printf("     %u 号没应答\n", (unsigned)id);
                }
            }
            continue;
        }

        printf("  [!] 本页只认 a / 1~4 / n / t / q，你按的是 '%c'\n", k);
    }
}

/* ============================================================ 5 马达模式 */

static const char *mode_name(uint8_t m)
{
    switch (m) {
    case 1: return "舵机 270度 顺时针";
    case 2: return "舵机 270度 逆时针";
    case 3: return "舵机 180度 顺时针";

    case 4: return "舵机 180度 逆时针";
    case 5: return "马达 定圈 顺时针（T=圈数）";
    case 6: return "马达 定圈 逆时针（T=圈数）";
    case 7: return "马达 定时 顺时针（T=秒数）";
    case 8: return "马达 定时 逆时针（T=秒数）";
    default: return "未知";
    }
}

/* ============================================================ 3 模式设定
 *
 * ★ 原 [3] 是「马达模式试用」，会让人真的去转舵机。
 *   按 2026-12-11 的要求改成**只设模式、不转**：这一页只回答
 *   "这只舵机现在是模式几、要改成模式几"。 */
void servo_page_mode(void)
{
    uint8_t sel = 1;

    printf("\n=== [3] 舵机模式设定（只设模式，不转）===\n");
    printf("  1 = 舵机 270度 顺   2 = 舵机 270度 逆   3 = 舵机 180度 顺   4 = 舵机 180度 逆\n");
    printf("  5 = 马达 定圈 顺     6 = 马达 定圈 逆     7 = 马达 定时 顺     8 = 马达 定时 逆\n");
    printf("  ★ 模式存在舵机 EEPROM，断电不丢；★★ 改过模式后上电自启位(PCSD)必须重设 ★★\n\n");

    for (;;) {
        uint8_t m = 0;
        bool have = (servo_read_mode(sel, &m) == SERVO_OK);

        printf("  选中 %u 号 | 当前模式：%s\n",
               (unsigned)sel,
               have ? mode_name(m) : "读不到（不代表坏，可能正忙）");
        printf("  1~4 选舵机 | m 设定模式(1~8) | r 重读模式 | q 返回\n");
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') {
            printf("  -> 退回主菜单\n");
            return;
        }

        if (k >= '1' && k <= '4') {
            sel = (uint8_t)(k - '0');
            printf("  -> 选中 %u 号\n", (unsigned)sel);
            continue;
        }

        if (k == 'r') {
            if (servo_read_mode(sel, &m) == SERVO_OK) {
                printf("  -> %u 号当前模式 %u（%s）\n",
                       (unsigned)sel, (unsigned)m, mode_name(m));
            } else {
                printf("  [!] 读不到 %u 号的模式\n", (unsigned)sel);
            }
            continue;
        }

        if (k == 'm') {
            printf("\n  要设成模式几（1~8），直接按键，其它键取消 > ");
            char mc;
            if (!console_read_key(&mc, 600000) || mc < '1' || mc > '8') {
                printf("\n  已取消\n");
                continue;
            }
            uint8_t nm = (uint8_t)(mc - '0');

            printf("%u（%s）\n", (unsigned)nm, mode_name(nm));
            printf("  确认把 %u 号设成模式 %u？y 确认 > ", (unsigned)sel, (unsigned)nm);

            char y;
            if (!console_read_key(&y, 600000) || y != 'y') {
                printf("\n  已取消\n");
                continue;
            }
            printf("\n");

            /* servo_set_mode 内部会等回包（最长 300ms），随后必须给 EEPROM 留写时间 */
            servo_set_mode(sel, nm);
            vTaskDelay(pdMS_TO_TICKS(600));

            if (servo_read_mode(sel, &m) == SERVO_OK && m == nm) {
                printf("  -> %u 号现在是模式 %u（%s）✓\n",
                       (unsigned)sel, (unsigned)m, mode_name(m));
            } else {
                printf("  -> 已下发，但这只没确认回来（读不到不代表失败）\n");
            }
            printf("  ★ 模式变过 -> 记得回 [1] 调零页按 p 重设上电自启位置\n");
            continue;
        }

        printf("  [!] 本页只认 1~4 / m / r / q，你按的是 '%c'\n", k);
    }
}

/* ============================================================ 4 跳跃断点调试
 *
 * ★ 用一只**不在机器人上的**舵机做断点调试，避免机械结构损毁。
 *
 * 完整跳跃流程（6 步，顺序**保持原样，不动**）：
 *   1) 舵机模式回到 1200
 *   2) 切马达定圈模式
 *   3) 定圈起转（**与第 1 步同一个 servo_move、同样的参数形式**）
 *   4) 手动刹停（PDST，打印从起转算起多少 ms）
 *   5) 切回舵机模式 1
 *   6) 回到 1200
 *
 * ★ 第 3、4 步拆开是为了分别测"转"和"停"的时间；
 *   合并版本按 g 连续跑（起转后等 c 设的毫秒数自动刹停）。 */
#define JSTEP_CNT  6

/* 每步状态：0 未执行 / 1 成功 / 2 失败 / 3 未判定 */
#define JS_NONE    0u
#define JS_OK      1u
#define JS_FAIL    2u
#define JS_UNK     3u

static uint8_t  s_jump_sel  = 1;
static uint8_t  s_jump_mode = SERVO_MOTOR_CW_TURNS;   /* 5 = 定圈顺 */
static uint16_t s_jump_t    = 1200;   /* T 值：与第 1 步的 T 相同，发的时候补零成 4 位 */
static uint16_t s_jump_pwm  = 2500;   /* 速度 PWM，2500 = 最快 */
static uint16_t s_jump_home = 1200;   /* 回归目标 */
static uint16_t s_jump_auto = 500;    /* g 连续跑时，起转后等多久自动刹停 */
/* ★ 第 4 步用哪种「停止」方式 —— 这是当前要定的核心问题。
 *
 *   PDST 已实测不满足需求：停是停住了，但之后所有运动指令都失效（卡在 981）。
 *   所以做成可切换，把几种候选一次测完：
 *
 *     0 = PDST           停止（松力矩）        —— 已知会卡死，留作对照
 *     1 = PDPT           暂停（保力矩）        —— 只冻结，不动状态
 *     2 = PDPT -> PDCT   暂停再解除            —— 解除后可能又能动
 *     3 = PDST -> PULR   停止后重新上力        —— 靠 PULR 把状态救回来
 *     4 = PDPT -> PDCT -> 定位钉住当前位置     —— 解除暂停后立即用定位指令把剩余行程覆盖掉
 *
 *   判据（两条都要满足）：
 *     ① 这一步能让它停下来
 *     ② 第 5 步切模式后，第 6 步还能正常运动 */
static uint8_t s_jump_stopmode = 1;

static const char *jstop_name(uint8_t m)
{
    switch (m) {
    case 0: return "PDST 停止（松力矩）";
    case 1: return "PDPT 暂停（保力矩）";
    case 2: return "PDPT -> PDCT（暂停再解除）";
    case 3: return "PDST -> PULR（停止后重新上力）";
    case 4: return "PDPT -> PDCT -> 定位钉住当前位置";
    default: return "?";
    }
}

static int      s_jump_at   = 0;
static uint8_t  s_jump_res[JSTEP_CNT + 1];
static int64_t  s_jump_t0   = 0;

static const char *jstep_title(int s)
{
    switch (s) {
    case 1: return "回 1200（舵机模式）";
    case 2: return "切马达定圈模式";
    case 3: return "定圈起转（不自动停）";
    case 4: return "手动刹停（PDST）";
    case 5: return "切回舵机模式 1";
    case 6: return "回 1200";
    default: return "?";
    }
}

static char jstep_mark(int s)
{
    if (s < 1 || s > JSTEP_CNT) return '?';
    switch (s_jump_res[s]) {
    case JS_OK:   return 'O';
    case JS_FAIL: return 'X';
    case JS_UNK:  return '?';
    default:      return '-';
    }
}

static long long jstep_elapsed_ms(void)
{
    if (s_jump_t0 <= 0) return 0;
    return (long long)((esp_timer_get_time() - s_jump_t0) / 1000);
}

/* 回回归目标：servo_move(id, 1200, 1200) —— 这就是第 1 步的调用 */
static int jstep_goto_home(uint8_t id)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!", (unsigned)id, (unsigned)s_jump_home, 1200u);

    printf("     发：%s（舵机模式，等 1500ms）\n", cmd);
    (void)servo_move(id, s_jump_home, 1200u);
    vTaskDelay(pdMS_TO_TICKS(1500));

    uint16_t p = 0;
    if (servo_read_pos(id, &p) != SERVO_OK) {
        printf("     位置读不到 —— 无法判定（记为未判定）\n");
        return JS_UNK;
    }

    int d = (int)p - (int)s_jump_home;
    printf("     位置 = %u（目标 %u，差 %+d 步）\n",
           (unsigned)p, (unsigned)s_jump_home, d);

    if (d <= 20 && d >= -20) { printf("     ✓ 已到位（±20 步以内）\n"); return JS_OK; }
    printf("     ✗ 没到位（差 %d 步，约 %.1f 度）\n", d, (float)d / 7.4074f);
    return JS_FAIL;
}

/* 切模式并回读确认 */
static int jstep_set_mode(uint8_t id, uint8_t mode)
{
    printf("     发 #%03uPMOD%u!，等 900ms 写 EEPROM\n", (unsigned)id, (unsigned)mode);
    servo_set_mode(id, mode);
    vTaskDelay(pdMS_TO_TICKS(900));

    uint8_t m = 0;
    if (servo_read_mode(id, &m) != SERVO_OK) {
        printf("     模式读不到 —— 无法确认（未判定，读不到不等于失败）\n");
        return JS_UNK;
    }

    printf("     回读模式 = %u\n", (unsigned)m);
    if (m == mode) { printf("     ✓ 已是模式 %u\n", (unsigned)mode); return JS_OK; }
    printf("     ✗ 回读是 %u，不是 %u\n", (unsigned)m, (unsigned)mode);
    return JS_FAIL;
}

/* 发送 PDST 并打印从起转起的时间 */
static void jstep_stop_now(const char *why)
{
    servo_err_t e = servo_stop(s_jump_sel);
    long long ms = jstep_elapsed_ms();

    printf("     %s -> 发 #%03uPDST!（%s）\n", why, (unsigned)s_jump_sel, servo_err_name(e));
    if (ms > 0) {
        printf("     ★ 从起转算起：**%lld ms**（约 %.2f 圈，按全速 1.3s/圈估算）\n",
               ms, (double)ms / 1300.0);
    } else {
        printf("     （还没起转过）\n");
    }

    vTaskDelay(pdMS_TO_TICKS(500));
}

/* 执行第 step 步 */
static void jstep_run(int step)
{
    uint8_t id = s_jump_sel;

    if (step < 1 || step > JSTEP_CNT) return;

    printf("\n  ── 第 %d/%d 步：%s ──\n", step, JSTEP_CNT, jstep_title(step));

    switch (step) {
    case 1:
        /* 读到不是模式 1 才切，读不到就照常回位（原样，不动） */
        {
            uint8_t m = 0;
            if (servo_read_mode(id, &m) == SERVO_OK && m != 1) {
                printf("     当前模式 %u 不是舵机模式，先切回模式 1\n", (unsigned)m);
                (void)jstep_set_mode(id, 1);
            }
        }
        s_jump_res[1] = (uint8_t)jstep_goto_home(id);
        break;

    case 2:
        s_jump_res[2] = (uint8_t)jstep_set_mode(id, s_jump_mode);
        break;

    case 3:
        /* ★★★ 报文与第 1 步**完全一致**，一个字节都不差 ★★★
         *
         *   第 1 步： (void)servo_move(id, s_jump_home, 1200u);
         *   第 3 步： (void)servo_move(id, s_jump_home, 1200u);   ← 同一句话
         *
         *   两处是同一个函数、同一组参数，报文逐字节相同：
         *       #001P1200T1200!
         *
         *   唯一的变量是**舵机模式**（第 2 步已切到马达定圈模式）。
         *   同一串字节在不同模式下的行为：
         *       模式 1（舵机）   -> 去 PWM 1200 的位置（这正是第 1 步在做的事）
         *       模式 5（马达定圈）-> 速度 |1200-1500| = 300，转 1200 圈
         *   所以这一步验证的就是「同一串包，换个模式能不能转」。
         *
         *   不自动停；停靠第 4 步或按 k。 */
        {
            char cmd[24];
            snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!",
                     (unsigned)id, (unsigned)s_jump_home, 1200u);

            printf("     发：%s（与第 1 步逐字节相同，只是模式变了）\n", cmd);
            (void)servo_move(id, s_jump_home, 1200u);
            s_jump_t0 = esp_timer_get_time();

            printf("     ▶ 已发出，不自动停。按 k 立即刹停（会打时间），或按 d 进第 4 步\n");
            s_jump_res[3] = JS_UNK;
        }
        break;

    case 4:
        /* ★ 按 s_jump_stopmode 选择的停止方式执行，并打印结果 + 从起转起的时间 */
        {
            long long ms0 = jstep_elapsed_ms();
            char r0[16] = "", r1[16] = "", r2[16] = "";

            printf("     停止方式 %u：%s\n",
                   (unsigned)s_jump_stopmode, jstop_name(s_jump_stopmode));
            if (ms0 > 0) {
                printf("     （此时已转 %lld ms，约 %.2f 圈）\n", ms0, (double)ms0 / 1300.0);
            }

            if (s_jump_stopmode == 0) {
                servo_err_t e = servo_stop(id);
                snprintf(r0, sizeof(r0), "%s", servo_err_name(e));
                printf("     -> 已发 #%03uPDST!（%s）\n", (unsigned)id, r0);
            } else if (s_jump_stopmode == 1) {
                servo_err_t e = servo_pause(id);
                snprintf(r0, sizeof(r0), "%s", servo_err_name(e));
                printf("     -> 已发 #%03uPDPT!（%s）\n", (unsigned)id, r0);
            } else if (s_jump_stopmode == 2) {
                servo_pause(id);
                vTaskDelay(pdMS_TO_TICKS(200));
                servo_err_t e = servo_resume(id);
                snprintf(r1, sizeof(r1), "%s", servo_err_name(e));
                printf("     -> PDPT 后等 200ms -> 已发 #%03uPDCT!（%s）\n", (unsigned)id, r1);
            } else if (s_jump_stopmode == 3) {
                servo_stop(id);
                vTaskDelay(pdMS_TO_TICKS(200));
                servo_err_t e = servo_relock(id);
                snprintf(r1, sizeof(r1), "%s", servo_err_name(e));
                printf("     -> PDST 后等 200ms -> 已发 #%03uPULR!（%s）\n", (unsigned)id, r1);
            } else {
                uint16_t cur = 0;
                bool have = (servo_read_pos(id, &cur) == SERVO_OK);
                servo_pause(id);
                vTaskDelay(pdMS_TO_TICKS(150));
                servo_resume(id);
                vTaskDelay(pdMS_TO_TICKS(40));
                if (have) {
                    servo_err_t e = servo_move(id, cur, 200u);
                    snprintf(r2, sizeof(r2), "%s", servo_err_name(e));
                    printf("     -> PDPT -> 等 150ms -> PDCT -> 等 40ms -> 定位钉住 PWM %u（%s）\n",
                           (unsigned)cur, r2);
                } else {
                    printf("     -> PDPT -> 等 150ms -> PDCT -> 读不到位置，**无法钉住**\n");
                }
            }

            vTaskDelay(pdMS_TO_TICKS(500));

            uint16_t pp = 0;
            if (servo_read_pos(id, &pp) == SERVO_OK) {
                printf("     停后位置 = %u\n", (unsigned)pp);
            } else {
                printf("     停后位置 = ?（马达模式下读不到是正常的）\n");
            }

            printf("     ★ 看它是否还转。\n");
            s_jump_res[4] = JS_UNK;
        }
        break;

    case 5:
        s_jump_res[5] = (uint8_t)jstep_set_mode(id, 1);
        break;

    case 6:
        s_jump_res[6] = (uint8_t)jstep_goto_home(id);
        break;

    default:
        break;
    }

    if (s_jump_at < step) s_jump_at = step;

    printf("     状态：");
    switch (s_jump_res[step]) {
    case JS_OK:   printf("✓ 成功\n"); break;
    case JS_FAIL: printf("✗ 失败 —— **问题就在这一步**\n"); break;
    case JS_UNK:  printf("? 未判定（读不到回包，不等于失败；看舵机行为或按 o/x 标记）\n"); break;
    default:      printf("未执行\n"); break;
    }
}

/* s：重置 —— 切回舵机模式 1 + 回 1200 */
static void jstep_reset(void)
{
    printf("\n  ── 重置：切回舵机模式 1 + 回 %u ──\n", (unsigned)s_jump_home);
    (void)jstep_set_mode(s_jump_sel, 1);
    (void)jstep_goto_home(s_jump_sel);
    memset(s_jump_res, 0, sizeof(s_jump_res));
    s_jump_at = 0;
    s_jump_t0 = 0;
    printf("  已重置：指针回到起点，各步结果清空\n");
}

static void jstep_show(void)
{
    printf("\n  目标 %u 号 | 马达模式 %u | T=%u | 速度 PWM %u | 回归 %u | 自动等待 %u ms\n",
           (unsigned)s_jump_sel, (unsigned)s_jump_mode, (unsigned)s_jump_t,
           (unsigned)s_jump_pwm, (unsigned)s_jump_home, (unsigned)s_jump_auto);
    printf("  第4步停止方式：%u = %s\n",
           (unsigned)s_jump_stopmode, jstop_name(s_jump_stopmode));

    for (int i = 1; i <= JSTEP_CNT; i++) {
        printf("   [%d] %c %s\n", i, jstep_mark(i), jstep_title(i));
    }

    printf("  指针：");
    if (s_jump_at == 0) printf("还没开始（按 d 执行第 1 步）\n");
    else if (s_jump_at >= JSTEP_CNT) printf("6 步全部执行过\n");
    else printf("已执行到第 %d 步（按 d 执行第 %d 步）\n", s_jump_at, s_jump_at + 1);

    if (s_jump_t0 > 0 && s_jump_res[3] != JS_NONE && s_jump_res[4] == JS_NONE) {
        printf("  ⏱ 已经转了 %lld ms（还没刹停）\n", jstep_elapsed_ms());
    }
}

void servo_page_jump1(void)
{
    memset(s_jump_res, 0, sizeof(s_jump_res));
    s_jump_at = 0;
    s_jump_t0 = 0;

    printf("\n=== [4] 跳跃断点调试（单舵机台架）===\n");
    printf("  流程 6 步（顺序未改）：\n");
    printf("   1 回 %u（舵机模式）        2 切马达定圈模式\n", (unsigned)s_jump_home);
    printf("   3 **定圈起转**（不自动停）  4 **手动刹停**（PDST+计时）\n");
    printf("   5 切回舵机模式 1           6 回 %u\n", (unsigned)s_jump_home);
    printf("  标记：O=成功  X=失败(问题在这步)  ?=未判定(读不到，不等于失败)  -=未执行\n\n");
    printf("  d 下一步 | a 回退一步 | s 重置 | 1~4 选舵机 | q 返回\n");
    printf("  w 切换第4步停止方式(PDST/PDPT/PDPT+PDCT/PDST+PULR/PDPT+PDCT+定位)\n");
    printf("  c ★ 继续(PDCT)：把被暂停/停止锁死的舵机救回来 | e 自动等待ms\n");
    printf("  k ★ 立即刹停并打时间 | n 直接跳到第N步 | o 标记成功 | x 标记失败\n");
    printf("  m 马达模式(5/6) | t T | v 速度PWM | h 回归目标 | e 自动等待ms | g 连续跑\n");

    /* 进页自检 */
    printf("\n  进入自检（1~4 号）：\n");
    for (uint8_t id = 1; id <= 4; id++) {
        servo_err_t pe = servo_ping(id, 120);
        printf("   %u 号 ping=%-6s", (unsigned)id, servo_err_name(pe));
        if (pe == SERVO_OK) {
            uint8_t  m = 0;
            uint16_t pos = 0;
            if (servo_read_mode(id, &m) == SERVO_OK)  printf(" 模式=%u", (unsigned)m);
            else                                      printf(" 模式=?");
            if (servo_read_pos(id, &pos) == SERVO_OK) printf(" 位置=%u", (unsigned)pos);
            else                                      printf(" 位置=?");
        }
        printf("\n");
    }
    printf("   ★ 如果 %u 号显示「超时(无回包)」，说明它不在这个编号上：", (unsigned)s_jump_sel);
    printf("按 1~4 换号，或去 [5] 扫描 / 改编号\n");

    for (;;) {
        jstep_show();
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') { printf("  -> 退回主菜单\n"); return; }

        if (k >= '1' && k <= '4') {
            s_jump_sel = (uint8_t)(k - '0');
            printf("  -> 选中 %u 号（结果已清空，请按 s 重置舵机状态）\n", (unsigned)s_jump_sel);
            memset(s_jump_res, 0, sizeof(s_jump_res));
            s_jump_at = 0;
            s_jump_t0 = 0;
            continue;
        }

        /* ★ n：直接执行指定的某一��（不用一步步按 d）
         *   第三步出问题时，用它可以直接去测第 4/5/6 步。 */
        if (k == 'n') {
            printf("\n  要直接执行第几步（1~%d）> ", JSTEP_CNT);
            char line[8];
            if (!console_read_line(line, sizeof(line), 600000)) { printf("\n  超时\n"); continue; }
            int v = 0;
            bool ok = false;
            for (const char *q = line; *q; q++) {
                if (*q >= '0' && *q <= '9') { v = v * 10 + (*q - '0'); ok = true; }
                else if (*q == ' ') continue;
                else { ok = false; break; }
            }
            if (!ok || v < 1 || v > JSTEP_CNT) { printf("  [!] 只能是 1~%d\n", JSTEP_CNT); continue; }
            jstep_run(v);
            continue;
        }

        /* ★ c：继续（PDCT）—— 把被 PDPT 暂停 / 被 PDST 停住锁死的舵机救回来
         *
         * 顺序有讲究：先 PDCT 继续，再看它动不动。
         *   如果 PDCT 后位置/模式能正常读写，说明状态解开了。 */
        if (k == 'c') {
            servo_err_t e = servo_resume(s_jump_sel);
            printf("  -> 已发 #%03uPDCT!（%s）\n", (unsigned)s_jump_sel, servo_err_name(e));
            vTaskDelay(pdMS_TO_TICKS(300));

            uint8_t m = 0;
            uint16_t pos = 0;
            if (servo_read_mode(s_jump_sel, &m) == SERVO_OK) {
                printf("     模式 = %u\n", (unsigned)m);
            } else {
                printf("     模式 = ?（读不到）\n");
            }
            if (servo_read_pos(s_jump_sel, &pos) == SERVO_OK) {
                printf("     位置 = %u\n", (unsigned)pos);
            } else {
                printf("     位置 = ?（读不到）\n");
            }
            printf("     ★ 按完 c 再按 d 走第 6 步看它能不能回 1200\n");
            continue;
        }

        /* ★ w：切换第 4 步的停止方式（0~4 循环） */
        if (k == 'w') {
            s_jump_stopmode = (uint8_t)((s_jump_stopmode + 1u) % 5u);
            printf("  -> 第 4 步停止方式改为 %u：%s\n",
                   (unsigned)s_jump_stopmode, jstop_name(s_jump_stopmode));
            continue;
        }

        if (k == 'k') { jstep_stop_now("立即刹停"); continue; }

        if (k == 'o' || k == 'x') {
            if (s_jump_at <= 0) { printf("  还没执行任何步 —— 先按 d\n"); continue; }
            s_jump_res[s_jump_at] = (k == 'o') ? JS_OK : JS_FAIL;
            printf("  -> 已把第 %d 步标记为「%s」\n", s_jump_at, (k == 'o') ? "成功" : "失败");
            continue;
        }

        if (k == 'd') {
            if (s_jump_at >= JSTEP_CNT) { printf("  6 步都执行过了。要重来先按 s 重置\n"); continue; }
            jstep_run(s_jump_at + 1);
            continue;
        }

        if (k == 'a') {
            if (s_jump_at <= 0) { printf("  已经在起点之前了\n"); continue; }
            s_jump_at--;
            s_jump_res[s_jump_at + 1] = JS_NONE;
            printf("  -> 指针退回到「第 %d 步之前」（**物理状态没有回退**）\n", s_jump_at + 1);
            continue;
        }

        if (k == 's') { jstep_reset(); continue; }

        if (k == 'g') {
            printf("\n  连续执行 6 步（第 3 步起转后等 %u ms 自动刹停，遇失败即停）\n",
                   (unsigned)s_jump_auto);
            for (int i = 1; i <= JSTEP_CNT; i++) {
                jstep_run(i);
                if (i == 3) {
                    printf("     自动模式：等 %u ms 后自动刹停\n", (unsigned)s_jump_auto);
                    vTaskDelay(pdMS_TO_TICKS(s_jump_auto));
                }
                if (s_jump_res[i] == JS_FAIL) {
                    printf("\n  ✗ 第 %d 步失败，停止连续执行\n", i);
                    break;
                }
            }
            continue;
        }

        if (k == 'm') {
            printf("\n  马达定圈模式：5=顺 6=逆，按键 > ");
            char mc;
            if (!console_read_key(&mc, 600000) || mc < '5' || mc > '6') { printf("\n  已取消\n"); continue; }
            s_jump_mode = (uint8_t)(mc - '0');
            printf("%u\n", (unsigned)s_jump_mode);
            continue;
        }

        if (k == 't' || k == 'v' || k == 'h' || k == 'e') {
            const char *nm = (k=='t') ? "T（定圈=圈数，定时=秒数）" : (k=='v') ? "速度 PWM" :
                             (k=='h') ? "回归目标 PWM" : "自动模式等待 ms";
            printf("\n  %s > ", nm);
            char line[12];
            if (!console_read_line(line, sizeof(line), 600000)) { printf("\n  超时\n"); continue; }
            int v = 0;
            bool ok = false;
            for (const char *q = line; *q; q++) {
                if (*q >= '0' && *q <= '9') { v = v * 10 + (*q - '0'); ok = true; }
                else if (*q == ' ') continue;
                else { ok = false; break; }
            }
            if (!ok) { printf("  [!] 要输入数字\n"); continue; }

            if (k == 't') {
                if (v < 1 || v > SERVO_T_MAX) { printf("  [!] T 要在 1~%d\n", SERVO_T_MAX); continue; }
                s_jump_t = (uint16_t)v;
            } else if (k == 'v') {
                if (v < 1501 || v > SERVO_PWM_MAX) { printf("  [!] 速度 PWM 要在 1501~%d\n", SERVO_PWM_MAX); continue; }
                s_jump_pwm = (uint16_t)v;
            } else if (k == 'h') {
                if (v < SERVO_PWM_MIN || v > SERVO_PWM_MAX) { printf("  [!] 要在 %d~%d\n", SERVO_PWM_MIN, SERVO_PWM_MAX); continue; }
                s_jump_home = (uint16_t)v;
            } else {
                if (v < 50 || v > 5000) { printf("  [!] 等待要在 50~5000 ms\n"); continue; }
                s_jump_auto = (uint16_t)v;
            }
            printf("  -> 已设置\n");
            continue;
        }

        printf("  [!] 本页只认 1~4 / d / a / s / w / c / e / n / k / o / x / g / m / t / v / h / q，你按的是 '%c'\n", k);
    }
}

void servo_page_motor(void)
{
    uint8_t sel   = 1;
    uint8_t mode  = 0;     /* 0 = 还没读到 */
    int     speed = 300;   /* 1..1000，实际 PWM = 1500 + speed */
    int     tval  = 1;     /* 圈数或秒数，1..9999，禁止 0（0 = 无限循环） */

    printf("\n=== [3] 马达模式试用 ===\n");
    printf("！！只在台架上试：单只舵机、脱开机械臂、手边能断电！！\n");
    printf("手册 p.26：马达模式下指令格式不变，但含义全变 ——\n");
    printf("  速度 = |PWM - 1500|，方向由【模式号】决定，不看 PWM 大小；\n");
    printf("  模式 5/6 定圈：T = 圈数；模式 7/8 定时：T = 秒数；T=0 会无限转，本页禁止。\n");
    printf("  马达模式没有绝对零点，想「转到某个角度」是做不到的，只能按时间/圈数走。\n\n");

    for (;;) {
        printf("\n  选中 %u 号 | 当前模式：%s\n",
               (unsigned)sel, mode ? mode_name(mode) : "未读（按 p 读一下）");
        printf("  速度 %d（PWM %d）| T = %d（%s）\n",
               speed, (int)SERVO_PWM_MID + speed, tval,
               (mode == 5 || mode == 6) ? "圈" : "秒");
        printf("  1~4 换舵机 | p 读模式 | m 设模式(1~8) | 5~8 快捷切马达模式\n");
        printf("  v 设速度 | t 设T | g 开始转 | x 急停(PDST) | s 读位置 | q 返回\n");
        printf("  [提示] 想切回舵机模式就按 m 再输 1（1~4 是舵机模式）\n");
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') {
            servo_stop(sel);
            printf("  -> 已发急停，退回主菜单\n");
            return;
        }

        if (k >= '1' && k <= '4') {
            sel = (uint8_t)(k - '0');
            if (servo_read_mode(sel, &mode) != SERVO_OK) {
                mode = 0;
                printf("  -> 选中 %u 号，但读不到模式\n", (unsigned)sel);
            } else {
                printf("  -> 选中 %u 号，当前模式 %u：%s\n",
                       (unsigned)sel, (unsigned)mode, mode_name(mode));
            }
            continue;
        }

        if (k == 'p') {
            if (servo_read_mode(sel, &mode) == SERVO_OK) {
                printf("  -> %u 号当前模式 %u：%s\n",
                       (unsigned)sel, (unsigned)mode, mode_name(mode));
            } else {
                mode = 0;
                printf("  [!] 读不到 %u 号的模式\n", (unsigned)sel);
            }
            continue;
        }

        /* m：设任意模式 1~8。
         * 为什么必须单独给一个键：1~4 被「选舵机」占了，
         * 只留 5~8 的话切到马达模式以后就再也回不到舵机模式了。 */
        if (k == 'm') {
            /* 这里故意不用行输入：不用回车，按一个数字就进去。
             * 行输入要靠终端发 CR/LF，很多串口工具这一步不可靠，
             * 万一收不到就会卡在提示符上不动 —— 实测踩过一次。 */
            printf("\n  直接按 1~8 选新模式（1~4 舵机模式 270/270/180/180，5~8 马达模式）\n");
            printf("  按其他键取消。模式 > ");

            char mc;
            if (!console_read_key(&mc, 60000) || mc < '1' || mc > '8') {
                printf("\n  已取消\n");
                continue;
            }
            int m = mc - '0';
            printf("%d（%s）\n", m, mode_name((uint8_t)m));

            printf("  确认把 %u 号从模式 %u 改成 %u（%s）？y 确认 > ",
                   (unsigned)sel, (unsigned)mode, (unsigned)m, mode_name((uint8_t)m));
            char y;
            if (!console_read_key(&y, 60000) || y != 'y') {
                printf("\n  已取消\n");
                continue;
            }
            printf("\n");

            servo_set_mode(sel, (uint8_t)m);
            vTaskDelay(pdMS_TO_TICKS(400));

            if (servo_read_mode(sel, &mode) == SERVO_OK) {
                printf("  -> 现在是模式 %u：%s\n", (unsigned)mode, mode_name(mode));
            } else {
                mode = (uint8_t)m;
                printf("  -> 已发送，但读不回来，暂时按模式 %u 记\n", (unsigned)m);
            }
            continue;
        }

        if (k >= '5' && k <= '8') {
            uint8_t m = (uint8_t)(k - '0');
            printf("  [!] 要把 %u 号从模式 %u 改成模式 %u（%s）吗？\n",
                   (unsigned)sel, (unsigned)mode, (unsigned)m, mode_name(m));
            printf("      改模式会写进舵机，掉电不丢。y 确认，其他键取消 > ");

            char y;
            if (!console_read_key(&y, 60000) || y != 'y') {
                printf("\n  已取消\n");
                continue;
            }
            printf("\n");
            servo_set_mode(sel, m);
            vTaskDelay(pdMS_TO_TICKS(300));

            if (servo_read_mode(sel, &mode) == SERVO_OK) {
                printf("  -> 现在是模式 %u：%s\n", (unsigned)mode, mode_name(mode));
            } else {
                mode = m;
                printf("  -> 已发送，但读不回来，暂时按模式 %u 记\n", (unsigned)m);
            }
            continue;
        }

        if (k == 'v') {
            printf("\n  速度 1~1000（对应 PWM 1501~2500，PWM=1500 就是不转）\n");
            printf("  速度 > ");
            char line[16];
            if (!console_read_line(line, sizeof(line), 120000)) {
                printf("\n  超时\n");
                continue;
            }
            int v = 0;
            bool ok = false;
            for (const char *p = line; *p; p++) {
                if (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); ok = true; }
                else if (*p == ' ') continue;
                else { ok = false; break; }
            }
            if (!ok || v < 1 || v > 1000) {
                printf("  [!] 速度要在 1~1000\n");
                continue;
            }
            speed = v;
            printf("  -> 速度 %d（PWM %d）\n", speed, (int)SERVO_PWM_MID + speed);
            continue;
        }

        if (k == 't') {
            printf("\n  T = 圈数（模式 5/6）或秒数（模式 7/8），1~9999；0 会无限转，禁止\n");
            printf("  T > ");
            char line[16];
            if (!console_read_line(line, sizeof(line), 120000)) {
                printf("\n  超时\n");
                continue;
            }
            int v = 0;
            bool ok = false;
            for (const char *p = line; *p; p++) {
                if (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); ok = true; }
                else if (*p == ' ') continue;
                else { ok = false; break; }
            }
            if (!ok || v < 1 || v > SERVO_T_MAX) {
                printf("  [!] T 要在 1~%d（0 会让舵机无限转，不允许）\n", SERVO_T_MAX);
                continue;
            }
            tval = v;
            printf("  -> T = %d\n", tval);
            continue;
        }

        if (k == 'g') {
            if (mode < 5 || mode > 8) {
                printf("  [!] 当前不是马达模式（模式 %u）。先按 5~8 切过去\n", (unsigned)mode);
                continue;
            }
            printf("  -> 发 #%03uP%04uT%04u!（速度 %d，走 %d %s）\n",
                   (unsigned)sel, (unsigned)((int)SERVO_PWM_MID + speed),
                   (unsigned)tval, speed, tval,
                   (mode == 5 || mode == 6) ? "圈" : "秒");
            printf("     要停就按 x。如果它不停，直接断电！\n");
            servo_move(sel, (uint16_t)((int)SERVO_PWM_MID + speed), (uint16_t)tval);
            continue;
        }

        /* ★ 停止指令实测：比较 PDST(松力矩停止) 和 PDPT(保力矩暂停) 谁真的能停住。
         * 你要的是「定时旋转 0.2s 后强制停」——但马达模式最短 T 是 1 秒/1 圈，
         * 所以只能靠主动发停止指令打断。这两个键就是用来验证停止指令灵不灵的。 */
        if (k == 'a') {   /* 四只全停 */
            printf("\n  四只全部 PDST 急停（停止，松力矩）...\n");
            int64_t t0 = esp_timer_get_time();
            for (uint8_t id = 1; id <= 4; id++) {
                servo_stop(id);
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            printf("  已发出，耗时 %lld ms\n", (long long)((esp_timer_get_time()-t0)/1000));

            /* 等 300ms 再读四只位置，看是不是真的停了 */
            vTaskDelay(pdMS_TO_TICKS(300));
            printf("  300ms 后位置：");
            for (uint8_t id = 1; id <= 4; id++) {
                uint16_t p1 = 0, p2 = 0;
                if (servo_read_pos(id, &p1) == SERVO_OK) {
                    vTaskDelay(pdMS_TO_TICKS(50));
                    servo_read_pos(id, &p2);
                    printf(" %u号→%u(差%d)", (unsigned)id, (unsigned)p2, (int)p2-(int)p1);
                } else {
                    printf(" %u号读不到", (unsigned)id);
                }
            }
            printf("\n  （差=0 说明真的停了；差很大说明没刹住）\n");
            continue;
        }

        if (k == 'b') {   /* 四只全暂停 */
            printf("\n  四只全部 PDPT 暂停（保力矩，可 PDCT 继续）...\n");
            for (uint8_t id = 1; id <= 4; id++) {
                servo_pause(id);
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            vTaskDelay(pdMS_TO_TICKS(300));
            printf("  300ms 后位置：");
            for (uint8_t id = 1; id <= 4; id++) {
                uint16_t p1 = 0, p2 = 0;
                if (servo_read_pos(id, &p1) == SERVO_OK) {
                    vTaskDelay(pdMS_TO_TICKS(50));
                    servo_read_pos(id, &p2);
                    printf(" %u号→%u(差%d)", (unsigned)id, (unsigned)p2, (int)p2-(int)p1);
                } else {
                    printf(" %u号读不到", (unsigned)id);
                }
            }
            printf("\n  （PDPT 保力矩，位置应该稳）\n");
            continue;
        }

        if (k == 'r') {   /* 四只全切回模式1 */
            printf("\n  四只全部切回舵机模式 1...\n");
            int n = servo_recover_to_servo_mode();
            printf("  完成：%d/4\n", n);
            if (servo_read_mode(sel, &mode) == SERVO_OK) {
                printf("  %u 号当前模式 %u\n", (unsigned)sel, (unsigned)mode);
            }
            continue;
        }

        if (k == 'x') {
            servo_stop(sel);
            printf("  -> 已发 PDST 急停（停在当前位置）\n");
            continue;
        }

        if (k == 's') {
            uint16_t pwm = 0;
            if (servo_read_pos(sel, &pwm) == SERVO_OK) {
                printf("  -> %u 号位置读数 PWM %u（马达模式下这个值的含义手册没写，仅供观察）\n",
                       (unsigned)sel, (unsigned)pwm);
            } else {
                printf("  [!] 读不到位置\n");
            }
            continue;
        }

        printf("  [!] 本页只认 1~4 / p / m / 5~8 / v / t / g / x / s / q，你按的是 '%c'\n", k);
    }
}

/* ============================================================ 6 总线探测 */

static void hexdump(const uint8_t *b, int n, uint32_t ms)
{
    printf("    窗口 %u ms，收到 %d 字节：", (unsigned)ms, n);
    if (n <= 0) {
        printf("（一个字都没有 = 指令没被回应）\n");
        return;
    }
    printf("\n    文本: ");
    for (int i = 0; i < n; i++) {
        uint8_t c = b[i];
        if (c >= 0x20 && c < 0x7f) putchar((int)c);
        else if (c == '\r')        printf("\\r");
        else if (c == '\n')        printf("\\n");
        else                       printf("\\x%02X", (unsigned)c);
    }
    printf("\n    HEX : ");
    for (int i = 0; i < n; i++) printf("%02X ", (unsigned)b[i]);
    printf("\n");
}

static void probe_cmd(const char *cmd)
{
    uint8_t buf[64];
    printf("  发 %s\n", cmd);
    int n = servo_sniff(cmd, buf, sizeof(buf), 300);
    if (n < 0) {
        printf("    发送失败\n");
        return;
    }
    hexdump(buf, n, 300);
}

void servo_page_probe(void)
{
    uint8_t sel = 1;

    printf("\n=== [4] 总线探测（看舵机到底回了什么）===\n");
    printf("这一页不发定位指令，只把原始字节打出来，用来判断：\n");
    printf("  - PULK/PULR 到底回不回包、回的是什么格式；\n");
    printf("  - 温度和电压到底有没有可用指令。\n");
    printf("注意：a / b 会真的释放/恢复力矩，手要扶稳。\n\n");

    for (;;) {
        printf("\n  选中 %u 号\n", (unsigned)sel);
        printf("  1~4 换舵机 | a PULK | b PULR | r PRAD | p PMOD | v PVER | e PRTE(电压)\n");
        printf("  t 温度候选扫描 | h 手输命令 | q 返回\n");
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') {
            printf("  -> 退回主菜单\n");
            return;
        }

        if (k >= '1' && k <= '4') {
            sel = (uint8_t)(k - '0');
            printf("  -> 选中 %u 号\n", (unsigned)sel);
            continue;
        }

        char cmd[32];

        if (k == 'a') {
            snprintf(cmd, sizeof(cmd), "#%03uPULK!", (unsigned)sel);
            probe_cmd(cmd);
            continue;
        }
        if (k == 'b') {
            snprintf(cmd, sizeof(cmd), "#%03uPULR!", (unsigned)sel);
            probe_cmd(cmd);
            continue;
        }
        if (k == 'r') {
            snprintf(cmd, sizeof(cmd), "#%03uPRAD!", (unsigned)sel);
            probe_cmd(cmd);
            continue;
        }
        if (k == 'p') {
            snprintf(cmd, sizeof(cmd), "#%03uPMOD!", (unsigned)sel);
            probe_cmd(cmd);
            continue;
        }
        if (k == 'v') {
            snprintf(cmd, sizeof(cmd), "#%03uPVER!", (unsigned)sel);
            probe_cmd(cmd);
            continue;
        }
        if (k == 'e') {
            snprintf(cmd, sizeof(cmd), "#%03uPRTE!", (unsigned)sel);
            probe_cmd(cmd);
            continue;
        }

        if (k == 't') {
            /* 手册 p.24 说有温度和电压反馈，但 p.25~27 的 21 条指令里
             * 没有一条是读温度/电压的。这里挨个试，看哪个有回包。 */
            static const char *const cand[] = {
                "PVOT", "PVOL", "PTEM", "PTMP", "PTPE", "PTEP",
                "PWAT", "PVTG", "PTE1", "PVO1",
            };
            const int cn = (int)(sizeof(cand) / sizeof(cand[0]));

            printf("\n  逐条试 %d 个候选命令（全部只读，不改舵机设置）\n", cn);
            for (int i = 0; i < cn; i++) {
                snprintf(cmd, sizeof(cmd), "#%03u%s!", (unsigned)sel, cand[i]);
                probe_cmd(cmd);
                vTaskDelay(pdMS_TO_TICKS(120));
            }
            printf("  扫完了。哪条有回包就把命令记下来，我给你加进程序。\n");
            continue;
        }

        if (k == 'h') {
            printf("\n  输入要发的指令（含 # 和 !，例如 #001PVOT!）\n");
            printf("  指令 > ");
            char line[48];
            if (!console_read_line(line, sizeof(line), 120000)) {
                printf("\n  超时\n");
                continue;
            }
            if (line[0] == '\0') {
                printf("  空指令，跳过\n");
                continue;
            }
            probe_cmd(line);
            continue;
        }

        printf("  [!] 本页只认 1~4 / a / b / r / p / v / e / t / h / q，你按的是 '%c'\n", k);
    }
}

/* ============================================================ 7 往返速度测量 */

#define ARRIVE_WIN   20      /* 到位判定窗口，单位 PWM 步，约 2.7 度 */

/* 轮询 PRAD 直到落进目标窗口，返回从发指令到到位的毫秒数。
 * 注意：这个时间包含 PRAD 的往返开销（115200 下约 2~4 ms），
 * 所以结果比真实机械到位时间略大一点点，做跳跃估算够用。 */
#define SETTLE_STEP   3     /* 相邻两次读数相差 <=3 步（约 0.4 度）算「没动」 */
#define SETTLE_HITS   3     /* 连续 3 次没动 -> 认为停稳了 */
#define READ_RETRY    2     /* 单次 PRAD 失败立刻重试几次 */

/* 读一次位置，失败自动重试。运动中舵机对查询的响应优先级很低，
 * 单次 PRAD 偶尔读不回来是常态，不能因为一次没读到就判失败。 */
static bool read_pos_retry(uint8_t id, uint16_t *pwm)
{
    for (int r = 0; r < READ_RETRY; r++) {
        if (servo_read_pos(id, pwm) == SERVO_OK) return true;
        vTaskDelay(pdMS_TO_TICKS(3));
    }
    return false;
}

/* 发一条移动指令并测出「从发出到停稳」用了多少毫秒。
 *
 * 相比「轮询到进入目标窗口」的做法，这里改成**停稳检测**：
 * 每隔约 10ms 读一次位置，连续 3 次几乎不变就认为停住了，
 * 用「最后一次明显变化」的时间作为到位时间。
 *
 * 为什么这样更抗丢包：偶尔丢一两帧 PRAD 只是把采样间隔拉长，
 * 不影响「有没有在动」的判断；而原来的「进窗口」法只要漏掉
 * 那一次进窗口的采样，就会一直等到超时，误判成没到位。
 *
 * 返回 true = 停稳且落点在目标 ±ARRIVE_WIN 内。 */
static bool move_and_wait(uint8_t id, uint16_t target, uint16_t t_ms,
                          uint32_t timeout_ms, uint32_t *ms_out)
{
    servo_move_rep(id, target, t_ms, 2, 15);
    vTaskDelay(pdMS_TO_TICKS(15));          /* 让它先动起来，别把起始抖动算进去 */

    int64_t last_send = esp_timer_get_time();

    int64_t  t0 = esp_timer_get_time();
    uint16_t prev = 0xFFFF;
    int      stable = 0;
    bool     moved = false;
    uint32_t last_move_ms = 0;

    for (;;) {
        uint16_t p = 0;
        if (read_pos_retry(id, &p)) {
            if (prev != 0xFFFF) {
                int d = (int)p - (int)prev;
                if (d < 0) d = -d;
                if (d <= SETTLE_STEP) {
                    stable++;
                    if (stable >= SETTLE_HITS) { prev = p; break; }
                } else {
                    stable = 0;
                    moved = true;      /* 只要动过就算真的在动 */
                    last_move_ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
                }
            }
            prev = p;
        }

        /* 关键补丁：运动过程中每 60ms 重发一次目标指令。
         * 大幅运动时舵机对总线的响应优先级极低，第一条指令经常被吞；
         * 重发同一目标（位置指令幂等）能把「漏收」这件事基本消灭。
         * 已经接近目标就不再发了，免得跟最后一段收敛打架。 */
        if ((esp_timer_get_time() - last_send) / 1000 >= 60) {
            int dd = (int)((prev == 0xFFFF) ? target : prev) - (int)target;
            if (dd < 0) dd = -dd;
            if (dd > ARRIVE_WIN) servo_move(id, target, t_ms);
            last_send = esp_timer_get_time();
        }

        if ((esp_timer_get_time() - t0) / 1000 > (int64_t)timeout_ms) break;
        vTaskDelay(pdMS_TO_TICKS(7));
    }

    /* 落点校验：再读 3 次，取最后一次 */
    uint16_t fin = (prev == 0xFFFF) ? target : prev;
    for (int r = 0; r < 3; r++) {
        uint16_t q = 0;
        if (servo_read_pos(id, &q) == SERVO_OK) fin = q;
        vTaskDelay(pdMS_TO_TICKS(8));
    }

    *ms_out = last_move_ms;

    /* 完全没动过 = 指令多半被吞了，或者它本来就在目标上，
     * 这两种都不算一次有效测量。 */
    if (!moved) return false;

    int d = (int)fin - (int)target;
    if (d < 0) d = -d;
    return (d <= ARRIVE_WIN);
}

/* 一次「转过去并确认到位」。
 * 失败会先 PDST 清掉可能还在跑的运动，再完整重来一次。
 * 宁可慢一点，也要保证转得过去 —— 这是现在的优先目标。 */
static bool measure_move(uint8_t id, uint16_t target, uint16_t t_ms,
                         uint32_t timeout_ms, uint32_t *ms_out)
{
    if (move_and_wait(id, target, t_ms, timeout_ms, ms_out)) return true;

    servo_stop(id);
    vTaskDelay(pdMS_TO_TICKS(150));

    return move_and_wait(id, target, t_ms, timeout_ms, ms_out);
}

/* 一次完整往返测量。
 * 相比第一版加了三件事，都是为了「几乎每次都能跑完」：
 *   1) 指令连发两次 —— 舵机运动中漏收指令是「下半程不动」的头号原因
 *   2) 到位后强制 settle 150ms 再发反向指令 —— 它还在收尾时发新目标容易被吞
 *   3) 某一段没到位就重来一次（必要时先 PDST 打断） */

/* 往返可靠性测试：连跑 N 轮，统计「去得过去、回得回来」的成功率。
 * 这是现在的主目标 —— 速度先不管，先保证每次都能完整走完。 */

/* 自动扫 T：一个个试过去，看哪个最快 */


/* ============================================================ 8 舵机维护 */

/* ============================================================ t 微调
 *
 * ★ 这一页专门给「拆腿重装 + 微调 + 定开机位」用，和三件事有关：
 *
 *   1) 原始 PWM 点动：不经过 IK、不经过 leg_cal 的角度换算，直接下发
 *      #III Pxxxx Tyyyy !。腿拆下来重装时，最需要的就是「把它停在一个
 *      指定的原始编码上」，因为这时 IK 模型根本不可信（腿都没装上）。
 *
 *   2) 直达中位编码：向下为加的两只（2、4 号）拉回 ~1200，
 *      向下为减的两只（1、3 号）拉回 ~1800。这两个数是机械中位的锚点，
 *      装腿前后都靠它对齐。
 *
 *   3) ★ 写开机位：按 b 把「当前位置」写进舵机内部的启动位(PCSD)，
 *      按 n 把四只一起写。上电之后舵机自己会回到这个位置 ——
 *      也就是说开机归位逻辑改由这一页人工决定，不再上电自动做。
 *
 *  ★ 重要：PCSD 存的是**原始 PWM 数值**，模式一换含义就全变。
 *    写完开机位之后如果又切了模式，必须重新写一次，否则上电回错位。 */

#define TUNE_PWM_INC_ADD  1200    /* 向下为加的两只（2/4 号）的机械中位 */
#define TUNE_PWM_INC_SUB  1800    /* 向下为减的两只（1/3 号）的机械中位 */

static void tune_goto(uint8_t id, uint16_t pwm)
{
    servo_move(id, pwm, 800);
    vTaskDelay(pdMS_TO_TICKS(850));

    uint16_t p = 0;
    if (servo_read_pos(id, &p) == SERVO_OK) {
        printf("  -> %u 号已到 %u（目标 %u，差 %+d 步）\n",
               (unsigned)id, (unsigned)p, (unsigned)pwm, (int)p - (int)pwm);
    } else {
        printf("  -> %u 号已发到 %u，但读不回位置（马达模式下正常）\n",
               (unsigned)id, (unsigned)pwm);
    }
}

static void tune_show(uint8_t sel)
{
    uint8_t m = 0;
    uint16_t p = 0;
    bool have_p = (servo_read_pos(sel, &p) == SERVO_OK);
    bool have_m = (servo_read_mode(sel, &m) == SERVO_OK);

    printf("\n  选中 %u 号 | 位置 %s | 模式 %s\n",
           (unsigned)sel,
           have_p ? "见下" : "读不到",
           have_m ? "见下" : "读不到");
    if (have_p) printf("           位置 = %u\n", (unsigned)p);
    if (have_m) printf("           模式 = %u（%s）\n", (unsigned)m, mode_name(m));
}

void servo_page_tune(void)
{
    uint8_t sel = 1;

    printf("\n=== [t] 舵机微调（拆装腿 / 对齐中位 / 写开机位）===\n");
    printf("  这一页**不走 IK**，直接对单只舵机下发原始编码。\n");
    printf("  1/3 号向下为减 -> 机械中位约 %u\n", TUNE_PWM_INC_SUB);
    printf("  2/4 号向下为加 -> 机械中位约 %u\n", TUNE_PWM_INC_ADD);
    printf("  ★ 写开机位(PCSD) 存的是原始 PWM，切过模式之后必须重写一次。\n\n");

    for (;;) {
        tune_show(sel);
        printf("  1~4 选舵机 | a/d 减/加 1 步 | w/e 减/加 10 步 | p 输入目标编码\n");
        printf("  g  去 1200（向下为加的两只）      v  去 1800（向下为减的两只）\n");
        printf("  s  读当前位置                     0  四只一起读一遍\n");
        printf("  u  松力矩(PULK，可手掰)           l  锁力矩(PULR)\n");
        printf("  b  ★ 把当前位置写成这 1 只的开机位  n  ★ 四只全部写成开机位\n");
        printf("  q  返回\n");
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') { printf("  -> 退回主菜单\n"); return; }

        if (k >= '1' && k <= '4') {
            sel = (uint8_t)(k - '0');
            printf("  -> 选中 %u 号\n", (unsigned)sel);
            continue;
        }

        if (k == 'a' || k == 'd') {
            uint16_t p = 0;
            if (servo_read_pos(sel, &p) != SERVO_OK) {
                printf("  [!] 读不到 %u 号位置，没法相对点动。按 g/v 直接给绝对值。\n",
                       (unsigned)sel);
                continue;
            }
            int np = (int)p + ((k == 'd') ? 1 : -1);
            if (np < SERVO_PWM_MIN) np = SERVO_PWM_MIN;
            if (np > SERVO_PWM_MAX) np = SERVO_PWM_MAX;
            tune_goto(sel, (uint16_t)np);
            continue;
        }

        if (k == 'w' || k == 'e') {
            uint16_t p = 0;
            if (servo_read_pos(sel, &p) != SERVO_OK) {
                printf("  [!] 读不到 %u 号位置，没法相对点动。按 g/v 直接给绝对值。\n",
                       (unsigned)sel);
                continue;
            }
            int np = (int)p + ((k == 'e') ? 10 : -10);
            if (np < SERVO_PWM_MIN) np = SERVO_PWM_MIN;
            if (np > SERVO_PWM_MAX) np = SERVO_PWM_MAX;
            tune_goto(sel, (uint16_t)np);
            continue;
        }

        if (k == 'g') {
            printf("  -> %u 号去 %u\n", (unsigned)sel, TUNE_PWM_INC_ADD);
            tune_goto(sel, TUNE_PWM_INC_ADD);
            continue;
        }

        if (k == 'v') {
            printf("  -> %u 号去 %u\n", (unsigned)sel, TUNE_PWM_INC_SUB);
            tune_goto(sel, TUNE_PWM_INC_SUB);
            continue;
        }

        if (k == 's') {
            uint16_t p = 0;
            if (servo_read_pos(sel, &p) == SERVO_OK)
                printf("  -> %u 号位置 = %u\n", (unsigned)sel, (unsigned)p);
            else
                printf("  [!] %u 号读不到位置\n", (unsigned)sel);
            continue;
        }

        if (k == '0') {
            printf("  -> 四只一起读：");
            for (uint8_t id = 1; id <= 4; id++) {
                uint16_t p = 0;
                if (servo_read_pos(id, &p) == SERVO_OK)
                    printf("  %u=%u", (unsigned)id, (unsigned)p);
                else
                    printf("  %u=?", (unsigned)id);
            }
            printf("\n");
            continue;
        }

        if (k == 'u') {
            servo_unlock(sel);
            printf("  -> %u 号已松力矩（现在可以手掰）\n", (unsigned)sel);
            continue;
        }

        if (k == 'l') {
            servo_relock(sel);
            printf("  -> %u 号已锁力矩\n", (unsigned)sel);
            continue;
        }

        if (k == 'b') {
            printf("\n  把 %u 号**当前位置**写成它的开机位(PCSD)？\n", (unsigned)sel);
            printf("  上电之后它会自己回到这个位置。y 确认，其它键取消 > ");
            char y;
            if (!console_read_key(&y, 600000) || y != 'y') {
                printf("\n  已取消\n");
                continue;
            }
            servo_err_t e = servo_set_boot_pos(sel);
            printf("  PCSD -> %s\n", servo_err_name(e));

            /* 记进 NVS：boot_pwm 存「已经写进去的那个位置」，
             * 这样上电纠偏才能判断"要不要重写"。 */
            uint16_t p = 0;
            if (servo_read_pos(sel, &p) == SERVO_OK) {
                leg_cal_set_boot_written(sel, p);
                printf("  已记录：%u 号开机位 = 位置 %u\n", (unsigned)sel, (unsigned)p);
            } else {
                printf("  读不到当前位置，NVS 里没记录（舵机内部已经写好了）\n");
            }
            continue;
        }

        if (k == 'n') {
            printf("\n  把四只**当前位置**全部写成开机位(PCSD)？\n");
            printf("  ★ 四只必须都已经在正确的装配姿态上。y 确认，其它键取消 > ");
            char y;
            if (!console_read_key(&y, 600000) || y != 'y') {
                printf("\n  已取消\n");
                continue;
            }
            for (uint8_t id = 1; id <= 4; id++) {
                servo_err_t e = servo_set_boot_pos(id);
                uint16_t p = 0;
                if (servo_read_pos(id, &p) == SERVO_OK) {
                    leg_cal_set_boot_written(id, p);
                    printf("  %u 号 PCSD -> %s，记录 位置 %u\n",
                           (unsigned)id, servo_err_name(e), (unsigned)p);
                } else {
                    printf("  %u 号 PCSD -> %s，读不到位置\n",
                           (unsigned)id, servo_err_name(e));
                }
                vTaskDelay(pdMS_TO_TICKS(120));
            }
            printf("  -> 四只开机位已写入\n");
            continue;
        }

        /* p：输入一个目标编码，直接去那里（多位数，回车结束） */
        if (k == 'p') {
            printf("\n  目标编码 500~2500 > ");
            char line[16];
            if (!console_read_line(line, sizeof(line), 600000)) {
                printf("\n  超时\n");
                continue;
            }
            int v = 0;
            bool ok = false;
            for (const char *q = line; *q; q++) {
                if (*q >= '0' && *q <= '9') { v = v * 10 + (*q - '0'); ok = true; }
                else if (*q == ' ') continue;
                else { ok = false; break; }
            }
            if (!ok || v < SERVO_PWM_MIN || v > SERVO_PWM_MAX) {
                printf("  [!] 编码要在 %d~%d\n", SERVO_PWM_MIN, SERVO_PWM_MAX);
                continue;
            }
            printf("  -> %u 号去 %d\n", (unsigned)sel, v);
            tune_goto(sel, (uint16_t)v);
            continue;
        }
    }
}

/* ============================================================ 5 改编号
 *
 * ★ 2026-12-11 重做：原来的做法是用 1~4 四个数字键选"旧 ID"，
 *   这只对 1~4 号有效 —— 万一舵机编号被改成了 17 号、或者要对全体广播，
 *   那条路就废了。现在改成**两次输入**：
 *
 *     第一次：要改的舵机 ID（0~255，**255 = 广播全体**）
 *     第二次：要改成的新 ID（0~254）
 *
 *   并且改前先扫描、改后再扫描，用回包确认到底谁在线。 */

#define SVC_SCAN_MAX  20

static void svc_scan(void)
{
    printf("  扫描 1~%d 在线：", SVC_SCAN_MAX);
    int cnt = 0;
    for (uint8_t id = 1; id <= SVC_SCAN_MAX; id++) {
        if (servo_ping(id, 120) == SERVO_OK) {
            uint8_t m = 0;
            if (servo_read_mode(id, &m) == SERVO_OK) printf(" %u(模式%u)", (unsigned)id, (unsigned)m);
            else                                    printf(" %u(?)", (unsigned)id);
            cnt++;
        }
    }
    if (!cnt) printf(" （一只都没应答）");
    printf("\n");
}

/* 读一行数字。空行/非数字会**重新问**，问 3 次仍无效才放弃。
 * 注意：console_read_line 内部已经排掉残留 CR/LF，所以这里不会"被空行提交"。 */
static int svc_read_num(const char *prompt, int lo, int hi)
{
    for (int tries = 0; tries < 3; tries++) {
        printf("%s（%d~%d）> ", prompt, lo, hi);

        char line[12];
        if (!console_read_line(line, sizeof(line), 600000)) {
            printf("\n  超时\n");
            return -1;
        }

        int v = 0;
        bool got = false;
        for (const char *q = line; *q; q++) {
            if (*q >= '0' && *q <= '9') { v = v * 10 + (*q - '0'); got = true; }
            else if (*q == ' ') continue;
            else { got = false; break; }
        }

        if (!got) { printf("  没读到数字，重新输入（还剩 %d 次）\n", 2 - tries); continue; }
        if (v < lo || v > hi) { printf("  [!] 只接受 %d~%d\n", lo, hi); continue; }
        return v;
    }
    printf("  多次无效输入，已取消\n");
    return -1;
}

static void svc_change_id(void)
{
    printf("\n--- 改编号 ---\n");
    printf("  单只改时总线上只接那一只；**读不到不影响改编号**——本来就是读不到才要改。\n\n");

    printf("  当前在线情况（仅供参考，不参与判断）：\n");
    svc_scan();

    int old_id = svc_read_num("\n  要改的舵机 ID（255=广播全体）", 0, 255);
    if (old_id < 0) return;

    /* ---------- 广播 ---------- */
    if (old_id > 254) {
        printf("\n  广播模式：总线上所有舵机会一起被改成同一个号\n");
        int nid = svc_read_num("  新 ID", 0, 254);
        if (nid < 0) return;

        printf("  ⚠ 即将发 #255PID%03d!\n", nid);
        printf("     **所有在线舵机的编号都会变成 %d，之后就分不开了**\n", nid);
        printf("     确定吗？y 确认，其它键取消 > ");

        char y;
        if (!console_read_key(&y, 600000) || y != 'y') { printf("\n  已取消\n"); return; }
        printf("\n");

        char cmd[24];
        snprintf(cmd, sizeof(cmd), "#255PID%03d!", nid);
        servo_send_raw(cmd);
        printf("  广播改编号已下发，等 500ms...\n");
        vTaskDelay(pdMS_TO_TICKS(500));
        printf("  改完扫描（读不到不代表失败，多扫几次）：\n");
        svc_scan();
        svc_scan();
        return;
    }

    /* ---------- 单只 ---------- */
    uint8_t old8 = (uint8_t)old_id;

    /* ★ 这里**不再**因为 ping 失败而要求确认 —— 读不到照样发。
     *   改编号是写命令，舵机写 EEPROM 时不回包极常见。 */
    servo_err_t pe = servo_ping(old8, 200);
    printf("  %d 号 ping = %s（仅作参考，不影响下面照常下发）\n",
           old_id, servo_err_name(pe));

    int nid = svc_read_num("  要改成的新 ID", 0, 254);
    if (nid < 0) return;
    if (nid == old_id) { printf("  新旧相同，不用改\n"); return; }

    servo_err_t e = servo_set_id(old8, (uint8_t)nid);
    printf("  已发 #%03dPID%03d! -> %s\n", old_id, nid, servo_err_name(e));
    printf("  ★ 回包缺失/超时**不代表失败**（写 EEPROM 期间不回包很常见）\n");

    vTaskDelay(pdMS_TO_TICKS(500));

    printf("  用新编号 ping：");
    servo_err_t ne = servo_ping((uint8_t)nid, 250);
    printf("%s\n", servo_err_name(ne));

    if (ne != SERVO_OK) {
        printf("  新编号没应答，再用**旧编号**试一次：");
        servo_err_t oe = servo_ping(old8, 250);
        printf("%s\n", servo_err_name(oe));
        if (oe == SERVO_OK) {
            printf("     -> 旧编号还有应答，说明这次改写可能没生效（再按 i 重试一次）\n");
        } else {
            printf("     -> 新旧编号都没应答：舵机可能正在写 EEPROM，断电等几秒再上电扫描\n");
        }
    }

    printf("  改完扫描（多扫两次，读不到不代表失败）：\n");
    svc_scan();
    svc_scan();
}

void servo_page_service(void)
{
    printf("\n=== [5] 改编号 / 半恢复出厂 ===\n");
    printf("  改编号走两次输入：先输【要改的 ID】(255=广播)，再输【新 ID】\n");
    printf("  ★ 单只改编号时总线上只能接那一只；广播改会把所有舵机改成同一个号\n\n");

    for (;;) {
        printf("  i 改编号 | s 扫描 1~%d | c 半恢复出厂(PCLEO) | q 返回\n", SVC_SCAN_MAX);
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') {
            printf("  -> 退回主菜单\n");
            return;
        }

        if (k == 's') { svc_scan(); continue; }

        if (k == 'i') { svc_change_id(); continue; }

        if (k == 'c') {
            int id = svc_read_num("  对哪一只做半恢复出厂（ID 会保留）", 0, 254);
            if (id < 0) continue;

            printf("  ⚠ PCLEO 会把 %d 号恢复成：模式1 / 波特率115200 / 矫正值1500 / 限位500~2500\n", id);
            printf("     **零位会被清掉，之后必须重新调零**。确定吗？y 确认 > ");

            char y;
            if (!console_read_key(&y, 600000) || y != 'y') { printf("\n  已取消\n"); continue; }
            printf("\n");

            servo_err_t e = servo_factory_reset_keepid((uint8_t)id);
            printf("  PCLEO -> %s\n", servo_err_name(e));
            vTaskDelay(pdMS_TO_TICKS(500));
            svc_scan();
            continue;
        }

        printf("  [!] 本页只认 i / s / c / q，你按的是 '%c'\n", k);
    }
}

/* ============================================================ 9 按键诊断 */


/* ============================================================ 10 蓝牙 */

void servo_page_ble(void)
{
    char buf[128];
    uint32_t shown = 0;
    int      last_state = -1;

    printf("\n=== [6] 蓝牙（BLE）===\n");
    printf("设备名 \"%s\"，手机蓝牙列表里搜这个名字。\n", BLE_LINK_NAME);
    printf("本机 MAC：%s （扫描列表里对一下，别连到别的设备）\n", ble_link_addr());
    printf("服务 UUID FFE0 / 写入 FFE1 / 通知 FFE2。\n");
    printf("手机端用 nRF Connect 或者支持 BLE 的串口助手，往 FFE1 写字符串即可。\n\n");
    printf("  收到数据会自动打印；r 取一次 / s 发测试 / m 手动发 / p 刷状态 / q 返回\n");

    for (;;) {
        /* 状态只在变化时打一次，不要每次循环都刷屏 */
        int st = ble_link_is_connected() ? 1 : 0;
        if (st != last_state) {
            printf("\n  状态：%s\n", st ? "手机已连接" : "等待连接（广播中）");
            last_state = st;
        }

        /* 自动把收到的新数据打出来，不用按键 */
        int n = ble_link_read(buf, sizeof(buf));
        if (n > 0) {
            shown += (uint32_t)n;
            printf("  <- 收到 %d 字节: ", n);
            for (int i = 0; i < n; i++) {
                unsigned char ch = (unsigned char)buf[i];
                if (ch >= 0x20 && ch < 0x7f) putchar((int)ch);
                else if (ch == 0x0D)         printf("\\r");
                else if (ch == 0x0A)         printf("\\n");
                else                         printf("\\x%02X", ch);
            }
            printf("\n  按键 > ");
        }

        char k;
        /* 200ms 静默轮询：超时就回去看有没有新数据，不打印任何东西 */
        if (!console_read_key(&k, 200)) continue;

        if (k == 'p') {
            printf("  状态：%s   已收 %u 字节\n",
                   ble_link_is_connected() ? "手机已连接" : "等待连接（广播中）",
                   (unsigned)shown);
            printf("  按键 > ");
            continue;
        }

        if (k == 'q') {
            printf("  -> 退回主菜单\n");
            return;
        }

        if (k == 'r') {
            n = ble_link_read(buf, sizeof(buf));
            if (n <= 0) {
                printf("  没有新数据\n");
            } else {
                printf("  <- %d 字节: %s\n", n, buf);
            }
            continue;
        }

        if (k == 's') {
            if (!ble_link_is_connected()) {
                printf("  [!] 手机还没连上\n");
                continue;
            }
            const char *msg = "HELLO_FROM_WHEELFOOT";
            int rc = ble_link_send(msg);
            printf("  -> 发送 \"%s\"，返回 %d\n", msg, rc);
            continue;
        }

        if (k == 'm') {
            if (!ble_link_is_connected()) {
                printf("  [!] 手机还没连上\n");
                continue;
            }
            printf("\n  要发给手机的文本（回车结束）> ");
            char line[96];
            if (!console_read_line(line, sizeof(line), 120000)) {
                printf("\n  超时\n");
                continue;
            }
            if (line[0] == '\0') {
                printf("  空内容，跳过\n");
                continue;
            }
            int rc = ble_link_send(line);
            printf("  -> 发送 %d 字节，返回 %d\n", (int)strlen(line), rc);
            continue;
        }

        /* 其它键忽略，不刷屏 */
    }
}

/* ============================================================ 11 跳跃模拟 */

/* 在「马达模式全速冲」期间高速追角度。
 * 返回 true = 靠角度判据刹住了；false = PRAD 不可信，靠时间刹的。 */
static bool motor_ramp_until_angle(uint8_t id, int delta_pwm,
                                   uint32_t time_limit_ms,
                                   uint16_t *max_dev, uint32_t *ms_out)
{
    int64_t  t0 = esp_timer_get_time();
    uint16_t base = 0;
    bool     have_base = false;
    int      same_cnt = 0;
    uint16_t last = 0;
    int      dev_max = 0;

    *max_dev = 0;

    for (;;) {
        uint16_t p = 0;
        /* 超时给 12ms：马达全速下 90 度只要 200ms 左右，
         * 采样率必须够高，单次读不到就立刻算下一次。 */
        if (servo_read_pos_to(id, &p, 12) == SERVO_OK) {
            if (!have_base) {
                base = p;
                last = p;
                have_base = true;
            } else {
                int dev = (int)p - (int)base;
                if (dev < 0) dev = -dev;
                if (dev > dev_max) dev_max = dev;
                *max_dev = (uint16_t)dev_max;

                if (dev >= delta_pwm) {
                    *ms_out = (uint32_t)((esp_timer_get_time() - t0) / 1000);
                    return true;
                }

                if (p == last) same_cnt++;
                else           same_cnt = 0;
                last = p;

                /* 判 PRAD 在马达模式下没更新：
                 * 不能用「连续 N 次读数相同」—— 指令生效前它本来就一动不动，
                 * 会被误判。改用时间：跑了 350ms 还是几乎没位移，才认定读不到变化。 */
                if (same_cnt > 4 &&
                    (esp_timer_get_time() - t0) / 1000 > 350 &&
                    dev_max <= 3) {
                    *ms_out = (uint32_t)((esp_timer_get_time() - t0) / 1000);
                    return false;
                }
            }
        }

        if ((esp_timer_get_time() - t0) / 1000 > (int64_t)time_limit_ms) {
            *ms_out = (uint32_t)((esp_timer_get_time() - t0) / 1000);
            return false;
        }
    }
}

void servo_page_jump(void)
{
    uint8_t sel   = 1;
    int     deg   = 90;      /* 冲出多少度就刹 */
    int     dir   = +1;      /* +1 用模式5(顺)，-1 用模式6(逆) */
    int     speed = 1000;    /* 1~1000，马达模式最大速度 */
    int     t_out = 300;     /* PRAD 不可信时，按这个毫秒数刹 */

    printf("\n=== [7] 跳跃模拟（马达全速冲 + 刹回）===\n");
    printf("这是极端工况测试：\n");
    printf("  舵机模式回零位 -> 切马达模式定圈 -> 全速冲 %d 度 -> 立刻刹住\n", deg);
    printf("  -> 切回舵机模式 -> 绝对位置回零位 -> 锁力矩\n");
    printf("马达模式最少转 1 圈，所以 T 给 1 圈当安全上限，实际靠角度提前刹。\n");
    printf("！！单只舵机、脱开机械臂、手放在电源开关上！！\n\n");

    for (;;) {
        printf("\n  选中 %u 号 | 冲出 %d 度 %s | 速度 %d | 失效退避 %d ms\n",
               (unsigned)sel, deg, (dir > 0) ? "顺时针(模式5)" : "逆时针(模式6)",
               speed, t_out);
        printf("  1~4 换舵机 | z 翻方向 | n 换角度(30/45/60/90/120) | v 设速度\n");
        printf("  t 设失效退避 | g 执行一次 | q 返回\n");
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') {
            printf("  -> 退回主菜单\n");
            return;
        }

        if (k >= '1' && k <= '4') {
            sel = (uint8_t)(k - '0');
            printf("  -> 选中 %u 号\n", (unsigned)sel);
            continue;
        }
        if (k == 'z') { dir = -dir; continue; }

        if (k == 'n') {
            if (deg == 30)      deg = 45;
            else if (deg == 45) deg = 60;
            else if (deg == 60) deg = 90;
            else if (deg == 90) deg = 120;
            else                deg = 30;
            continue;
        }

        if (k == 'v') {
            printf("\n  马达速度 1~1000（实际 PWM = 1500 + 速度）> ");
            char line[12];
            if (!console_read_line(line, sizeof(line), 120000)) { printf("\n  超时\n"); continue; }
            int v = 0; bool ok = false;
            for (const char *p = line; *p; p++) {
                if (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); ok = true; }
                else if (*p == ' ') continue;
                else { ok = false; break; }
            }
            if (!ok || v < 1 || v > 1000) { printf("  [!] 速度要在 1~1000\n"); continue; }
            speed = v;
            printf("  -> 速度 %d\n", speed);
            continue;
        }

        if (k == 't') {
            printf("\n  PRAD 在马达模式下读不到变化时，用这个毫秒数强行刹（100~2000）> ");
            char line[12];
            if (!console_read_line(line, sizeof(line), 120000)) { printf("\n  超时\n"); continue; }
            int v = 0; bool ok = false;
            for (const char *p = line; *p; p++) {
                if (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); ok = true; }
                else if (*p == ' ') continue;
                else { ok = false; break; }
            }
            if (!ok || v < 100 || v > 2000) { printf("  [!] 要在 100~2000 ms\n"); continue; }
            t_out = v;
            printf("  -> 失效退避 %d ms\n", t_out);
            continue;
        }

        if (k == 'g') {
            if (servo_ping(sel, 300) != SERVO_OK) {
                printf("  [!] %u 号不在线\n", (unsigned)sel);
                continue;
            }

            uint8_t mode = 0;
            servo_read_mode(sel, &mode);
            printf("\n  ---- 开始，当前模式 %u ----\n", (unsigned)mode);

            /* 1) 保险：先回舵机模式，绝对位置回 1500 */
            if (mode != 1) {
                printf("  [1/6] 切回舵机模式 1 ...\n");
                servo_set_mode(sel, 1);
                vTaskDelay(pdMS_TO_TICKS(450));
            }
            printf("  [1/6] 回零位 %d ...\n", (unsigned)mech_zero_of(sel));
            uint32_t w = 0;
            measure_move(sel, mech_zero_of(sel), 800, 5000, &w);
            printf("        到位耗时 %u ms\n", (unsigned)w);

            /* 2) 切马达模式定圈 */
            uint8_t m_motor = (dir > 0) ? 5 : 6;
            printf("  [2/6] 切马达模式 %u（%s，定圈）...\n",
                   (unsigned)m_motor, (dir > 0) ? "顺" : "逆");
            servo_set_mode(sel, m_motor);
            vTaskDelay(pdMS_TO_TICKS(450));

            uint8_t chk = 0;
            if (servo_read_mode(sel, &chk) == SERVO_OK) {
                printf("        确认模式 %u\n", (unsigned)chk);
                if (chk != m_motor) {
                    printf("  [!] 模式没切成功，中止（别在马达模式下用定位指令）\n");
                    servo_set_mode(sel, 1);
                    continue;
                }
            } else {
                printf("  [!] 读不回模式，谨慎继续\n");
            }

            /* 3) 恢复力矩（马达模式转完会自动松力，这里先给上） */
            printf("  [3/6] 恢复力矩 PULR\n");
            servo_relock(sel);
            vTaskDelay(pdMS_TO_TICKS(120));

            /* 4) 全速冲 */
            uint16_t pwm_out = (uint16_t)((int)SERVO_PWM_MID + speed);
            int delta_pwm = deg_to_pwm(deg);

            printf("  [4/6] 全速冲：%03uP%04uT0001!（T=1 圈当安全上限）\n",
                   (unsigned)sel, (unsigned)pwm_out);

            int64_t t_all = esp_timer_get_time();
            servo_move(sel, pwm_out, 1);      /* T=1 圈 */
            servo_move(sel, pwm_out, 1);      /* 连发第二条，防吞 */

            uint16_t max_dev = 0;
            uint32_t t_ramp = 0;
            bool by_angle = motor_ramp_until_angle(sel, delta_pwm, 1500, &max_dev, &t_ramp);

            /* 5) 立刻刹：PDPT 暂停（保力矩），比 PDST 温和 */
            printf("  [5/6] 刹住（%s，%u ms，最大偏移 %u 步）\n",
                   by_angle ? "角度判据命中" : "PRAD 无变化，按时间退避",
                   (unsigned)t_ramp, (unsigned)max_dev);
            servo_pause(sel);
            vTaskDelay(pdMS_TO_TICKS(60));
            servo_stop(sel);
            vTaskDelay(pdMS_TO_TICKS(60));

            /* 6) 切回舵机模式，绝对位置回 1500 */
            printf("  [6/6] 切回舵机模式并回零位 %d ...\n", (unsigned)mech_zero_of(sel));
            servo_set_mode(sel, 1);
            vTaskDelay(pdMS_TO_TICKS(450));
            servo_relock(sel);
            vTaskDelay(pdMS_TO_TICKS(80));

            uint32_t back = 0;                 /* 毫秒数，必须是 uint32_t */
            measure_move(sel, mech_zero_of(sel), 800, 5000, &back);

            uint32_t t_total = (uint32_t)((esp_timer_get_time() - t_all) / 1000);
            uint16_t fin = 0;
            servo_read_pos(sel, &fin);

            printf("\n  ---- 结果 ----\n");
            printf("  冲出阶段 %u ms，全程 %u ms\n", (unsigned)t_ramp, (unsigned)t_total);
            printf("  最大偏移 %u 步（约 %d 度）\n", (unsigned)max_dev,
                   (int)max_dev * 270 / 2000);
            printf("  回中耗时 %u ms，最终位置 PWM %u\n",
                   (unsigned)back, (unsigned)fin);

            if (!by_angle) {
                printf("  注意：这次是靠时间退避刹的，说明 PRAD 在马达模式下没跟着变。\n");
                printf("        把 t 调小一点（比如 200）再试，或者接受这个精度。\n");
            }
            printf("  建议再按一次 g 复测；跑 3 次看稳定性。\n");
            continue;
        }

        printf("  [!] 本页只认 1~4 / p / m / 5~8 / v / t / g / x / a / b / r / s / q，你按的是 '%c'\n", k);
    }
}

/* ============================================================ 上电纠偏 */

#define POWERUP_T_MS      800
#define POWERUP_SETTLE    900
#define POWERUP_TOL       15
#define POWERUP_ROUNDS    2

static bool pu_read(uint8_t id, uint16_t *pwm)
{
    for (int r = 0; r < 3; r++) {
        if (servo_read_pos(id, pwm) == SERVO_OK) return true;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

void servo_core_powerup_zero(void)
{
    uint16_t target[LEG_SERVOS + 1];
    bool     need_write[LEG_SERVOS + 1];

    /* ★★★ 写启动位(PCSD)前必须先确认四只都在舵机模式 1 ★★★
     *
     * 为什么：PCSD 存的是「PWM 数值」，而这个数值在不同模式下代表
     * **完全不同的物理角度**（模式2 是 500→2500 逆，模式1 是顺）。
     *
     * 如果 3 号还在模式2，而我们按模式1 的零位 1805 下发，
     * 舵机会走到一个完全错误的姿态，然后**把这个错误位置写进 EEPROM**，
     * 之后每次单独上电都回错位。
     *
     * 所以：模式不确定就**不归位、不写 PCSD**，先恢复模式。 */
    {
        uint8_t m = 0;
        bool mode_ok = servo_read_mode_all(&m) && (m == 1);
        if (!mode_ok) {
            printf("[上电纠偏] 四只模式不一致，先恢复模式 1 再归位...\n");
            servo_recover_to_servo_mode();

            if (!servo_read_mode_all(&m) || m != 1) {
                printf("[上电纠偏] ⚠ 模式仍无法确认，**跳过归位和启动位写入**\n");
                printf("[上电纠偏]   按 [f] 急救，或到 [3] 页逐只确认模式后再上电\n\n");
                return;
            }
            printf("[上电纠偏] 模式已恢复，继续归位\n");
        }
    }

    /* 取每只的零位；顺便判断要不要写舵机内部启动位：
     *   boot_pwm == 0            -> 从来没写过
     *   boot_pwm != zero_pwm     -> 零位改过，旧启动位已失效
     * 两种情况都要重写 PCSD。 */
    for (uint8_t id = 1; id <= LEG_SERVOS; id++) {
        leg_cal_t c;
        leg_cal_load(id, &c);
        if (LEG_HAS_ZERO(c.flags) && c.zero_pwm >= 500 && c.zero_pwm <= 2500) {
            target[id] = c.zero_pwm;
            need_write[id] = (c.boot_pwm != c.zero_pwm);
        } else {
            target[id] = 0;
            need_write[id] = false;
        }
    }

    bool any = false;
    for (uint8_t id = 1; id <= LEG_SERVOS; id++) {
        if (target[id]) { any = true; break; }
    }
    if (!any) return;

    printf("\n[上电纠偏] 目标零位：");
    for (uint8_t id = 1; id <= LEG_SERVOS; id++) {
        printf(" %u=%u", (unsigned)id, (unsigned)target[id]);
    }
    printf("\n");

    for (int round = 0; round < POWERUP_ROUNDS; round++) {
        for (int leg = 0; leg < 2; leg++) {
            uint8_t a = k_leg_pair[leg][0];
            uint8_t b = k_leg_pair[leg][1];
            if (!target[a] || !target[b]) continue;

            uint8_t  ids[2] = { a, b };
            uint16_t pws[2] = { target[a], target[b] };

            servo_burst(ids, pws, 2, POWERUP_T_MS);
            vTaskDelay(pdMS_TO_TICKS(24));
            servo_burst(ids, pws, 2, POWERUP_T_MS);
        }

        vTaskDelay(pdMS_TO_TICKS(POWERUP_SETTLE));

        bool all_ok = true;
        for (uint8_t id = 1; id <= LEG_SERVOS; id++) {
            if (!target[id]) continue;

            uint16_t p = 0;
            if (!pu_read(id, &p)) {
                printf("  [纠偏] %u 号读不到位置\n", (unsigned)id);
                all_ok = false;
                continue;
            }
            int d = (int)p - (int)target[id];
            if (d < 0) d = -d;
            if (d > POWERUP_TOL) {
                printf("  [纠偏] %u 号偏了 %+d 步（目标 %u，实际 %u），补发\n",
                       (unsigned)id, (int)p - (int)target[id],
                       (unsigned)target[id], (unsigned)p);
                all_ok = false;
            }
        }

        if (all_ok || round == 0) {
            if (all_ok) printf("[上电纠偏] 第 %d 轮全部到位\n", round + 1);
            else        printf("[上电纠偏] 第 1 轮有个别偏差，仍先写启动位（避免单只异常导致永远不写）\n");

            /* 到位后，把「当前位置」写进舵机内部的启动位(PCSD)。
             * 这样**不接 ESP32 单独给舵机上电，它也会自己走到这里**，
             * 不会因为停在错误的启动位而卡死。
             * 每只只写一次（记 boot_pwm），零位变了才会重写。 */
            for (uint8_t id = 1; id <= LEG_SERVOS; id++) {
                if (!target[id] || !need_write[id]) continue;

                servo_set_boot_pos(id);          /* #xxxPCSD! */
                vTaskDelay(pdMS_TO_TICKS(150));
                servo_boot_on(id);               /* #xxxPCSR! 确保启动位功能开着 */
                vTaskDelay(pdMS_TO_TICKS(150));

                leg_cal_set_boot_written(id, target[id]);
                printf("  [启动位] %u 号写入 PWM%u（以后单独上电也会回这里）\n",
                       (unsigned)id, (unsigned)target[id]);
            }
            printf("\n");
            return;
        }
        if (round == POWERUP_ROUNDS - 1) {
            printf("[上电纠偏] 补了 %d 轮仍有偏差，请用 [9] 页重新记零位\n\n",
                   POWERUP_ROUNDS);
        }
    }
}

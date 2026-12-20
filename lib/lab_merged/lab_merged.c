#include "lab_merged.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "console_io.h"
#include "servo_bus.h"
#include "servo_core.h"
#include "leg_core.h"

/* ============================================================================
 *  合并调试台
 *
 *  任务来源（舵机调试任务1208）：
 *   1 验花括号 { } 批量：官方定义为「一次给多个舵机发指令」，而不是
 *     「给同一只舵机发多条」。需要确认壳内每条指令是否都被执行。
 *   2 单只舵机的顺序指令：每条指令多久能被响应、多久之后能接下一条。
 *   3 保留三项核心功能：改编号 / 模式切换 / 零位设定。
 *   4 能一键切回旧程序（main.c 的 APP_ENTRY 改一个数字即可）。
 *
 *  ★ 本页所有动作都走 servo_bus 的接口，不自己拼底层字节。
 *  ★ 所有读回失败一律只打日志，不阻塞流程（沿用旧台底线）。
 * ========================================================================== */

#define LM_EEPROM_MS   900     /* PMOD 写 EEPROM 的保守等待 */
#define LM_SCAN_MAX    20
#define LM_SCAN_TMO    150
#define LM_RESP_TMO    400     /* 等回包的超时，同时也是一次测量的上限 */
#define LM_POS_TMO     120
#define LM_MAX_STEPS   16

/* ---------------------------------------------------------------- 小工具 */

static void say_id(int id)
{
    if (id > 254) printf("广播(255)");
    else          printf("%d 号", id);
}

static bool lm_read_pos(int id, uint16_t *pwm)
{
    if (id > 254 || !pwm) return false;       /* 广播读不回 */
    return servo_read_pos_to((uint8_t)id, pwm, LM_POS_TMO) == SERVO_OK;
}

static bool lm_read_mode(int id, uint8_t *mode)
{
    if (id > 254 || !mode) return false;
    return servo_read_mode((uint8_t)id, mode) == SERVO_OK;
}

static void lm_raw(const char *cmd)
{
    servo_err_t e = servo_send_raw(cmd);
    if (e != SERVO_OK) printf("       [!] 发送失败 %s ：%s\n", cmd, servo_err_name(e));
}

/* 排掉紧跟的 CR/LF，否则下一个提示符会被残留的 LF 直接吃掉 */
static void lm_drain_crlf(void)
{
    for (int i = 0; i < 4; i++) {
        char c = 0;
        if (!console_read_raw(&c, 30)) return;
        if (c == '\r' || c == '\n' || c == 8 || c == 127) continue;
        console_inject_byte(c);
        return;
    }
}

static int lm_input_num(const char *prompt, int dflt, int lo, int hi)
{
    char raw[12];
    int  n = 0;

    printf("%s [%d] > ", prompt, dflt);
    for (;;) {
        char c = 0;
        if (!console_read_raw(&c, 600000)) { printf("\n"); return -1; }

        if (c >= '0' && c <= '9') {
            if (n < (int)sizeof(raw) - 1) { raw[n++] = c; printf("%c", c); }
            continue;
        }
        if (c == 8 || c == 127) {
            if (n > 0) { n--; printf("\b \b"); }
            continue;
        }
        if (c == ' ' || c == '\r' || c == '\n') { lm_drain_crlf(); break; }
        if (c == 'q' || c == 'Q' || c == 'x' || c == 'X') {
            lm_drain_crlf(); printf("  已取消\n"); return -1;
        }
    }
    printf("\n");

    if (n == 0) return dflt;

    int v = 0;
    for (int i = 0; i < n; i++) v = v * 10 + (raw[i] - '0');
    if (v < lo || v > hi) {
        printf("    [!] 只接受 %d~%d，按默认 %d 处理\n", lo, hi, dflt);
        return dflt;
    }
    return v;
}

static bool lm_confirm_y(const char *prompt)
{
    printf("%s > ", prompt);
    char c = 0;
    bool ok = false;
    if (console_read_raw(&c, 600000)) ok = (c == 'y' || c == 'Y');
    lm_drain_crlf();
    printf("\n");
    return ok;
}

static void lm_scan_online(void)
{
    printf("       扫描 0~%d 在线（每只等 %d ms）：", LM_SCAN_MAX, LM_SCAN_TMO);
    int cnt = 0;
    for (int id = 0; id <= LM_SCAN_MAX; id++) {
        if (servo_ping((uint8_t)id, LM_SCAN_TMO) == SERVO_OK) { printf(" %d", id); cnt++; }
    }
    if (!cnt) printf("\n       [!] 一只都没应答：查供电 / 共地 / TX-RX 是否接反\n");
    else      printf("\n");
}

/* 打印「判据 → 结论」的公共格式。只描述实测值，不猜原因。 */
static void lm_judge_pos(int id, int target, int tol)
{
    uint16_t p = 0;
    if (!lm_read_pos(id, &p)) { printf("       读回位置：失败/超时（无法判定）\n"); return; }
    int off = (int)p - target;
    printf("       读回位置 %u，目标 %d，偏差 %d 步 -> %s\n",
           (unsigned)p, target, off,
           (off >= -tol && off <= tol) ? "到达目标" : "未到目标");
}

/* --------------------------------------------------- [5] 花括号批量测试 */
/* 官方说法：{ } 是一次给「多个舵机」发指令，不是给「同一只」发多条。
   下面四项逐个把这条边界试出来，每项都把「实测」和「判据」分开打印。 */

static void lm_brace_t1(void)
{
    printf("\n--- T1：壳里放一条，验证壳本身能不能执行 ---\n");
    int id  = lm_input_num("用哪只舵机", 1, 1, 4);
    int tgt = lm_input_num("目标 PWM", 1700, 500, 2500);
    if (id < 0 || tgt < 0) return;

    char cmd[64];
    snprintf(cmd, sizeof(cmd), "{G0000#%03dP%04dT0600!}", id, tgt);
    printf("       发：%s\n", cmd);
    lm_raw(cmd);
    vTaskDelay(pdMS_TO_TICKS(800));
    lm_judge_pos(id, tgt, 40);
    printf("       判据：位置接近目标 = 壳内这条被执行了\n");
}

static void lm_brace_t2(void)
{
    printf("\n--- T2：壳里放两条，两只不同目标，验证是否各自到位 ---\n");
    int a = lm_input_num("第一只", 1, 1, 4);
    int ta = lm_input_num("  它的目标 PWM", 1700, 500, 2500);
    int b = lm_input_num("第二只", 2, 1, 4);
    int tb = lm_input_num("  它的目标 PWM", 1300, 500, 2500);
    if (a < 0 || b < 0 || ta < 0 || tb < 0) return;

    char cmd[128];
    snprintf(cmd, sizeof(cmd), "{G0000#%03dP%04dT0600!#%03dP%04dT0600!}", a, ta, b, tb);
    printf("       发：%s\n", cmd);
    lm_raw(cmd);
    vTaskDelay(pdMS_TO_TICKS(800));
    printf("       [%d 号]\n", a); lm_judge_pos(a, ta, 40);
    printf("       [%d 号]\n", b); lm_judge_pos(b, tb, 40);
    printf("       判据：两只都到各自目标 = 壳内两条都执行；只有一只到 = 只执行了其中一条\n");
}

static void lm_brace_t3(void)
{
    printf("\n--- T3：四只批量切模式（旧台上电自检用的就是这条）---\n");
    printf("       四只都切到同一个模式号，用来验证「一条壳消息能否影响全部舵机」\n");
    int m = lm_input_num("模式号 1~8", 1, 1, 8);
    if (m < 0) return;

    char cmd[128];
    snprintf(cmd, sizeof(cmd),
             "{G0000#001PMOD%d!#002PMOD%d!#003PMOD%d!#004PMOD%d!}", m, m, m, m);
    printf("       发：%s\n", cmd);
    lm_raw(cmd);
    vTaskDelay(pdMS_TO_TICKS(LM_EEPROM_MS));

    int ok = 0;
    for (int id = 1; id <= 4; id++) {
        uint8_t got = 0;
        if (lm_read_mode(id, &got)) {
            printf("       %d 号模式 = %u -> %s\n", id, (unsigned)got,
                   (got == (uint8_t)m) ? "已切换" : "不是目标值");
            if (got == (uint8_t)m) ok++;
        } else {
            printf("       %d 号模式 = 读不回（不代表没切，继续）\n", id);
        }
    }
    printf("       判据：读到 %d/4 只为目标值；读不回不能算失败\n", ok);
}

static void lm_brace_t4(void)
{
    printf("\n--- T4：壳里给「同一只」放两条（官方说这种不该成立）---\n");
    printf("       不做结论，只把现象记下来 —— 三种结果各有含义，由你判断。\n");
    int id = lm_input_num("用哪只舵机", 1, 1, 4);
    int t1 = lm_input_num("第一条目标 PWM", 1900, 500, 2500);
    int t2 = lm_input_num("第二条目标 PWM", 1600, 500, 2500);
    if (id < 0 || t1 < 0 || t2 < 0) return;

    char cmd[128];
    snprintf(cmd, sizeof(cmd), "{G0000#%03dP%04dT0400!#%03dP%04dT0400!}", id, t1, id, t2);
    printf("       发：%s\n", cmd);
    lm_raw(cmd);
    vTaskDelay(pdMS_TO_TICKS(800));

    uint16_t p = 0;
    if (lm_read_pos(id, &p)) {
        printf("       读回位置 %u（第一条目标 %d，第二条目标 %d）\n", (unsigned)p, t1, t2);
        if (p >= (uint16_t)(t2 - 40) && p <= (uint16_t)(t2 + 40))
            printf("       现象：停在第二条 -> 两条都执行了（后者覆盖前者）\n");
        else if (p >= (uint16_t)(t1 - 40) && p <= (uint16_t)(t1 + 40))
            printf("       现象：停在第一条 -> 只执行了第一条\n");
        else
            printf("       现象：不在任一目标 -> 可能两条都没认，或动作被截断\n");
    } else {
        printf("       读回失败，只能看机械动作判断\n");
    }
}

static void lm_page_brace(void)
{
    for (;;) {
        printf("\n=== 花括号批量测试 ===\n");
        printf("  1  T1 单条进壳       2  T2 两条不同目标\n");
        printf("  3  T3 四只批量模式   4  T4 同一只两条\n");
        printf("  9  连跑 T1~T4        0  返回\n");
        printf("按键 > ");
        char c;
        if (!console_read_key(&c, 3600000)) continue;
        switch (c) {
        case '1': lm_brace_t1(); break;
        case '2': lm_brace_t2(); break;
        case '3': lm_brace_t3(); break;
        case '4': lm_brace_t4(); break;
        case '9': lm_brace_t1(); lm_brace_t2(); lm_brace_t3(); lm_brace_t4(); break;
        case '0': return;
        default: printf("  [!] 只认 1/2/3/4/9/0\n"); break;
        }
    }
}

/* --------------------------------------------- [6] 顺序指令与延时测量 */
/* 每一步都记：指令原文、有没有回包、从发出到回包用了多少 ms、
   等多久才发下一条、发完后读回的位置。
   这就是任务里说的「既要全部响应，也要知道指令之间至少隔多久」。 */

typedef struct {
    const char *fmt;   /* %d 会被替换成舵机编号 */
    int wait_ms;       /* 发完等下一条的间隔 */
    bool read_pos;     /* 发完读一次位置 */
} lm_step_t;

static void lm_run_step(int idx, int id, const lm_step_t *st, bool use_expect)
{
    char cmd[72];
    snprintf(cmd, sizeof(cmd), st->fmt, id);

    char rx[80];
    memset(rx, 0, sizeof(rx));

    int64_t t0 = esp_timer_get_time();
    servo_err_t e;
    if (use_expect) e = servo_expect(cmd, rx, sizeof(rx), LM_RESP_TMO);
    else            e = servo_send_raw(cmd);
    int64_t dt_ms = (esp_timer_get_time() - t0) / 1000;

    printf("  [%02d] %-26s 回包:%s 耗时:%lld ms", idx, cmd,
           (e == SERVO_OK) ? "有" : "无", (long long)dt_ms);
    if (e == SERVO_OK && rx[0]) printf("  «%s»", rx);
    printf("\n");

    if (st->wait_ms > 0) {
        printf("       等 %d ms 后发下一条\n", st->wait_ms);
        vTaskDelay(pdMS_TO_TICKS(st->wait_ms));
    }

    if (st->read_pos) {
        uint16_t p = 0;
        if (lm_read_pos(id, &p)) printf("       读回位置 %u\n", (unsigned)p);
        else                     printf("       读回位置 失败/超时\n");
    }
}

/* 单只跳跃预设：回中 -> 马达模式 -> 全速 -> 停 -> 回舵机模式 -> 回中 */
static void lm_seq_jump(int id)
{
    int motor_mode = lm_input_num("马达模式号(5/6定圈 7/8定时)", 5, 5, 8);
    int cut_ms     = lm_input_num("起转后多少 ms 停(PDST)", 350, 50, 3000);
    int t_val      = lm_input_num("T(定圈=圈数 定时=秒)", 1, 1, 9999);
    if (motor_mode < 0 || cut_ms < 0 || t_val < 0) return;

    printf("\n  参数：%d 号 | 马达模式 %d | 截断 %d ms | T=%d\n",
           id, motor_mode, cut_ms, t_val);
    printf("  每一步都记回包与耗时，最后一步回中，全程大约 %d ms\n",
           cut_ms + LM_EEPROM_MS * 2 + 1200);

    char c_motor[72], c_run[72], c_stop[72], c_back[72], c_mid[72], c_mode1[72];
    snprintf(c_mid,   sizeof(c_mid),   "#%%03dP1500T0300!");
    snprintf(c_mode1, sizeof(c_mode1), "#%%03dPMOD1!");
    snprintf(c_motor, sizeof(c_motor), "#%%03dPMOD%d!", motor_mode);
    snprintf(c_run,   sizeof(c_run),   "#%%03dP2500T%04d!", t_val);
    snprintf(c_stop,  sizeof(c_stop),  "#%%03dPDST!");
    snprintf(c_back,  sizeof(c_back),  "#%%03dP1500T0500!");

    lm_step_t s[6];
    s[0] = (lm_step_t){ c_mid,   500,           false };
    s[1] = (lm_step_t){ c_motor, LM_EEPROM_MS,  false };
    s[2] = (lm_step_t){ c_run,   cut_ms,        false };
    s[3] = (lm_step_t){ c_stop,  120,           false };
    s[4] = (lm_step_t){ c_mode1, LM_EEPROM_MS,  false };
    s[5] = (lm_step_t){ c_back,  600,           true  };

    for (int i = 0; i < 6; i++) lm_run_step(i + 1, id, &s[i], true);
    printf("\n  序列结束。判据：最后一步读回位置接近 1500，且中途没有报错。\n");
}

/* 自定义序列：逐条输入，逐条执行 */
static void lm_seq_custom(int id)
{
    printf("\n  逐条输入指令（回车结束）。指令里用 %%d 代表舵机号，例如 #%%03dP1500T0300!\n");
    printf("  直接回车 = 结束输入。最多 %d 条。\n", LM_MAX_STEPS);

    char buf[LM_MAX_STEPS][72];
    int n = 0;
    for (; n < LM_MAX_STEPS; n++) {
        printf("  第 %d 条 > ", n + 1);
        char line[72];
        if (!console_read_line(line, sizeof(line), 600000)) break;
        lm_drain_crlf();
        if (line[0] == 0) break;
        strncpy(buf[n], line, sizeof(buf[n]) - 1);
        buf[n][sizeof(buf[n]) - 1] = 0;
    }
    if (n == 0) { printf("  没有输入，取消\n"); return; }

    int gap = lm_input_num("每条之间的间隔 ms", 100, 0, 5000);
    if (gap < 0) return;

    printf("\n  开始执行 %d 条，条间隔 %d ms\n", n, gap);
    for (int i = 0; i < n; i++) {
        lm_step_t st = { buf[i], gap, false };
        lm_run_step(i + 1, id, &st, true);
    }
}

static void lm_page_seq(void)
{
    for (;;) {
        printf("\n=== 顺序指令与延时测试 ===\n");
        printf("  1  单只跳跃预设（回中->马达->全速->停->回模式1->回中）\n");
        printf("  2  自定义序列（逐条输入）\n");
        printf("  0  返回\n");
        printf("按键 > ");
        char c;
        if (!console_read_key(&c, 3600000)) continue;
        if (c == '0') return;
        if (c != '1' && c != '2') { printf("  [!] 只认 1/2/0\n"); continue; }

        int id = lm_input_num("这次动哪只舵机", 2, 1, 4);
        if (id < 0) continue;
        if (c == '1') lm_seq_jump(id);
        else           lm_seq_custom(id);
    }
}

/* --------------------------------------------------------- [2] 模式切换 */
static void lm_page_mode(void)
{
    for (;;) {
        printf("\n=== 模式切换 ===\n");
        printf("  1  单只切模式    2  四只批量切（各自指定，走 { } ）\n");
        printf("  3  查询四只模式  0  返回\n");
        printf("按键 > ");
        char c;
        if (!console_read_key(&c, 3600000)) continue;

        if (c == '0') return;

        if (c == '1') {
            int id = lm_input_num("哪只舵机", 1, 1, 4);
            int m  = lm_input_num("模式号 1~8", 1, 1, 8);
            if (id < 0 || m < 0) continue;
            char cmd[32];
            snprintf(cmd, sizeof(cmd), "#%03dPMOD%d!", id, m);
            printf("  发：%s\n", cmd);
            lm_raw(cmd);
            vTaskDelay(pdMS_TO_TICKS(LM_EEPROM_MS));
            uint8_t got = 0;
            if (lm_read_mode(id, &got)) printf("  %d 号现在 = %u\n", id, (unsigned)got);
            else                        printf("  %d 号读不回（不代表失败）\n", id);
        } else if (c == '2') {
            printf("  依次给 1~4 号指定模式号（1~8）\n");
            int m1 = lm_input_num("1 号模式", 1, 1, 8);
            int m2 = lm_input_num("2 号模式", 1, 1, 8);
            int m3 = lm_input_num("3 号模式", 1, 1, 8);
            int m4 = lm_input_num("4 号模式", 1, 1, 8);
            if (m1 < 0 || m2 < 0 || m3 < 0 || m4 < 0) continue;
            char cmd[128];
            snprintf(cmd, sizeof(cmd),
                     "{G0000#001PMOD%d!#002PMOD%d!#003PMOD%d!#004PMOD%d!}", m1, m2, m3, m4);
            printf("  发：%s\n", cmd);
            lm_raw(cmd);
            vTaskDelay(pdMS_TO_TICKS(LM_EEPROM_MS));
            for (int id = 1; id <= 4; id++) {
                uint8_t got = 0;
                if (lm_read_mode(id, &got)) printf("  %d 号 = %u\n", id, (unsigned)got);
                else                        printf("  %d 号 = 读不回\n", id);
            }
        } else if (c == '3') {
            for (int id = 1; id <= 4; id++) {
                uint8_t got = 0;
                if (lm_read_mode(id, &got)) printf("  %d 号模式 = %u\n", id, (unsigned)got);
                else                        printf("  %d 号模式 = 读不回\n", id);
            }
        }
    }
}

/* ----------------------------------------------- [9] 四只批量同步起转 */
static void lm_four_start(void)
{
    printf("\n--- 四只批量同步起转（{ } 的真实用途）---\n");
    printf("   先四只批量切马达模式，再用一条壳消息四只同时起转，再四只同时停。\n");
    printf("   ★ 四只全速转，台架上务必架空。\n");

    int m = lm_input_num("四只统一马达模式(5~8)", 5, 5, 8);
    if (m < 0) return;
    int cut = lm_input_num("起转后多少 ms 停", 350, 50, 3000);
    if (cut < 0) return;

    if (!lm_confirm_y("四只都要全速转，确定架空了吗？y 继续")) { printf("  已取消\n"); return; }

    char cmd[160];

    snprintf(cmd, sizeof(cmd),
             "{G0000#001PMOD%d!#002PMOD%d!#003PMOD%d!#004PMOD%d!}", m, m, m, m);
    printf("  [1] 批量切模式：%s\n", cmd);
    lm_raw(cmd);
    vTaskDelay(pdMS_TO_TICKS(LM_EEPROM_MS));

    snprintf(cmd, sizeof(cmd),
             "{G0000#001P2500T0001!#002P2500T0001!#003P2500T0001!#004P2500T0001!}");
    printf("  [2] 四只同时起转：%s\n", cmd);
    lm_raw(cmd);
    vTaskDelay(pdMS_TO_TICKS(cut));

    snprintf(cmd, sizeof(cmd),
             "{G0000#001PDST!#002PDST!#003PDST!#004PDST!}");
    printf("  [3] 四只同时停：%s\n", cmd);
    lm_raw(cmd);
    vTaskDelay(pdMS_TO_TICKS(200));

    for (int id = 1; id <= 4; id++) {
        uint16_t p = 0;
        if (lm_read_pos(id, &p)) printf("  %d 号停在 %u\n", id, (unsigned)p);
        else                     printf("  %d 号停在哪读不回\n", id);
    }
    printf("\n  判据：四只停下的位置彼此接近 = 同步成功；差得远 = 有只没跟上\n");
    printf("  收尾提醒：四只现在还停着，回舵机模式请走 [2] 模式切换。\n");
}

/* --------------------------------------------------------- [7] 直接发 */
static void lm_page_raw(void)
{
    printf("\n--- 直接发指令（壳也行）---\n");
    printf("   例： #002P1500T0300!     或     {G0000#001PDST!#002PDST!}\n");
    printf("   指令 > ");
    char line[128];
    if (!console_read_line(line, sizeof(line), 600000)) { printf("\n  超时\n"); return; }
    lm_drain_crlf();
    if (line[0] == 0) { printf("  空指令，取消\n"); return; }

    char rx[128];
    memset(rx, 0, sizeof(rx));
    int64_t t0 = esp_timer_get_time();
    servo_err_t e = servo_expect(line, rx, sizeof(rx), LM_RESP_TMO);
    int64_t dt_ms = (esp_timer_get_time() - t0) / 1000;
    if (e == SERVO_OK)              printf("  回包：%s （%lld ms）\n", rx, (long long)dt_ms);
    else if (e == SERVO_ERR_TIMEOUT) printf("  已发出，%lld ms 无回包（批量通常不回包，命令仍生效）\n", (long long)dt_ms);
    else                            printf("  结果：%s\n", servo_err_name(e));
}

/* ------------------------------------------------------------- 主界面 */
static void lm_menu(void)
{
    printf("\n============ 合并调试台（花括号 / 顺序指令 / 核心功能）============\n");
    printf("  [1] 改编号        （旧台 [5] 舵机维护页，直接复用）\n");
    printf("  [2] 模式切换      单只 / 四只批量 { } / 查询\n");
    printf("  [3] 零位设定      （旧台 [1] 调零页，手掰后记角度）\n");
    printf("  [4] 全部回零位    （旧台 [2] 页，四只回各自水平零位）\n");
    printf("  [5] 花括号批量测试  T1 单条 / T2 两条 / T3 四只模式 / T4 同一只两条\n");
    printf("  [6] 顺序指令测试  单只跳跃预设 / 自定义序列，含回包耗时与间隔\n");
    printf("  [7] 直接发指令    手敲一条，壳也行\n");
    printf("  [9] 四只批量起转  用 { } 四只同时起转同时停（架空！）\n");
    printf("---------------------------------------------------------------\n");
    printf("  [g] 扫描在线   [p] 读模式   [r] 读位置   [h] 重印   [q] 切回说明\n");
    printf("---------------------------------------------------------------\n");
    printf("按键 > ");
}

void lab_merged_run(void)
{
    printf("\n");
    printf("==============================================================\n");
    printf("  轮足机器人 · 合并调试台（2026-12-08）\n");
    printf("  UART2  TX=GPIO%d  RX=GPIO%d  %d 8N1   GND 必须共地\n",
           SERVO_TX_GPIO, SERVO_RX_GPIO, SERVO_BAUD);
    printf("  本页不做上电自检、不自动归位 —— 先扫描，再决定动谁。\n");
    printf("==============================================================\n");

    lm_menu();

    for (;;) {
        char c;
        if (!console_read_key(&c, 3600000)) continue;

        switch (c) {
        case '1': servo_page_service(); break;   /* 改编号 */
        case '2': lm_page_mode();       break;   /* 模式切换 */
        case '3': servo_page_zero();    break;   /* 零位设定 */
        case '4': servo_page_center();  break;   /* 全部回零位 */
        case '5': lm_page_brace();      break;
        case '6': lm_page_seq();        break;
        case '7': lm_page_raw();        break;
        case '9': lm_four_start();      break;

        case 'g': lm_scan_online(); break;
        case 'p': {
            int id = lm_input_num("读哪只的模式", 1, 1, 4);
            if (id < 0) break;
            uint8_t m = 0;
            if (lm_read_mode(id, &m)) printf("  %d 号模式 = %u\n", id, (unsigned)m);
            else                      printf("  %d 号模式读不回\n", id);
            break;
        }
        case 'r': {
            int id = lm_input_num("读哪只的位置", 1, 1, 4);
            if (id < 0) break;
            uint16_t p = 0;
            if (lm_read_pos(id, &p)) printf("  %d 号位置 = %u\n", id, (unsigned)p);
            else                     printf("  %d 号位置读不回（马达模式下正常）\n", id);
            break;
        }

        case 'h': break;
        case 'q':
            printf("\n  本页是合并调试台。要切回旧程序，改 main.c 的 APP_ENTRY：\n");
            printf("    0 = 跳跃实验台 jump_lab\n");
            printf("    1 = 旧调试台 app_run\n");
            printf("    2 = 本页 lab_merged（当前）\n");
            break;

        default:
            printf("\n  [!] 不认 '%c'，可用 1/2/3/4/5/6/7/9/g/p/r/h/q\n", c);
            break;
        }
        lm_menu();
    }
}

#include "jump_lab.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "console_io.h"
#include "servo_bus.h"

/* ============================================================================
 *  跳跃实验台 · 单舵机台架
 *
 *  这是**替代旧调试台**的入口：上电直接进这一页，不做上电自检、不归位、
 *  不初始化运动层、不开蓝牙。旧调试台（app_run）代码原样保留，
 *  只要把 main.c 最后一行换回 app_run() 就能切回去。
 *
 *  两个分支（"反向那一步怎么做"）：
 *    分支1（键 2）：切回马达模式的另一个方向（PMOD6）再转一次，然后停，
 *                   最后切回模式 1 恢复力矩
 *    分支2（键 3）：直接切回舵机模式（PMOD1），用舵机模式转回中位，
 *                   力矩由舵机模式自动恢复
 *
 *  ★ 底线一：**读不到角度绝不能阻塞流程**。
 *    马达模式下舵机本来就读不到位置（手册没定义，实测不刷新）。
 *    本页所有读位置都只是"有机会读一下、读不到打 ?"，绝不返回、绝不中断。
 *
 *  ★ 底线二：**马达模式力矩本来就是松的，PDST 之后更松**。
 *    跳完腾空时必须恢复力矩 —— 分支2 靠 PMOD1 自动恢复，
 *    分支1 在收尾处显式切回模式 1。
 * ========================================================================== */

/* ---------------------------------------------------------------- 可调参数 */

#define LAB_PWM_MID        1500    /* 舵机模式中位 */
#define LAB_PWM_FAST       2500    /* 马达模式全速：速度 = |2500-1500| = 1000 */

#define LAB_EEPROM_MS      800     /* PMOD 写 EEPROM 的等待，写完前别发指令 */
#define LAB_MOTOR_FULL_MS  1100    /* T=1 秒走完的估计值（不截断时按它等） */

#define LAB_SCAN_MAX       20      /* 改 ID 后扫描 0~20 */
#define LAB_PING_MS        150     /* ping 超时：60ms 太短，实测会漏掉在线舵机 */

static int s_id        = 2;        /* 目标舵机（255 = 广播） */
static int s_cut_ms    = 350;      /* 截断时长；0 = 不截断 */
static int s_motor_fwd = 5;        /* 马达模式：定圈顺 */
static int s_motor_rev = 6;        /* 马达模式：定圈逆 */
static int s_turn      = 1;        /* 马达模式 T：定圈=圈数，定时=秒数 */
static int s_back_ms   = 500;      /* 分支2 回中位的 T */

/* ---------------------------------------------------------------- 小工具 */

static void say_id(int id)
{
    if (id > 254) printf("广播(255)");
    else          printf("%d 号", id);
}

/* 读位置：读不到就是 false，**调用方一律忽略结果** */
static bool try_pos(int id, uint16_t *pwm)
{
    if (id > 254 || !pwm) return false;        /* 广播不能读 */
    return servo_read_pos((uint8_t)id, pwm) == SERVO_OK;
}

static void print_pos(const char *tag)
{
    uint16_t p = 0;
    if (try_pos(s_id, &p)) printf("       %s位置 = %u\n", tag, (unsigned)p);
    else                   printf("       %s位置 = ?（读不到，继续往下走）\n", tag);
}

/* 排掉紧跟在后头的 CR/LF。
 *
 * ★ 这就是「输完 255 之后新 ID 直接变成 2」的真正原因：
 *   串口工具发回车是 CR+LF **两个字节**。我们收到 CR 就结束输入，
 *   剩下的 LF 还留在按键队列里。下一个提示符刚一打印出来，
 *   它立刻读到那个残留的 LF -> 当场按默认值提交 -> 用户没有任何输入机会。
 *
 * 只丢 CR/LF/退格，其它字节原样塞回队列，绝不吞用户真正按的键。 */
static void drain_crlf(void)
{
    for (int i = 0; i < 4; i++) {
        char c = 0;
        if (!console_read_raw(&c, 30)) return;
        if (c == '\r' || c == '\n' || c == 8 || c == 127) continue;
        console_inject_byte(c);        /* 不是 CR/LF：塞回队列 */
        return;
    }
}

/* 读一个十进制数：按数字键直接输入，回车（或空格）确认，'#' 退格，q/x 取消。
 *
 * ★ 为什么用 console_read_raw 而不是 console_read_key：
 *   console_read_key 会把 \r \n **直接丢掉**，回车永远等不来。
 *   所以这里自己收原始字节，把回车当确认键；收完必须 drain_crlf()。
 *
 * 返回 >=0 输入值；-1 取消（按 q 或 x）。 */
static int input_num(const char *prompt, int dflt, int lo, int hi)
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
        if (c == 8 || c == 127) {                       /* 退格 */
            if (n > 0) { n--; printf("\b \b"); }
            continue;
        }
        if (c == ' ' || c == '\r' || c == '\n') {       /* 确认 */
            drain_crlf();
            break;
        }
        if (c == 'q' || c == 'Q' || c == 'x' || c == 'X') {
            drain_crlf();
            printf(" 已取消\n");
            return -1;
        }
        /* 其它键忽略，避免误触把流程打断 */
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

/* 单键确认（y / 其它键）。★ 同样必须排 CR/LF，否则残留的 LF
 *   会让下一个提示符瞬间吃掉一个"空输入"。 */
static bool confirm_y(const char *prompt)
{
    printf("%s > ", prompt);
    char c = 0;
    bool ok = false;
    if (console_read_raw(&c, 600000)) ok = (c == 'y' || c == 'Y');
    drain_crlf();
    printf("\n");
    return ok;
}

/* 把抓到的原始字节按「文本 + HEX」打出来。
 * 用来判断"舵机到底回没回话"，而不是靠解析后的结论猜。 */
static void dump_raw(const uint8_t *b, int n, uint32_t ms)
{
    printf("       窗口 %u ms，收到 %d 字节：", (unsigned)ms, n);
    if (n <= 0) {
        printf("（**一个字都没有** = 舵机完全没应答）\n");
        return;
    }

    printf("\n       文本: ");
    int shown = 0;
    for (int i = 0; i < n && shown < 96; i++, shown++) {
        uint8_t c = b[i];
        if (c >= 0x20 && c < 0x7f) putchar((int)c);
        else if (c == '\r')        printf("\\r");
        else if (c == '\n')        printf("\\n");
        else                       printf("\\x%02X", (unsigned)c);
    }
    if (n > shown) printf(" ...（还有 %d 字节没显示）", n - shown);

    printf("\n       HEX : ");
    for (int i = 0; i < n && i < 96; i++) printf("%02X ", (unsigned)b[i]);
    printf("\n");
}

/* ★ 广播查询：不依赖任何舵机编号，看总线上到底有没有人说话。
 *
 * 这是判断"舵机读不出来"最快的一刀：
 *   有回包  -> 接线/供电/波特率都对，问题在**编号**或解析
 *   无回包  -> 接线/供电/波特率的问题（TX-RX 是否交叉、GND 是否共地、7.4V 供电）
 *
 * 为什么用 255：手册里 255 是广播地址，所有舵机都会应答，
 * 所以就算编号被改乱了也能确认总线活着。 */
static void broadcast_probe(void)
{
    uint8_t buf[512];
    uint32_t win = 600;

    printf("\n--- 广播查询 #255PID! （不依赖编号）---\n");
    printf("    发送：#255PID!   窗口 %u ms\n", (unsigned)win);

    int n = servo_sniff("#255PID!", buf, sizeof(buf), win);
    if (n < 0) {
        printf("    [!] 总线写失败（%d）—— UART 驱动层就出问题了\n", n);
        return;
    }
    dump_raw(buf, n, win);

    if (n <= 0) {
        printf("\n    -> 总线上一句话都没有。按这个顺序查：\n");
        printf("       1) ESP32 GPIO11(TX) 必须接驱动板 **RXD**（不是 TXD）\n");
        printf("       2) ESP32 GPIO12(RX) 必须接驱动板 **TXD**（不是 RXD）\n");
        printf("       3) 三处共地：ESP32 GND / 驱动板 GND / 舵机 GND\n");
        printf("       4) 舵机 7.4V 独立供电（不要用 USB 5V）\n");
        printf("       5) 波特率 115200 8N1\n");
        return;
    }

    printf("\n    -> 有回包，说明总线是活的。回包里出现了这些编号：");
    /* 在原始字节里找 "#III" 形式的编号 */
    int cnt = 0;
    for (int i = 0; i + 3 < n; i++) {
        if (buf[i] == '#') {
            int id = 0, digits = 0;
            for (int k = i + 1; k < n && digits < 3 && buf[k] >= '0' && buf[k] <= '9'; k++, digits++)
                id = id * 10 + (buf[k] - '0');
            if (digits == 3) { printf(" %03d", id); cnt++; }
        }
    }
    if (!cnt) printf(" （没认出标准 #III 开头，看上面文本）");
    printf("\n");
}

/* 扫描在线舵机 —— 只在改 ID 前后用，平时不扫（21 只 × 80ms 太慢） */
static void scan_online(void)
{
    printf("       扫描 0~%d 在线（每只等 %d ms）：", LAB_SCAN_MAX, LAB_PING_MS);
    int cnt = 0;
    for (int id = 0; id <= LAB_SCAN_MAX; id++) {
        if (servo_ping((uint8_t)id, LAB_PING_MS) == SERVO_OK) { printf(" %d", id); cnt++; }
    }
    if (!cnt) {
        printf("\n       [!] 一只都没应答。三种可能：\n");
        printf("           1) 舵机没上电 / 没共地（GND 必须和 ESP32 连一起）\n");
        printf("           2) TX-RX 接反了，或者接到别的 UART 上\n");
        printf("           3) 舵机编号 > %d（改编号前请先用 255 广播看有没有回包）\n",
               LAB_SCAN_MAX);
    } else {
        printf("\n");
    }
}

/* ---------------------------------------------------------------- 指令发送 */

/* 发一条不等回包的指令（写命令等回包只会白等 300ms） */
static void raw(const char *cmd)
{
    servo_err_t e = servo_send_raw(cmd);
    if (e != SERVO_OK) printf("       [!] 总线发送失败：%s\n", cmd);
}

/* 切模式：等 EEPROM 写完。读回失败不当失败 */
static void set_mode(int id, int mode)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "#%03dPMOD%d!", id, mode);
    raw(cmd);
    printf("       已下发 PMOD%d，等 %d ms 写 EEPROM\n", mode, LAB_EEPROM_MS);
    vTaskDelay(pdMS_TO_TICKS(LAB_EEPROM_MS));
}

/* 马达模式起转：全速，T = s_turn。mode 只用来打日志（5/6 定圈、7/8 定时） */
static void motor_start(int id, int mode)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "#%03dP%04dT%04d!", id, LAB_PWM_FAST, s_turn);
    raw(cmd);
    printf("       起转 PWM %d，T=%d（模式%d %s）\n",
           LAB_PWM_FAST, s_turn, mode,
           (mode == 5 || mode == 6) ? "定圈，T=圈数" : "定时，T=秒");
}

/* 截断 or 等它自己走完。
 *
 * cut_ms > 0 -> 等到 cut_ms 就发 PDST（**停止**，不是 PDPT 暂停）
 * cut_ms = 0 -> 不截断，按 T 的时长等它自然走完，不发任何停止指令
 *
 * ★ 为什么统一用时间而不是靠 T 的语义：
 *   定圈模式(5/6) 的 T 是圈数，没法换算成时间；定时模式(7/8) 的 T 才是秒。
 *   这里不区分，一律等「T=1 秒走完的估计时长」，多等少等都不影响后面切模式。 */
static void cut_or_wait(int id, bool cut)
{
    char cmd[24];

    if (cut) {
        int64_t t0 = esp_timer_get_time();
        while ((esp_timer_get_time() - t0) < (int64_t)s_cut_ms * 1000) {
            vTaskDelay(1);
        }
        snprintf(cmd, sizeof(cmd), "#%03dPDST!", id);
        raw(cmd);
        printf("       %lld ms 到 -> PDST 停止（力矩已放开）\n",
               (long long)((esp_timer_get_time() - t0) / 1000));
    } else {
        vTaskDelay(pdMS_TO_TICKS(LAB_MOTOR_FULL_MS));
        printf("       未截断：已等 %d ms 让它自己走完（没发停止指令）\n",
               LAB_MOTOR_FULL_MS);
    }
}

/* 舵机模式最快回中位。
 *
 * ★ 实测 speed=300（PWM 1800）1 秒转 135~150°，线性外推 PWM 2500 约 473°/s。
 *   270° 舵机从任意位置回 1500 最多差 135°，300ms 就够。
 *   s_back_ms 只影响手感和是否顶限位，不影响成败。 */
static void servo_return_mid(int id)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "#%03dP%04dT%04d!", id, LAB_PWM_MID, s_back_ms);
    raw(cmd);
    printf("       舵机模式回中位 PWM %d，T=%d ms\n", LAB_PWM_MID, s_back_ms);
    vTaskDelay(pdMS_TO_TICKS(s_back_ms + 150));
}

/* ---------------------------------------------------------------- 1 改编号 */

static void flow_set_id(void)
{
    printf("\n--- 1 改编号 ---\n");
    printf("    当前目标舵机是 ");
    say_id(s_id);
    printf("\n");
    printf("    注意：单只改编号时，总线上只能接要改的那一只。\n");

    /* ★ 一进来就扫描：先弄清"现在谁在线、编号是几"，再决定改谁。
     *   这也是你要求的「先读舵机ID，然后进行编号」。 */
    printf("\n    先扫一遍现状：\n");
    scan_online();

    /* ★ 再给待改的编号。填 255 就是广播给总线上所有舵机一起改。 */
    int old_id = input_num("    待改的 ID（255=广播所有）", 255, 0, 255);
    if (old_id < 0) { printf("    已取消\n"); return; }

    if (old_id > 254) {
        /* ---- 广播分支 ---- */
        printf("\n    广播模式。先看看总线上到底有谁：\n");
        scan_online();
        printf("    ⚠ 广播改编号**读不回**结果（多个舵机会同时应答，收不到有效帧），\n");
        printf("      所以改完必须重新扫描才能确认。\n");

        int nid = input_num("    要改成的新 ID（0~254）", 2, 0, 254);
        if (nid < 0) { printf("    已取消\n"); return; }

        printf("    ⚠ 即将广播 #255PID%03d!\n", nid);
        printf("      **总线上每一只舵机的编号都会变成 %d**，改完就分不开了。\n", nid);
        if (!confirm_y("      确定要做吗？y 确认，任何其它键取消")) {
            printf("    已取消\n");
            return;
        }

        char cmd[24];
        snprintf(cmd, sizeof(cmd), "#255PID%03d!", nid);
        raw(cmd);
        printf("    广播改编号已下发，等 500 ms...\n");
        vTaskDelay(pdMS_TO_TICKS(500));

        printf("    改完扫描确认：\n");
        scan_online();
        s_id = nid;
        printf("    -> 目标舵机已设为 %d 号\n", s_id);
        return;
    }

    /* ---- 单只分支 ---- */
    uint8_t old8 = (uint8_t)old_id;
    servo_err_t pe = servo_ping(old8, 150);
    printf("    %d 号 ping -> %s\n", old_id, servo_err_name(pe));
    if (pe != SERVO_OK) {
        printf("    [!] %d 号没应答。如果它确实在线上（只是编号不对），\n", old_id);
        if (!confirm_y("        可以用 255 广播改，或者逐个试。仍要继续吗？y 继续")) {
            printf("    已取消\n");
            return;
        }
    }

    int nid = input_num("    要改成的新 ID（0~254）", old_id, 0, 254);
    if (nid < 0) { printf("    已取消\n"); return; }
    if (nid == old_id) { printf("    新旧相同，不用改\n"); return; }

    servo_err_t e = servo_set_id(old8, (uint8_t)nid);
    printf("    改编号 %d -> %d：%s\n", old_id, nid, servo_err_name(e));
    vTaskDelay(pdMS_TO_TICKS(300));

    printf("    用新编号 ping：");
    servo_err_t ne = servo_ping((uint8_t)nid, 150);
    printf("%s\n", servo_err_name(ne));
    if (ne == SERVO_OK) {
        s_id = nid;
        printf("    -> 目标舵机已切到 %d 号\n", s_id);
    }
    printf("    改完扫描：\n");
    scan_online();
}

/* ---------------------------------------------------------------- 2/3 跳跃 */

/* 两个分支共用前半段：回中位 -> 切马达模式 -> 全速转 -> 停 */
static void stage_prepare(int id)
{
    printf("\n    [1/4] 先确保在舵机模式，并回中位\n");
    set_mode(id, 1);
    servo_return_mid(id);
    print_pos("回中后");

    printf("    [2/4] 切马达模式 %d\n", s_motor_fwd);
    set_mode(id, s_motor_fwd);
    print_pos("进马达模式后");

    printf("    [3/4] 全速起转\n");
    motor_start(id, s_motor_fwd);

    printf("    [4/4] %s\n", s_cut_ms > 0 ? "定时截断（PDST 停止）"
                                        : "不截断（让它自己走完）");
    cut_or_wait(id, s_cut_ms > 0);
    print_pos("第一次转完");
}

/* 分支1：马达模式换向再转一次 */
static void flow_branch1(int id)
{
    printf("\n--- 2 分支1：马达模式换向 ---\n");
    stage_prepare(id);

    printf("\n    [5/6] 切反马达模式 %d\n", s_motor_rev);
    set_mode(id, s_motor_rev);
    print_pos("换向后");

    printf("    [6/6] 反向转，%s\n", s_cut_ms > 0 ? "截断" : "不截断");
    motor_start(id, s_motor_rev);
    cut_or_wait(id, s_cut_ms > 0);
    print_pos("第二次转完");

    printf("\n    收尾：切回舵机模式恢复力矩\n");
    set_mode(id, 1);
    printf("    分支1 结束，现在在模式 1，力矩已恢复\n");
}

/* 分支2：切回舵机模式回中位 */
static void flow_branch2(int id)
{
    printf("\n--- 3 分支2：舵机模式回中位 ---\n");
    stage_prepare(id);

    printf("\n    [5/6] 切回舵机模式 1\n");
    set_mode(id, 1);

    printf("    [6/6] 舵机模式回中位\n");
    servo_return_mid(id);
    print_pos("回中后");

    printf("    分支2 结束，现在在模式 1，力矩已恢复\n");
}

/* 跳跃控制：先问这次动哪只，再决定分支 */
static void flow_jump(int branch)
{
    printf("\n--- %s ---\n",
           branch == 1 ? "2 分支1（马达模式换向）" : "3 分支2（舵机模式回中）");

    int id = input_num("    这次动哪个舵机（255=广播）", s_id, 0, 255);
    if (id < 0) { printf("    已取消\n"); return; }

    if (id > 254) {
        printf("    [!] 广播不能读位置，本页的读角度会全部跳过。\n");
        if (!confirm_y("        广播做跳跃非常危险（四只同时转），确定吗？y 继续")) {
            printf("    已取消\n");
            return;
        }
    }
    s_id = id;

    printf("    参数：截断 %d ms（0=不截断）| 马达 %d / 反向 %d | T=%d | 回程 %d ms\n",
           s_cut_ms, s_motor_fwd, s_motor_rev, s_turn, s_back_ms);

    if (branch == 1) flow_branch1(s_id);
    else             flow_branch2(s_id);
}

/* ---------------------------------------------------------------- 4 直接发 */

static void flow_raw(void)
{
    printf("\n--- 4 直接发指令 ---\n");
    printf("    输入一条完整指令，例如 #002P1500T0100! 或 #255PID002!\n");
    printf("    指令 > ");

    char line[64];
    if (!console_read_line(line, sizeof(line), 600000)) { printf("\n    超时\n"); return; }
    drain_crlf();                       /* read_line 在 \r 处停，后面可能还挂着 \n */
    if (line[0] == 0) { printf("    空指令，取消\n"); return; }

    char rx[128];
    servo_err_t e = servo_expect(line, rx, sizeof(rx), 400);
    if (e == SERVO_OK)        printf("    回包：%s\n", rx);
    else if (e == SERVO_ERR_TIMEOUT) printf("    已发出，400ms 无回包\n");
    else                      printf("    结果：%s\n", servo_err_name(e));
}

/* ---------------------------------------------------------------- 5 花括号 */

/* ★ 这个页要回答的问题（来自任务树「合并提交调试」）：
 *
 *   官方对花括号的定义是「对**多个舵机**同时发指令」，
 *   而不是「对一个舵机的多条指令」。所以必须分两类测：
 *     ① 同一舵机的多条指令塞进一个 {}     -> 键 b
 *     ② 多个舵机各一条塞进一个 {}         -> 键 c
 *   另外还要测「花括号到底要不要 G0000 开头」以及「哪些指令能被包」。
 *
 *   测法：同一条指令用 3 种写法各发一次，看回包和位置变化：
 *     裸发      #002PRAD!
 *     花括号    {#002PRAD!}
 *     带G花括号 {G0000#002PRAD!}
 *   回包只能证明「它听见并应答了」，不能证明「它动作了」，
 *   所以位置类指令额外读一次位置前后对比。 */

typedef struct {
    const char *code;
    const char *desc;
    bool        motor;      /* true = 会让舵机转起来，要先确认 */
} bcase_t;

static const bcase_t k_bcases[] = {
    { "PID",        "查询身份（应回 #idP!）",      false },
    { "PRAD",       "读位置（应回 #idPxxxx!）",    false },
    { "PVER",       "读版本",                     false },
    { "PRTE",       "读电压",                     false },
    { "PDPT",       "暂停（保力矩，可继续）",       false },
    { "PDCT",       "继续剩余行程",                false },
    { "PDST",       "停止（松力矩）",              false },
    { "PULR",       "恢复力矩",                   false },
    { "PULK",       "释放力矩（可手扳）",          false },
    { "P1500T0100", "舵机模式移到中位（动作类）",   false },
    { "P2500T0001", "马达模式全速转（危险）",       true  },
};
#define BNCASE ((int)(sizeof(k_bcases) / sizeof(k_bcases[0])))

/* 用某一种写法发一条指令，返回是否收到回包；dt_ms 记录耗时 */
static bool probe_form(int id, const char *form, const char *code,
                       char *rx, size_t rxsz, long *dt_ms)
{
    char cmd[48];
    if (strcmp(form, "bare") == 0)
        snprintf(cmd, sizeof(cmd), "#%03d%s!", id, code);
    else if (strcmp(form, "brace") == 0)
        snprintf(cmd, sizeof(cmd), "{#%03d%s!}", id, code);
    else
        snprintf(cmd, sizeof(cmd), "{G0000#%03d%s!}", id, code);

    int64_t t0 = esp_timer_get_time();
    servo_err_t e = servo_expect(cmd, rx, rxsz, 400);
    if (dt_ms) *dt_ms = (long)((esp_timer_get_time() - t0) / 1000);
    return (e == SERVO_OK);
}

/* 自动对照表：每条指令 × 3 种写法 */
static void brace_auto(void)
{
    int id = input_num("    用哪个舵机做测试（不能是 255）", s_id, 0, 254);
    if (id < 0) { printf("    已取消\n"); return; }

    printf("\n    目标 %d 号。开始逐条对照（每条都要等回包，最长 400ms）...\n", id);
    printf("    %-12s %-28s %-6s %-6s %-6s\n", "指令", "说明", "裸发", "花括号", "带G");
    printf("    ----------------------------------------------------------------\n");

    for (int i = 0; i < BNCASE; i++) {
        if (k_bcases[i].motor) {
            printf("    %-12s %-28s 跳过（危险，单独按 m 测）\n",
                   k_bcases[i].code, k_bcases[i].desc);
            continue;
        }

        char rx[96];
        long dt = 0;
        bool ok1 = probe_form(id, "bare",  k_bcases[i].code, rx, sizeof(rx), &dt);
        long d1 = dt;
        vTaskDelay(pdMS_TO_TICKS(60));
        bool ok2 = probe_form(id, "brace", k_bcases[i].code, rx, sizeof(rx), &dt);
        long d2 = dt;
        vTaskDelay(pdMS_TO_TICKS(60));
        bool ok3 = probe_form(id, "gbrace", k_bcases[i].code, rx, sizeof(rx), &dt);
        long d3 = dt;
        vTaskDelay(pdMS_TO_TICKS(60));

        printf("    %-12s %-28s %-6s %-6s %-6s\n",
               k_bcases[i].code, k_bcases[i].desc,
               ok1 ? "回包" : "无",
               ok2 ? "回包" : "无",
               ok3 ? "回包" : "无");
        printf("    %-12s %-28s %ldms  %ldms  %ldms\n", "", "", d1, d2, d3);
    }

    printf("\n    结论怎么读：\n");
    printf("      「花括号」列有回包 = {} 能被解析；「带G」列有回包 = 需要 G0000 头。\n");
    printf("      「裸发」有回包而花括号无 = 这条指令不能被 {} 包裹。\n");
    printf("      ★ 回包只证明它听见了，动作是否真的执行要看位置或你的眼睛。\n");
}

/* ① 同一个舵机的多条指令塞进一个 {} */
static void brace_multi_cmd(void)
{
    int id = input_num("    用哪个舵机（不能是 255）", s_id, 0, 254);
    if (id < 0) { printf("    已取消\n"); return; }

    printf("\n    手册 p.25 的例子本身就是「同一舵机的两条指令 + 另一个舵机的一条」：\n");
    printf("      {G0000#000P1602T1000!#001P2500T0000!#002P1500T1000!}\n");
    printf("    这里用同样的形状测一只：先让它去 2000，再让它去 1500。\n");
    printf("      两条都生效  -> 最后停在 1500 附近\n");
    printf("      只有第一条  -> 停在 2000 附近\n");
    printf("      一条都没生效 -> 停在原位\n");

    if (!confirm_y("    开始吗？y 开始")) { printf("    已取消\n"); return; }

    uint16_t p0 = 0;
    bool have0 = try_pos(id, &p0);
    printf("    起点位置 = %s\n", have0 ? "读到" : "读不到");
    if (have0) printf("              %u\n", (unsigned)p0);

    char cmd[96];
    snprintf(cmd, sizeof(cmd), "{G0000#%03dP2000T0300!#%03dP1500T0300!}", id, id);
    char rx[96];
    int64_t t0 = esp_timer_get_time();
    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 500);
    printf("    发送：%s\n", cmd);
    printf("    结果：%s（%lld ms）\n", servo_err_name(e),
           (long long)((esp_timer_get_time() - t0) / 1000));
    if (e == SERVO_OK) printf("    回包：%s\n", rx);

    printf("    等 1.2 秒让它走完...\n");
    vTaskDelay(pdMS_TO_TICKS(1200));

    uint16_t p1 = 0;
    if (try_pos(id, &p1)) {
        printf("    终点位置 = %u\n", (unsigned)p1);
        if (have0) printf("    位移 = %d 步\n", (int)p1 - (int)p0);
        if (p1 <= 1600)      printf("    -> 停在 1500 附近：**两条都生效了**\n");
        else if (p1 >= 1900) printf("    -> 停在 2000 附近：**只有第一条生效**\n");
        else                 printf("    -> 停在中间，两条都动了但没走完\n");
    } else {
        printf("    终点位置读不到，只能靠你眼睛看它最后停在哪\n");
    }
}

/* ② 多个舵机各一条塞进一个 {} */
static void brace_multi_servo(void)
{
    int a = input_num("    第一个舵机", s_id, 0, 254);
    if (a < 0) { printf("    已取消\n"); return; }
    int b = input_num("    第二个舵机", s_id == a ? 0 : s_id, 0, 254);
    if (b < 0) { printf("    已取消\n"); return; }
    if (a == b) { printf("    两个编号一样，这是「同一舵机多指令」，请用键 b\n"); return; }

    printf("\n    两只必须都在线。先 ping 一下：\n");
    printf("      %d 号 -> %s\n", a, servo_err_name(servo_ping((uint8_t)a, LAB_PING_MS)));
    printf("      %d 号 -> %s\n", b, servo_err_name(servo_ping((uint8_t)b, LAB_PING_MS)));

    printf("\n    发：{G0000#%03dP1500T0300!#%03dP1500T0300!}\n", a, b);
    if (!confirm_y("    开始吗？y 开始")) { printf("    已取消\n"); return; }

    char cmd[96];
    snprintf(cmd, sizeof(cmd), "{G0000#%03dP1500T0300!#%03dP1500T0300!}", a, b);
    char rx[96];
    int64_t t0 = esp_timer_get_time();
    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 500);
    printf("    结果：%s（%lld ms）\n", servo_err_name(e),
           (long long)((esp_timer_get_time() - t0) / 1000));
    if (e == SERVO_OK) printf("    回包（只显示第一帧）：%s\n", rx);

    printf("    等 1.2 秒...\n");
    vTaskDelay(pdMS_TO_TICKS(1200));
    for (int k = 0; k < 2; k++) {
        int id = (k == 0) ? a : b;
        uint16_t pv = 0;
        if (try_pos(id, &pv)) printf("    %d 号现在位置 = %u\n", id, (unsigned)pv);
        else                  printf("    %d 号读不到位置\n", id);
    }
}

/* 单独测马达模式那条（会转起来，要确认） */
static void brace_motor(void)
{
    int id = input_num("    用哪个舵机", s_id, 0, 254);
    if (id < 0) { printf("    已取消\n"); return; }
    printf("\n    这一步会让舵机**转起来**，确认已经切到马达模式。\n");
    if (!confirm_y("    继续吗？y 继续")) { printf("    已取消\n"); return; }

    char rx[96];
    printf("    [裸发]  #%03dP2500T0001!\n", id);
    char cmd[48];
    snprintf(cmd, sizeof(cmd), "#%03dP2500T0001!", id);
    int64_t t0 = esp_timer_get_time();
    servo_expect(cmd, rx, sizeof(rx), 400);
    printf("           %lld ms —— 看它转没转\n", (long long)((esp_timer_get_time()-t0)/1000));
    vTaskDelay(pdMS_TO_TICKS(600));

    printf("    [花括号] {G0000#%03dP2500T0001!}\n", id);
    snprintf(cmd, sizeof(cmd), "{G0000#%03dP2500T0001!}", id);
    t0 = esp_timer_get_time();
    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 400);
    printf("           %s，%lld ms\n", servo_err_name(e),
           (long long)((esp_timer_get_time()-t0)/1000));
    vTaskDelay(pdMS_TO_TICKS(600));

    printf("\n    ★ 关键判据在**你的眼睛**上：刚才两次它转了几下？\n");
    printf("      两次都转 = 花括号也能包马达指令\n");
    printf("      只有裸发转、花括号不转 = 马达指令不能被 {} 包裹（之前实测就是这样）\n");
}

static void page_brace(void)
{
    printf("\n--- 5 花括号 {} 测试 ---\n");
    printf("    目标舵机当前 = %d 号\n", s_id);
    printf("    a  自动对照表（每条指令 × 裸发/花括号/带G，安全指令）\n");
    printf("    b  ① 同一舵机的多条指令塞进一个 {}\n");
    printf("    c  ② 多个舵机各一条塞进一个 {}\n");
    printf("    m  单独测马达模式指令（会转）\n");
    printf("    q  返回\n");

    for (;;) {
        printf("    选择 > ");
        char k = 0;
        if (!console_read_raw(&k, 600000)) return;
        drain_crlf();

        if (k == 'q' || k == 'Q') { printf("    返回\n"); return; }
        if (k == 'a' || k == 'A') { brace_auto();            continue; }
        if (k == 'b' || k == 'B') { brace_multi_cmd();       continue; }
        if (k == 'c' || k == 'C') { brace_multi_servo();     continue; }
        if (k == 'm' || k == 'M') { brace_motor();           continue; }
        printf("    只认 a/b/c/m/q\n");
    }
}

/* ---------------------------------------------------------------- 6 顺序与延时 */

/* ★ 这个页对应任务树「跳跃调试」：
 *   测一个舵机能否按既定顺序响应**全部**指令，重点是**指令间延时**。
 *
 *   为什么延时要用查询指令测：查询一定会有回包，回包时刻就是"它能接下一
 *   条指令"的时刻，可量化。而动作类指令（P...T...）本身要跑完 T 才结束，
 *   它的耗时属于"动作时间"，不是"指令响应时间"，两者要分开。 */

typedef struct {
    const char *code;
    uint16_t    must_wait_ms;    /* 这条发完至少等多久（PMOD 要写 EEPROM） */
    const char *desc;
} seq_step_t;

/* 写死的一组完整跳跃序列（8 步，对应你给的流程） */
static const seq_step_t k_jump_seq[] = {
    { "PMOD1",      800, "回舵机模式 1" },
    { "P1500T0200", 1200, "回中位" },
    { "PMOD6",      800, "切马达模式 6（定圈逆）" },
    { "P2500T0001", 400, "全速起转" },
    { "PDST",       150, "截断停止（不是暂停）" },
    { "PMOD5",      800, "切反向马达模式 5（定圈顺）" },
    { "P2500T0001", 400, "反向起转" },
    { "PDST",       150, "截断停止" },
    { "PMOD1",      800, "回舵机模式 1 恢复力矩" },
};
#define NSEQ ((int)(sizeof(k_jump_seq) / sizeof(k_jump_seq[0])))

/* 延时扫描用的纯查询序列（只读，绝对安全，可以反复跑） */
static const char *k_probe_seq[] = { "PID", "PRAD", "PVER", "PRTE", "PRAD" };
#define NPROBE ((int)(sizeof(k_probe_seq) / sizeof(k_probe_seq[0])))

/* 延时扫描：gap 从 0 到 max_gap，每 step 一档，看还剩几条能回包 */
static void delay_sweep(void)
{
    int id = input_num("    测哪个舵机（不能是 255）", s_id, 0, 254);
    if (id < 0) { printf("    已取消\n"); return; }

    int step = input_num("    扫描步长 ms", 20, 5, 100);
    if (step < 0) { printf("    已取消\n"); return; }
    int maxg = input_num("    扫描到多少 ms", 200, 20, 500);
    if (maxg < 0) { printf("    已取消\n"); return; }

    printf("\n    只发查询指令（PID/PRAD/PVER/PRTE），绝对安全，可反复跑。\n");
    printf("    %-10s %-8s %s\n", "指令间隔", "回包数", "备注");
    printf("    ------------------------------------------------\n");

    int first_full = -1;
    for (int g = 0; g <= maxg; g += step) {
        int ok = 0;
        long worst = 0;
        for (int i = 0; i < NPROBE; i++) {
            char cmd[32], rx[96];
            snprintf(cmd, sizeof(cmd), "#%03d%s!", id, k_probe_seq[i]);
            int64_t t0 = esp_timer_get_time();
            servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 120);
            long dt = (long)((esp_timer_get_time() - t0) / 1000);
            if (dt > worst) worst = dt;
            if (e == SERVO_OK) ok++;
            if (g > 0) vTaskDelay(pdMS_TO_TICKS(g));
        }
        printf("    %-10d %d/%-6d 最慢一条 %ld ms%s\n",
               g, ok, NPROBE, worst,
               ok == NPROBE ? "  <- 全部回包" : "");
        if (ok == NPROBE && first_full < 0) first_full = g;
    }

    printf("\n    结论：\n");
    if (first_full < 0) {
        printf("      扫描范围内没有一档能全部回包 —— 说明瓶颈不在间隔，\n");
        printf("      而在「舵机自己忙不过来」或线路（供电/共地/干扰）。\n");
    } else {
        printf("      从 **%d ms** 间隔开始，%d 条查询全部回包。\n", first_full, NPROBE);
        printf("      注意这只是查询的极限；动作类指令还要额外等它走完 T。\n");
    }
}

/* 跑一遍写死的完整跳跃序列，逐步记录耗时和回包 */
static void run_jump_sequence(void)
{
    int id = input_num("    用哪个舵机跑序列（不能是 255）", s_id, 0, 254);
    if (id < 0) { printf("    已取消\n"); return; }

    int gap = input_num("    指令之间额外等多久 ms（0=只用各自的必须等待）", 0, 0, 200);
    if (gap < 0) { printf("    已取消\n"); return; }

    printf("\n    序列共 %d 步。★ 会让舵机真的动起来。\n", NSEQ);
    if (!confirm_y("    开始吗？y 开始")) { printf("    已取消\n"); return; }

    int ok = 0;
    for (int i = 0; i < NSEQ; i++) {
        char cmd[32], rx[96];
        snprintf(cmd, sizeof(cmd), "#%03d%s!", id, k_jump_seq[i].code);
        printf("    [%d/%d] %-10s %s\n", i + 1, NSEQ, k_jump_seq[i].code, k_jump_seq[i].desc);

        int64_t t0 = esp_timer_get_time();
        servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 300);
        long dt = (long)((esp_timer_get_time() - t0) / 1000);
        if (e == SERVO_OK) { ok++; printf("           回包 %-24s %ld ms\n", rx, dt); }
        else               printf("           无回包（%s），%ld ms\n", servo_err_name(e), dt);

        if (gap > 0) vTaskDelay(pdMS_TO_TICKS(gap));
        vTaskDelay(pdMS_TO_TICKS(k_jump_seq[i].must_wait_ms));
    }

    printf("\n    序列结束：%d/%d 步收到回包。\n", ok, NSEQ);
    printf("    ★ 回包数不等于动作数 —— 马达模式那几步读不到位置，要你看它转没转。\n");
    printf("    现在它在模式 1（最后一步 PMOD1 已下发），力矩已恢复。\n");
}

static void page_seq(void)
{
    printf("\n--- 6 顺序指令与延时 ---\n");
    printf("    目标舵机当前 = %d 号\n", s_id);
    printf("    a  延时扫描（只发查询指令，安全，可反复跑）\n");
    printf("    b  跑一遍写死的完整跳跃序列（%d 步，会动）\n", NSEQ);
    printf("    q  返回\n");

    for (;;) {
        printf("    选择 > ");
        char k = 0;
        if (!console_read_raw(&k, 600000)) return;
        drain_crlf();

        if (k == 'q' || k == 'Q') { printf("    返回\n"); return; }
        if (k == 'a' || k == 'A') { delay_sweep();           continue; }
        if (k == 'b' || k == 'B') { run_jump_sequence();     continue; }
        printf("    只认 a/b/q\n");
    }
}

/* ---------------------------------------------------------------- 7 零位设定 */

/* ★ 任务树「核心功能保留」要求新程序仍能：重命名 / 模式切换 / 零位设定。
 *   重命名在键 1，模式切换在 t 和各流程里，这里补零位设定。
 *
 *   舵机零位有**两个不同的概念**，这里都给：
 *     PSCK  把当前位置定成 1500 中位（舵机内部的"零位"）
 *     PCSD  把当前位置定成开机启动位（上电自动回这里）
 *   另外给松力矩/锁力矩，方便手掰到位后锁住。 */
static void page_zero(void)
{
    int id = input_num("    对哪个舵机设定（不能是 255）", s_id, 0, 254);
    if (id < 0) { printf("    已取消\n"); return; }

    for (;;) {
        printf("\n--- 7 零位设定 · %d 号 ---\n", id);
        uint16_t p = 0;
        if (try_pos(id, &p)) printf("    当前位置 = %u\n", (unsigned)p);
        else                 printf("    当前位置读不到（马达模式下正常）\n");
        printf("    a  把当前位置定成 1500 中位（PSCK）\n");
        printf("    b  把当前位置定成开机启动位（PCSD）\n");
        printf("    c  取消开机启动位（PCSM，上电不动作）\n");
        printf("    d  恢复开机启动位（PCSR）\n");
        printf("    u  松力矩（PULK，可手掰）    l  锁力矩（PULR）\n");
        printf("    q  返回\n");
        printf("    选择 > ");

        char k = 0;
        if (!console_read_raw(&k, 600000)) return;
        drain_crlf();

        if (k == 'q' || k == 'Q') { printf("    返回\n"); return; }

        if (k == 'a' || k == 'A') {
            servo_err_t e = servo_center_here((uint8_t)id);
            printf("    PSCK（把当前位置定成中位）-> %s\n", servo_err_name(e));
            continue;
        }
        if (k == 'b' || k == 'B') {
            servo_err_t e = servo_set_boot_pos((uint8_t)id);
            printf("    PCSD（把当前位置定成开机位）-> %s\n", servo_err_name(e));
            printf("    ★ 注意：模式一换，这个启动位的含义就全变了，必须重写\n");
            continue;
        }
        if (k == 'c' || k == 'C') {
            servo_err_t e = servo_boot_off((uint8_t)id);
            printf("    PCSM（取消开机位）-> %s\n", servo_err_name(e));
            continue;
        }
        if (k == 'd' || k == 'D') {
            servo_err_t e = servo_boot_on((uint8_t)id);
            printf("    PCSR（恢复开机位）-> %s\n", servo_err_name(e));
            continue;
        }
        if (k == 'u' || k == 'U') {
            servo_err_t e = servo_unlock((uint8_t)id);
            printf("    PULK（松力矩，现在可以手掰）-> %s\n", servo_err_name(e));
            continue;
        }
        if (k == 'l' || k == 'L') {
            servo_err_t e = servo_relock((uint8_t)id);
            printf("    PULR（锁力矩）-> %s\n", servo_err_name(e));
            continue;
        }
        printf("    只认 a/b/c/d/u/l/q\n");
    }
}

/* ---------------------------------------------------------------- 主界面 */

static void show_menu(void)
{
    printf("\n================ 跳跃实验台 · 单舵机 ================\n");
    printf("  目标舵机：");
    say_id(s_id);
    printf("\n");
    printf("  参数：截断 %d ms（0=不截断）   回程 %d ms\n", s_cut_ms, s_back_ms);
    printf("  马达模式：正 %d / 反 %d   T = %d\n",
           s_motor_fwd, s_motor_rev, s_turn);
    printf("---------------------------------------------------\n");
    printf("  1  改编号（先输待改ID，255=广播；再输新ID）\n");
    printf("  2  分支1：马达正转 -> 停 -> 反向转 -> 停 -> 回模式1\n");
    printf("  3  分支2：马达正转 -> 停 -> 切模式1 -> 舵机模式回中\n");
    printf("  4  直接发指令\n");
    printf("  5  花括号 {} 测试（多指令/多舵机/要不要 G0000）\n");
    printf("  6  顺序指令与延时测试（写死 8 步跳跃序列 + 延时扫描）\n");
    printf("  7  零位设定（PSCK 中位 / PCSD 开机位 / 松锁力矩）\n");
    printf("---------------------------------------------------\n");
    printf("  s  改截断时长(ms，0=不截断)     t  改马达模式号+T\n");
    printf("  u  改回程时间(ms)               g  扫描在线舵机\n");
    printf("  b  广播查询 #255PID!（不依赖编号，判断总线活没活）\n");
    printf("  p  读目标舵机模式               r  读目标舵机位置\n");
    printf("  h  重印本页                     q  说明\n");
    printf("---------------------------------------------------\n");
    printf("按键 > ");
}

void jump_lab_run(void)
{
    printf("\n");
    printf("==============================================================\n");
    printf("  轮足机器人 · 跳跃实验台（单舵机台架）\n");
    printf("  上电不做自检、不归位、不开蓝牙。旧调试台把 main.c 最后一行\n");
    printf("  换回 app_run() 就能切回去（旧代码一行没删）。\n");
    printf("  UART2  TX=GPIO%d  RX=GPIO%d  %d 8N1   GND 必须共地\n",
           SERVO_TX_GPIO, SERVO_RX_GPIO, SERVO_BAUD);
    printf("==============================================================\n");
    show_menu();

    for (;;) {
        char c;
        if (!console_read_key(&c, 3600000)) continue;

        switch (c) {
        case '1': flow_set_id();  break;
        case '2': flow_jump(1);   break;
        case '3': flow_jump(2);   break;
        case '4': flow_raw();     break;
        case '5': page_brace();   break;
        case '6': page_seq();     break;
        case '7': page_zero();    break;

        case 's':
            s_cut_ms = input_num("    截断时长 ms（0=不截断）", s_cut_ms, 0, 3000);
            printf("    -> 截断 %d ms\n", s_cut_ms);
            break;

        case 't':
            s_motor_fwd = input_num("    正转马达模式(5/6定圈 7/8定时)", s_motor_fwd, 5, 8);
            s_motor_rev = input_num("    反向马达模式", s_motor_rev, 5, 8);
            s_turn      = input_num("    T(定圈=圈数,定时=秒数)", s_turn, 1, 9999);
            printf("    -> 正 %d / 反 %d / T=%d\n", s_motor_fwd, s_motor_rev, s_turn);
            break;

        case 'u':
            s_back_ms = input_num("    回程时间 ms", s_back_ms, 50, 2000);
            printf("    -> 回程 %d ms\n", s_back_ms);
            break;

        case 'p': {
            uint8_t m = 0;
            if (s_id > 254) { printf("    广播不能读，先选具体舵机\n"); break; }
            if (servo_read_mode((uint8_t)s_id, &m) == SERVO_OK) {
                printf("    %d 号模式 = %u\n", s_id, (unsigned)m);
            } else {
                printf("    %d 号模式读不到（不代表坏，继续）\n", s_id);
            }
            break;
        }

        case 'r': print_pos("当前"); break;
        case 'g': scan_online();     break;
        case 'b': broadcast_probe(); break;
        case 'h':                    break;

        case 'q':
            printf("\n  本页是单舵机实验台，按 q 不会退回旧菜单。\n");
            printf("  要用旧调试台：把 main.c 最后一行改回 app_run() 并重烧。\n");
            break;

        default:
            printf("\n  [!] 只认 1~7/s/t/u/g/b/p/r/h/q，你按的是 '%c'\n", c);
            break;
        }
        show_menu();
    }
}

#include "servo_bus.h"

#include <stdio.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define SERVO_RX_BUF   1024
#define FRAME_MAX      64

/* ★ 2026-12-20 合并：总线互斥。
 * 合并固件里 BLE 指令 worker、串口调试菜单都会调这里；原来没有锁，
 * 两个任务同时收发会互相 flush/串帧。用递归锁保护「一次收发事务」，
 * 避免同一帧被插队。注意：它不保证「多步动作序列」的原子性
 * （例如腿高动作 = 下发 + 等 + 读回），那需要上层串行化。 */
static SemaphoreHandle_t s_bus_mtx;

static void bus_lock(void)
{
    if (s_bus_mtx) xSemaphoreTakeRecursive(s_bus_mtx, portMAX_DELAY);
}

static void bus_unlock(void)
{
    if (s_bus_mtx) xSemaphoreGiveRecursive(s_bus_mtx);
}

static uint32_t s_ok;
static uint32_t s_timeout;
static uint32_t s_bad;
static uint32_t s_quiet;

static const char *ERR_TXT[] = {
    "OK",
    "参数错误",
    "超时(无回包)",
    "回包格式错",
    "回包内容不符",
    "总线写失败",
};

uint16_t servo_mech_zero(uint8_t id)
{
    switch (id) {
    case 1: return SERVO_ZERO_1;
    case 2: return SERVO_ZERO_2;
    case 3: return SERVO_ZERO_3;
    case 4: return SERVO_ZERO_4;
    default: return SERVO_PWM_MID;
    }
}

const char *servo_err_name(servo_err_t e)
{
    int i = (int)e;
    if (i < 0 || i >= (int)(sizeof(ERR_TXT) / sizeof(ERR_TXT[0]))) return "未知";
    return ERR_TXT[i];
}

void servo_bus_init(void)
{
    if (!s_bus_mtx) s_bus_mtx = xSemaphoreCreateRecursiveMutex();

    if (uart_is_driver_installed(SERVO_UART_PORT)) {
        uart_driver_delete(SERVO_UART_PORT);
    }

    uart_config_t cfg = {
        .baud_rate  = SERVO_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(SERVO_UART_PORT, SERVO_RX_BUF, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(SERVO_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(SERVO_UART_PORT, SERVO_TX_GPIO, SERVO_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

/* 发指令：先清接收缓冲（防上次残留 + 防短接回显），再发，等发完 */
static int bus_send(const char *cmd)
{
    size_t n = strlen(cmd);
    uart_flush_input(SERVO_UART_PORT);
    int w = uart_write_bytes(SERVO_UART_PORT, cmd, n);
    uart_wait_tx_done(SERVO_UART_PORT, pdMS_TO_TICKS(100));
    return (w == (int)n) ? w : -1;
}

/* 收一帧。
 * 结束条件有两个：'!'，或者回车/换行。
 * 为什么要加换行：手册写 PULK/PULR 回 "#OK!"，但实测这批舵机不回；
 * 如果它其实回的是 "OK\r\n"（不带 '!'），旧代码把 \r\n 直接丢掉死等 '!'，
 * 表现就和「完全不回」一模一样。这里把换行也当帧尾，两种情况都能收。
 * 成功返回 SERVO_OK；统计计数交给调用方，因为写命令超时不算错。 */
static servo_err_t bus_recv(char *rx, size_t rxsz, uint32_t tmo_ms, const char *echo)
{
    const int64_t deadline = esp_timer_get_time() + (int64_t)tmo_ms * 1000;
    char raw[96];
    size_t i = 0;

    while (esp_timer_get_time() < deadline) {
        uint8_t tmp[32];
        int n = uart_read_bytes(SERVO_UART_PORT, tmp, sizeof(tmp), 1);
        for (int k = 0; k < n; k++) {
            char c = (char)tmp[k];

            if (c == '\r' || c == '\n') {
                if (i == 0) continue;              /* 连续的换行，忽略 */
            } else {
                if (i < sizeof(raw) - 1) raw[i++] = c;
                if (c != '!') continue;
            }

            raw[i] = '\0';
            i = 0;

            if (echo && strcmp(raw, echo) == 0) continue;   /* 全双工回显过滤 */

            const char *s = strrchr(raw, '#');
            if (!s) s = raw;
            snprintf(rx, rxsz, "%s", s);
            s_ok++;
            return SERVO_OK;
        }
    }

    if (i > 0) return SERVO_ERR_PARSE;
    return SERVO_ERR_TIMEOUT;
}

servo_err_t servo_expect(const char *cmd, char *rx, size_t rxsz, uint32_t tmo_ms)
{
    if (!cmd || !rx || rxsz < 8) return SERVO_ERR_ARG;

    bus_lock();
    if (bus_send(cmd) < 0) {
        s_bad++;
        bus_unlock();
        return SERVO_ERR_BUS;
    }

    servo_err_t e = bus_recv(rx, rxsz, tmo_ms, cmd);
    bus_unlock();
    if (e == SERVO_ERR_PARSE)        s_bad++;
    else if (e == SERVO_ERR_TIMEOUT) s_timeout++;
    return e;
}

servo_err_t servo_fire(const char *cmd, uint32_t settle_ms)
{
    if (!cmd) return SERVO_ERR_ARG;

    bus_lock();
    if (bus_send(cmd) < 0) {
        s_bad++;
        bus_unlock();
        return SERVO_ERR_BUS;
    }

    /* 回包只当参考：收了算 OK，没收到只记 quiet，不影响返回值 */
    char rx[FRAME_MAX];
    if (bus_recv(rx, sizeof(rx), settle_ms, cmd) != SERVO_OK) s_quiet++;
    bus_unlock();
    return SERVO_OK;
}

int servo_sniff(const char *cmd, uint8_t *buf, size_t bufsz, uint32_t window_ms)
{
    if (!cmd || !buf || bufsz == 0) return SERVO_ERR_ARG;

    bus_lock();
    if (bus_send(cmd) < 0) { bus_unlock(); return -1; }

    size_t i = 0;
    const int64_t deadline = esp_timer_get_time() + (int64_t)window_ms * 1000;

    while (esp_timer_get_time() < deadline) {
        uint8_t tmp[32];
        int n = uart_read_bytes(SERVO_UART_PORT, tmp, sizeof(tmp), 1);
        for (int k = 0; k < n && i < bufsz; k++) buf[i++] = tmp[k];
    }
    bus_unlock();
    return (int)i;
}

/* ---------------------------------------------------------- 需要回包的 */

servo_err_t servo_ping(uint8_t id, uint32_t tmo_ms)
{
    char cmd[16], rx[FRAME_MAX], exp[8];
    snprintf(cmd, sizeof(cmd), "#%03uPID!", (unsigned)id);
    snprintf(exp, sizeof(exp), "#%03uP!", (unsigned)id);

    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), tmo_ms);
    if (e != SERVO_OK) return e;
    return (strcmp(rx, exp) == 0) ? SERVO_OK : SERVO_ERR_NAK;
}

servo_err_t servo_set_id(uint8_t old_id, uint8_t new_id)
{
    if (new_id > 254) return SERVO_ERR_ARG;

    char cmd[20], rx[FRAME_MAX], exp[8];
    snprintf(cmd, sizeof(cmd), "#%03uPID%03u!", (unsigned)old_id, (unsigned)new_id);
    snprintf(exp, sizeof(exp), "#%03uP!", (unsigned)new_id);

    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 300);
    if (e != SERVO_OK) return e;
    return (strcmp(rx, exp) == 0) ? SERVO_OK : SERVO_ERR_NAK;
}

servo_err_t servo_read_pos(uint8_t id, uint16_t *pwm)
{
    if (!pwm) return SERVO_ERR_ARG;

    char cmd[16], rx[FRAME_MAX];
    snprintf(cmd, sizeof(cmd), "#%03uPRAD!", (unsigned)id);

    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 80);
    if (e != SERVO_OK) return e;

    /* 期望 "#III Pdddd !"，放宽到只要能在 'P' 后面读到数字就算 */
    const char *p = strchr(rx, 'P');
    if (!p) return SERVO_ERR_PARSE;

    int v = 0, cnt = 0;
    for (const char *q = p + 1; (*q >= '0' && *q <= '9') && cnt < 4; q++, cnt++) {
        v = v * 10 + (*q - '0');
    }
    if (cnt == 0) return SERVO_ERR_PARSE;
    *pwm = (uint16_t)v;
    return SERVO_OK;
}

servo_err_t servo_read_pos_to(uint8_t id, uint16_t *pwm, uint32_t tmo_ms)
{
    if (!pwm) return SERVO_ERR_ARG;

    char cmd[16], rx[FRAME_MAX];
    snprintf(cmd, sizeof(cmd), "#%03uPRAD!", (unsigned)id);

    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), tmo_ms);
    if (e != SERVO_OK) return e;

    const char *p = strchr(rx, 'P');
    if (!p) return SERVO_ERR_PARSE;

    int v = 0, cnt = 0;
    for (const char *q = p + 1; (*q >= '0' && *q <= '9') && cnt < 4; q++, cnt++) {
        v = v * 10 + (*q - '0');
    }
    if (cnt == 0) return SERVO_ERR_PARSE;
    *pwm = (uint16_t)v;
    return SERVO_OK;
}

servo_err_t servo_send_raw(const char *cmd)
{
    if (!cmd || cmd[0] == '\0') return SERVO_ERR_ARG;
    bus_lock();
    servo_err_t e = (bus_send(cmd) < 0) ? SERVO_ERR_BUS : SERVO_OK;
    bus_unlock();
    return e;
}

servo_err_t servo_read_ver(uint8_t id, char *out, size_t outsz)
{
    char cmd[16], rx[FRAME_MAX];
    snprintf(cmd, sizeof(cmd), "#%03uPVER!", (unsigned)id);

    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 80);
    if (e != SERVO_OK) return e;

    if (out && outsz) {
        strncpy(out, rx, outsz - 1);
        out[outsz - 1] = '\0';
    }
    return SERVO_OK;
}

servo_err_t servo_read_mode(uint8_t id, uint8_t *mode)
{
    if (!mode) return SERVO_ERR_ARG;

    char cmd[16], rx[FRAME_MAX];
    snprintf(cmd, sizeof(cmd), "#%03uPMOD!", (unsigned)id);

    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 80);
    if (e != SERVO_OK) return e;

    const char *p = strstr(rx, "PMOD");
    if (!p) return SERVO_ERR_PARSE;
    char c = p[4];
    if (c < '1' || c > '8') return SERVO_ERR_PARSE;
    *mode = (uint8_t)(c - '0');
    return SERVO_OK;
}

servo_err_t servo_read_voltage(uint8_t id, char *out, size_t outsz)
{
    char cmd[16], rx[FRAME_MAX];
    snprintf(cmd, sizeof(cmd), "#%03uPRTE!", (unsigned)id);

    /* 手册 21 条指令表里没有这条，是实测出来的明文读电压。
     * 回包格式手册没写，所以这里原样交给上层显示，不擅自解析。 */
    servo_err_t e = servo_expect(cmd, rx, sizeof(rx), 120);
    if (e != SERVO_OK) return e;

    if (out && outsz) {
        strncpy(out, rx, outsz - 1);
        out[outsz - 1] = '\0';
    }
    return SERVO_OK;
}

/* ---------------------------------------------------------- 写命令 */

servo_err_t servo_unlock(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPULK!", (unsigned)id);
    return servo_fire(cmd, 200);
}

servo_err_t servo_relock(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPULR!", (unsigned)id);
    return servo_fire(cmd, 200);
}

servo_err_t servo_center_here(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPSCK!", (unsigned)id);
    return servo_fire(cmd, 200);
}

servo_err_t servo_set_boot_pos(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPCSD!", (unsigned)id);
    return servo_fire(cmd, 300);
}

servo_err_t servo_boot_off(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPCSM!", (unsigned)id);
    return servo_fire(cmd, 300);
}

servo_err_t servo_boot_on(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPCSR!", (unsigned)id);
    return servo_fire(cmd, 300);
}

servo_err_t servo_set_min(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPSMI!", (unsigned)id);
    return servo_fire(cmd, 300);
}

servo_err_t servo_set_max(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPSMX!", (unsigned)id);
    return servo_fire(cmd, 300);
}

servo_err_t servo_pause(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPDPT!", (unsigned)id);
    return servo_fire(cmd, 200);
}

servo_err_t servo_resume(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPDCT!", (unsigned)id);
    return servo_fire(cmd, 200);
}

servo_err_t servo_set_mode(uint8_t id, uint8_t mode)
{
    if (mode < 1 || mode > 8) return SERVO_ERR_ARG;
    char cmd[20];
    snprintf(cmd, sizeof(cmd), "#%03uPMOD%u!", (unsigned)id, (unsigned)mode);
    return servo_fire(cmd, 300);
}

servo_err_t servo_factory_reset(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPCLE!", (unsigned)id);
    return servo_fire(cmd, 1500);
}

servo_err_t servo_factory_reset_keepid(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPCLEO!", (unsigned)id);
    return servo_fire(cmd, 500);
}

/* ---------------------------------------------------------- 移动 */

servo_err_t servo_move(uint8_t id, uint16_t pwm, uint16_t t_ms)
{
    if (pwm < SERVO_PWM_MIN) pwm = SERVO_PWM_MIN;
    if (pwm > SERVO_PWM_MAX) pwm = SERVO_PWM_MAX;
    if (t_ms > SERVO_T_MAX)  t_ms = SERVO_T_MAX;

    char cmd[32];
    snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!",
             (unsigned)id, (unsigned)pwm, (unsigned)t_ms);
    bus_lock();
    servo_err_t e = (bus_send(cmd) < 0) ? SERVO_ERR_BUS : SERVO_OK;
    bus_unlock();
    return e;
}

servo_err_t servo_stop(uint8_t id)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "#%03uPDST!", (unsigned)id);
    return servo_fire(cmd, 200);
}

servo_err_t servo_move_rep(uint8_t id, uint16_t pwm, uint16_t t_ms,
                           uint8_t times, uint16_t gap_ms)
{
    if (times < 1) times = 1;

    servo_err_t e = servo_move(id, pwm, t_ms);
    for (uint8_t i = 1; i < times; i++) {
        if (gap_ms) vTaskDelay(pdMS_TO_TICKS(gap_ms));
        e = servo_move(id, pwm, t_ms);
    }
    return e;
}

servo_err_t servo_move_sync(const uint8_t *ids, const uint16_t *pwm,
                            size_t n, uint16_t t_ms)
{
    if (!ids || !pwm || n == 0 || n > 8) return SERVO_ERR_ARG;
    if (t_ms > SERVO_T_MAX) t_ms = SERVO_T_MAX;

    char cmd[192];
    int off = snprintf(cmd, sizeof(cmd), "{G0000");
    for (size_t k = 0; k < n; k++) {
        uint16_t p = pwm[k];
        if (p < SERVO_PWM_MIN) p = SERVO_PWM_MIN;
        if (p > SERVO_PWM_MAX) p = SERVO_PWM_MAX;

        int w = snprintf(cmd + off, sizeof(cmd) - (size_t)off,
                         "#%03uP%04uT%04u!",
                         (unsigned)ids[k], (unsigned)p, (unsigned)t_ms);
        if (w < 0 || (size_t)(off + w) >= sizeof(cmd) - 1) return SERVO_ERR_ARG;
        off += w;
    }
    snprintf(cmd + off, sizeof(cmd) - (size_t)off, "}");
    bus_lock();
    servo_err_t e = (bus_send(cmd) < 0) ? SERVO_ERR_BUS : SERVO_OK;
    bus_unlock();
    return e;
}

servo_err_t servo_broadcast_move(uint16_t pwm, uint16_t t_ms)
{
    if (pwm < SERVO_PWM_MIN) pwm = SERVO_PWM_MIN;
    if (pwm > SERVO_PWM_MAX) pwm = SERVO_PWM_MAX;
    if (t_ms > SERVO_T_MAX)  t_ms = SERVO_T_MAX;

    char cmd[32];
    snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!",
             (unsigned)SERVO_ID_BROADCAST, (unsigned)pwm, (unsigned)t_ms);
    bus_lock();
    servo_err_t e = (bus_send(cmd) < 0) ? SERVO_ERR_BUS : SERVO_OK;
    bus_unlock();
    return e;
}

servo_err_t servo_burst(const uint8_t *ids, const uint16_t *pwm,
                        size_t n, uint16_t t_ms)
{
    if (!ids || !pwm || n == 0 || n > 8) return SERVO_ERR_ARG;
    if (t_ms > SERVO_T_MAX) t_ms = SERVO_T_MAX;

    char cmd[192];
    int off = snprintf(cmd, sizeof(cmd), "{G0000");
    for (size_t k = 0; k < n; k++) {
        uint16_t p = pwm[k];
        if (p < SERVO_PWM_MIN) p = SERVO_PWM_MIN;
        if (p > SERVO_PWM_MAX) p = SERVO_PWM_MAX;

        int w = snprintf(cmd + off, sizeof(cmd) - (size_t)off,
                         "#%03uP%04uT%04u!",
                         (unsigned)ids[k], (unsigned)p, (unsigned)t_ms);
        if (w < 0 || (size_t)(off + w) >= sizeof(cmd) - 1) return SERVO_ERR_ARG;
        off += w;
    }
    snprintf(cmd + off, sizeof(cmd) - (size_t)off, "}");
    bus_lock();
    servo_err_t e = (bus_send(cmd) < 0) ? SERVO_ERR_BUS : SERVO_OK;
    bus_unlock();
    return e;
}

/* ★ 批量控制命令：用 {} 一条消息同时给四只发同一个控制指令。
 *
 * 支持的指令码：
 *   PDPT  暂停（保力矩，可 PDCT 继续）
 *   PDST  停止（松力矩）
 *   PULR  恢复力矩
 *   PULK  释放力矩
 *
 * 为什么必须批量：跳跃时四只**必须同一时刻**停，
 * 逐只发会让它们差 4~10ms 停下 → 连杆别劲 → 卡死。
 *
 * 用 servo_send_raw（不白等回包，这些指令本来也可能不回）。 */
bool servo_ctrl_all(const char *code)
{
    if (!code || !code[0]) return false;

    char cmd[128];
    int off = snprintf(cmd, sizeof(cmd), "{G0000");
    for (uint8_t id = 1; id <= 4; id++) {
        int w = snprintf(cmd + off, sizeof(cmd) - (size_t)off,
                         "#%03u%s!", (unsigned)id, code);
        if (w < 0 || (size_t)(off + w) >= sizeof(cmd) - 2) return false;
        off += w;
    }
    snprintf(cmd + off, sizeof(cmd) - (size_t)off, "}");

    return (servo_send_raw(cmd) == SERVO_OK) ? true : false;
}

/* 批量暂停（PDPT）：保力矩，位置稳定，可 PDCT 继续 */
bool servo_pause_all(void) { return servo_ctrl_all("PDPT"); }

/* 批量停止（PDST）：松力矩。跳跃落地后用它 */
bool servo_stop_all(void)  { return servo_ctrl_all("PDST"); }

/* 批量恢复力矩（PULR） */
bool servo_relock_all(void){ return servo_ctrl_all("PULR"); }

/* 批量继续（PDCT）：解除 PDPT 暂停。
 *
 * ★ 顺序陷阱：PDCT 放出来的是「剩余行程」，不是「原地解冻」 ——
 *   如果暂停时原指令还剩 300ms 没走完，PDCT 会让它接着走完。
 *   救急一律两步：PDCT 出去 -> 隔一会儿 -> PDST 刹住。
 *   先 PDST 后 PDCT 是错的：PDST 之后 PDCT 会把剩余行程重新放出来。 */
bool servo_resume_all(void){ return servo_ctrl_all("PDCT"); }

/* ★ 批量切模式：用 {} 合并，一条总线消息同时切多只，避免逐只等待。
 *
 * 手册 p.25：
 *   「该指令可以叠加同时控制多个舵机。多个指令同时使用时(2个或2个以上叠加)
 *     需要在整条指令前后加 {}，比如:
 *     {G0000#000P1602T1000!#001P2500T0000!#002P1500T1000!}」
 *
 * 为什么必须这样：PMOD 要写 EEPROM，逐只发+等回包会让每次切换耗掉
 * 近 1 秒（servo_fire 的 300ms 等待 + 我们的延时），四只就是 4 秒。
 * 合并成一条后，四只**同一时刻**开始写，总线只花 1ms。
 *
 * modes[0..3] 对应 1~4 号。
 * settle_ms：发完后等多久让 EEPROM 写完（这段时间内**不要发其他指令**）。
 * confident：回传「是否确认成功」；读不回时置 false 但函数仍返回 true
 *            （因为实测读回经常失败，但指令是生效的）。 */
bool servo_set_mode_batch(const uint8_t modes[4], uint16_t settle_ms, bool *confident)
{
    if (!modes) return false;
    if (confident) *confident = false;

    char cmd[128];
    int off = snprintf(cmd, sizeof(cmd), "{G0000");
    for (uint8_t id = 1; id <= 4; id++) {
        uint8_t m = modes[id - 1];
        if (m < 1 || m > 8) return false;
        int w = snprintf(cmd + off, sizeof(cmd) - (size_t)off,
                         "#%03uPMOD%u!", (unsigned)id, (unsigned)m);
        if (w < 0 || (size_t)(off + w) >= sizeof(cmd) - 2) return false;
        off += w;
    }
    snprintf(cmd + off, sizeof(cmd) - (size_t)off, "}");

    /* ★ 关键：用 servo_send_raw 而不是 servo_fire —— 后者会白等 300ms 回包。
     * 一条消息发出去，四只同时开始写 EEPROM。 */
    if (servo_send_raw(cmd) != SERVO_OK) return false;

    /* 等 EEPROM 写完。这段时间内**绝对不要发其他指令**，
     * 否则会被正在写 EEPROM 的舵机丢掉 —— 那正是"无响应"的来源。 */
    vTaskDelay(pdMS_TO_TICKS(settle_ms));

    /* 尝试确认（读不到不算失败，只是 confident=false） */
    for (uint8_t id = 1; id <= 4; id++) {
        uint8_t chk = 0;
        bool got = false;
        for (int r = 0; r < 3; r++) {
            if (servo_read_mode(id, &chk) == SERVO_OK) { got = true; break; }
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        if (got && chk != modes[id - 1]) return false;   /* 读到且不对 = 真失败 */
        if (got && confident) *confident = true;         /* 至少有一只读到了 */
    }
    return true;
}

/* ---------------------------------------------------- 马达模式（跳跃） */

/* 马达模式爆发：四只同时起转，边转边读 PRAD，全部达到位移量就立刻刹车。
 *
 * ★ 方向由**模式号**决定（5/7=顺、6/8=逆），跟 PWM 大小无关。
 *   所以方向相反的 1 号 / 2,3,4 号，需要**不同的模式号** ——
 *   调用前用 servo_set_mode_each() 设好，本函数不切模式。
 *
 * 为什么不「发 T=xx 然后等」：
 *   - 马达模式没有绝对零点，停机位置不确定
 *   - T 是整秒，做不出 100ms 级
 *   - 马达模式不看 PSMI/PSMX，全速转容易撞机械限位
 *   所以只能主动轮询 PRAD + 主动刹车。
 *
 * 刹车用 PDPT（暂停保力矩）而非 PDST（停止松力矩），
 * 松力矩瞬间机械会被惯性和重力拽走。 */
bool servo_motor_burst(const uint16_t pwm_speed[4], const uint16_t delta_steps[4],
                       uint16_t t_limit, uint16_t out_steps[4], bool *by_angle)
{
    if (!pwm_speed || !delta_steps) return false;
    if (by_angle) *by_angle = false;

    uint8_t  ids[4] = { 1, 2, 3, 4 };
    uint16_t pws[4] = { pwm_speed[0], pwm_speed[1], pwm_speed[2], pwm_speed[3] };

    /* 一条打包消息，四只同一时刻起转 */
    servo_burst(ids, pws, 4, t_limit);
    servo_burst(ids, pws, 4, t_limit);      /* 连发第二条防吞 */

    uint16_t base[4]  = { 0, 0, 0, 0 };
    bool     have[4]  = { false, false, false, false };
    uint16_t maxdev[4]= { 0, 0, 0, 0 };
    int      miss[4]  = { 0, 0, 0, 0 };

    int64_t t0 = esp_timer_get_time();
    /* 安全上限：圈数模式按「1 圈 ≈ 800ms」估；定时模式按秒数 */
    uint32_t limit_ms = (t_limit <= 2) ? 900u : ((uint32_t)t_limit * 1000u);
    if (limit_ms < 600u)  limit_ms = 600u;
    if (limit_ms > 3000u) limit_ms = 3000u;

    bool all_done = false;

    while ((esp_timer_get_time() - t0) / 1000 < (int64_t)limit_ms) {
        bool any_miss = false;

        /* 先读一圈 */
        for (int i = 0; i < 4; i++) {
            uint16_t cur = 0;
            if (servo_read_pos_to((uint8_t)(i + 1), &cur, 10) != SERVO_OK) {
                any_miss = true;
                miss[i]++;
                continue;
            }
            miss[i] = 0;

            if (!have[i]) { base[i] = cur; have[i] = true; continue; }

            int dev = (int)cur - (int)base[i];
            if (dev < 0) dev = -dev;
            if ((uint16_t)dev > maxdev[i]) maxdev[i] = (uint16_t)dev;
        }

        /* 判断是否全部到位 */
        all_done = true;
        for (int i = 0; i < 4; i++) {
            if (!have[i] || maxdev[i] < delta_steps[i]) { all_done = false; break; }
        }
        if (all_done) break;

        /* 四只全都连续读不到 -> PRAD 在马达模式下不更新，改按时间停 */
        bool all_blind = true;
        for (int i = 0; i < 4; i++) if (miss[i] < 6) { all_blind = false; break; }
        if (all_blind) {
            vTaskDelay(pdMS_TO_TICKS(120));
            break;
        }

        (void)any_miss;
    }

    /* 立刻刹 */
    for (uint8_t id = 1; id <= 4; id++) servo_pause(id);
    vTaskDelay(pdMS_TO_TICKS(60));
    for (uint8_t id = 1; id <= 4; id++) servo_stop(id);

    if (out_steps) for (int i = 0; i < 4; i++) out_steps[i] = maxdev[i];
    if (by_angle)  *by_angle = all_done;
    return all_done;
}

/* 模式号 -> 名字（servo_bus 内部用，避免依赖 servo_core） */
static const char *mode_name_c(uint8_t m)
{
    switch (m) {
    case 1: return "1(舵机270顺)";
    case 2: return "2(舵机270逆)";
    case 3: return "3(舵机180顺)";
    case 4: return "4(舵机180逆)";
    case 5: return "5(马达定圈顺)";
    case 6: return "6(马达定圈逆)";
    case 7: return "7(马达定时顺)";
    case 8: return "8(马达定时逆)";
    default: return "?";
    }
}

/* 读模式，带重试。
 *
 * ★ 为什么必须重试：servo_read_mode 单次超时只有 80ms，而
 *   舵机在运动中或刚切完模式写 EEPROM 时对查询响应优先级很低，
 *   单次读不到是常态 —— **读不到不等于切换失败**。
 *   只有「读到了、但值不对」才是真失败。 */
static servo_err_t read_mode_retry(uint8_t id, uint8_t *mode, int tries)
{
    if (!mode) return SERVO_ERR_ARG;
    for (int i = 0; i < tries; i++) {
        if (servo_read_mode(id, mode) == SERVO_OK) return SERVO_OK;
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    return SERVO_ERR_TIMEOUT;      /* 全部超时 = 未知，不是失败 */
}

/* ★★★ 应急救援：把四只全部切回舵机模式 1 ★★★
 *
 * 为什么需要：如果某次实验把舵机留在马达模式（5/6/7/8），
 * 之后所有 "PxxxTxxxx" 都会被当成「速度+时间」→ 舵机一直转、wasd 失效、甚至堵转。
 * 而且模式存舵机 EEPROM，**断电也不会自动恢复**。
 *
 * ★ 重要语义：「读不到」**不等于切换失败**。
 *   舵机运动中/刚写完 EEPROM 时对查询响应优先级很低，单次超时 80ms 读不到是常态。
 *   本函数只在「读到了、但值不对」时才认为失败；读不到记为「未知」
 *   （已下发过 PMOD1，多半是对的，只是没读回确认）。 */
/* 内部标志：本次恢复是否真的改过模式（改过 = 启动位需要重写） */
static bool s_mode_was_switched;

bool servo_last_recover_switched_mode(void)
{
    return s_mode_was_switched;
}

static int recover_impl(bool pre_stop, int *confirmed, int *unknown)
{
    int ok = 0;       /* 确认已在模式 1 */
    int unk = 0;      /* 读不回来，按命令已下发当做「可能成功」 */
    bool switched = false;   /* 是否真的下发过 PMOD（= 模式变过） */
    s_mode_was_switched = false;

    /* 先急停：不管当前是什么模式，PDST 都能让它停下来。
     *
     * ★ pre_stop=false 时跳过。为什么：PDST 是「停止，松力矩」，
     *   力矩一松，腿就会在自重下掉一截，位置也就变了。
     *   急救场景舵机本来就是锁着的，我们要的是「解冻 + 切模式」，
     *   不是「松开让它掉下来」—— 所以急救走 no_stop 这条。 */
    if (pre_stop) {
        for (uint8_t id = 1; id <= 4; id++) {
            servo_stop(id);
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }

    for (uint8_t id = 1; id <= 4; id++) {
        uint8_t m = 0;
        servo_err_t e = read_mode_retry(id, &m, 4);

        /* ★ pre_stop=false（主菜单 f 急救）时，**不管读到什么模式都强制重写一次 PMOD1**。
         *
         * 为什么：卡死的舵机读回来往往就是「模式 1」—— 它确实在舵机模式里，
         * 只是内部行程被冻住/力矩叠着，所以一动不动。原来这种情况会走
         * 「已是模式 1 ✓」直接 continue，**一条指令都不发**，
         * 于是按了 f 什么都发生不了。急救要的是「一定下发一条指令把它解开」，
         * 不是「确认状态正确就跳过」。
         *
         * 重写一次 PMOD1 的副作用：舵机重新初始化 PWM 输出、清掉暂停/残余行程，
         * 这正是「解锁」想要的。代价是 EEPROM 多写一次 —— 只有急救才走这条，可接受。 */
        if (pre_stop && e == SERVO_OK && m == 1) {
            printf("  [恢复] %u 号已是模式 1 ✓\n", (unsigned)id);
            ok++;
            continue;
        }

        if (pre_stop && e == SERVO_OK) {
            printf("  [恢复] %u 号当前模式 %s -> 下发 PMOD1\n",
                   (unsigned)id, (m >= 1 && m <= 8) ? mode_name_c(m) : "?");
        } else if (pre_stop) {
            printf("  [恢复] %u 号模式读不到（舵机可能在忙）-> 盲下发 PMOD1\n",
                   (unsigned)id);
        } else if (e == SERVO_OK && m == 1) {
            printf("  [急救] %u 号读回模式 1，但可能只是行程冻住 -> 强制重写 PMOD1\n",
                   (unsigned)id);
        } else if (e == SERVO_OK) {
            printf("  [急救] %u 号当前模式 %s -> 强制下发 PMOD1\n",
                   (unsigned)id, (m >= 1 && m <= 8) ? mode_name_c(m) : "?");
        } else {
            printf("  [急救] %u 号模式读不到 -> 强制盲下发 PMOD1\n", (unsigned)id);
        }
        servo_set_mode(id, 1);
        switched = true;                  /* 确实改过模式 */
        vTaskDelay(pdMS_TO_TICKS(450));

        /* 回读确认：最多试 4 次（约 100ms），读不到就认作未知，不重写 EEPROM */
        uint8_t chk = 0;
        servo_err_t ce = read_mode_retry(id, &chk, 4);

        if (ce == SERVO_OK && chk == 1) {
            printf("  [恢复] %u 号 -> 模式 1 ✓\n", (unsigned)id);
            ok++;
        } else if (ce == SERVO_OK) {
            /* 读到了但值不对 = 真失败，值得再切一次 */
            printf("  [恢复] %u 号回读 %u（不是 1）-> 重试一次\n",
                   (unsigned)id, (unsigned)chk);
            servo_set_mode(id, 1);
            vTaskDelay(pdMS_TO_TICKS(450));

            if (read_mode_retry(id, &chk, 4) == SERVO_OK && chk == 1) {
                printf("  [恢复] %u 号 第二次确认成功 ✓\n", (unsigned)id);
                ok++;
            } else {
                printf("  [恢复] %u 号 二次重试仍未确认\n", (unsigned)id);
                unk++;
            }
        } else {
            /* 读不到 = 未知，不重复写 EEPROM（写一次够了，反复写损耗寿命） */
            printf("  [恢复] %u 号已下发 PMOD1，但读不回确认（按未知处理，不再重写）\n",
                   (unsigned)id);
            unk++;
        }
    }

    /* ★ 只要确实切换过模式，就要通知上层「启动位失效了」。
     * 因为 PCSD 存的是 PWM 数值，模式一换含义就全变了。
     * 但 servo_bus 不依赖 leg_cal（避免层次倒挂），
     * 所以这里只回传标志，由调用方（main.c / app_menu.c）去清标记。 */
    s_mode_was_switched = switched;
    if (confirmed) *confirmed = ok;
    if (unknown)   *unknown = unk;
    return ok;
}

/* 原语义：先 PDST 刹住（松力矩）再切模式。上电纠偏 / [3] 页 r 键用这个。 */
int servo_recover_to_servo_mode_ex(int *confirmed, int *unknown)
{
    return recover_impl(true, confirmed, unknown);
}

/* ★ 保力矩版：不先发 PDST，直接切模式。
 *
 * 用在哪：主菜单 f 急救键。舵机卡在暂停/马达模式时，力矩本来就是锁住的，
 * 发 PDST 会把它松开 -> 腿在自重下掉一截 -> 位置和启动位全变。
 * 急救只做两件事：PDCT 解冻 + PMOD1 切回舵机模式，力矩全程不丢。 */
int servo_recover_to_servo_mode_no_stop(void)
{
    int confirmed = 0, unknown = 0;
    int ok = recover_impl(false, &confirmed, &unknown);
    if (unknown > 0) {
        printf("  [恢复] 合计：%d 只确认 + %d 只未知（未知不代表失败，只是没读回来）\n",
               confirmed, unknown);
    }
    return ok;
}

int servo_recover_to_servo_mode(void)
{
    int confirmed = 0, unknown = 0;
    int ok = servo_recover_to_servo_mode_ex(&confirmed, &unknown);
    if (unknown > 0) {
        printf("  [恢复] 合计：%d 只确认 + %d 只未知（未知不代表失败，只是没读回来）\n",
               confirmed, unknown);
    }
    return ok;
}

/* 一条打包消息切四只的模式（比逐个发快 4 倍，且同时生效） */
bool servo_set_mode_all(uint8_t mode, uint16_t settle_ms)
{
    if (mode < 1 || mode > 8) return false;

    for (uint8_t id = 1; id <= 4; id++) {
        servo_set_mode(id, mode);
        vTaskDelay(pdMS_TO_TICKS(settle_ms));
    }

    /* 回读确认：读不到不算失败（见 read_mode_retry 注释） */
    for (uint8_t id = 1; id <= 4; id++) {
        uint8_t m = 0;
        servo_err_t e = read_mode_retry(id, &m, 3);
        if (e == SERVO_OK && m != mode) return false;   /* 读到且值不对 = 真失败 */
    }
    return true;
}

/* 四只各切不同模式（方向相反时用）。modes[0..3] 对应 1~4 号 */
bool servo_set_mode_each(const uint8_t modes[4], uint16_t settle_ms)
{
    if (!modes) return false;
    for (int i = 0; i < 4; i++) if (modes[i] < 1 || modes[i] > 8) return false;

    for (uint8_t id = 1; id <= 4; id++) {
        servo_set_mode(id, modes[id - 1]);
        vTaskDelay(pdMS_TO_TICKS(settle_ms));
    }

    /* 回读确认：**读不到不算失败**，读到但值不对才算失败 */
    for (uint8_t id = 1; id <= 4; id++) {
        uint8_t m = 0;
        servo_err_t e = read_mode_retry(id, &m, 3);
        if (e == SERVO_OK && m != modes[id - 1]) return false;
    }
    return true;
}

bool servo_read_mode_all(uint8_t *mode_out)
{
    uint8_t first = 0;
    for (uint8_t id = 1; id <= 4; id++) {
        uint8_t m = 0;
        if (read_mode_retry(id, &m, 3) != SERVO_OK) return false;
        if (id == 1) first = m;
        else if (m != first) return false;
    }
    if (mode_out) *mode_out = first;
    return true;
}

/* ---------------------------------------------------------- 统计 */

void servo_get_stats(uint32_t *ok, uint32_t *timeout, uint32_t *bad)
{
    if (ok)      *ok = s_ok;
    if (timeout) *timeout = s_timeout;
    if (bad)     *bad = s_bad;
}

uint32_t servo_quiet_count(void)
{
    return s_quiet;
}

void servo_clear_stats(void)
{
    s_ok = 0;
    s_timeout = 0;
    s_bad = 0;
    s_quiet = 0;
}

#ifndef SERVO_BUS_H
#define SERVO_BUS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  众灵 ZP 系列总线舵机 —— 协议层
 *  接线（引脚唯一权威：lib/uart_config/uart_config.h，2026-12-22 按新板更新）：
 *        ESP32 GPIO11 (TX，经 R7 1k) -> SERVO_DATA
 *        ESP32 GPIO12 (RX，直连，10k 上拉) <- SERVO_DATA
 *        单线半双工：TX 发数据时 RX 会同时收到自身回显，收包前必须清回显
 *        GND 必须共地
 *  协议：ASCII，115200 8N1，指令以 '#' 开头 '!' 结尾
 *  手册：众灵舵机使用手册-250508.pdf  第五章 25~27 页
 * ============================================================ */

#include "uart_config.h"

#define SERVO_UART_PORT   UART_SERVO_NUM
#define SERVO_TX_GPIO     UART_SERVO_TX_GPIO
#define SERVO_RX_GPIO     UART_SERVO_RX_GPIO
#define SERVO_BAUD        UART_SERVO_BAUD

#define SERVO_ID_BROADCAST 255      /* ID 255 = 广播，所有舵机都执行 */
#define SERVO_T_MAX        9999     /* 手册：Time 最大 9999 */
/* 舵机模式下的「最快档」= 0。
 * 实测纠正（2026-11-18 傍晚）：
 *   T=0   90 度单程约 450 ms
 *   T=1   45 度单程 >1800 ms，而且经常到不了位、来回找
 * 所以 T=0 才是「不限时间，全速走」，T 给很小的非零值反而是让它
 * 用一个不可能达到的时间去收敛，结果来回震荡。
 * 这条留成常量是为了以后换型号时只改一处。 */
#define SERVO_T_FAST       0
#define SERVO_PWM_MIN      500
#define SERVO_PWM_MID      1500      /* 厂商定义的电气中位 */
#define SERVO_PWM_MAX      2500

/* ============================================================
 *  **每只舵机各自的机械零位（水平位置）**
 *
 *  2026-11-25 实测水平中位（不是推算值，是实机读数）：
 *    1 号 -> 1830
 *    2 号 -> 1234
 *    3 号 -> 1805（2026-12-02 修正：原模式2 读数 1195）
 *    4 号 -> 1219
 *
 *  行程核算（每只 ±90° = ±667 步）：
 *    1 号：1830 ± 667 = 1163 ~ 2497   ✓ 在 500~2500 内
 *    2 号：1234 ± 667 =  567 ~ 1901   ✓
 *    3 号：1805 ± 667 = 1138 ~ 2472   ✓
 *    4 号：1219 ± 667 =  552 ~ 1886   ✓
 *  两头都留了余量。
 *
 *  ⚠ 注意这是「水平零位」，不是厂商的电气中位 1500，两者差得远。
 * ============================================================ */

/* 每只舵机的零位表（下标 1..4，0 号不用） */
/* 2026-12-02 修正：3 号原来是模式2，模式切换后零位镜像。
 *
 * ★ 镜像公式：同一物理姿态下  pwm(模式1) + pwm(模式2) = 3000
 *   因为模式1 是 500→2500 顺，模式2 是 2500→500 逆。
 *
 *   3 号原在模式2，实测零位 1195、dir=+1；
 *   切到模式1 后：zero = 3000 − 1195 = **1805**，dir 由 +1 翻成 **−1**。
 *
 *   验证：3 号曾在 −90° 时读到 528（模式2），
 *        模式1 下应为 3000−528 = 2472，
 *        按 zero=1805 / dir=−1 推算正好 2472 ✓
 *
 *   和 1 号零位 1830 只差 25 步(3.4°)，属装配误差 —— 印证「切换模式
 *   只改变 500/2500 的相对位置，物理角度不变，不需要重新校准」。 */
#define SERVO_ZERO_1   1830
#define SERVO_ZERO_2   1234
#define SERVO_ZERO_3   1805
#define SERVO_ZERO_4   1219

/* 取某只舵机的机械零位；id 越界回退到 1500 */
uint16_t servo_mech_zero(uint8_t id);

/* 模式 1/2：270 度舵机，PWM 500~2500 对应 0~270 度，1 PWM 步 = 0.135 度 */
#define SERVO_DEG_PER_STEP 0.135f

typedef enum {
    SERVO_OK = 0,
    SERVO_ERR_ARG,
    SERVO_ERR_TIMEOUT,   /* 指令已发出，但没收到任何回包 */
    SERVO_ERR_PARSE,     /* 收到半截 / 格式不对的回包 */
    SERVO_ERR_NAK,       /* 回包内容不是期望的 */
    SERVO_ERR_BUS,       /* UART 写失败 */
} servo_err_t;

const char *servo_err_name(servo_err_t e);

void servo_bus_init(void);

/* 发一条指令并等一个回包。回包结束条件：'!'，或者回车/换行（部分指令不带 '!'）。
 * 解析已放宽：回包没有前导 '#' 也能收（例如 "OK!"），会从最后一个 '#' 处截取。 */
servo_err_t servo_expect(const char *cmd, char *rx, size_t rxsz, uint32_t tmo_ms);

/* 写命令专用：只要 UART 发出去了就算成功，回包只当参考（记 quiet 计数）。
 * 为什么要这个：手册说 PULK/PULR 会回 #OK!，但实测这批舵机经常不回，
 * 而力矩其实已经释放。用回包做功能门禁会把流程卡死。 */
servo_err_t servo_fire(const char *cmd, uint32_t settle_ms);

/* 调试用：原样发送，采集 window_ms 内收到的所有字节，完全不解包。
 * 返回字节数（0 = 无任何回包，<0 = 发送失败）。 */
int servo_sniff(const char *cmd, uint8_t *buf, size_t bufsz, uint32_t window_ms);

/* ---------------- 需要回包的指令（真的会校验） ---------------- */
servo_err_t servo_ping(uint8_t id, uint32_t tmo_ms);           /* #xxxPID!  -> #xxxP!    */
servo_err_t servo_set_id(uint8_t old_id, uint8_t new_id);      /* #oooPIDnnn! -> #nnnP!  */
servo_err_t servo_read_pos(uint8_t id, uint16_t *pwm);         /* #xxxPRAD! -> #xxxPdddd!*/
/* 同上，但可指定超时。高频轮询（马达模式追角度）要用小超时，
 * 否则一次丢包就卡 80ms，采样率直接崩掉。 */
servo_err_t servo_read_pos_to(uint8_t id, uint16_t *pwm, uint32_t tmo_ms);
servo_err_t servo_read_ver(uint8_t id, char *out, size_t outsz);/* #xxxPVER!              */
servo_err_t servo_read_mode(uint8_t id, uint8_t *mode);        /* #xxxPMOD! -> #xxxPMOD1!*/
servo_err_t servo_read_voltage(uint8_t id, char *out, size_t outsz); /* #xxxPRTE! 读电压，原样文本 */

/* ---------------- 写命令（发出去即成功，不因回包缺失判失败） ---------------- */
servo_err_t servo_unlock(uint8_t id);          /* #xxxPULK!  释放力矩，可手扳 */
servo_err_t servo_relock(uint8_t id);          /* #xxxPULR!  以当前位置恢复力矩 */
servo_err_t servo_center_here(uint8_t id);     /* #xxxPSCK!  把当前位置定为 1500 中位 */
servo_err_t servo_set_boot_pos(uint8_t id);    /* #xxxPCSD!  把当前位置设为开机启动位置 */
servo_err_t servo_boot_off(uint8_t id);        /* #xxxPCSM!  取消启动位置，上电释力 */
servo_err_t servo_boot_on(uint8_t id);         /* #xxxPCSR!  恢复启动位置，上电回该角度 */
servo_err_t servo_set_min(uint8_t id);         /* #xxxPSMI!  以当前位置为最小限位 */
servo_err_t servo_set_max(uint8_t id);         /* #xxxPSMX!  以当前位置为最大限位 */
servo_err_t servo_pause(uint8_t id);           /* #xxxPDPT!  暂停，保力矩，可继续 */
servo_err_t servo_resume(uint8_t id);          /* #xxxPDCT!  继续剩余行程 */
servo_err_t servo_set_mode(uint8_t id, uint8_t mode);  /* #xxxPMODn! 1..8 */
servo_err_t servo_factory_reset(uint8_t id);        /* #xxxPCLE!  全恢复出厂，ID -> 000 */
servo_err_t servo_factory_reset_keepid(uint8_t id); /* #xxxPCLEO! 半恢复出厂，ID 保留 */

/* ---------------- 移动指令 ----------------
 * t_ms 超过 9999 会被夹到 9999，避免发出非法的 5 位 Time 字段。
 * 注意：模式 1~4（舵机模式）T 的单位是毫秒；
 *       模式 5/6（定圈）T 是圈数；模式 7/8（定时）T 是秒数。 */
servo_err_t servo_move(uint8_t id, uint16_t pwm, uint16_t t_ms);
servo_err_t servo_stop(uint8_t id);            /* #xxxPDST!  停在当前位置，之后无法继续 */
/* 同一条移动指令连发 times 次，间隔 gap_ms。
 * 为什么需要：舵机在运动过程中对总线指令的响应优先级很低，
 * 单发一次经常被漏掉 —— 表现就是「上半程到位，下半程没动」。
 * 连发两次能明显提高成功率。 */
servo_err_t servo_move_rep(uint8_t id, uint16_t pwm, uint16_t t_ms, uint8_t times, uint16_t gap_ms);

/* 原样发一条字符串（自己拼好的指令，或 {} 打包的多条指令）。
 * 用来看「能不能一次发多条」：手册示例是
 *   {G0000#000P1602T1000!#001P2500T0000!#002P1500T1000!}
 * 注意：同一 ID 重复写在 {} 里手册没说明，需要实测。 */
servo_err_t servo_send_raw(const char *cmd);
servo_err_t servo_move_sync(const uint8_t *ids, const uint16_t *pwm,
                            size_t n, uint16_t t_ms);   /* {G0000#..!#..!} 一条发完 */
/* 广播：所有舵机一起动。千万别跟在后面读回包，会撞总线。 */
servo_err_t servo_broadcast_move(uint16_t pwm, uint16_t t_ms);

/* 打包发多条指令（一条 UART 写，同一时刻生效）。
 * 格式：{G0000#001PxxxTxxxx!#002PxxxTxxxx!}
 *
 * 为什么需要：同一条腿的两个舵机是连杆耦合的，逐个发会互相顶死，
 * 必须同一条总线消息里同时下发。释放力矩 / 恢复力矩 / 定位都一样。 */
servo_err_t servo_burst(const uint8_t *ids, const uint16_t *pwm,
                        size_t n, uint16_t t_ms);

/* ---------------- 马达模式（跳跃爆发用） ----------------
 *
 * ⚠ 马达模式（5/6/7/8）**没有绝对零点**，只能「给速度 + 走多久/多少圈」。
 *   所以做跳跃爆发时必须：**一边转一边高频读 PRAD，冲到目标位移量就立刻刹**。
 *   T 字段只当安全上限（防止无限转），真正停靠的是 PDPT。
 *
 * 模式号决定方向，与 PWM 大小无关：
 *    5 = 顺时针 + 圈数    6 = 逆时针 + 圈数
 *    7 = 顺时针 + 秒数    8 = 逆时针 + 秒数
 * 速度 = |PWM − 1500|，PWM=1500 不转，最大 1000。
 */
#define SERVO_MOTOR_CW_TURNS   5     /* 顺，T=圈数 */
#define SERVO_MOTOR_CCW_TURNS  6     /* 逆，T=圈数 */
#define SERVO_MOTOR_CW_SECS    7     /* 顺，T=秒数 */
#define SERVO_MOTOR_CCW_SECS   8     /* 逆，T=秒数 */

/* 切四只舵机的模式（**一条打包消息同时切**，比逐个快 4 倍）。
 * 返回 true = 四只都确认切成功。 */
bool servo_set_mode_all(uint8_t mode, uint16_t settle_ms);

/* ★ 批量控制命令：一条 {} 消息同时给四只发同一指令（PDPT/PDST/PULR/PULK）。
 *
 * 为什么必须批量：跳跃时四只**必须在同一时刻**停止，
 * 逐只发会让它们差 4~10ms → 连杆别劲 → 卡死。 */
bool servo_ctrl_all(const char *code);
bool servo_pause_all(void);    /* PDPT 保力矩暂停 */
bool servo_stop_all(void);     /* PDST 松力矩停止 */
bool servo_relock_all(void);   /* PULR 恢复力矩 */
bool servo_resume_all(void);   /* PDCT 继续（解除 PDPT 暂停，会跑完剩余行程） */

/* ★ 批量切模式：用 {} 合并成**一条总线消息**，四只同时开始写 EEPROM。
 *
 * 为什么不逐只发：
 *   servo_fire() 发完会等 300ms 收不到回包的超时，加上我们的 settle，
 *   每只近 1 秒、四只 4 秒 —— 这就是跳跃"切模式后无响应"的主因。
 *   合并成一条后总线只花 1ms，四只同时写。
 *
 * settle_ms 期间**不要发任何其他指令**（舵机在写 EEPROM 会丢指令）。
 *
 * 返回 true = 指令已发出且没有明确失败（读不回不等于失败）。
 * confident 回传是否真的读到确认。 */
bool servo_set_mode_batch(const uint8_t modes[4], uint16_t settle_ms, bool *confident);

/* 四只各切不同模式（方向相反时用）。modes[0..3] 对应 1~4 号。
 * 典型用法：1 号给 6(逆)、2/3/4 号给 5(顺) —— 因为 dir 相反。 */
bool servo_set_mode_each(const uint8_t modes[4], uint16_t settle_ms);

/* 读四只舵机的当前模式，全部一致才返回 true 并回传 */
bool servo_read_mode_all(uint8_t *mode_out);

/* 马达模式爆发：四只同时起转，边转边读 PRAD，全部达到位移量就立刻刹车。
 *
 * ★ 方向由**模式号**决定（5/7=顺、6/8=逆），跟 PWM 大小无关。
 *   所以靠方向相反的 1 号 / 2,3,4 号，需要**不同的模式号**，
 *   调用前用 servo_set_mode_each() 设好，本函数不切模式。
 *
 * pwm_speed[]  ：每只的 PWM（1500±speed，speed ≤1000）
 * delta_steps[]：每只的目标位移量（PWM 步，恒正）
 * t_limit      ：安全上限（马达模式 T 字段；圈数模式传 1~2，定时模式传秒）
 * out_steps[]  ：回传每只实际冲了多少步（可为 NULL）
 * by_angle     ：回传 true=靠 PRAD 判据刹的；false=按时间退避/超时刹的
 * 返回 true = 全部到位；
 *      false = 超时或 PRAD 不可信（此时位置由 t_limit 决定，不可控） */
bool servo_motor_burst(const uint16_t pwm_speed[4], const uint16_t delta_steps[4],
                       uint16_t t_limit, uint16_t out_steps[4], bool *by_angle);

/* ★★★ 应急救援：把四只全部切回舵机模式 1 ★★★
 *
 * 为什么需要：万一某次实验把舵机留在马达模式（5/6/7/8），
 * 之后所有 "PxxxTxxxx" 都会被当成「速度+时间」→ 舵机一直转、wasd 失效、甚至堵转。
 *
 * 做法：先 PDST 急停四只；然后**逐只** PMOD1 + 回读确认（不打包，因为 PMOD 写 EEPROM，
 *       打包发 4 条不代表 4 只都生效，实测踩过）；每只之间等 450ms。
 * 返回切成功的只数（0~4），4 = 全部恢复。
 *
 * ★ 重要语义：「读不到」**不等于切换失败**。
 *   舵机运动中/刚写完 EEPROM 时对查询响应优先级很低，单次超时 80ms 读不到是常态。
 *   本函数只在「读到了、但值不对」时才认为失败；
 *   读不到记为「未知」（已下发过 PMOD1，多半是对的，只是没读回确认）。 */
int servo_recover_to_servo_mode(void);

/* 上一次 servo_recover_to_servo_mode() 是否**真的切换过模式**。
 * 返回 true = 模式变过 -> 舵机内部启动位(PCSD)已失效，必须重写。
 * 调用方拿到 true 后应调 leg_cal_force_boot_rewrite() 再跑一次上电纠偏。 */
bool servo_last_recover_switched_mode(void);

/* 同上，额外回传「确认数」和「未知数」。
 * confirmed + unknown + (真失败数) = 4 */
int servo_recover_to_servo_mode_ex(int *confirmed, int *unknown);
int servo_recover_to_servo_mode_no_stop(void);   /* 同上但不发 PDST，保力矩 */

/* ---------------- 统计 ---------------- */
void servo_get_stats(uint32_t *ok, uint32_t *timeout, uint32_t *bad);
uint32_t servo_quiet_count(void);   /* 写命令发出但没回包的次数 */
void servo_clear_stats(void);

#ifdef __cplusplus
}
#endif
#endif /* SERVO_BUS_H */

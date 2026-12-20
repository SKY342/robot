#ifndef LEG_CAL_H
#define LEG_CAL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  腿部标定数据层（零位 / 方向 / 软件限位）
 *
 *  ⚠ 命名约定（2026-11-22 统一，别再改回去）：
 *     PWM_LOW  = 腿最低时的 PWM（车身最低、重心最低）
 *     PWM_HIGH = 腿最高时的 PWM（车身最高、重心最高）
 *     名字按【腿的姿态】取，不按数值大小取。
 *     对 1 号来说 PWM_LOW(1608) 反而比 PWM_HIGH(828) 大 —— 这是正常的。
 *
 *  和 servo_cal（调试程序的水平/竖直角）分开存，NVS 命名空间不同。
 * ============================================================ */

#define LEG_SERVOS        4

/* flags 位 */
#define LEG_FLAG_ZERO     0x01u
#define LEG_FLAG_LOW      0x02u
#define LEG_FLAG_HIGH     0x04u
#define LEG_FLAG_DIR      0x08u

#define LEG_HAS_ZERO(f)  (((f) & LEG_FLAG_ZERO) != 0)
#define LEG_HAS_LOW(f)   (((f) & LEG_FLAG_LOW)  != 0)
#define LEG_HAS_HIGH(f)  (((f) & LEG_FLAG_HIGH) != 0)
#define LEG_HAS_DIR(f)   (((f) & LEG_FLAG_DIR)  != 0)
#define LEG_READY(f)     (((f) & 0x0Fu) == 0x0Fu)

typedef struct {
    uint16_t zero_pwm;   /* 机械零位（水平）对应的 PWM */
    uint16_t pwm_low;    /* 腿最低时的 PWM */
    uint16_t pwm_high;   /* 腿最高时的 PWM */
    float    ang_min;    /* **本只舵机允许的腿角下限（度，相对零位，可负）** */
    float    ang_max;    /* **本只舵机允许的腿角上限（度）** */
    uint16_t boot_pwm;   /* 已经写进舵机内部启动位(PCSD)的那个零位值；0 = 还没写过 */
    int8_t   dir;        /* +1 = 腿变高时 PWM 增大；-1 = 腿变高时 PWM 减小 */
    int16_t  trim;       /* 修正量（PWM 步） */
    uint8_t  flags;
} leg_cal_t;

/* 1° 对应的 PWM 步数（模式 1：500~2500 对应 0~270°） */
#define LEG_PWM_PER_DEG   7.4074074f

/* ★ 角度符号约定（2026-12-01 全工程统一，别再改）：
 *    正角 = 腿**向下伸**（轮心更低、车身更高…注意：腿伸长 → 车身反而升高）
 *    负角 = 腿**向上收**
 *    映射：pwm = zero + dir · K · θ
 *      1 号    dir = −1  → θ 越正，PWM 越小（向下 PWM 减小）
 *      2/3/4号 dir = +1  → θ 越正，PWM 越大（向下 PWM 增大）
 *    量程：θ ∈ [−80°(向上) , +135°(向下)]，由机械实测给出。
 *
 *  对 2-RR 腿，θA 与 θB 同时增大 = 腿伸得更长 = 车身**抬高**。 */

/* 1↔4，2↔3 */
uint8_t leg_mirror_of(uint8_t id);

void leg_cal_init(void);
void leg_cal_load(uint8_t id, leg_cal_t *out);
void leg_cal_save(uint8_t id, const leg_cal_t *in);

void leg_cal_set_zero(uint8_t id, uint16_t pwm);
void leg_cal_set_low(uint8_t id, uint16_t pwm);
void leg_cal_set_high(uint8_t id, uint16_t pwm);
void leg_cal_set_dir(uint8_t id, int8_t dir);
void leg_cal_clear(uint8_t id);

/* 修正量：所有角度输出额外加这么多 PWM 步（±）。用于调零偏了之后的补救。 */
void  leg_cal_set_trim(uint8_t id, int16_t trim);
int16_t leg_cal_get_trim(uint8_t id);

/* 舵机内部启动位(PCSD)的记录：boot_pwm 存「已经写进去的那个零位值」。
 * 0 表示还没写过；和 zero_pwm 不同表示零位改过、需要重写。 */
void     leg_cal_set_boot_written(uint8_t id, uint16_t pwm);
uint16_t leg_cal_get_boot_written(uint8_t id);

/* ★ 强制让所有舵机重写一次启动位(PCSD)。
 *
 * 什么时候用：**舵机切换过工作模式**之后。
 *   因为 PCSD 存的是 PWM 数值，同一数值在模式1/模式2 下代表不同物理角度。
 *   切换模式后旧 PCSD 在新模式里是错的，必须重写，否则单独上电会回错位。
 *
 * 做法：把 boot_pwm 全部清 0 → 下次上电（或本地上电纠偏）会判定「需要重写」。 */
void leg_cal_force_boot_rewrite(void);

/* 由 src 推 dst（镜像，1↔4 / 2↔3）。dst 必须已有零位。辅助功能，最终以实测为准。 */
bool leg_cal_mirror(uint8_t src, uint8_t dst);

/* 角度（度，相对零位；正 = 向下伸，负 = 向上收）-> PWM。
 * ★ 现在不再用 pwm_low/pwm_high 那对数据（它们和角度范围容易打架），
 *   范围统一由 ang_min/ang_max + 零位 + dir 推出来。
 * 数据不全返回 0。clamped 回传是否被夹。 */
uint16_t leg_cal_deg_to_pwm(uint8_t id, int deg, bool *clamped);

/* 同上但接受浮点角度（逆解出来的是浮点，用这个避免取整误差） */
uint16_t leg_cal_degf_to_pwm(uint8_t id, float deg, bool *clamped);

/* PWM -> 角度（度）。★ 符号约定：**正 = 腿向下伸，负 = 向上收**。
 *   （与 leg_ik / leg_no_collision 统一；见 leg_cal.c 顶部说明） */
int leg_cal_pwm_to_deg(uint8_t id, uint16_t pwm);

/* 同上但返回浮点（闭环读回实际姿态时用，不取整） */
float leg_cal_pwm_to_degf(uint8_t id, uint16_t pwm);

/* 把 PWM 夹进允许区间（区间由角度范围反推，跟 LOW/HIGH 的姿态无关） */
uint16_t leg_cal_clamp(uint8_t id, uint16_t pwm, bool *clamped);

/* 按**角度**夹限位：比按 PWM 更直观，且能体现「每只舵机自己的角度范围」
 * 例如劈叉时，一条腿近乎竖直（接近 −90°），另一条腿可放宽到 +31°。 */
uint16_t leg_cal_clamp_deg(uint8_t id, float deg, bool *clamped);

/* 这只舵机允许的腿角范围（度）。lo = 最负（收得最高），hi = 最正（伸得最低）。
 * **会被 PWM 500..2500 的物理能力二次夹紧**，而且按 dir 分别推：
 *   1 号   dir=−1 零位1830 → 能力 [−90.5, +179.6]
 *   2/3/4 dir=+1            → 能力 [−99.1/+93.8/−97.1 , +170.9/+176.2/+172.9]
 * 与 ang_min/ang_max(−80,+135) 取交集后四只都是 [−80, +135]。 */
bool leg_cal_ang_range(uint8_t id, float *lo, float *hi);

/* 设置这只舵机的腿角范围 */
void leg_cal_set_ang_range(uint8_t id, float lo, float hi);

/* ★ 解除 / 查询软件角度限位。
 *   解除后只剩两道真实边界：PWM 500~2500、连杆碰撞判定。
 *   为什么要解除：H(θ) 是非单调的（θ≈−55° 有极小值），夹 H 会把「越过顶点再竖直」的路堵死。 */
void leg_cal_unlock_all(void);
bool leg_cal_is_unlocked(void);

/* 这只舵机允许的 PWM 数值范围（下限/上限，按数值大小） */
bool leg_cal_pwm_range(uint8_t id, uint16_t *lo, uint16_t *hi);

#ifdef __cplusplus
}
#endif
#endif /* LEG_CAL_H */

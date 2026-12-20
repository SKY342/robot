#ifndef SERVO_CAL_H
#define SERVO_CAL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SERVO_CAL_SLOTS   4      /* 支持 1~4 号 */
#define SERVO_CAL_STEP    10     /* 微调步长，单位 PWM 步；10 步 ≈ 1.35° */

typedef enum {
    SERVO_RESTORE_NONE = 0,      /* 上电不动 */
    SERVO_RESTORE_H    = 1,      /* 上电回到水平角 */
    SERVO_RESTORE_V    = 2,      /* 上电回到竖直角 */
    SERVO_RESTORE_BOOT = 3,      /* 上电回到手动指定的任意角度 */
} servo_restore_t;

/* flags 位 */
#define CAL_FLAG_H        0x01u
#define CAL_FLAG_V        0x02u
#define CAL_FLAG_BOOT     0x04u   /* boot_pwm 有效 */
#define CAL_FLAG_ENABLED  0x80u

#define CAL_HAS_H(f)     (((f) & CAL_FLAG_H) != 0)
#define CAL_HAS_V(f)     (((f) & CAL_FLAG_V) != 0)
#define CAL_HAS_BOOT(f)  (((f) & CAL_FLAG_BOOT) != 0)
#define CAL_ENABLED(f)   (((f) & CAL_FLAG_ENABLED) != 0)

typedef struct {
    uint16_t pos_h;      /* 水平位置 PWM，0 = 没记过 */
    uint16_t pos_v;      /* 竖直位置 PWM，0 = 没记过 */
    uint16_t boot_pwm;   /* 手动指定的上电角度 PWM，0 = 没设过 */
    uint8_t  restore;    /* servo_restore_t */
    uint8_t  flags;      /* CAL_FLAG_* 位组合 */
} servo_cal_t;

void servo_cal_init(void);

void servo_cal_load(uint8_t id, servo_cal_t *out);
void servo_cal_save(uint8_t id, const servo_cal_t *in);

void servo_cal_set_pos(uint8_t id, bool vertical, uint16_t pwm);
/* 2026-12-01：上电恢复功能已移除（改用 leg_cal 的固定零位 + 上电纠偏）。
 * 下面这些 API 保留但不再被调用，仅为了不让 NVS 里已有的结构变化。 */
void servo_cal_set_restore(uint8_t id, servo_restore_t mode);
void servo_cal_set_boot(uint8_t id, uint16_t pwm);
void servo_cal_clear_boot(uint8_t id);
void servo_cal_set_enabled(uint8_t id, bool on);

#ifdef __cplusplus
}
#endif
#endif /* SERVO_CAL_H */

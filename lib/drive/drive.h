#ifndef DRIVE_H
#define DRIVE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  底盘驱动层（2026-12-20 合并新增）
 *
 *  把 BLE 的 V <vx> <wz>（−1000~1000）换算成左右轮目标角速度，
 *  由 1ms FOC 任务周期调用 drive_update() 做斜坡后喂给
 *  motor_speed_set_target()。
 *
 *  语义（与 BLE 控制协议 v2 一致）：
 *    vx > 0 = 前进；wz > 0 = 右转；死区在 ble_cmd 里已处理。
 *
 *  ⚠ 以下参数是占位默认值，上车前必须按实车核对/实测：
 *    - DRIVE_TRACK_WIDTH_MM：左右轮中心距，需要卡尺/设计值
 *    - DRIVE_LEFT_SIGN / DRIVE_RIGHT_SIGN：轮子"前进"与编码器正方向是否一致
 *      （台架：架空轮子发 V 500 0，看左右轮是否都向前；反了就把对应 SIGN 取负）
 *    - DRIVE_V_MAX_MPS / DRIVE_W_MAX_RADPS：最大速度，先保守，实测后再放大
 * ============================================================ */

#define DRIVE_WHEEL_R_MM        32.5f   /* 轮半径（直径 65mm，与 leg_ik 的 LEG_WHEEL_R 一致） */

#define DRIVE_TRACK_WIDTH_MM    100.0f  /* TODO: 左右轮中心距，实测后修改 */

#define DRIVE_V_MAX_MPS         0.30f   /* V=±1000 对应的车体线速度 (m/s)，先保守 */
#define DRIVE_W_MAX_RADPS       1.50f   /* W=±1000 对应的转向角速度 (rad/s) */

#define DRIVE_WHEEL_MAX_RADPS   15.0f   /* 单轮目标角速度上限（保护，rad/s） */
#define DRIVE_ACCEL_RADPS2      30.0f   /* 目标斜坡 (rad/s^2)，防突加目标冲击 */

/* 电机编号（0 = FOC0，板1 H1；1 = FOC1，板1 H2）
 * 2026-12-22 新板：FOC0 = 右侧通道、FOC1 = 左侧通道，所以左轮 = 1 号、右轮 = 0 号。
 * 如果实车装反/转向相反，把两个 ID 对调或改下面的 SIGN。 */
#define DRIVE_LEFT_MOTOR_ID     1
#define DRIVE_RIGHT_MOTOR_ID    0

/* 前进方向符号：+1 = 该轮前进对应编码器角度增大；反了改 -1 */
#define DRIVE_LEFT_SIGN         (+1.0f)
#define DRIVE_RIGHT_SIGN        (+1.0f)

void drive_init(void);

/* 由 ble_cmd 在收到 V 指令时调用（任意任务上下文，内部只做换算+写变量） */
void drive_set_cmd(int vx, int wz);

/* 立即把目标清零（S 急停 / 断连 / 看门狗超时 / 跳转 M1） */
void drive_stop(void);

/* 1ms 控制任务调用：按斜坡逼近目标（dt_s 单位秒） */
void drive_update(float dt_s);

/* 1ms 控制任务调用：取当前应下发给两个电机的目标角速度 (rad/s) */
void drive_get(float *left_radps, float *right_radps);

/* 当前 BLE 指令值（用于状态帧显示） */
void drive_get_cmd(int *vx, int *wz);

bool drive_is_moving(void);

#ifdef __cplusplus
}
#endif
#endif /* DRIVE_H */

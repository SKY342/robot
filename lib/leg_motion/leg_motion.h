#ifndef LEG_MOTION_H
#define LEG_MOTION_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  轮足腿部运动层（高层封装）
 *
 *  **这是上层（BLE / App / LQR）唯一需要调用的接口。**
 *  它把三件事封装在一起，调用者不用碰：
 *      leg_ik   （2-RR 并联腿的正逆解 + 碰撞判定）
 *      leg_cal  （每只舵机的零位 / 方向 / 角度→PWM 换算）
 *      servo_bus（总线打包下发 + PRAD 读回）
 *
 *  设计原则：
 *    1. **只收「目标」，不暴露角度/PWM**（除非调用者明确要）
 *    2. **每次动作前先读回实测**，绝不盲推（这是防卡死的核心）
 *    3. **下发后等动作走完再读回验证**，回传目标-实测误差
 *    4. 出错一律返回 false + 一个原因码，不抛异常、不阻塞
 *
 *  两条腿编号：0 = 腿1（舵机 1、2），1 = 腿2（舵机 3、4）
 *  角度约定：正 = 腿向下伸，负 = 腿向上收（全工程统一）
 * ============================================================ */

#define LEG_MOTION_LEGS        2
#define LEG_MOTION_ANG_MIN  (-100.0f)   /* 仅约定值：★ 2026-12-29 起不再强制（不做任何限位） */
#define LEG_MOTION_ANG_MAX   160.0f
#define LEG_MOTION_H_MIN      60.0f     /* 仅约定值：不再强制 */
#define LEG_MOTION_H_MAX     200.0f     /* 仅约定值：不再强制 */
#define LEG_MOTION_X_MAX     140.0f     /* 仅约定值：不再强制 */
#define LEG_MOTION_HOME_H    100.6f     /* 回零位后的车身高度（腿角 0°，R=32.5） */

/* 失败原因码 */
typedef enum {
    LEG_M_OK = 0,
    LEG_M_ERR_ARG,          /* 参数非法 / 腿号越界 */
    LEG_M_ERR_READBACK,     /* 读不回舵机实际位置 */
    LEG_M_ERR_IK,           /* 逆解无解（目标够不着） */
    LEG_M_ERR_CLAMP,        /* 目标被角度/PWM 量程夹住 */
    LEG_M_ERR_COLLISION,    /* 姿态会自撞 */
    LEG_M_ERR_CONTACT,      /* 舵机总线无响应 */
    LEG_M_ERR_ABORT,        /* ★ v2：被 S 急停中止了跳跃 */
} leg_m_ret_t;

/* 一条腿的状态 */
typedef struct {
    float x, y;         /* 轮心目标（mm，相对两舵机中点） */
    float ang_a, ang_b; /* 该腿两个舵机的角度（度） */
    float h_mm;         /* 车身高度 = LEG_WHEEL_R - y */
    bool  valid;        /* 状态是否可信 */
} leg_m_state_t;

const char *leg_m_err_name(leg_m_ret_t r);

/* ---------------- 生命周期 ---------------- */

/* 初始化：读回两条腿的实际姿态，对齐内部缓存。不动作。
 * 返回 false = 有舵机读不回（此时仍可用于纯查询，但动作会失败）。 */
bool leg_motion_init(void);

/* ---------------- 查询 ---------------- */

/* 取该腿的缓存状态（不发总线指令，快） */
bool leg_motion_get(int leg, leg_m_state_t *out);

/* 现读该腿的实测状态（发 PRAD，慢，会阻塞约 2×80ms） */
bool leg_motion_read(int leg, leg_m_state_t *out);

/* 取该腿车身高度（mm），失败返回 -1 */
float leg_motion_height(int leg);

/* ---------------- 动作（会发总线指令 + 等待 + 读回） ---------------- */

/* 两腿同步到同一车身高度（平衡模式下右摇杆用它） */
leg_m_ret_t leg_motion_set_height(float h_mm);

/* 单腿设车身高度（另一腿不动） */
leg_m_ret_t leg_motion_set_leg_height(int leg, float h_mm);

/* 单腿设轮心坐标（做劈叉 / 姿态时用） */
leg_m_ret_t leg_motion_set_leg_w(int leg, float x, float y);

/* 单腿**直接给两个角度**（绕过逆解）。
 * 这是走到「完全竖直」的唯一途径 —— 因为 H(θ) 非单调，
 * 靠改高度在 θ≈-55° 就到头了，必须直接给角度。 */
leg_m_ret_t leg_motion_set_leg_angles(int leg, float ang_a, float ang_b);

/* 两腿都设成**对称角度**（例如 -90 = 竖直） */
leg_m_ret_t leg_motion_set_sym_angles(float ang);

/* 回中：两条腿轮心 x 归 0（回到两舵机轴正中间），
 * **各自保持自己的当前高度，不强制等高**。 */
leg_m_ret_t leg_motion_center(void);

/* 回机械零位：两条腿都回到腿角 0°（H≈100.6mm，x=0） */
leg_m_ret_t leg_motion_home(void);

/* ---------------- 跳跃（预留，尚未实现） ---------------- */

/* 跳跃流程还没做。现在返回 LEG_M_ERR_ARG。
 * 真正实现需要：蓄力下蹲 → 舵机/马达爆发 → 落地缓冲，见 md/待办与架构规划.md */
leg_m_ret_t leg_motion_jump(void);

/* ★ v2 (C5)：请求中止正在进行的跳跃。
 *   下一处检查点会让 leg_motion_jump() 提前返回 LEG_M_ERR_ABORT，
 *   并把舵机切回舵机模式 1（保力矩）。由 BLE 的 S 急停调用。 */
void leg_motion_jump_abort(void);

#ifdef __cplusplus
}
#endif
#endif /* LEG_MOTION_H */

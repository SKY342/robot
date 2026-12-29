#ifndef LEG_IK_H
#define LEG_IK_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  单腿 2-RR 并联机构正逆解
 *
 *  机构：两个舵机轴心相距 LEG_MOUNT_D，各驱动一条大腿 LEG_THIGH，
 *        两条小腿 LEG_SHANK 都铰在同一个轮毂轴心 W 上。
 *
 *  角度约定：相对水平零位，**正 = 腿向下伸（腿变低 / 车身抬高）**，
 *            负 = 腿向上收。和 leg_cal 的 dir、leg_no_collision 完全统一。
 *
 *  ★ 2026-12-01：本项目此前 leg_ik 用的是「正 = 腿变高」，和 leg_cal
 *    正好相反，逆解结果全部镜像错位（目标 H=90 实跑到 H=101）。已修正。
 * ============================================================ */

#define LEG_MOUNT_D     60.16f
#define LEG_THIGH       50.16f
#define LEG_SHANK      105.23f
/* 轮半径：**2026-12-11 用户确认轮直径 65mm** → R = 32.5
 *
 *  （2026-12-02 曾按卡尺读数 55mm 写成 27.5，现按用户最终确认改为 32.5。
 *    这个值决定 H = R − W.y 的全部换算，改它等于所有车身高度整体平移）
 * ★ 这个值**只影响「车身高度 H」的显示换算**（H = R − W.y），
 *   完全不参与正解/逆解/碰撞判定 —— 改它不会让腿动得更准，只让数字和实测对齐。 */
#define LEG_WHEEL_R     32.5f

/* ---- 腿的轮廓尺寸（用于干涉判定，来自用户给的实测/图纸）----
 * 大腿：根部半径 16，尖端半径 10（跑道圆）
 * 小腿：上端半径 10，底部半径 15，宽 20（恒定宽度 20）
 * 腿厚 5（面外方向，平面碰撞不参与） */
#define LEG_TH_R0       16.0f
#define LEG_TH_R1       10.0f
#define LEG_SH_R0       10.0f
#define LEG_SH_R1       15.0f
#define LEG_SH_W        20.0f

typedef struct {
    float x;   /* 轮心相对两舵机中点的水平偏移 mm（正 = 朝 B 侧） */
    float y;   /* 轮心垂直位置 mm，负 = 在舵机线下方 */
} leg_pt_t;

bool  leg_fk(float ang_a, float ang_b, leg_pt_t *w);

/* 逆解（4 分支全枚举，挑和上次姿态最近的）。
 * prev_a/prev_b 传上一次的腿角；首次可传 0。 */
bool  leg_ik_from(leg_pt_t target, float prev_a, float prev_b,
                  float *ang_a, float *ang_b);

/* 兼容旧接口：等价于 prev=0 */
bool  leg_ik(leg_pt_t target, float *ang_a, float *ang_b);
bool  leg_ik_height_sym(float height_mm, float *ang);
float leg_height_from_w(leg_pt_t w);

/* **干涉检测**：同一平面上的两对部件会不会撞。
 *   大腿A (A1→PA) ↔ 小腿B (PB→W)
 *   小腿A (PA→W)  ↔ 大腿B (A2→PB)
 * 用线段最小距离 vs 半径之和判定（保守，取两端半径的较大值）。
 * 返回 true = 安全；false = 会撞。
 * out_min_mm 回传最小间隙（正数=安全裕量，负数=侵入深度）。 */
/* ★ 2026-12-29：按用户要求「不做任何限位」→ 碰撞不再拒绝（恒返回 true）。
 *   间隙仍会算并回传 out_min_mm；置 1 恢复旧行为（best >= 0 才 true）。 */
#define LEG_IK_COLLISION_REJECT 0
bool leg_no_collision(float ang_a, float ang_b, float *out_min_mm);

#ifdef __cplusplus
}
#endif
#endif

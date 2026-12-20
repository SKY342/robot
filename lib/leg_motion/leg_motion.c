/* ============================================================
 *  轮足腿部运动层（实现）
 *
 *  这个文件是 leg_control.c（调试页）里那套逻辑的「无 UI 版本」：
 *      - 读回实测 → 反算姿态
 *      - 逆解 + 碰撞判定 + 限位
 *      - 打包下发 + 等停 + 读回验证
 *
 *  区别：不含任何 printf 菜单交互、不含全局「当前选中腿」概念，
 *  所以可以直接被 BLE 指令层 / LQR 控制层调用。
 * ============================================================ */

#include "leg_motion.h"

#include <stdio.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "servo_bus.h"
#include "leg_cal.h"
#include "leg_ik.h"

/* 两条腿的舵机编号 */
static const uint8_t k_leg[2][2] = { { 1, 2 }, { 3, 4 } };

/* 每次动作给舵机多少毫秒走完（模式 1 的 T 字段） */
#define MOVE_T_MS     280
/* 下发后等多久再读回（走完 + 余量） */
#define SETTLE_MS     (MOVE_T_MS + 60)

/* 零位（腿角 0°）时的轮心 y，由正解精确算出（θ=0,0 → W.y = -68.080） */
#define BASE_Y        (-68.080f)

static leg_m_state_t s_state[2];
static bool          s_inited = false;

const char *leg_m_err_name(leg_m_ret_t r)
{
    switch (r) {
    case LEG_M_OK:            return "OK";
    case LEG_M_ERR_ARG:       return "参数非法";
    case LEG_M_ERR_READBACK:  return "读不回舵机位置";
    case LEG_M_ERR_IK:        return "目标不可达(逆解无解)";
    case LEG_M_ERR_CLAMP:     return "目标超出限位";
    case LEG_M_ERR_COLLISION: return "姿态会自撞";
    case LEG_M_ERR_CONTACT:   return "舵机无响应";
    case LEG_M_ERR_ABORT:     return "被急停中止";
    default:                  return "未知";
    }
}

static bool leg_ok(int leg)
{
    return (leg >= 0) && (leg < LEG_MOTION_LEGS);
}

/* ---------------- 内部：读回实测 ---------------- */

/* 读该腿两只舵机的实际 PWM，反算成 W / 角度。
 * 返回 false = 读不回或正解不成立。 */
static bool read_back(int leg, leg_pt_t *out_w, float *out_a, float *out_b)
{
    uint8_t id_a = k_leg[leg][0];
    uint8_t id_b = k_leg[leg][1];
    uint16_t pa = 0, pb = 0;

    if (servo_read_pos(id_a, &pa) != SERVO_OK) return false;
    if (servo_read_pos(id_b, &pb) != SERVO_OK) return false;

    float ra = leg_cal_pwm_to_degf(id_a, pa);
    float rb = leg_cal_pwm_to_degf(id_b, pb);

    leg_pt_t w;
    if (!leg_fk(ra, rb, &w)) return false;

    if (out_w) *out_w = w;
    if (out_a) *out_a = ra;
    if (out_b) *out_b = rb;
    return true;
}

/* 把实测姿态同步进内部缓存（保证「下一步 = 实际位置 ± 步长」） */
static bool resync(int leg)
{
    leg_pt_t w;
    float a = 0, b = 0;
    if (!read_back(leg, &w, &a, &b)) return false;

    s_state[leg].x = w.x;
    s_state[leg].y = w.y;
    s_state[leg].ang_a = a;
    s_state[leg].ang_b = b;
    s_state[leg].h_mm = leg_height_from_w(w);
    s_state[leg].valid = true;
    return true;
}

/* ---------------- 内部：执行 ---------------- */

/* 按角度驱动一条腿。这是所有动作的最终执行点。
 * check_collision / check_pwm 都在这里做。 */
static leg_m_ret_t apply_angles(int leg, float aa, float ab)
{
    uint8_t a = k_leg[leg][0];
    uint8_t b = k_leg[leg][1];

    /* 1) 碰撞判定 —— 唯一的姿态硬边界 */
    float margin = 0.0f;
    if (!leg_no_collision(aa, ab, &margin)) {
        return LEG_M_ERR_COLLISION;
    }

    /* 2) 角度 → PWM（内部会按 PWM 500~2500 量程夹）。
     *    先确认标定数据齐（零位/方向/上下限都有），否则 clamp_deg 会返回 0。 */
    bool ca = false, cb = false;
    uint16_t pa = leg_cal_clamp_deg(a, aa, &ca);
    uint16_t pb = leg_cal_clamp_deg(b, ab, &cb);
    if (pa == 0 || pb == 0) return LEG_M_ERR_ARG;

    /* 3) 打包同时下发（同腿两只必须同时，否则连杆别劲） */
    uint8_t  ids[2] = { a, b };
    uint16_t pws[2] = { pa, pb };
    servo_burst(ids, pws, 2, MOVE_T_MS);

    /* 4) 等动作走完 */
    vTaskDelay(pdMS_TO_TICKS(SETTLE_MS));

    /* 5) 读回验证；读得回就以实测为准，读不回就记命令值 */
    leg_pt_t rw;
    float ra = 0, rb = 0;
    if (read_back(leg, &rw, &ra, &rb)) {
        s_state[leg].x = rw.x;
        s_state[leg].y = rw.y;
        s_state[leg].ang_a = ra;
        s_state[leg].ang_b = rb;
        s_state[leg].h_mm = leg_height_from_w(rw);
        s_state[leg].valid = true;
    } else {
        s_state[leg].ang_a = aa;
        s_state[leg].ang_b = ab;
        s_state[leg].valid = false;
    }

    return LEG_M_OK;
}

/* 把 W 目标夹进粗兜底，再逆解并执行 */
static leg_m_ret_t apply_w(int leg, float x, float y)
{
    /* 粗兜底：明显离谱才拒绝 */
    float h = LEG_WHEEL_R - y;
    if (h < LEG_MOTION_H_MIN) h = LEG_MOTION_H_MIN;
    if (h > LEG_MOTION_H_MAX) h = LEG_MOTION_H_MAX;
    y = LEG_WHEEL_R - h;

    if (x >  LEG_MOTION_X_MAX) x =  LEG_MOTION_X_MAX;
    if (x < -LEG_MOTION_X_MAX) x = -LEG_MOTION_X_MAX;

    s_state[leg].x = x;
    s_state[leg].y = y;

    /* 逆解（传上次角度，挑最接近的分支，避免姿态突然翻跳） */
    leg_pt_t tgt = { x, y };
    float aa = 0, ab = 0;
    if (!leg_ik_from(tgt, s_state[leg].ang_a, s_state[leg].ang_b, &aa, &ab)) {
        return LEG_M_ERR_IK;
    }

    return apply_angles(leg, aa, ab);
}

/* ---------------- 公开 API ---------------- */

bool leg_motion_init(void)
{
    bool all = true;
    for (int i = 0; i < LEG_MOTION_LEGS; i++) {
        if (!resync(i)) {
            all = false;
            s_state[i].valid = false;
        }
    }
    s_inited = all;
    return all;
}

bool leg_motion_get(int leg, leg_m_state_t *out)
{
    if (!leg_ok(leg) || !out) return false;
    *out = s_state[leg];
    return s_state[leg].valid;
}

bool leg_motion_read(int leg, leg_m_state_t *out)
{
    if (!leg_ok(leg) || !out) return false;
    leg_pt_t w;
    float a = 0, b = 0;
    if (!read_back(leg, &w, &a, &b)) return false;

    s_state[leg].x = w.x;
    s_state[leg].y = w.y;
    s_state[leg].ang_a = a;
    s_state[leg].ang_b = b;
    s_state[leg].h_mm = leg_height_from_w(w);
    s_state[leg].valid = true;

    *out = s_state[leg];
    return true;
}

float leg_motion_height(int leg)
{
    if (!leg_ok(leg)) return -1.0f;
    return s_state[leg].valid ? s_state[leg].h_mm : -1.0f;
}

leg_m_ret_t leg_motion_set_height(float h_mm)
{
    if (h_mm < LEG_MOTION_H_MIN || h_mm > LEG_MOTION_H_MAX) return LEG_M_ERR_ARG;

    /* 两腿都从实测出发，再各自设到同一高度 */
    if (!resync(0) || !resync(1)) return LEG_M_ERR_READBACK;

    leg_m_ret_t r = apply_w(0, s_state[0].x, LEG_WHEEL_R - h_mm);
    if (r != LEG_M_OK) return r;

    return apply_w(1, s_state[1].x, LEG_WHEEL_R - h_mm);
}

leg_m_ret_t leg_motion_set_leg_height(int leg, float h_mm)
{
    if (!leg_ok(leg)) return LEG_M_ERR_ARG;
    if (h_mm < LEG_MOTION_H_MIN || h_mm > LEG_MOTION_H_MAX) return LEG_M_ERR_ARG;

    if (!resync(leg)) return LEG_M_ERR_READBACK;
    return apply_w(leg, s_state[leg].x, LEG_WHEEL_R - h_mm);
}

leg_m_ret_t leg_motion_set_leg_w(int leg, float x, float y)
{
    if (!leg_ok(leg)) return LEG_M_ERR_ARG;
    if (!resync(leg)) return LEG_M_ERR_READBACK;
    return apply_w(leg, x, y);
}

leg_m_ret_t leg_motion_set_leg_angles(int leg, float ang_a, float ang_b)
{
    if (!leg_ok(leg)) return LEG_M_ERR_ARG;
    /* 注意：这里**故意不 resync** —— 直接给角度本来就是要绕开 W 路径，
     * 而且竖直这种姿态 H 非单调，resync 后再逆解会回到错误分支。 */
    return apply_angles(leg, ang_a, ang_b);
}

leg_m_ret_t leg_motion_set_sym_angles(float ang)
{
    if (ang < LEG_MOTION_ANG_MIN || ang > LEG_MOTION_ANG_MAX) return LEG_M_ERR_ARG;

    leg_m_ret_t r = apply_angles(0, ang, ang);
    if (r != LEG_M_OK) return r;
    return apply_angles(1, ang, ang);
}

leg_m_ret_t leg_motion_center(void)
{
    /* 先读实测，只把 x 归 0，y 保持各自的值（不强制等高） */
    if (!resync(0) || !resync(1)) return LEG_M_ERR_READBACK;

    leg_m_ret_t r = apply_w(0, 0.0f, s_state[0].y);
    if (r != LEG_M_OK) return r;
    return apply_w(1, 0.0f, s_state[1].y);
}

leg_m_ret_t leg_motion_home(void)
{
    for (int i = 0; i < LEG_MOTION_LEGS; i++) {
        s_state[i].x = 0.0f;
        s_state[i].y = BASE_Y;
        s_state[i].h_mm = LEG_WHEEL_R - BASE_Y;
        s_state[i].valid = true;
    }
    leg_m_ret_t r = apply_w(0, 0.0f, BASE_Y);
    if (r != LEG_M_OK) return r;
    return apply_w(1, 0.0f, BASE_Y);
}

/* ============================================================
 *  跳跃（只动舵机，写死流程）—— 2026-12-02 第二版
 *
 *  用户描述的完整流程（这一版严格按它实现）：
 *    舵机回中 -> 腿最低 -> 切马达模式最快运动 -> 持续读角度直到竖直
 *      -> 暂停 -> **反向旋转回最低** -> 暂停 -> 四只切回舵机模式
 *
 *  物理过程：轮足腿收缩(蹲) → 瞬间旋转伸长(爆发) → 收回 → 停止
 *
 *  ★ 上一版的错误（导致卡死）：
 *    1. 只有「蹲→爆发→舵机模式回中位」，**漏掉了「反向旋转回最低」这一步**
 *    2. 用 {} 打包切 4 只模式 —— PMOD 要写 EEPROM，打包发不等于 4 只都生效
 *    3. 中间任何一步失败就直接 return，**跳过了「切回舵机模式」**，
 *       结果舵机留在马达模式 → 之后 wasd 的 P...T... 被当成「速度+时间」→ 一直转
 *
 *  ★ 本版的三条铁律：
 *    A. 逐只切模式 + 逐只回读确认（每只 450ms 等 EEPROM）
 *    B. 用 goto 保证**无论成败都切回模式 1**（finally 语义）
 *    C. 四只的马达模式号**必须两两相反**（同腿两只反向），否则连杆别劲
 *
 *  ★ 关于「同侧舵机方向相反」：
 *    同一条腿的两只舵机装在镜像位置，要让两条小腿同时伸出，
 *    它们的旋转方向在电机坐标系里必然相反。
 *    leg_cal 里 dir 已经记录了这件事（1号=-1，2/3/4号=+1），
 *    所以「让角度 θ 增大」时，每只的目标 PWM 方向由 dir 决定。
 *    马达模式的**方向由模式号**决定（5/7=顺、6/8=逆），与 PWM 大小无关，
 *    因此模式号必须按 dir 分组给。
 * ============================================================ */

/* 三个跳跃姿态（对称角度，四只舵机都给同一个值） */
#define J_DOWN_DEG    (-57.0f)     /* 蹲到最低（腿收缩），H≈73.6mm */
#define J_MID_DEG       0.0f       /* 中位（零位），H≈95.6mm */
#define J_UP_DEG      (101.0f)     /* 爆发到竖直（腿伸长），H≈180mm */

/* PRAD 轮询超时（马达模式下舵机响应优先级低，给短超时反而读不到） */
#define J_POLL_TMO_MS   12





/* 马达模式爆发：**固定时长旋转**（不读位置）
 *
 * ★★ 2026-12-02 实测结论（用户亲自测的）★★
 *   1. speed=300 时，1 秒转 135~150°（取 142°/s）
 *   2. **马达模式读不出位置** —— PRAD 在 5/6/7/8 下不更新，读位判据彻底不可用
 *   3. **PDST 急停有效** —— 这是唯一可靠的停止手段
 *
 * 所以设计改成：
 *   · 不读 PRAD，不判"到位"
 *   · 用**固定时长**旋转，到点立刻 PDST 停
 *   · T 字段只当安全上限（1 秒/1 圈），真正停靠的是 PDST
 *
 * 为什么不用「T=秒数」靠舵机自己停：
 *   T 的最小粒度不确定，且停下来的位置不可控；
 *   主动 PDST 至少能保证「转的时长」是我们要的那个值。
 *
 * 角速度换算（由 speed=300 → 142°/s 线性外推）：
 *   speed 300 → 142°/s    500 → 237°/s    700 → 331°/s
 *   800 → 379°/s          900 → 426°/s   1000 → 473°/s（全速）
 *
 * ⚠ 这是**线性外推**，全速可能更快。首版故意给保守时长（宁可转少），
 *   确认方向正确后再逐步加长。转多了会撞机械限位（马达模式不看 PSMI/PSMX）。
 */
/* 全速 PWM（1500 + 1000） */
#define J_BURST_PWM     2500
/* 马达模式的 T 字段（秒）。给 1 秒 = 让舵机**全力跑满这段**，不是限速慢走。
 * 真正停靠的是下面的截断时间 + 批量 PDPT。 */
#define J_MOTOR_T_MS    1

/* 截断时间：发完起转指令后多久强制批量暂停。
 * 由实测 speed=300 → 142°/s 线性外推，全速约 473°/s：
 *   350ms ≈ 166°，目标 -57→+101 需 158°（334ms）—— 很接近。
 * ⚠ 之前给 450ms 会转 213°（终点 156°），**会顶到机械限位**，
 *   堵转后位置读数失准，导致后续全部动作错位。所以必须在 350 附近。 */
#define J_BURST_MS      350

/* ============================================================
 *  跳跃（一气呵成版，2026-12-02 第三版）
 *
 *  用户的明确要求：
 *    「直接不读了，回到最低腿高就行。然后改模式，跳跃，截断，回程一气呵成。
 *      时间改为 350ms。上电自检指令也需要合并，不需要回读状态。」
 *
 *  所以本版的核心原则：
 *    ★ **全程不读位置、不读模式** —— 实测读回经常完全失败，
 *      依赖读回只会让流程卡在"未知"状态（这正是前几版跳不起来的原因）。
 *    ★ 所有动作都由「绝对角度指令」和「定时」驱动，是可预测的。
 *    ★ 所有指令都用 {} 批量下发，四只严格同步。
 *
 *  流程（5 段，无分支、无判断）：
 *    000ms  ① 批量绝对角度 → 中位 0°（舵机模式）
 *          ② 批量绝对角度 → 最低 -57°（舵机模式，蓄力）
 *          ③ 批量 PMOD 切马达模式，等 500ms 让 EEPROM 写完
 *          ④ 批量起转 T=1 秒，350ms 后批量 PDPT 截断
 *          ⑤ 批量切反向模式，起转，350ms 后批量 PDPT 截断
 *          ⑥ 批量 PDST 停，批量 PMOD1 切回舵机模式，等 500ms
 *          ⑦ 批量绝对角度 → 中位 0°（把位置摆正，结束）
 *
 *  总计约 0.5 + 0.7 + 0.5 + 0.35 + 0.5 + 0.35 + 0.1 + 0.5 + 0.5 ≈ 4 秒
 * ============================================================ */

/* 把四只摆到同一角度（舵机模式，绝对位置）。
 * 不读回，只发指令 + 等走完。 */
/* ★ v2 (C5)：跳跃中止标志。由 leg_motion_jump_abort() 置位，
 *   各阶段边界、以及可变延时里都会检查。 */
static volatile bool s_jump_abort = false;

void leg_motion_jump_abort(void)
{
    s_jump_abort = true;
}

/* 可被急停打断的延时：每 10ms 检查一次 abort。返回 true = 被中止 */
static bool jump_wait(uint16_t ms)
{
    uint16_t i;
    for (i = 0; i < ms; i = (uint16_t)(i + 10u)) {
        if (s_jump_abort) return true;
        uint16_t chunk = (uint16_t)((ms - i < 10u) ? (ms - i) : 10u);
        vTaskDelay(pdMS_TO_TICKS(chunk));
    }
    return s_jump_abort;
}

static void jump_goto_sym_fast(float deg, uint16_t t_ms)
{
    bool ignored = false;
    uint16_t p1 = leg_cal_clamp_deg(1, deg, &ignored);
    uint16_t p2 = leg_cal_clamp_deg(2, deg, &ignored);
    uint16_t p3 = leg_cal_clamp_deg(3, deg, &ignored);
    uint16_t p4 = leg_cal_clamp_deg(4, deg, &ignored);
    if (p1 == 0 || p2 == 0 || p3 == 0 || p4 == 0) {
        printf("  [!] 标定数据不全，跳过角度 %.0f°\n", deg);
        return;
    }

    char cmd[160];
    snprintf(cmd, sizeof(cmd),
             "{G0000#001P%04uT%04u!#002P%04uT%04u!#003P%04uT%04u!#004P%04uT%04u!}",
             (unsigned)p1, (unsigned)t_ms, (unsigned)p2, (unsigned)t_ms,
             (unsigned)p3, (unsigned)t_ms, (unsigned)p4, (unsigned)t_ms);
    servo_send_raw(cmd);

    (void)jump_wait((uint16_t)(t_ms + 100));
}

/* 切四只马达模式（正向或反向）。
 *
 * ★★ 2026-12-02 关键修正：**PMOD 不能用 {} 打包** ★★
 *
 * 证据：用户实测同一次跳跃里
 *   · 舵机模式的 {G0000#001P..T..}  → 生效（回中位、蹲下都执行了）
 *   · 马达模式的 {G0000#001P2500..} → **不生效**（腿完全不动）
 * 而之前单只（不打包）测 speed=300 是能转的。
 * 所以结论：手册说的"可叠加"不覆盖所有指令类型，
 * **PMOD（写 EEPROM）和马达模式速度指令必须逐只发**。
 *
 * 逐只发虽然会有几毫秒的偏差，但对 350ms 的爆发来说完全可接受
 * （相比"完全不转"，几毫秒偏差根本不是问题）。 */
static void jump_set_dir(bool reverse)
{
    uint8_t modes[4];
    for (int i = 0; i < 4; i++) {
        leg_cal_t c;
        leg_cal_load((uint8_t)(i + 1), &c);
        bool cw = (c.dir > 0);
        if (reverse) cw = !cw;
        modes[i] = cw ? SERVO_MOTOR_CW_TURNS : SERVO_MOTOR_CCW_TURNS;
        printf("        %d号 dir=%+d -> 模式 %u(%s)\n",
               i + 1, (int)c.dir, (unsigned)modes[i], cw ? "顺" : "逆");
    }

    /* 逐只发 PMOD（不打包） */
    for (uint8_t id = 1; id <= 4; id++) {
        char cmd[24];
        snprintf(cmd, sizeof(cmd), "#%03uPMOD%u!", (unsigned)id, (unsigned)modes[id - 1]);
        servo_send_raw(cmd);
        vTaskDelay(pdMS_TO_TICKS(30));      /* 给总线一点间隔 */
    }

    /* 等 EEPROM 写完。这段时间内不要发任何指令 */
    (void)jump_wait(800);
    printf("        四只模式已切换完毕（逐只发，等 800ms）\n");
}



/* 全速冲一段，到 cut_ms 立刻停。不读位置。
 *
 * ★ 马达模式的速度指令也**逐只发**（理由同 jump_set_dir：
 *   {} 打包在马达模式下实测不生效）。
 *
 * ★ 起转用 T=1 秒，让它全力跑满，靠 cut_ms 处的 PDPT 截断。
 *   PDPT 是「暂停」指令，批量/逐只都可以（它不写 EEPROM）。 */
static void jump_burst(uint16_t cut_ms)
{
    /* 逐只起转：全速 + T=1 秒 */
    for (uint8_t id = 1; id <= 4; id++) {
        char cmd[24];
        snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!",
                 (unsigned)id, (unsigned)J_BURST_PWM, (unsigned)J_MOTOR_T_MS);
        servo_send_raw(cmd);
        vTaskDelay(pdMS_TO_TICKS(5));       /* 极小间隔，基本同时起转 */
    }

    /* 精准等 cut_ms（esp_timer 轮询，微秒精度） */
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < (int64_t)cut_ms * 1000) {
        if (s_jump_abort) break;     /* ★ v2 (C5) 急停：立刻停下 */
        vTaskDelay(1);
    }
    int64_t actual = (esp_timer_get_time() - t0) / 1000;

    /* 批量暂停（PDPT 不写 EEPROM，可以批量） */
    servo_pause_all();

    printf("        全速 %lld ms（T=%u 秒，截断 %u ms）\n",
           (long long)actual, (unsigned)J_MOTOR_T_MS, (unsigned)cut_ms);
    vTaskDelay(pdMS_TO_TICKS(40));

    /* 诊断：读一下是否真的转了（读不到不影响流程） */
    printf("        转后位置：");
    bool any = false;
    for (uint8_t id = 1; id <= 4; id++) {
        uint16_t pv = 0;
        if (servo_read_pos(id, &pv) == SERVO_OK) {
            printf(" %u=%u", (unsigned)id, (unsigned)pv);
            any = true;
        } else {
            printf(" %u=?", (unsigned)id);
        }
    }
    if (!any) printf(" （全读不到，无法确认是否转动）");
    printf("\n");
}



/* 一条 {} 切回舵机模式 1，然后恢复力矩。
 *
 * ★ 为什么等 800ms 而不是 500ms：
 *   PMOD 写 EEPROM 比预想慢，500ms 时舵机可能还没准备好接受
 *   后面的 P...T... 定位指令 —— 那正是"回中位没生效"的原因之一。
 *
 * ★ 为什么不用 PDST：
 *   PDST = 停止 + **松力矩**。腿会因重力下垂约 10mm，
 *   之后 PULR 只是"按当前位置锁力矩"，把下垂位置锁死了。
 *   改成全程 PDPT（保力矩暂停），腿不会掉。 */
static void jump_back_to_servo_mode(void)
{
    /* 先 PDPT 保力矩，防止松力矩瞬间掉落 */
    servo_pause_all();
    vTaskDelay(pdMS_TO_TICKS(60));

    /* 批量切回舵机模式 1 */
    char cmd[128];
    int off = snprintf(cmd, sizeof(cmd), "{G0000");
    for (uint8_t id = 1; id <= 4; id++) {
        off += snprintf(cmd + off, sizeof(cmd) - (size_t)off,
                        "#%03uPMOD1!", (unsigned)id);
    }
    snprintf(cmd + off, sizeof(cmd) - (size_t)off, "}");
    servo_send_raw(cmd);

    /* 等 EEPROM 写完（给足 800ms） */
    vTaskDelay(pdMS_TO_TICKS(800));

    /* 批量恢复力矩（此时舵机已在模式1，位置由内部保持） */
    servo_relock_all();
    vTaskDelay(pdMS_TO_TICKS(100));
    printf("        已切回舵机模式 1 并恢复力矩\n");
}



leg_m_ret_t leg_motion_jump(void)
{
    printf("  跳跃开始（不读位置，全程批量指令）\n");

    s_jump_abort = false;      /* ★ v2 (C5)：每次开跳先清掉上次的中止标志 */

    /* ① 回到中位（起点明确） */
    printf("  [1/5] 回中位 %.0f°\n", J_MID_DEG);
    jump_goto_sym_fast(J_MID_DEG, 450);
    if (s_jump_abort) goto aborted;

    /* ② 蹲到最低（蓄力） */
    printf("  [2/5] 蹲到最低 %.0f°（腿收缩）\n", J_DOWN_DEG);
    jump_goto_sym_fast(J_DOWN_DEG, 600);
    if (s_jump_abort) goto aborted;

    /* ③ 切马达模式 */
    printf("  [3/5] 切马达模式（正向）\n");
    jump_set_dir(false);
    if (s_jump_abort) goto aborted;

    /* ④ 爆发 + 截断 */
    printf("  [4/5] 爆发 %u ms\n", (unsigned)J_BURST_MS);
    jump_burst(J_BURST_MS);
    if (s_jump_abort) goto aborted;
    if (s_jump_abort) goto aborted;

    /* ⑤ 反向切模式 + 回程 + 截断 */
    printf("  [5/5] 反向回程 %u ms\n", (unsigned)J_BURST_MS);
    jump_set_dir(true);
    if (s_jump_abort) goto aborted;
    jump_burst(J_BURST_MS);

    /* ⑥ 切回舵机模式 + 恢复力矩（不 PDST，避免松力矩掉落） */
    printf("  [6/7] 切回舵机模式\n");
    jump_back_to_servo_mode();
    if (s_jump_abort) goto aborted;

    /* ⑦ 最后把位置摆回中位（此时已在舵机模式，绝对角度可靠）
     * 用 800ms 走完 + 等 1000ms，给足时间 */
    printf("  [7/7] 回中位 %.0f°（T=800ms）\n", J_MID_DEG);
    jump_goto_sym_fast(J_MID_DEG, 800);
    if (s_jump_abort) goto aborted;
    vTaskDelay(pdMS_TO_TICKS(200));

    /* 诊断：读一次最终位置（读不到只提示，不阻断） */
    printf("  最终位置：");
    {
        bool any = false;
        for (uint8_t id = 1; id <= 4; id++) {
            uint16_t pv = 0;
            if (servo_read_pos(id, &pv) == SERVO_OK) {
                printf(" %u号=%u", (unsigned)id, (unsigned)pv);
                any = true;
            } else {
                printf(" %u号=?", (unsigned)id);
            }
        }
        printf("%s\n", any ? "" : "  （全读不到）");
    }

    /* 更新缓存（读不到就用不到，尽力而为） */
    resync(0);
    resync(1);

    printf("  跳跃结束\n");
    return LEG_M_OK;

aborted:
    /* ★ v2 (C5)：被 S 急停中止 —— 立刻 PDPT 保力矩停下，再切回舵机模式 1 */
    printf("  [!] 跳跃被急停中止（S）\n");
    servo_pause_all();
    vTaskDelay(pdMS_TO_TICKS(50));
    jump_back_to_servo_mode();
    printf("  已中止并切回舵机模式 1\n");
    return LEG_M_ERR_ABORT;
}

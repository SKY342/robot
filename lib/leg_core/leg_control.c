/* ============================================================
 *  [9] 四舵机完全控制（闭环版 2026-12-01）
 *
 *  按键设计（用户指定）：
 *    w / s   车身抬高 / 降低（改目标轮心高度，正解）
 *    a / d   轮心左右偏移（正解）
 *    q / e   切换操作哪条腿（q = 1、2 号；e = 3、4 号）
 *    x / y   直接指定轮心坐标（逆解）
 *    1~6     换步长
 *    一次性功能：g 同步腿高+回中 / m 回零位 / c 修正 / p 重印状态
 *
 *  ★ 2026-12-01 两次事故后改成闭环：
 *    1) 角度约定在 leg_ik 和 leg_cal 之间是反的 → 逆解出来的角度全部镜像错位
 *       （目标 H=90，实际跑到 H=101）。已修 leg_ik。
 *    2) 开环 + 被夹角度写回缓存 → 越推越偏直到卡死。现在：
 *       - 进场先读四只舵机实际位置，不发任何动作指令
 *       - 每次动作前先 resync 到实测位置，再叠加步长
 *       - 显示同时给出「目标」和「实测」，误差一眼能看出来
 * ============================================================ */

#include "leg_core.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "servo_bus.h"
#include "console_io.h"
#include "leg_cal.h"
#include "leg_ik.h"
#include "leg_motion.h"

/* 两条腿的舵机编号 */
static const uint8_t k_leg[2][2] = { { 1, 2 }, { 3, 4 } };

/* 目标状态：每条腿的轮心位置（mm），以及当前腿角缓存 */
typedef struct {
    leg_pt_t w;        /* 目标轮心位置 */
    float    ang_a;    /* 当前腿角（正解缓存） */
    float    ang_b;
    bool     valid;    /* 目标是否有效（逆解成功过） */
} leg_state_t;

static leg_state_t s_leg[2];

/* 零位（腿角 0°）时的轮心 y —— 由正解精确算出（θA=θB=0 → W.y = −68.080）。
 * 和机械零位 PWM 无关：那只影响舵机怎么走，不影响几何。 */
#define BASE_Y  (-68.080f)

/* ---- 工作区（2026-12-02：软件限位解除，这里只放极粗的兜底）----
 *
 * 腿角约定：正 = 腿**向下伸**，负 = 腿**向上收**。
 *
 * ★ 上一版在这里卡了 H ≥ 73.5 / ≤ 170，是**卡错对象**：
 *   H(θ) 对腿角是非单调的 ——
 *     θ = −55° → H = 73.15mm（全局最低）
 *     θ = −90° → H = 77.68mm  ←「大腿完全竖直」在这里，H 反而更高
 *     θ =   0° → H = 100.58mm（零位，R=32.5）
 *     θ = 101° → H = 179.44mm（最高）
 *     θ = 135° → H = 167.56mm（伸过头又降）
 *   所以「按 s 一直降」永远到不了竖直：走到 θ≈−55° 就撞上 H 极小值，
 *   再往下的目标无解。**要竖直必须直接给角度**，用 [9] 页新增的 v / t 键。
 *
 * 现在这里只做「明显离谱才拒绝」的粗兜底，真正的边界是：
 *   leg_no_collision()（碰撞）+ leg_cal_clamp_deg()（PWM 500~2500 量程）。 */
#define WS_H_MIN   60.0f     /* 粗兜底，正常到不了 */
#define WS_H_MAX  200.0f
#define WS_X_SOFT_LIMIT   140.0f

/* 每次动作给舵机多少毫秒走完（模式 1 的 T 字段）。
 * 2026-12-02 用户反馈「5mm 一步太慢」，从 500 降到 280。
 * 不一味求快的原因：T 太小舵机会「追不上」而来回找，反而更慢更抖。
 * 还嫌慢可继续调低（200/160），但要观察是否到位不足。 */
#define MOVE_T_MS   280

/* 步长档位（mm） */
static const int k_step_tab[] = { 1, 2, 5, 10, 20, 40 };
#define STEP_N ((int)(sizeof(k_step_tab) / sizeof(k_step_tab[0])))

static int  s_step_idx = 2;         /* 默认 5mm */
static int  s_cur_leg  = 0;         /* 0 = 腿1(1,2)，1 = 腿2(3,4) */

static int step_mm(void) { return k_step_tab[s_step_idx]; }

/* ---------------- 闭环：读回实测姿态 ---------------- */

/* 读四只舵机的实际 PWM 并反算成当前 W / 腿角。
 * 为什么要这个：绝对目标 —— 绝对角度 —— 绝对 PWM 的开环链路，
 * 一旦「模型以为的」和「实际停在的」不一样，就会往一个做不到的位置硬推，
 * 两只舵机互顶 → 堵转。必须在每次动作前从实际位置出发。
 *
 * 返回 false = 有舵机读不回来（那就退回用缓存，但会打警告）。 */
static bool readback_leg(int lid, leg_pt_t *out_w, float *out_a, float *out_b, bool quiet)
{
    uint8_t id_a = k_leg[lid][0], id_b = k_leg[lid][1];
    uint16_t pa = 0, pb = 0;

    bool ok_a = (servo_read_pos(id_a, &pa) == SERVO_OK);
    bool ok_b = (servo_read_pos(id_b, &pb) == SERVO_OK);

    if (!ok_a || !ok_b) {
        if (!quiet) {
            printf("  [!] 腿%d 读回失败（%u号%s %u号%s），本次沿用缓存姿态\n",
                   lid + 1, (unsigned)id_a, ok_a ? "OK" : "×",
                   (unsigned)id_b, ok_b ? "OK" : "×");
        }
        return false;
    }

    float ra = leg_cal_pwm_to_degf(id_a, pa);
    float rb = leg_cal_pwm_to_degf(id_b, pb);

    leg_pt_t w;
    if (!leg_fk(ra, rb, &w)) {
        if (!quiet) {
            printf("  [!] 腿%d 实测角度(%u→%.1f°, %u→%.1f°) 正解不成立，读回作废\n",
                   lid + 1, (unsigned)id_a, ra, (unsigned)id_b, rb);
        }
        return false;
    }

    if (out_w) *out_w = w;
    if (out_a) *out_a = ra;
    if (out_b) *out_b = rb;
    return true;
}

/* 把「读回来的实测 W」同步进目标缓存 —— 保证「下一步 = 实际位置 ± 步长」。 */
static bool resync_leg(int lid)
{
    leg_pt_t w;
    float ra = 0, rb = 0;
    if (!readback_leg(lid, &w, &ra, &rb, false)) return false;

    float dx = w.x - s_leg[lid].w.x;
    float dy = w.y - s_leg[lid].w.y;

    s_leg[lid].w = w;
    s_leg[lid].ang_a = ra;
    s_leg[lid].ang_b = rb;
    s_leg[lid].valid = true;

    printf("  腿%d 实测复位：W(%.1f, %.1f) H=%.1fmm  ang(%.1f, %.1f)  （目标偏差 %+.1f/%+.1fmm）\n",
           lid + 1, w.x, w.y, leg_height_from_w(w), ra, rb, dx, dy);
    return true;
}

/* 把目标 W 夹进粗兜底范围（真正的边界还是碰撞 + 角度限位）。
 * 返回 true = 被夹过，调用方要提示用户"到头了"。 */
static bool clamp_target(leg_pt_t *w)
{
    bool hit = false;

    /* 高度：H = R − w.y，H 越高 w.y 越负 */
    float h = LEG_WHEEL_R - w->y;
    if (h < WS_H_MIN) { h = WS_H_MIN; hit = true; }
    if (h > WS_H_MAX) { h = WS_H_MAX; hit = true; }
    w->y = LEG_WHEEL_R - h;

    if (w->x >  WS_X_SOFT_LIMIT) { w->x =  WS_X_SOFT_LIMIT; hit = true; }
    if (w->x < -WS_X_SOFT_LIMIT) { w->x = -WS_X_SOFT_LIMIT; hit = true; }

    return hit;
}

/* ---------------- 执行：把某条腿的目标轮心送到舵机 ---------------- */

static bool apply_leg(int lid)
{
    uint8_t a = k_leg[lid][0];
    uint8_t b = k_leg[lid][1];

    if (clamp_target(&s_leg[lid].w)) {
        printf("  [!] 腿%d 目标已到头，夹到 W(%.1f, %.1f) H=%.1fmm\n",
               lid + 1, s_leg[lid].w.x, s_leg[lid].w.y,
               leg_height_from_w(s_leg[lid].w));
    }

    float aa = 0, ab = 0;
    /* 传上一次的角度，逆解会挑「最接近上次」的分支，避免姿态突然翻跳 */
    if (!leg_ik_from(s_leg[lid].w, s_leg[lid].ang_a, s_leg[lid].ang_b, &aa, &ab)) {
        printf("  [!] 腿%d 逆解失败：目标 (%.1f, %.1f) 在可达范围外\n",
               lid + 1, s_leg[lid].w.x, s_leg[lid].w.y);
        return false;
    }

    /* 干涉检测：大腿A↔小腿B、小腿A↔大腿B。
     * 撞了就拒绝执行，不硬转 —— 撞一次可能崩齿。 */
    float margin = 0.0f;
    if (!leg_no_collision(aa, ab, &margin)) {
        printf("  [!] 腿%d 姿态会自撞（间隙 %.1fmm，需 ≥0），拒绝执行\n",
               lid + 1, margin);
        return false;
    }

    /* 用**角度**夹限位，而不是先算 PWM 再夹 PWM。 */
    bool ca = false, cb = false;
    uint16_t pa = leg_cal_clamp_deg(a, aa, &ca);
    uint16_t pb = leg_cal_clamp_deg(b, ab, &cb);

    if (pa == 0 || pb == 0) {
        printf("  [!] 腿%d 的标定数据不全，先去 [8] 腿部标定页补齐\n", lid + 1);
        return false;
    }

    /* ★★★ 2026-12-01 关键修复 ★★★
     * 被限位夹住 = 这个目标姿态根本做不出来。
     *
     * 旧代码夹住之后**把夹过的角度写回 s_leg 缓存**，然后照样下发指令。
     * 后果：目标 W 还停在够不着的地方，下一步从「被夹坏的角度」继续逆解，
     * 越推越偏，最后卡在极限反复夹（表现就是"按 wasd 卡死"）。
     *
     * 正确做法：夹住就判失败、让调用方回滚目标，**绝不写回缓存**。 */
    if (ca || cb) {
        printf("  [!] 腿%d 目标超出限位（%s%s），本次不执行\n",
               lid + 1, ca ? "A 侧超限 " : "", cb ? "B 侧超限" : "");
        return false;
    }

    /* 同腿两只必须打包同时下发，否则连杆别劲 */
    uint8_t  ids[2] = { a, b };
    uint16_t pws[2] = { pa, pb };
    servo_burst(ids, pws, 2, MOVE_T_MS);

    /* 下发后把目标角度记进缓存（这只是「命令值」，真值以读回为准） */
    s_leg[lid].valid = true;
    s_leg[lid].ang_a = aa;
    s_leg[lid].ang_b = ab;

    printf("  腿%d  命令 W(%.1f, %.1f) H=%.1fmm -> ang(%.1f, %.1f) PWM(%u, %u)\n",
           lid + 1, s_leg[lid].w.x, s_leg[lid].w.y,
           leg_height_from_w(s_leg[lid].w),
           aa, ab, (unsigned)pa, (unsigned)pb);

    /* ★ 等动作走完再读回：既确认真的到位，又保证下一次读到的不是「半路」。
     *   不等的话，快速连按会读到中途位置，然后从「半路」出发再叠加，
     *   越按越滞后 —— 这也是旧版卡死的成因之一。 */
    vTaskDelay(pdMS_TO_TICKS(MOVE_T_MS + 60));

    leg_pt_t rw;
    float ra = 0, rb = 0;
    if (readback_leg(lid, &rw, &ra, &rb, true)) {
        float e = leg_height_from_w(rw) - leg_height_from_w(s_leg[lid].w);
        printf("        到位 H=%.1fmm  角(%.1f, %.1f)  与目标差 %+.1fmm\n",
               leg_height_from_w(rw), ra, rb, e);
    }
    return true;
}

/* ---------------- 按「角度」直接驱动（绕过 W 逆解） ---------------- */

/* 为什么需要：对称姿态下 H(θ) 非单调，靠「按 s 降车身」永远到不了 θ=−90°（竖直），
 * 因为 θ≈−55° 就是 H 的极小值，再降的目标无解。要走到竖直必须**直接给角度**。
 * 这里不走逆解、不夹工作区，只用 PWM 量程 + 碰撞判定这两道真实边界。 */
static bool apply_leg_angles(int lid, float aa, float ab)
{
    uint8_t a = k_leg[lid][0];
    uint8_t b = k_leg[lid][1];

    /* 碰撞判定（唯一的姿态硬边界） */
    float margin = 0.0f;
    if (!leg_no_collision(aa, ab, &margin)) {
        printf("  [!] 腿%d 角度(%.1f, %.1f) 会自撞（间隙 %.1fmm），拒绝\n",
               lid + 1, aa, ab, margin);
        return false;
    }

    /* PWM 量程夹紧（500~2500，这是硬边界，改不了） */
    bool ca = false, cb = false;
    uint16_t pa = leg_cal_clamp_deg(a, aa, &ca);
    uint16_t pb = leg_cal_clamp_deg(b, ab, &cb);

    if (pa == 0 || pb == 0) {
        printf("  [!] 腿%d 标定数据不全，先补零位\n", lid + 1);
        return false;
    }

    printf("  腿%d  角度(%.1f, %.1f) -> PWM(%u, %u)%s%s\n",
           lid + 1, aa, ab, (unsigned)pa, (unsigned)pb,
           ca ? "  [A 到 PWM 量程端点]" : "", cb ? "  [B 到 PWM 量程端点]" : "");

    uint8_t  ids[2] = { a, b };
    uint16_t pws[2] = { pa, pb };
    servo_burst(ids, pws, 2, MOVE_T_MS);
    vTaskDelay(pdMS_TO_TICKS(MOVE_T_MS + 60));

    /* 读回：同时更新 W 缓存，保证后续 wasd 从真实位置出发 */
    leg_pt_t rw;
    float ra = 0, rb = 0;
    if (readback_leg(lid, &rw, &ra, &rb, true)) {
        s_leg[lid].w = rw;
        s_leg[lid].ang_a = ra;
        s_leg[lid].ang_b = rb;
        s_leg[lid].valid = true;
        printf("        到位 角度(%.1f, %.1f)  W(%.1f, %.1f) H=%.1fmm\n",
               ra, rb, rw.x, rw.y, leg_height_from_w(rw));
    } else {
        s_leg[lid].ang_a = aa;
        s_leg[lid].ang_b = ab;
        s_leg[lid].valid = false;   /* W 不可信，下次 wasd 会先 resync */
    }
    return true;
}

/* 扫一条腿的两只舵机，各自单独能走到哪个角度（另两只固定 0°）
 * 只报告「PWM 量程」和「碰撞」这两道真实边界，不涉及任何软件角度限位。 */
static void scan_angle_limit(int lid)
{
    printf("\n  扫描腿%d（舵机 %u、%u）角度极限：\n",
           lid + 1, (unsigned)k_leg[lid][0], (unsigned)k_leg[lid][1]);
    printf("  （另一只固定 0°，逐步往外走，记录最后一个安全角度）\n");

    for (int i = 0; i < 2; i++) {
        uint8_t id = k_leg[lid][i];
        float last_ok = 0.0f, first_bad = 0.0f;
        bool  got_bad = false;

        for (float t = -140.0f; t <= 200.0f; t += 2.0f) {
            float aa = (i == 0) ? t : 0.0f;
            float ab = (i == 1) ? t : 0.0f;

            bool ca = false, cb = false;
            uint16_t pa = leg_cal_clamp_deg(k_leg[lid][0], aa, &ca);
            uint16_t pb = leg_cal_clamp_deg(k_leg[lid][1], ab, &cb);
            bool pwm_hit = (i == 0) ? ca : cb;
            if (pa == 0 || pb == 0) { printf("    [!] 标定不全\n"); return; }

            if (pwm_hit) {
                if (!got_bad) { first_bad = t; got_bad = true; }
                break;                       /* PWM 量程到顶，再往外没意义 */
            }

            float m = 0.0f;
            if (!leg_no_collision(aa, ab, &m)) {
                if (!got_bad) { first_bad = t; got_bad = true; }
                printf("    %u 号：走到 %+.1f° 安全；%+.1f° 开始撞（间隙 %.1fmm）\n",
                       (unsigned)id, last_ok, t, m);
                break;
            }
            last_ok = t;
        }

        if (!got_bad) {
            printf("    %u 号：扫到 %+.1f° 都没被挡（PWM 量程内还能继续）\n",
                   (unsigned)id, last_ok);
        } else if (first_bad == last_ok) {
            printf("    %u 号：从 %+.1f° 起就被挡\n", (unsigned)id, first_bad);
        }
    }
}

/* 两条腿一起送到各自目标 */
static void apply_both(void)
{
    apply_leg(0);
    apply_leg(1);
}

/* ---------------- 状态显示 ---------------- */

static void show_state(void)
{
    printf("\n  当前操作：腿%d（舵机 %u、%u）步骤 %dmm\n",
           s_cur_leg + 1,
           (unsigned)k_leg[s_cur_leg][0], (unsigned)k_leg[s_cur_leg][1],
           step_mm());

    for (int i = 0; i < 2; i++) {
        char mark = (i == s_cur_leg) ? '*' : ' ';
        if (!s_leg[i].valid) {
            printf("  %c 腿%d  目标未设定\n", mark, i + 1);
            continue;
        }

        /* 目标（这是缓存） */
        printf("  %c 腿%d  目标 W(%6.1f,%7.1f)  H=%6.1fmm  角(%6.1f,%6.1f)\n",
               mark, i + 1,
               s_leg[i].w.x, s_leg[i].w.y,
               leg_height_from_w(s_leg[i].w),
               s_leg[i].ang_a, s_leg[i].ang_b);

        /* 实测（每次显示都现读，能看到真实停在哪） */
        leg_pt_t rw;
        float ra = 0, rb = 0;
        if (readback_leg(i, &rw, &ra, &rb, true)) {
            float dh = leg_height_from_w(rw) - leg_height_from_w(s_leg[i].w);
            printf("      实测 W(%6.1f,%7.1f)  H=%6.1fmm  角(%6.1f,%6.1f)   误差 %+.1fmm\n",
                   rw.x, rw.y, leg_height_from_w(rw), ra, rb, dh);
        } else {
            printf("      实测 （读不到）\n");
        }
    }

    float dh = leg_height_from_w(s_leg[0].w) - leg_height_from_w(s_leg[1].w);
    float dx = s_leg[0].w.x - s_leg[1].w.x;
    printf("        两腿目标高度差 %+.1fmm   水平差 %+.1fmm\n", dh, dx);
}

/* ---------------- 一次性功能 ---------------- */

/* ★ 2026-12-02 改：g = 「轮毂回到两舵机轴中间」，**不强制两条腿等高**。
 *
 * 旧实现的错：把目标高度设成两腿的**平均值**，于是按 g 一定会把两条腿拉平。
 * 用户要的是「保持当前高度（或近似）的情况下，轮毂回到两舵机轴正中间」——
 * 两条腿是独立机构，各自高度可以不同，不该被强行对齐。
 *
 * 新实现：只把每只轮心的 x 归 0（回到垂直平分线），y 一律用**该腿自己的实测值**。
 *   - 两腿本来就等高 -> 高度完全不变
 *   - 两腿不等高     -> 各自保持自己高度，只对齐水平位置
 */
static void do_sync(void)
{
    /* 先读实测，否则是拿「没到位的目标」当基准 */
    resync_leg(0);
    resync_leg(1);

    float h0 = leg_height_from_w(s_leg[0].w);
    float h1 = leg_height_from_w(s_leg[1].w);

    for (int i = 0; i < 2; i++) {
        /* y 保持实测值不动，只把 x 归零 */
        s_leg[i].w.x = 0.0f;
        s_leg[i].valid = true;
    }

    printf("  -> 回中：轮心 x=0（两舵机轴正中间），高度各自保持（腿1 %.1f / 腿2 %.1f mm）\n",
           h0, h1);
    if (h0 > h1 + 0.5f || h1 > h0 + 0.5f) {
        printf("     （两腿差 %.1fmm，未强制拉平；要等高请按 m 回零位）\n",
               (h0 > h1) ? (h0 - h1) : (h1 - h0));
    }
    apply_both();
}

/* 回机械零位：所有腿角归 0 */
static void do_home(void)
{
    for (int i = 0; i < 2; i++) {
        s_leg[i].w.y = BASE_Y;
        s_leg[i].w.x = 0.0f;
        s_leg[i].valid = true;
    }
    printf("  -> 回零位（腿角 0°，H≈%.1fmm）\\n", leg_height_from_w(s_leg[0].w));
    apply_both();
}

/* 修正：给某只舵机加一个 PWM 偏移，补救调零偏差 */
static void do_trim(void)
{
    printf("\n  修正量用于补救调零偏移。给哪只舵机加修正？\\n");
    printf("  1~4 选舵机，a/d 加减，q 结束\\n");

    uint8_t sel = 0;
    for (;;) {
        if (sel) {
            printf("  当前 %u 号修正量 = %+d 步（约 %+.1f 度）\\n",
                   (unsigned)sel, (int)leg_cal_get_trim(sel),
                   (float)leg_cal_get_trim(sel) / LEG_PWM_PER_DEG);
            /* 立即生效：重发当前目标 */
            apply_both();
        }
        printf("按键 > ");

        char k;
        if (!console_read_key(&k, 3600000)) continue;

        if (k == 'q') { printf("  -> 修正结束\\n"); return; }
        if (k >= '1' && k <= '4') {
            sel = (uint8_t)(k - '0');
            printf("  -> 选中 %u 号\\n", (unsigned)sel);
            continue;
        }
        if (!sel) {
            printf("  先按 1~4 选舵机\\n");
            continue;
        }
        if (k == 'a' || k == 'd') {
            int16_t t = leg_cal_get_trim(sel);
            t += (k == 'd') ? 2 : -2;
            if (t > 100) t = 100;
            if (t < -100) t = -100;
            leg_cal_set_trim(sel, t);
            continue;
        }
        if (k == 'z') { leg_cal_set_trim(sel, 0); continue; }
    }
}

/* ---------------- 页面主循环 ---------------- */

void leg_page_control(void)
{
    printf("\n=== [9] 四舵机完全控制（闭环）===\n");
    printf("  w/s 车身抬高/降低   a/d 轮心左移/右移（每次先读实测，再叠一步）\n");
    printf("  q/e 切换腿（q=腿1[1,2]  e=腿2[3,4]）  1~6 换步长   x/y 输轮心坐标\n");
    printf("  v=两腿对称给角度（走到竖直用这个！）  t=当前腿分别给两个角度\n");
    printf("  u=扫描当前腿的角度极限  r=重读实测（不动）  j=执行跳跃\n");
    printf("  一次性：g=同步腿高+回中  m=回机械零位  c=修正  p=重印状态  0=退出\n");
    printf("  ★ 每次动作前都会先读回四只舵机的实际位置，不会盲推。\n");
    printf("  ★ 注意：H(θ) 非单调，按 s 降车身在 θ≈-55° 就到头；要到竖直请用 v 给 -90。\n\n");
    printf("  注意：w/s/a/d 只改当前这条腿；按 g（同步）会让两条腿一起动。\n");

    /* ★ 初始化：先读四只舵机的实际位置，把缓存对齐到「真实停在哪」，
     *   然后再动作。这一步是防卡死的核心 ——
     *   开环时缓存一旦和实际不一致，后面每一步都是在错误基准上叠加。 */
    printf("\n  正在读取四只舵机实际位置...\n");
    for (int i = 0; i < 2; i++) {
        s_leg[i].w.x = 0.0f;
        s_leg[i].w.y = BASE_Y;
        s_leg[i].ang_a = 0.0f;
        s_leg[i].ang_b = 0.0f;
        s_leg[i].valid = true;

        if (!resync_leg(i)) {
            printf("  [!] 腿%d 读不到实际位置，退出本页，先去 [8] 检查接线\n", i + 1);
            printf("  -> 退回主菜单\n");
            return;
        }
    }
    printf("  -> 已对齐到实际姿态，未发任何动作指令\n");
    show_state();

    for (;;) {
        printf("\n按键 > ");
        char k;
        if (!console_read_key(&k, 3600000)) continue;

        /* 退出用 0（用户指定）。console_read_key 会把大写转小写。 */
        if (k == '0') { printf("  -> 退回主菜单\n"); return; }

        /* 切腿 */
        if (k == 'q') { s_cur_leg = 0; show_state(); continue; }
        if (k == 'e') { s_cur_leg = 1; show_state(); continue; }

        /* 步长 */
        if (k >= '1' && k <= '6') {
            int idx = k - '1';
            if (idx < STEP_N) { s_step_idx = idx; }
            printf("  -> 步长 %dmm\n", step_mm());
            continue;
        }

        /* 正解：改目标轮心。
         * ★ 每次动作前先把目标复位到「实测位置」，再叠加这一次的步长。
         *   这样即使上一拍没走到位、或者被别劲吃掉了行程，
         *   也不会一路累积偏差把舵机推到极限。 */
        if (k == 'w' || k == 's' || k == 'a' || k == 'd') {
            int st = step_mm();

            if (!resync_leg(s_cur_leg)) {
                printf("  [!] 读不到实际位置，本次不动作（防止盲推）\n");
                show_state();
                continue;
            }

            /* w/s：车身抬高 / 降低。注意 w.y 是「轮心在舵机线下方的坐标」，
             * y 越负 = 轮心越低 = 腿伸得越长 = 车身越高。
             * 所以**车身抬高 = w.y 减小 = 腿伸直（角度变大）**。
             * 之前写反了（w 让 y 增大 = 车身降低），和直觉相反。 */
            if (k == 'w') s_leg[s_cur_leg].w.y -= st;     /* 车身抬高，腿伸长 */
            if (k == 's') s_leg[s_cur_leg].w.y += st;     /* 车身降低，腿收回 */
            if (k == 'a') s_leg[s_cur_leg].w.x -= st;     /* 轮心左移 */
            if (k == 'd') s_leg[s_cur_leg].w.x += st;     /* 轮心右移 */

            if (!apply_leg(s_cur_leg)) {
                /* 逆解失败就回滚 */
                if (k == 'w') s_leg[s_cur_leg].w.y += st;
                if (k == 's') s_leg[s_cur_leg].w.y -= st;
                if (k == 'a') s_leg[s_cur_leg].w.x += st;
                if (k == 'd') s_leg[s_cur_leg].w.x -= st;
            }
            show_state();
            continue;
        }

        /* 逆解：直接输坐标 */
        if (k == 'x' || k == 'y') {
            printf("\n  输入目标 %s（mm，负值可直接带负号）> ",
                   (k == 'x') ? "轮心水平偏移 X（0 = 垂直平分线）" : "轮心垂直位置 Y（约 -68 = 零位高度）");
            char line[24];
            if (!console_read_line(line, sizeof(line), 120000)) { printf("\n  超时\n"); continue; }

            float v = 0; bool got = false;
            if (sscanf(line, "%f", &v) == 1) got = true;
            if (!got) { printf("  [!] 看不懂 '%s'\n", line); continue; }

            float old = (k == 'x') ? s_leg[s_cur_leg].w.x : s_leg[s_cur_leg].w.y;
            if (k == 'x') s_leg[s_cur_leg].w.x = v;
            else          s_leg[s_cur_leg].w.y = v;

            if (!apply_leg(s_cur_leg)) {
                if (k == 'x') s_leg[s_cur_leg].w.x = old;
                else          s_leg[s_cur_leg].w.y = old;
            }
            show_state();
            continue;
        }

        /* 一次性功能
         * 注意：console_read_key 会把 CR/LF 过滤掉，所以「回车」收不到，
         * 同步用 'g' 触发。 */
        if (k == 'g') { do_sync(); show_state(); continue; }
        if (k == 'm') { do_home(); show_state(); continue; }
        if (k == 'c') { do_trim(); show_state(); continue; }
        if (k == 'p') { show_state(); continue; }

        /* ★ 新增：直接给角度 —— 这是走到「完全竖直」的唯一途径。
         * 因为 H(θ) 非单调，靠 wasd 降车身在 θ≈−55° 就到头了。 */
        if (k == 'v') {
            printf("\n  输入【两腿对称】腿角（度）：负=向上收(竖直≈-90)  正=向下伸  0=水平\n");
            printf("  （车身高 H = 27 - W.y，会自动算出来显示）> ");
            char line[24];
            if (!console_read_line(line, sizeof(line), 120000)) { printf("\n  超时\n"); continue; }
            float deg = 0.0f;
            if (sscanf(line, "%f", &deg) != 1) { printf("  [!] 看不懂 '%s'\n", line); continue; }

            printf("  -> 两腿都走到 %.1f°\n", deg);
            if (apply_leg_angles(0, deg, deg)) { apply_leg_angles(1, deg, deg); }
            show_state();
            continue;
        }

        if (k == 't') {
            printf("\n  输入【当前腿 %d】两个角度（两次输入，先 %u 号后 %u 号）；负=上收 正=下伸 > ",
                   s_cur_leg + 1,
                   (unsigned)k_leg[s_cur_leg][0], (unsigned)k_leg[s_cur_leg][1]);
            char line[24];
            float aa = 0, ab = 0;
            if (!console_read_line(line, sizeof(line), 120000)) { printf("\n  超时\n"); continue; }
            if (sscanf(line, "%f", &aa) != 1) { printf("  [!] 看不懂，取消\n"); continue; }
            printf("  第二个角度 > ");
            if (!console_read_line(line, sizeof(line), 120000)) { printf("\n  超时\n"); continue; }
            if (sscanf(line, "%f", &ab) != 1) { printf("  [!] 看不懂，取消\n"); continue; }

            apply_leg_angles(s_cur_leg, aa, ab);
            show_state();
            continue;
        }

        if (k == 'u') {
            scan_angle_limit(s_cur_leg);
            continue;
        }

        if (k == 'r') {
            printf("  -> 重新读取实测（不动）\n");
            resync_leg(0);
            resync_leg(1);
            show_state();
            continue;
        }

        /* ★ 跳跃测试：直接调 leg_motion 的跳跃流程
         *   蹲最低(-57°) -> 马达模式爆发到最高(+101°) -> 回中位(0°)
         *   全程四只同步，轮毂恒在中位。 */
        if (k == 'j') {
            printf("\n  >>> 执行跳跃：蹲−57° → 爆发马达模式 → +101° → 回中位\n");
            printf("  预计 4~6 秒，请扶稳/抬离地面\n");

            leg_m_ret_t r = leg_motion_jump();
            printf("  <<< 跳跃结束：%s\n", leg_m_err_name(r));

            /* 跳跃后重新对齐缓存 */
            resync_leg(0);
            resync_leg(1);
            show_state();
            continue;
        }

        printf("  [!] 只认 w/s/a/d q/e x/y 1~6 g m c p v t u r j 0，你按的是 '%c'\n", k);
    }
}

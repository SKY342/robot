#include "leg_ik.h"

#include <math.h>

#define AX (-(LEG_MOUNT_D) / 2.0f)
#define BX ( (LEG_MOUNT_D) / 2.0f)

#define DEG2RAD(d) ((d) * 3.14159265358979f / 180.0f)
#define RAD2DEG(r) ((r) * 180.0f / 3.14159265358979f)

static int circ_intersect(float c0x, float c0y, float r0,
                          float c1x, float c1y, float r1,
                          leg_pt_t *o0, leg_pt_t *o1)
{
    float dx = c1x - c0x;
    float dy = c1y - c0y;
    float d  = sqrtf(dx * dx + dy * dy);

    if (d < 1e-6f) return 0;
    if (d > r0 + r1 - 1e-4f) return 0;
    if (d < fabsf(r0 - r1) + 1e-4f) return 0;

    float a  = (r0 * r0 - r1 * r1 + d * d) / (2.0f * d);
    float h2 = r0 * r0 - a * a;
    if (h2 < 0.0f) h2 = 0.0f;
    float h = sqrtf(h2);

    float mx = c0x + a * dx / d;
    float my = c0y + a * dy / d;
    float rx = -dy / d;
    float ry =  dx / d;

    o0->x = mx + h * rx;  o0->y = my + h * ry;
    o1->x = mx - h * rx;  o1->y = my - h * ry;
    return (h > 1e-5f) ? 2 : 1;
}

/* ★ 2026-12-01 修符号：本文件原来用「正 = 腿变高」，和 leg_cal /
 *   leg_no_collision 的「正 = 腿变低(向下伸)」是反的，导致逆解出来的
 *   绝对角度全部镜像错位（实测：目标 H=90 实际跑到 H=101）。
 *   现在统一为「正 = 腿变低」，与全工程一致。
 *
 *   tA = 180 + ang_a （大腿 A 从舵机轴指向末端的方位角）
 *   tB = -ang_b     （大腿 B 镜像）
 *   ang = 0  → tA=180(向左水平)、tB=0(向右水平) → 轮心 y = -68.08，H = 100.58（R=32.5） */
bool leg_fk(float ang_a, float ang_b, leg_pt_t *w)
{
    if (!w) return false;

    float tA = DEG2RAD(180.0f + ang_a);
    float tB = DEG2RAD(-ang_b);

    float pax = AX + LEG_THIGH * cosf(tA);
    float pay =      LEG_THIGH * sinf(tA);
    float pbx = BX + LEG_THIGH * cosf(tB);
    float pby =      LEG_THIGH * sinf(tB);

    leg_pt_t u0, u1;
    int n = circ_intersect(pax, pay, LEG_SHANK, pbx, pby, LEG_SHANK, &u0, &u1);
    if (n == 0) return false;

    if (n == 2 && u0.y < u1.y) *w = u0; else *w = (n == 2 ? u1 : u0);
    return true;
}

/* 逆解：把 4 个分支组合全枚举，用 FK 验证后再挑「与上一次姿态最接近」的解。
 *
 * 为什么不能只取一个分支：每个枢轴有两个解，4 个组合里只有一部分
 * 和 FK 的取解一致（FK 固定取轮心在下方的那个）。早期版本只取
 * 「A 末端在左 / B 末端在右」，把劈叉和大幅伸展的姿态全砍掉了 ——
 * 实测工作区从 ±75mm 缩到 ±40mm，就是这里的问题。
 *
 * prev_a / prev_b：上一次的腿角。为 0 时退化成「取角度绝对值最小」的解。 */
bool leg_ik_from(leg_pt_t target, float prev_a, float prev_b,
                 float *ang_a, float *ang_b)
{
    if (!ang_a || !ang_b) return false;

    leg_pt_t a0, a1, b0, b1;

    int na = circ_intersect(AX, 0.0f, LEG_THIGH, target.x, target.y, LEG_SHANK, &a0, &a1);
    if (na == 0) return false;

    int nb = circ_intersect(BX, 0.0f, LEG_THIGH, target.x, target.y, LEG_SHANK, &b0, &b1);
    if (nb == 0) return false;

    bool  have = false;
    float best_d = 1e9f, best_a = 0, best_b = 0;

    for (int ia = 0; ia < na; ia++) {
        leg_pt_t pa = (ia == 0) ? a0 : a1;
        for (int ib = 0; ib < nb; ib++) {
            leg_pt_t pb = (ib == 0) ? b0 : b1;

            float tA = RAD2DEG(atan2f(pa.y, pa.x - AX));
            float tB = RAD2DEG(atan2f(pb.y, pb.x - BX));

            float aa = tA - 180.0f;
            float ab = -tB;
            /* 归到 ±180。注意腿角允许范围是 −90 ~ +150，
             * 全都落在 ±180 内，不会被折返。 */
            while (aa >  180.0f) aa -= 360.0f;
            while (aa < -180.0f) aa += 360.0f;
            while (ab >  180.0f) ab -= 360.0f;
            while (ab < -180.0f) ab += 360.0f;

            /* 用 FK 验证这个分支和 FK 的取解一致（否则 W 会跑到上面去） */
            leg_pt_t wf;
            if (!leg_fk(aa, ab, &wf)) continue;
            float ex = wf.x - target.x, ey = wf.y - target.y;
            if (sqrtf(ex * ex + ey * ey) > 0.05f) continue;

            float d = (aa - prev_a) * (aa - prev_a) + (ab - prev_b) * (ab - prev_b);
            if (d < best_d) { best_d = d; best_a = aa; best_b = ab; have = true; }
        }
    }

    if (!have) return false;
    *ang_a = best_a;
    *ang_b = best_b;
    return true;
}

bool leg_ik(leg_pt_t target, float *ang_a, float *ang_b)
{
    return leg_ik_from(target, 0.0f, 0.0f, ang_a, ang_b);
}

/* 底盘离地高度：轮心在舵机线下方 distance，再减去轮半径
 *   H = R − w.y      （w.y 是负值，所以负得正）
 * 例：零位 w.y = −68.08，R = 32.5 → H = 100.58 ✓ */
float leg_height_from_w(leg_pt_t w)
{
    return LEG_WHEEL_R - w.y;
}

/* ---------------- 干涉检测 ---------------- */


bool leg_no_collision(float ang_a, float ang_b, float *out_min_mm)
{
    leg_pt_t w;
    if (!leg_fk(ang_a, ang_b, &w)) return false;

    /* 大腿末端位置 */
    float tA = (180.0f + ang_a) * 3.14159265f / 180.0f;
    float tB = (-ang_b)          * 3.14159265f / 180.0f;

    float pax = AX + LEG_THIGH * cosf(tA);
    float pay =      LEG_THIGH * sinf(tA);
    float pbx = BX + LEG_THIGH * cosf(tB);
    float pby =      LEG_THIGH * sinf(tB);

    /* **精确锥形判定**：沿线段插值半径，算「最小间隙 = 距离 − (半径A+半径B)」。
     * 比「用最粗半径之和做阈值」保守得多、也准得多 —— 实测的劈叉极端姿态
     * 在保守判定下会误报"撞"（差 2.8mm），精确判定下还有 1.2mm 裕量。 */
    const int N = 20;

    float best = 1e9f;

    for (int side = 0; side < 2; side++) {
        /* side=0: 大腿A ↔ 小腿B ; side=1: 小腿A ↔ 大腿B */
        float p0x, p0y, p1x, p1y, q0x, q0y, q1x, q1y;
        float rp0, rp1, rq0, rq1;

        if (side == 0) {
            p0x = AX;   p0y = 0.0f;  p1x = pax;  p1y = pay;
            q0x = pbx;  q0y = pby;   q1x = w.x;  q1y = w.y;
            rp0 = LEG_TH_R0; rp1 = LEG_TH_R1;
            rq0 = LEG_SH_R0; rq1 = LEG_SH_R1;
        } else {
            p0x = pax;  p0y = pay;   p1x = w.x;  p1y = w.y;
            q0x = BX;   q0y = 0.0f;  q1x = pbx;  q1y = pby;
            rp0 = LEG_SH_R0; rp1 = LEG_SH_R1;
            rq0 = LEG_TH_R0; rq1 = LEG_TH_R1;
        }

        /* 双边采样：P 上的点对 Q 线段，Q 上的点对 P 线段 */
        for (int i = 0; i <= N; i++) {
            float u  = (float)i / (float)N;
            float px = p0x + (p1x - p0x) * u;
            float py = p0y + (p1y - p0y) * u;
            float pr = rp0 + (rp1 - rp0) * u;

            /* 这点到 Q 线段最近点 */
            float vx = q1x - q0x, vy = q1y - q0y;
            float wx = px - q0x,  wy = py - q0y;
            float c2 = vx * vx + vy * vy;
            float t  = (c2 < 1e-9f) ? 0.0f : (vx * wx + vy * wy) / c2;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;

            float ddx = px - (q0x + t * vx);
            float ddy = py - (q0y + t * vy);
            float d   = sqrtf(ddx * ddx + ddy * ddy);
            float qr  = rq0 + (rq1 - rq0) * t;

            float gap = d - (pr + qr);
            if (gap < best) best = gap;
        }

        for (int i = 0; i <= N; i++) {
            float u  = (float)i / (float)N;
            float qx = q0x + (q1x - q0x) * u;
            float qy = q0y + (q1y - q0y) * u;
            float qr = rq0 + (rq1 - rq0) * u;

            float vx = p1x - p0x, vy = p1y - p0y;
            float wx = qx - p0x,  wy = qy - p0y;
            float c2 = vx * vx + vy * vy;
            float t  = (c2 < 1e-9f) ? 0.0f : (vx * wx + vy * wy) / c2;
            if (t < 0.0f) t = 0.0f;
            if (t > 1.0f) t = 1.0f;

            float ddx = qx - (p0x + t * vx);
            float ddy = qy - (p0y + t * vy);
            float d   = sqrtf(ddx * ddx + ddy * ddy);
            float pr  = rp0 + (rp1 - rp0) * t;

            float gap = d - (qr + pr);
            if (gap < best) best = gap;
        }
    }

    if (out_min_mm) *out_min_mm = best;
#if LEG_IK_COLLISION_REJECT
    return (best >= 0.0f);
#else
    /* ★ 2026-12-29：不做任何限位 —— 间隙仍算出并回传（out_min_mm 可看），
     *   但不再用间隙拒绝姿态。要做旧行为把 LEG_IK_COLLISION_REJECT 置 1。 */
    return true;
#endif
}

bool leg_ik_height_sym(float height_mm, float *ang)
{
    if (!ang) return false;

    leg_pt_t w = { 0.0f, LEG_WHEEL_R - height_mm };

    float a, b;
    if (!leg_ik(w, &a, &b)) return false;

    *ang = (a + b) / 2.0f;
    return true;
}

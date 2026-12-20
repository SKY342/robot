#include "drive.h"

#include <math.h>

static int   s_vx, s_wz;
static float s_target_l, s_target_r;   /* 斜坡目标（已含方向符号） */
static float s_out_l, s_out_r;         /* 当前输出（已含方向符号） */

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void drive_init(void)
{
    s_vx = 0;
    s_wz = 0;
    s_target_l = s_target_r = 0.0f;
    s_out_l = s_out_r = 0.0f;
}

void drive_set_cmd(int vx, int wz)
{
    if (vx < -1000) vx = -1000;
    if (vx >  1000) vx =  1000;
    if (wz < -1000) wz = -1000;
    if (wz >  1000) wz =  1000;

    s_vx = vx;
    s_wz = wz;

    /* 差速运动学：v = 车体线速度 (m/s)，w = 车体角速度 (rad/s, 正=右转)
     *   ω_左 = (v - w * B/2) / R
     *   ω_右 = (v + w * B/2) / R
     * 这里 ω 是"轮子前进方向"的角速度，乘 SIGN 后才是编码器正方向的 rad/s。 */
    const float R    = DRIVE_WHEEL_R_MM / 1000.0f;
    const float half = DRIVE_TRACK_WIDTH_MM / 2000.0f;
    const float v    = (float)vx / 1000.0f * DRIVE_V_MAX_MPS;
    const float w    = (float)wz / 1000.0f * DRIVE_W_MAX_RADPS;

    float wl = (v - w * half) / R;
    float wr = (v + w * half) / R;

    wl = clampf(wl, -DRIVE_WHEEL_MAX_RADPS, DRIVE_WHEEL_MAX_RADPS);
    wr = clampf(wr, -DRIVE_WHEEL_MAX_RADPS, DRIVE_WHEEL_MAX_RADPS);

    s_target_l = wl * DRIVE_LEFT_SIGN;
    s_target_r = wr * DRIVE_RIGHT_SIGN;
}

void drive_stop(void)
{
    s_vx = 0;
    s_wz = 0;
    s_target_l = 0.0f;
    s_target_r = 0.0f;
}

void drive_update(float dt_s)
{
    if (dt_s <= 0.0f || dt_s > 0.1f) dt_s = 0.001f;

    const float step = DRIVE_ACCEL_RADPS2 * dt_s;

    if (s_out_l < s_target_l) {
        s_out_l += step;
        if (s_out_l > s_target_l) s_out_l = s_target_l;
    } else if (s_out_l > s_target_l) {
        s_out_l -= step;
        if (s_out_l < s_target_l) s_out_l = s_target_l;
    }

    if (s_out_r < s_target_r) {
        s_out_r += step;
        if (s_out_r > s_target_r) s_out_r = s_target_r;
    } else if (s_out_r > s_target_r) {
        s_out_r -= step;
        if (s_out_r < s_target_r) s_out_r = s_target_r;
    }
}

void drive_get(float *left_radps, float *right_radps)
{
    if (left_radps)  *left_radps  = s_out_l;
    if (right_radps) *right_radps = s_out_r;
}

void drive_get_cmd(int *vx, int *wz)
{
    if (vx) *vx = s_vx;
    if (wz) *wz = s_wz;
}

bool drive_is_moving(void)
{
    return (s_vx != 0) || (s_wz != 0) ||
           (fabsf(s_out_l) > 0.05f) || (fabsf(s_out_r) > 0.05f);
}

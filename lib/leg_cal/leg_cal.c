#include "leg_cal.h"

#include <string.h>

#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"

/* key 升到 lim15：2026-12-02 3 号从模式2 切到模式1，零位 1195 -> 1805 */
#define LEG_NS   "legcal"
#define LEG_KEY  "lim15"  /* 2026-12-02 3号切模式1，零位 1195->1805 */

static const char *TAG = "legcal";
static leg_cal_t s[LEG_SERVOS];

/* ============================================================
 *  出厂默认值 —— 2026-12-02 **解除软件角度限位**
 *
 *  ★ 本轮改动：把 ang_min / ang_max 放到 −120 / +180，让它永远不生效。
 *    现在只剩两道**真实存在**的边界：
 *      ① PWM 硬边界 500 ~ 2500（舵机本体量程，改不了）
 *      ② 连杆碰撞 leg_no_collision()（机械上真的会撞到）
 *
 *  为什么要解除：用户实测「限位太死，腿到不了完全竖直」。
 *  另一个隐藏原因（上一轮没发现）：车身高度 H 对腿角 θ 是**非单调**的 ——
 *    对称姿态下 H(θ) 在 θ≈−55° 有极小值 73.15mm，然后往 θ=−90° 又回升到 77.7mm。
 *    上一轮在 [9] 页把 H 夹在 ≥73.5mm，**正好把这条「越过头顶再竖直」的路径堵死**，
 *    腿最高只能走到 θ≈−48°。这不是舵机不行，是夹错了对象。
 *
 *  角度约定（全工程统一）：
 *     正角 = 腿**向下伸**（轮心更低 / 车身抬高）
 *     负角 = 腿**向上收**（轮心抬高 / 车身降低）
 *     映射：pwm = zero_pwm + dir · K · θ ，K = 2000/270 = 7.4074 步/度
 *
 *  编码方向为何 1 号与 2/3/4 相反（由零位反推，用户判据：向下自由度更大）：
 *     1 号 zero=1830 → 到 500 有 1330 步(179.6°)，到 2500 只有 670 步(90.5°)
 *                      → 短的一侧是「向上」→ 向下 = PWM 减小 → dir = −1
 *     2/3/4 号       → 到 2500 还有 1266~1305 步(170~176°)，短的是 500
 *                      → 向上 = PWM 减小 → 向下 = PWM 增大 → dir = +1
 *
 *  四个零位（2026-11-25 实测水平位置，[8] 页按 z 可重新覆盖）：
 *     1 号 1830   2 号 1234   3 号 **1805**（2026-12-02 从模式2切到模式1）   4 号 1219
 *
 *  ★ 解除限位后每只舵机纯 PWM 的真实能力（现算，不再写死）：
 *     1 号 θ ∈ [ −90.5°, +179.6° ]   ← 只能到 −90.5°，**「完全竖直」需要 −90°，只剩 3 步余量**
 *     2 号 θ ∈ [ −99.1°, +170.9° ]
 *     3 号 θ ∈ [ −93.8°, +176.2° ]
 *     4 号 θ ∈ [ −97.1°, +172.9° ]
 *   四只交集 θ ∈ [−90.5°, +170.9°]；
 *   其中「碰撞安全」的对称段 θ ∈ [−90.5°, +113.3°]，对应 H ∈ [73.1, 177.8] mm。
 *
 *  ⚠ 注意：1 号到完全竖直只剩 3 个 PWM 步（2497 / 2500）。
 *     如果实机仍到不了竖直，那不是软件限位，而是 **1 号零位 1830 偏高**，
 *     需要把零位往下调（例如 1800），腾出更多向上行程。见 [8] 页 z 键。
 *
 *  ★★ 血的教训（2026-12-01 两次事故）★★
 *    1) 曾把「用户掰到手掰不动时的读数」当成行程端点 → 2 号 PWM 被限成 500~649，
 *       而它零位 1234 —— 零位被排到范围外，一进 [9] 页角度夹到 −79°，两只舵机互顶堵转。
 *    2) 曾把角度范围写死 ±90° / −80~+135°，都不是实测端点。
 *    教训：**pwm_low/pwm_high 不参与限位计算**；限位只由零位 + dir + 角度范围推导，
 *          且角度范围宁宽勿窄，真正的硬边界靠 PWM 500~2500 和碰撞判定。
 * ============================================================ */
static const leg_cal_t k_default[LEG_SERVOS] = {
    /*  ★ 2026-12-02：ang_min/ang_max 放到 −120/+180 = **软件角度限位解除**。
     *    真正生效的只剩「PWM 500~2500」和「碰撞判定」。
     *  pwm_low / pwm_high 两个字段保留只为 NVS 结构兼容，**不参与任何计算**。
     *  字段顺序：zero, pwm_low, pwm_high, ang_min, ang_max, boot_pwm, dir, trim, flags */
    { 1830,  830, 2423,  -120.0f, 180.0f, 0, -1, 0, 0x0F },  /* 1 号 */
    { 1234,  641, 2234,  -120.0f, 180.0f, 0, +1, 0, 0x0F },  /* 2 号 */
    { 1805, 2195,  602,  -120.0f, 180.0f, 0, -1, 0, 0x0F },  /* 3 号（模式1，原模式2） */
    { 1219,  626, 2219,  -120.0f, 180.0f, 0, +1, 0, 0x0F },  /* 4 号 */
};

uint8_t leg_mirror_of(uint8_t id)
{
    switch (id) {
    case 1: return 4u;
    case 2: return 3u;
    case 3: return 2u;
    case 4: return 1u;
    default: return 0u;
    }
}

static bool id_ok(uint8_t id)
{
    return (id >= 1) && (id <= LEG_SERVOS);
}

static void persist(void)
{
    nvs_handle_t h;
    if (nvs_open(LEG_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "NVS 打开失败");
        return;
    }
    nvs_set_blob(h, LEG_KEY, s, sizeof(s));
    nvs_commit(h);
    nvs_close(h);
}

void leg_cal_init(void)
{
    memset(s, 0, sizeof(s));

    bool loaded = false;
    nvs_handle_t h;
    if (nvs_open(LEG_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s);
        if (nvs_get_blob(h, LEG_KEY, s, &len) == ESP_OK) loaded = true;
        nvs_close(h);
    }

    if (!loaded) {
        /* 第一次跑：用实测默认值，这样 [12] 页一进去就有数据可用 */
        memcpy(s, k_default, sizeof(s));
        persist();
        ESP_LOGI(TAG, "首次载入，写入出厂默认标定");
        return;
    }

    ESP_LOGI(TAG, "腿部标定载入完成");
}

void leg_cal_load(uint8_t id, leg_cal_t *out)
{
    if (!out) return;
    if (!id_ok(id)) { memset(out, 0, sizeof(*out)); return; }
    *out = s[id - 1];
}

void leg_cal_save(uint8_t id, const leg_cal_t *in)
{
    if (!in || !id_ok(id)) return;
    s[id - 1] = *in;
    persist();
}

void leg_cal_set_zero(uint8_t id, uint16_t pwm)
{
    if (!id_ok(id)) return;
    s[id - 1].zero_pwm = pwm;
    s[id - 1].flags |= LEG_FLAG_ZERO;
    persist();
}

void leg_cal_set_low(uint8_t id, uint16_t pwm)
{
    if (!id_ok(id)) return;
    s[id - 1].pwm_low = pwm;
    s[id - 1].flags |= LEG_FLAG_LOW;
    persist();
}

void leg_cal_set_high(uint8_t id, uint16_t pwm)
{
    if (!id_ok(id)) return;
    s[id - 1].pwm_high = pwm;
    s[id - 1].flags |= LEG_FLAG_HIGH;
    persist();
}

void leg_cal_set_dir(uint8_t id, int8_t dir)
{
    if (!id_ok(id)) return;
    s[id - 1].dir = (dir < 0) ? -1 : 1;
    s[id - 1].flags |= LEG_FLAG_DIR;
    persist();
}

void leg_cal_set_boot_written(uint8_t id, uint16_t pwm)
{
    if (!id_ok(id)) return;
    s[id - 1].boot_pwm = pwm;
    persist();
}

uint16_t leg_cal_get_boot_written(uint8_t id)
{
    if (!id_ok(id)) return 0;
    return s[id - 1].boot_pwm;
}

void leg_cal_set_trim(uint8_t id, int16_t trim)
{
    if (!id_ok(id)) return;
    s[id - 1].trim = trim;
    persist();
}

int16_t leg_cal_get_trim(uint8_t id)
{
    if (!id_ok(id)) return 0;
    return s[id - 1].trim;
}

void leg_cal_clear(uint8_t id)
{
    if (!id_ok(id)) return;
    int8_t d = s[id - 1].dir;
    memset(&s[id - 1], 0, sizeof(leg_cal_t));
    s[id - 1].dir = d;
    s[id - 1].flags = LEG_FLAG_DIR;
    persist();
}

/* ★ 强制让所有舵机重写一次启动位(PCSD)。
 * 把 boot_pwm 全部清 0，下次 powerup_zero 会判定 need_write=true。 */
void leg_cal_force_boot_rewrite(void)
{
    for (int i = 0; i < LEG_SERVOS; i++) {
        s[i].boot_pwm = 0;
    }
    persist();
}

bool leg_cal_pwm_range(uint8_t id, uint16_t *lo, uint16_t *hi)
{
    if (!id_ok(id)) return false;
    leg_cal_t c = s[id - 1];

    /* ★ 2026-12-01 改：PWM 范围不再用用户记下来的 pwm_low/high，
     *   而是由「角度范围 + 零位 + dir」直接推出来，保证
     *   「角度限幅」和「PWM 限幅」是同一个东西、不会互相打架。
     *   （旧做法两套数据各管一套，一处改错就夹死零位 —— 2 号那次卡死就是这个。） */
    float tlo = 0, thi = 0;
    if (!leg_cal_ang_range(id, &tlo, &thi)) return false;

    float k = LEG_PWM_PER_DEG;
    float z = (float)c.zero_pwm;
    float d = (c.dir > 0) ? 1.0f : -1.0f;
    float p1 = z + d * k * tlo;
    float p2 = z + d * k * thi;

    float pm = (p1 < p2) ? p1 : p2;
    float px = (p1 < p2) ? p2 : p1;

    if (pm < 500.0f)  pm = 500.0f;
    if (px > 2500.0f) px = 2500.0f;

    if (lo) *lo = (uint16_t)(pm + 0.5f);
    if (hi) *hi = (uint16_t)(px + 0.5f);
    return true;
}

uint16_t leg_cal_clamp(uint8_t id, uint16_t pwm, bool *clamped)
{
    if (clamped) *clamped = false;
    if (!id_ok(id)) return pwm;

    uint16_t lo = 500, hi = 2500;
    leg_cal_pwm_range(id, &lo, &hi);

    uint16_t v = pwm;
    if (v < lo) { v = lo; if (clamped) *clamped = true; }
    if (v > hi) { v = hi; if (clamped) *clamped = true; }
    return v;
}

uint16_t leg_cal_deg_to_pwm(uint8_t id, int deg, bool *clamped)
{
    return leg_cal_degf_to_pwm(id, (float)deg, clamped);
}

uint16_t leg_cal_degf_to_pwm(uint8_t id, float deg, bool *clamped)
{
    if (clamped) *clamped = false;
    if (!id_ok(id)) return 0;

    leg_cal_t c = s[id - 1];
    if (!LEG_READY(c.flags)) return 0;

    float st = deg * LEG_PWM_PER_DEG;
    int steps = (int)((st >= 0.0f) ? (st + 0.5f) : (st - 0.5f));
    int pwm = (int)c.zero_pwm + (int)c.dir * steps + (int)c.trim;   /* trim = 修正量 */

    if (pwm < 0)    pwm = 0;
    if (pwm > 65535) pwm = 65535;

    bool cl = false;
    uint16_t out = leg_cal_clamp(id, (uint16_t)pwm, &cl);
    if (clamped) *clamped = cl;
    return out;
}

int leg_cal_pwm_to_deg(uint8_t id, uint16_t pwm)
{
    if (!id_ok(id)) return 0;
    leg_cal_t c = s[id - 1];
    if (!LEG_HAS_ZERO(c.flags)) return 0;

    float deg = (float)((int)pwm - (int)c.zero_pwm - (int)c.trim) / LEG_PWM_PER_DEG;
    if (c.dir < 0) deg = -deg;
    return (int)((deg >= 0) ? (deg + 0.5f) : (deg - 0.5f));
}

/* PWM -> 角度（浮点版，闭环读回用；不取整，避免累积误差） */
float leg_cal_pwm_to_degf(uint8_t id, uint16_t pwm)
{
    if (!id_ok(id)) return 0.0f;
    leg_cal_t c = s[id - 1];
    if (!LEG_HAS_ZERO(c.flags)) return 0.0f;

    float deg = ((float)pwm - (float)c.zero_pwm - (float)c.trim) / LEG_PWM_PER_DEG;
    if (c.dir < 0) deg = -deg;
    return deg;
}

/* ---------------- 角度范围（支持劈叉） ---------------- */

bool leg_cal_ang_range(uint8_t id, float *lo, float *hi)
{
    if (!id_ok(id)) return false;
    leg_cal_t c = s[id - 1];

    /* ★ 2026-12-29：按用户要求「不做任何限位」——
     *   不再用 NVS 里的 ang_min / ang_max 限制角度，只返回由
     *   零位 + dir + 舵机 PWM 500~2500 推出来的**物理可达范围**。
     *   ang_min / ang_max 字段仍保留（NVS 结构兼容），但不再参与夹紧。 */
    float a = -1000.0f;    /* 无零位时的兜底（clamp_deg 要求 LEG_READY，走不到） */
    float b =  1000.0f;

    /* ★ 2026-12-01 修：原来这里假设「向上 = PWM 减小」，对 1 号 dir=-1 是反的。
     *
     *   统一公式：pwm(θ) = zero + dir · K · θ ，要求 500 ≤ pwm ≤ 2500
     *     dir = +1（2/3/4 号）→ θ 越大 PWM 越大
     *        θ ∈ [ (500−zero)/K , (2500−zero)/K ]
     *     dir = −1（1 号）    → θ 越大 PWM 越小
     *        θ ∈ [ (2500−zero)/K , (500−zero)/K ]
     *
     *   ！旧代码不分 dir，一律按 dir=+1 算，导致 1 号的「可用角度范围」
     *     显示成 −179.6 ~ +90.5（其实是 −90.5 ~ +179.6）。
     *     1 号向上只能到 −90.5°，不是 −179.6°。 */
    if (LEG_HAS_ZERO(c.flags)) {
        float k = LEG_PWM_PER_DEG;
        float z = (float)c.zero_pwm;
        float cap_lo, cap_hi;

        if (c.dir > 0) {
            /* pwm = z + K·θ 递增：θ 小 → pwm 小 */
            cap_lo = (500.0f  - z) / k;
            cap_hi = (2500.0f - z) / k;
        } else {
            /* pwm = z − K·θ 递减：θ 小 → pwm 大 */
            cap_lo = (z - 2500.0f) / k;
            cap_hi = (z -  500.0f) / k;
        }

        if (a < cap_lo) a = cap_lo;
        if (b > cap_hi) b = cap_hi;
    }

    if (lo) *lo = a;
    if (hi) *hi = b;
    return true;
}

void leg_cal_set_ang_range(uint8_t id, float lo, float hi)
{
    if (!id_ok(id)) return;
    if (lo > hi) { float t = lo; lo = hi; hi = t; }
    /* 跨度上限放到 360°，允许 −120~+240 这种「几乎等于解除」的设定 */
    if (hi - lo > 360.0f) { hi = lo + 360.0f; }
    s[id - 1].ang_min = lo;
    s[id - 1].ang_max = hi;
    persist();
}

uint16_t leg_cal_clamp_deg(uint8_t id, float deg, bool *clamped)
{
    if (clamped) *clamped = false;
    if (!id_ok(id)) return 0;

    leg_cal_t c = s[id - 1];
    if (!LEG_READY(c.flags)) return 0;

    /* ★ 2026-12-29：不再用 leg_cal_ang_range() 夹角度（不做任何限位）。
     *   直接按 deg 换算 PWM；只剩舵机 PWM 500~2500 的硬件量程
     *   通过 leg_cal_clamp() 夹紧，并通过 clamped 告知。 */
    float st = deg * LEG_PWM_PER_DEG;
    int steps = (int)((st >= 0.0f) ? (st + 0.5f) : (st - 0.5f));
    int pwm = (int)c.zero_pwm + (int)c.dir * steps + (int)c.trim;

    if (pwm < 0)     pwm = 0;
    if (pwm > 65535) pwm = 65535;

    bool cl2 = false;
    uint16_t out = leg_cal_clamp(id, (uint16_t)pwm, &cl2);
    if (clamped) *clamped = cl2;
    return out;
}

/* 解除软件角度限位：把四只的 ang_min/ang_max 放到 −120~+180。
 * 只留 PWM 500~2500 和碰撞判定这两道真实边界。 */
void leg_cal_unlock_all(void)
{
    for (int i = 0; i < LEG_SERVOS; i++) {
        s[i].ang_min = -120.0f;
        s[i].ang_max = 180.0f;
    }
    persist();
}

/* 查当前是不是已解除（四只都在 −120~+180 即视为解除） */
bool leg_cal_is_unlocked(void)
{
    for (int i = 0; i < LEG_SERVOS; i++) {
        if (s[i].ang_min > -119.0f || s[i].ang_max < 179.0f) return false;
    }
    return true;
}

bool leg_cal_mirror(uint8_t src, uint8_t dst)
{
    if (!id_ok(src) || !id_ok(dst) || src == dst) return false;

    leg_cal_t a = s[src - 1];
    leg_cal_t b = s[dst - 1];

    if (!LEG_HAS_ZERO(a.flags) || !LEG_HAS_ZERO(b.flags)) return false;

    /* 方向镜像取反，限位偏移镜像取反 */
    b.dir = (int8_t)(-a.dir);
    b.flags |= LEG_FLAG_DIR;

    if (LEG_HAS_LOW(a.flags)) {
        int off = (int)a.pwm_low - (int)a.zero_pwm;
        int v = (int)b.zero_pwm - off;
        if (v < 500)  v = 500;
        if (v > 2500) v = 2500;
        b.pwm_low = (uint16_t)v;
        b.flags |= LEG_FLAG_LOW;
    }
    if (LEG_HAS_HIGH(a.flags)) {
        int off = (int)a.pwm_high - (int)a.zero_pwm;
        int v = (int)b.zero_pwm - off;
        if (v < 500)  v = 500;
        if (v > 2500) v = 2500;
        b.pwm_high = (uint16_t)v;
        b.flags |= LEG_FLAG_HIGH;
    }

    s[dst - 1] = b;
    persist();
    return true;
}

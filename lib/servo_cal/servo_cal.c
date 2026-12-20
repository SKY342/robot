#include "servo_cal.h"

#include <string.h>

#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"

/* 换了 key：结构体从 6 字节变成 8 字节（多了 boot_pwm），
 * 用新 key 直接避开旧数据长度不匹配的问题。旧 key "slots" 留着不管，不占多少空间。 */
#define CAL_NS   "scal"
#define CAL_KEY  "slot2"

static const char *TAG = "cal";
static servo_cal_t s_slot[SERVO_CAL_SLOTS];

static bool id_ok(uint8_t id)
{
    return (id >= 1) && (id <= SERVO_CAL_SLOTS);
}

static void persist(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(CAL_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS 打开失败: %s", esp_err_to_name(err));
        return;
    }
    nvs_set_blob(h, CAL_KEY, s_slot, sizeof(s_slot));
    nvs_commit(h);
    nvs_close(h);
}

void servo_cal_init(void)
{
    memset(s_slot, 0, sizeof(s_slot));

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS 需要擦除，正在擦除");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS 初始化失败: %s", esp_err_to_name(err));
        return;
    }

    nvs_handle_t h;
    if (nvs_open(CAL_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_slot);
        if (nvs_get_blob(h, CAL_KEY, s_slot, &len) != ESP_OK) {
            memset(s_slot, 0, sizeof(s_slot));
        }
        nvs_close(h);
    }

    /* 注意：这里绝对不能再给没记录过的槽位填 1500。
     * 填了就会让界面显示「水平 无 1500」这种假数据（0 才是「没记过」）。 */
    ESP_LOGI(TAG, "标定数据载入完成");
}

void servo_cal_load(uint8_t id, servo_cal_t *out)
{
    if (!out) return;
    if (!id_ok(id)) {
        memset(out, 0, sizeof(*out));
        return;
    }
    *out = s_slot[id - 1];
}

void servo_cal_save(uint8_t id, const servo_cal_t *in)
{
    if (!in || !id_ok(id)) return;
    s_slot[id - 1] = *in;
    persist();
}

void servo_cal_set_pos(uint8_t id, bool vertical, uint16_t pwm)
{
    if (!id_ok(id)) return;
    servo_cal_t *c = &s_slot[id - 1];
    if (vertical) {
        c->pos_v = pwm;
        c->flags |= CAL_FLAG_V;
    } else {
        c->pos_h = pwm;
        c->flags |= CAL_FLAG_H;
    }
    persist();
}

void servo_cal_set_restore(uint8_t id, servo_restore_t mode)
{
    if (!id_ok(id)) return;
    servo_cal_t *c = &s_slot[id - 1];
    c->restore = (uint8_t)mode;
    if (mode != SERVO_RESTORE_NONE) {
        c->flags |= CAL_FLAG_ENABLED;
    }
    persist();
}

void servo_cal_set_boot(uint8_t id, uint16_t pwm)
{
    if (!id_ok(id)) return;
    if (pwm < 500 || pwm > 2500) return;
    servo_cal_t *c = &s_slot[id - 1];
    c->boot_pwm = pwm;
    c->flags |= CAL_FLAG_BOOT;
    c->restore = (uint8_t)SERVO_RESTORE_BOOT;
    c->flags |= CAL_FLAG_ENABLED;
    persist();
}

void servo_cal_clear_boot(uint8_t id)
{
    if (!id_ok(id)) return;
    servo_cal_t *c = &s_slot[id - 1];
    c->boot_pwm = 0;
    c->flags &= (uint8_t)~CAL_FLAG_BOOT;
    if (c->restore == (uint8_t)SERVO_RESTORE_BOOT) {
        c->restore = (uint8_t)SERVO_RESTORE_NONE;
    }
    persist();
}

void servo_cal_set_enabled(uint8_t id, bool on)
{
    if (!id_ok(id)) return;
    servo_cal_t *c = &s_slot[id - 1];
    if (on) c->flags |= CAL_FLAG_ENABLED;
    else    c->flags &= (uint8_t)~CAL_FLAG_ENABLED;
    persist();
}

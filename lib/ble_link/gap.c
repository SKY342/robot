#include "gap.h"
#include "common.h"
#include "gatt_svc.h"
#include "services/gap/ble_svc_gap.h"

static void format_addr(char *addr_str, uint8_t addr[]);
static void start_advertising(void);

static uint8_t own_addr_type;
static uint8_t addr_val[6] = {0};
static bool    s_advertising = false;
static char    s_addr_str[18] = {0};

const char *gap_local_addr(void)
{
    return s_addr_str[0] ? s_addr_str : "(未知)";
}

static int gap_event_handler(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(BLE_TAG, "手机已连接, conn_handle: %d", event->connect.conn_handle);
        /* 连上以后广播就停了，标志要清掉，否则断开后不会重新广播 */
        s_advertising = false;
        gatt_svc_gap_event_handler(event);
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(BLE_TAG, "手机断开, reason: %d，重新广播", event->disconnect.reason);
        s_advertising = false;
        gatt_svc_gap_event_handler(event);
        start_advertising();
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(BLE_TAG, "广播结束，重新开始");
        s_advertising = false;
        start_advertising();
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(BLE_TAG, "订阅事件, attr_handle: %d", event->subscribe.attr_handle);
        gatt_svc_gap_event_handler(event);   /* ★ 2026-12-28：跟踪 FFE3 订阅状态 */
        break;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(BLE_TAG, "MTU 更新: %d", event->mtu.value);
        break;

    default:
        break;
    }
    return 0;
}

static void format_addr(char *addr_str, uint8_t addr[])
{
    sprintf(addr_str, "%02X:%02X:%02X:%02X:%02X:%02X",
            addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
}

static void start_advertising(void)
{
    if (s_advertising) return;   /* 防止重复启动导致 -1 错误 */

    int rc = 0;
    const char *name;
    struct ble_hs_adv_fields adv_fields = {0};
    struct ble_hs_adv_fields rsp_fields = {0};
    struct ble_gap_adv_params adv_params = {0};

    adv_fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    name = ble_svc_gap_device_name();
    adv_fields.name = (uint8_t *)name;
    adv_fields.name_len = strlen(name);
    adv_fields.name_is_complete = 1;

    adv_fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;
    adv_fields.tx_pwr_lvl_is_present = 1;

    adv_fields.appearance = BLE_GAP_APPEARANCE_GENERIC_TAG;
    adv_fields.appearance_is_present = 1;

    adv_fields.le_role = BLE_GAP_LE_ROLE_PERIPHERAL;
    adv_fields.le_role_is_present = 1;

    rc = ble_gap_adv_set_fields(&adv_fields);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "设置广播数据失败: %d", rc);
        return;
    }

    /* 扫描响应里带上 MAC，手机端好辨认是哪台 */
    rsp_fields.device_addr = addr_val;
    rsp_fields.device_addr_type = own_addr_type;
    rsp_fields.device_addr_is_present = 1;

    /* ★ v2 (C1)：把 FFE0 Service UUID 放进**扫描响应**（主广播包已被名字等占满）。
     *   App 才能按 service 过滤扫描结果。 */
    static const ble_uuid16_t adv_svc_uuid = BLE_UUID16_INIT(0xFFE0);
    rsp_fields.uuids16 = &adv_svc_uuid;
    rsp_fields.num_uuids16 = 1;
    rsp_fields.uuids16_is_complete = 1;

    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "设置扫描响应失败: %d", rc);
        return;
    }

    /* 必须是可连接模式，否则手机连不上 */
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv_params,
                           gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "启动广播失败: %d", rc);
        return;
    }

    s_advertising = true;
    ESP_LOGI(BLE_TAG, "正在广播，手机蓝牙列表里搜 \"%s\"", name);
}

void adv_init(void)
{
    int rc = 0;
    char addr_str[18] = {0};

    rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "没有可用的蓝牙地址: %d", rc);
        return;
    }

    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "推断地址类型失败: %d", rc);
        return;
    }

    rc = ble_hs_id_copy_addr(own_addr_type, addr_val, NULL);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "读取地址失败: %d", rc);
        return;
    }
    format_addr(addr_str, addr_val);
    snprintf(s_addr_str, sizeof(s_addr_str), "%s", addr_str);
    ESP_LOGI(BLE_TAG, "本机蓝牙地址: %s", addr_str);

    s_advertising = false;
    start_advertising();
}

int gap_init(void)
{
    int rc = 0;

    ble_svc_gap_init();

    rc = ble_svc_gap_device_name_set(BLE_DEVICE_NAME);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "设置设备名失败: %d", rc);
        return rc;
    }

    rc = ble_svc_gap_device_appearance_set(BLE_GAP_APPEARANCE_GENERIC_TAG);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "设置外观失败: %d", rc);
        return rc;
    }
    return rc;
}

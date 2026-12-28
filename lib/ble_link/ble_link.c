#include "ble_link.h"
#include "common.h"

#include "gap.h"
#include "gatt_svc.h"

static ble_link_rx_fn s_rx_fn = NULL;
static ble_link_disc_fn s_disc_fn = NULL;
/* ★ 2026-12-28：串口镜像 FFE3（Notify） */
bool ble_link_console_ready(void)
{
    return gatt_svc_console_ready();
}

int ble_link_console_send(const char *data, int len)
{
    if (!data || len <= 0) return 0;
    if (!gatt_svc_console_ready()) return 0;

    int mtu = (int)gatt_svc_mtu();
    int chunk = mtu - 3;            /* 通知最多 ATT_MTU-3 */
    if (chunk < 20) chunk = 20;
    if (chunk > 240) chunk = 240;
    if (chunk > len) chunk = len;

    int sent = 0;
    while (sent < len) {
        int n = len - sent;
        if (n > chunk) n = chunk;
        if (gatt_svc_console_send(data + sent, n) != 0) break;
        sent += n;
    }
    return sent;
}

void ble_link_set_disconnect_callback(ble_link_disc_fn fn)
{
    s_disc_fn = fn;
}

void ble_link_notify_disconnect(void)
{
    if (s_disc_fn) s_disc_fn();
}

/* NimBLE 主机同步后开始广播 */
static void ble_host_sync_cb(void)
{
    ESP_LOGI(BLE_TAG, "NimBLE 同步完成");
    adv_init();
}

static void ble_host_reset_cb(int reason)
{
    ESP_LOGW(BLE_TAG, "NimBLE 复位, reason: %d", reason);
}

static void ble_host_task(void *param)
{
    (void)param;

    ble_hs_cfg.sync_cb  = ble_host_sync_cb;
    ble_hs_cfg.reset_cb = ble_host_reset_cb;

    nimble_port_run();     /* 不返回 */

    vTaskDelete(NULL);
}

void ble_link_init(void)
{
    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(BLE_TAG, "NimBLE 初始化失败: %s（检查 sdkconfig 里 CONFIG_BT_ENABLED / CONFIG_BT_NIMBLE_ENABLED）",
                 esp_err_to_name(ret));
        return;
    }

    if (gap_init() != 0) {
        ESP_LOGE(BLE_TAG, "GAP 初始化失败");
        return;
    }

    ble_cmd_init();

    nimble_port_freertos_init(ble_host_task);

    ESP_LOGI(BLE_TAG, "蓝牙已启动，设备名 \"%s\"", BLE_DEVICE_NAME);
}

bool ble_link_is_connected(void)
{
    return gatt_svc_is_connected();
}

/* 把 gatt_svc 的接收回调转发到注册的函数 */
static void on_gatt_rx(const char *data, int len)
{
    if (s_rx_fn) s_rx_fn(data, len);
}

void ble_link_set_rx_callback(ble_link_rx_fn fn)
{
    s_rx_fn = fn;
    ble_cmd_set_callback(fn ? on_gatt_rx : NULL);
}

const char *ble_link_addr(void)
{
    return gap_local_addr();
}

int ble_link_read(char *buf, size_t sz)
{
    if (!buf || sz < 2) return 0;
    return ble_cmd_get_message(buf, (int)sz);
}

int ble_link_send(const char *msg)
{
    if (!msg) return -1;

    /* ★ v2 (C2)：每条通知以 '\n' 结尾。
     *   之前通知是裸行，App 无法判断一条通知是否完整（只能赌"一条通知=一行"）。
     *   注意：调用方不要自己在字符串末尾再加 '\n'。 */
    char buf[256];
    int n = snprintf(buf, sizeof(buf), "%s\n", msg);
    if (n < 0) return -1;
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
    return ble_send_response(buf, n);
}

void ble_link_console_set_input_callback(ble_link_console_in_fn fn)
{
    gatt_svc_console_set_input_cb(fn);
}

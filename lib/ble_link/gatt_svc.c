#include "gatt_svc.h"
#include "common.h"
#include "ble_link.h"

#include <stdlib.h>
#include <string.h>

static ble_cmd_callback_t cmd_callback = NULL;

#define RX_BUFFER_SIZE 512
static char rx_buffer[RX_BUFFER_SIZE];
static int  rx_index = 0;
static uint32_t rx_total = 0;

static uint16_t rx_char_handle = 0;
static uint16_t tx_char_handle = 0;
/* ★ 2026-12-16 (App 侧审计第 4 条)：NimBLE 的无效连接句柄是 0xFFFF，不是 0。
 *   以前拿 0 当"未连接"，万一首连 conn_handle 正好=0，
 *   is_connected() 会判未连接、通知静默失败。改用 0xFFFF 哨兵。 */
#define GATT_CONN_NONE 0xFFFFu
static uint16_t current_conn_handle = GATT_CONN_NONE;

static const ble_uuid16_t message_service_uuid = BLE_UUID16_INIT(0xFFE0);
static const ble_uuid16_t rx_char_uuid         = BLE_UUID16_INIT(0xFFE1);
static const ble_uuid16_t tx_char_uuid         = BLE_UUID16_INIT(0xFFE2);
/* ★ 2026-12-28：串口镜像特征 FFE3（Notify）
 *   按 App 侧约定《ESP32端接口约定-串口镜像FFE3-20261228.md》 */
static const ble_uuid16_t console_char_uuid = BLE_UUID16_INIT(0xFFE3);
static uint16_t console_char_handle = 0;
static bool     console_subscribed = false;

/* ★ 2026-12-28 v2.3：FFE4 = 串口输入（App→ESP32 写原始字节） */
static const ble_uuid16_t console_in_uuid = BLE_UUID16_INIT(0xFFE4);
static uint16_t console_in_handle = 0;
static gatt_svc_console_in_cb_t console_in_cb = NULL;

static int message_service_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                                     struct ble_gatt_access_ctxt *ctxt, void *arg);
static int send_notification(uint16_t conn_handle, uint16_t char_handle,
                             uint8_t *data, uint16_t len);

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &message_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &rx_char_uuid.u,
                .access_cb = message_service_access_cb,
                /* 同时支持「带响应」和「无响应」写：
                 * 带响应适合终端调试（能确认收到），
                 * 无响应适合 20Hz 的摇杆流（不带往返延迟）。
                 * App 端用 writeWithoutResponse 走高频通道。 */
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                .val_handle = &rx_char_handle,
            },
            {
                .uuid = &tx_char_uuid.u,
                .access_cb = message_service_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &tx_char_handle,
            },
            /* ---- ★ 2026-12-28：FFE3 = 串口输出镜像（Notify） ---- */
            {
                .uuid = &console_char_uuid.u,
                .access_cb = message_service_access_cb,
                .flags = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &console_char_handle,
            },
            /* ---- ★ 2026-12-28 v2.3：FFE4 = 串口输入（Write, 原始字节） ---- */
            {
                .uuid = &console_in_uuid.u,
                .access_cb = message_service_access_cb,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                .val_handle = &console_in_handle,
            },
            { 0 },
        },
    },
    { 0 },
};

static int message_service_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                                    struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)arg;
    int rc;

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_WRITE_CHR:
        if (attr_handle == rx_char_handle) {
            struct os_mbuf *om = ctxt->om;
            if (om == NULL || om->om_len == 0) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }

            uint16_t data_len = om->om_len;
            char *data = malloc((size_t)data_len + 1);
            if (data == NULL) return BLE_ATT_ERR_INSUFFICIENT_RES;

            rc = os_mbuf_copydata(om, 0, data_len, (uint8_t *)data);
            if (rc != 0) {
                free(data);
                return BLE_ATT_ERR_UNLIKELY;
            }
            data[data_len] = '\0';

            /* 塞进缓冲：满了就丢最旧的，宁可丢数据也不能卡住 BLE 栈 */
            if (rx_index + (int)data_len > RX_BUFFER_SIZE) {
                int drop = rx_index + (int)data_len - RX_BUFFER_SIZE;
                if (drop > rx_index) drop = rx_index;
                memmove(rx_buffer, rx_buffer + drop, (size_t)(rx_index - drop));
                rx_index -= drop;
            }
            memcpy(rx_buffer + rx_index, data, data_len);
            rx_index += (int)data_len;
            rx_total += data_len;

            if (cmd_callback) cmd_callback(data, (int)data_len);

            /* ★ v2 (C2/整改 #9)：**不再回 OK**。
             *   之前所有非 V/H 的写都会追加一条 "OK" 通知 —— App 解析时会多出一条
             *   反复困扰的未知类型，而且它跟 A/E 应答重复。
             *   现在只回协议里定义的 S / A / E / M 四种。 */
            free(data);
        }
        else if (attr_handle == console_in_handle) {
            /* ★ 2026-12-28 v2.3：FFE4 串口输入，原始字节
             *   不解析、不改写、不加换行 → 直接回调（逐字节 console_inject_byte） */
            struct os_mbuf *om = ctxt->om;
            if (om == NULL || om->om_len == 0) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            uint16_t data_len = om->om_len;
            char *data = malloc((size_t)data_len + 1);
            if (data == NULL) return BLE_ATT_ERR_INSUFFICIENT_RES;
            rc = os_mbuf_copydata(om, 0, data_len, (uint8_t *)data);
            if (rc != 0) { free(data); return BLE_ATT_ERR_UNLIKELY; }
            data[data_len] = '\0';
            if (console_in_cb) console_in_cb(data, (int)data_len);
            free(data);
        }
        break;

    case BLE_GATT_ACCESS_OP_READ_CHR:
        if (attr_handle == tx_char_handle) {
            char status[40];
            snprintf(status, sizeof(status), "buf:%d total:%u",
                     rx_index, (unsigned)rx_total);
            rc = os_mbuf_append(ctxt->om, status, strlen(status));
            return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        break;

    default:
        return BLE_ATT_ERR_UNLIKELY;
    }

    return 0;
}

static int send_notification(uint16_t conn_handle, uint16_t char_handle,
                             uint8_t *data, uint16_t len)
{
    if (conn_handle == GATT_CONN_NONE || char_handle == 0 || data == NULL || len == 0) return -1;

    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (om == NULL) return -1;

    int rc = ble_gattc_notify_custom(conn_handle, char_handle, om);
    if (rc != 0) {
        ESP_LOGW(BLE_TAG, "通知发送失败: %d", rc);
    }
    return rc;
}

void ble_cmd_init(void)
{
    int rc;

    ble_svc_gatt_init();

    rc = ble_gatts_count_cfg(gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "统计 GATT 服务失败: %d", rc);
        return;
    }

    rc = ble_gatts_add_svcs(gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(BLE_TAG, "注册 GATT 服务失败: %d", rc);
        return;
    }

    ESP_LOGI(BLE_TAG, "GATT 就绪：FFE0 服务 / FFE1+FFE2 指令协议 / FFE3 串口镜像(Notify)");
}

bool ble_cmd_available(void)
{
    return rx_index > 0;
}

char ble_cmd_get(void)
{
    if (rx_index <= 0) return '\0';
    char c = rx_buffer[0];
    for (int i = 0; i < rx_index - 1; i++) rx_buffer[i] = rx_buffer[i + 1];
    rx_index--;
    return c;
}

int ble_cmd_get_message(char *buf, int buf_len)
{
    if (buf == NULL || buf_len <= 0 || rx_index == 0) return 0;

    int copy_len = (rx_index < buf_len) ? rx_index : buf_len - 1;
    memcpy(buf, rx_buffer, (size_t)copy_len);
    buf[copy_len] = '\0';

    rx_index = 0;
    memset(rx_buffer, 0, RX_BUFFER_SIZE);

    return copy_len;
}

void ble_cmd_set_callback(ble_cmd_callback_t callback)
{
    cmd_callback = callback;
}

int ble_send_response(const char *message, int len)
{
    if (current_conn_handle == GATT_CONN_NONE || tx_char_handle == 0) return -1;
    return send_notification(current_conn_handle, tx_char_handle,
                             (uint8_t *)message, (uint16_t)len);
}

bool gatt_svc_is_connected(void)
{
    return current_conn_handle != GATT_CONN_NONE;
}

/* ---------------- ★ 2026-12-28：串口镜像（FFE3 Notify）辅助 ---------------- */

bool gatt_svc_console_ready(void)
{
    return current_conn_handle != GATT_CONN_NONE && console_subscribed && console_char_handle != 0;
}

int gatt_svc_console_send(const char *data, int len)
{
    if (!gatt_svc_console_ready()) return -1;
    if (data == NULL || len <= 0) return 0;
    return send_notification(current_conn_handle, console_char_handle,
                             (uint8_t *)data, (uint16_t)len);
}

uint16_t gatt_svc_mtu(void)
{
    if (current_conn_handle == GATT_CONN_NONE) return BLE_ATT_MTU_DFLT;
    return ble_att_mtu(current_conn_handle);
}

void gatt_svc_gap_event_handler(struct ble_gap_event *event)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        current_conn_handle = event->connect.conn_handle;
        console_subscribed = false;      /* 新连接：等重新订阅 FFE3 */
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        current_conn_handle = GATT_CONN_NONE;
        console_subscribed = false;      /* 断连清订阅状态（重连要重新订阅） */
        rx_index = 0;
        memset(rx_buffer, 0, RX_BUFFER_SIZE);
        /* ★ v2 (C4/整改 #3)：通知 ble_cmd 断连（清速度/模式/跳跃busy） */
        ble_link_notify_disconnect();
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        /* ★ 2026-12-28：跟踪 FFE3 的 CCCD 订阅状态（gap.c 转发过来） */
        if (event->subscribe.attr_handle == console_char_handle) {
            console_subscribed = event->subscribe.cur_notify;
            ESP_LOGI(BLE_TAG, "FFE3 串口镜像订阅: %d", (int)console_subscribed);
        }
        break;

    default:
        break;
    }
}

void gatt_svc_console_set_input_cb(gatt_svc_console_in_cb_t cb)
{
    console_in_cb = cb;
}

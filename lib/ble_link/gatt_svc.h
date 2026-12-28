#ifndef BLE_GATT_SVC_H
#define BLE_GATT_SVC_H

#include <stdbool.h>
#include <stdint.h>
#include "host/ble_gap.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 服务 UUID FFE0 / RX FFE1(Write) / TX FFE2(Read+Notify) */
void ble_cmd_init(void);

bool ble_cmd_available(void);
char ble_cmd_get(void);
int  ble_cmd_get_message(char *buf, int buf_len);

typedef void (*ble_cmd_callback_t)(const char *cmd, int len);
void ble_cmd_set_callback(ble_cmd_callback_t callback);

int  ble_send_response(const char *message, int len);

/* 当前是否有手机连着 */
bool gatt_svc_is_connected(void);

void gatt_svc_gap_event_handler(struct ble_gap_event *event);

/* ★ 2026-12-28：串口镜像 FFE3（Notify）
 * 已连接 且 FFE3 的 CCCD 已订阅 → 才能往 FFE3 通知 */
bool gatt_svc_console_ready(void);

/* 往 FFE3 发一条通知（原样字节，不加换行）。
 * 返回 0 = 成功交给 NimBLE；非 0 = 失败。len 须 <= gatt_svc_mtu()-3。 */
int  gatt_svc_console_send(const char *data, int len);

/* 当前连接协商到的 ATT MTU（未连返回 23） */
uint16_t gatt_svc_mtu(void);

/* ★ 2026-12-28 v2.3《双端约定-蓝牙串口桥》：FFE4 = 串口输入（App→ESP32，原始字节）
 *  回调收到原始字节（不解析、不改写）→ 通常逐字节 console_inject_byte。 */
typedef void (*gatt_svc_console_in_cb_t)(const char *data, int len);
void gatt_svc_console_set_input_cb(gatt_svc_console_in_cb_t cb);

#ifdef __cplusplus
}
#endif
#endif

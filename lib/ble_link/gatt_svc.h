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

#ifdef __cplusplus
}
#endif
#endif

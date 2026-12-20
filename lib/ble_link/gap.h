#ifndef BLE_GAP_H
#define BLE_GAP_H

#include "host/ble_gap.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_GAP_APPEARANCE_GENERIC_TAG 0x0200
#define BLE_GAP_URI_PREFIX_HTTPS 0x17
#define BLE_GAP_LE_ROLE_PERIPHERAL 0x00

void adv_init(void);
int  gap_init(void);

/* 本机蓝牙 MAC 字符串（"AA:BB:CC:DD:EE:FF"），adv_init 之后有效 */
const char *gap_local_addr(void);

#ifdef __cplusplus
}
#endif
#endif

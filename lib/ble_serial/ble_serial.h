#ifndef BLE_SERIAL_H
#define BLE_SERIAL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  蓝牙串口透传（2026-12-28）
 *
 *  手机通过 BLE 当串口用：
 *    · 写 FFE3 的原始字节 → console 按键队列（等价于在串口里敲字）
 *    · ESP32 的 stdout（printf / ESP_LOG）→ 照旧写 UART，同时镜像到 FFE4 通知
 *
 *  用法：console_init() 之后、ble_link_init() 之后调用一次。
 *  没有连接时镜像直接丢弃（不攒旧日志）。
 * ============================================================ */

void ble_serial_init(void);

#ifdef __cplusplus
}
#endif
#endif /* BLE_SERIAL_H */

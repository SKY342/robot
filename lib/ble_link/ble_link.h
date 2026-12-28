#ifndef BLE_LINK_H
#define BLE_LINK_H

#include <stdbool.h>
#include <stddef.h>

/* 手机蓝牙列表里看到的名字。
 * 必须和 common.h 里的 BLE_DEVICE_NAME 保持一致。 */
#define BLE_LINK_NAME "WheelFoot_Servo"

#ifdef __cplusplus
extern "C" {
#endif

/* 启动 BLE：初始化 NimBLE、注册 GAP/GATT，开始广播。
 * 在 app_main 里、servo_bus_init() 之后调用。
 * 名字见 BLE_DEVICE_NAME（手机蓝牙列表里搜这个）。 */
void ble_link_init(void);

/* 手机是否已连上 */
bool ble_link_is_connected(void);

/* 本机蓝牙 MAC 字符串，手机扫描时用来确认是哪一台 */
const char *ble_link_addr(void);

/* 取走接收缓冲区里的内容（手机发过来的字节）。
 * 返回实际拷贝的字节数，0 表示没有新数据。缓冲区会被清空。 */
int ble_link_read(char *buf, size_t sz);

/* 主动给手机发一条文本（走 TX 特征通知） */
int ble_link_send(const char *msg);

/* 注册「收到手机数据」的回调。
 * 用途：把手机发的字节转给 console_io，实现蓝牙终端。
 * 回调在 BLE 任务里执行，**不要在里面做慢操作**。 */
typedef void (*ble_link_rx_fn)(const char *data, int len);
void ble_link_set_rx_callback(ble_link_rx_fn fn);

/* ★ v2 (2026-12-16)：断连回调
 *   之前 ble_cmd_on_disconnect() 定义了却没人调用 → 断开后速度/模式残留。
 *   现在 gatt_svc 的 DISCONNECT 事件里会调 ble_link_notify_disconnect()。 */
typedef void (*ble_link_disc_fn)(void);
void ble_link_set_disconnect_callback(ble_link_disc_fn fn);
void ble_link_notify_disconnect(void);

/* ★ 2026-12-28：串口镜像 FFE3（Notify，按 App 侧约定）
 *   ESP32 串口输出 → 由 ble_serial 模块 → FFE3 通知（原样字节，不加 \n）
 *   手机 → 串口输入：走 FFE1 的 T <text>（带转义）
 *
 *   ble_link_console_send(): 原样字节、不追加换行，内部按 ATT MTU 自动分片。
 *   返回成功提交的字节数；未连接/未订阅 FFE3 → 返回 0。 */
bool ble_link_console_ready(void);
int  ble_link_console_send(const char *data, int len);

/* ★ 2026-12-28 v2.3：FFE4 = 串口输入（App→ESP32 原始字节）
 *   注册后：FFE4 收到的每个字节 → 回调（ble_serial 里就是逐字节 console_inject_byte） */
typedef void (*ble_link_console_in_fn)(const char *data, int len);
void ble_link_console_set_input_callback(ble_link_console_in_fn fn);

#ifdef __cplusplus
}
#endif
#endif /* BLE_LINK_H */

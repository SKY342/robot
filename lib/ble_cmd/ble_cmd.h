#ifndef BLE_CMD_H
#define BLE_CMD_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  BLE 指令层
 *
 *  把手机 App 发来的一行 ASCII 文本解析成动作，调用 leg_motion。
 *  协议见 md/BLE控制协议_v1.md
 *
 *  ★ 关键设计：**不再把 App 数据直接灌进 console 菜单队列**。
 *    旧做法是为了「手机也能操作调试菜单」，但那样 App 发 "H 120"
 *    会被拆成 h/e/空格/1/2/0 逐个当按键，菜单会乱。
 *    现在：
 *      - 以 T 开头的行 -> 转给 console（终端调试台复用菜单）
 *      - 其余行 -> 走协议解析
 * ============================================================ */

/* 喂入一行（不带换行符）。会立即分发执行。 */
void ble_cmd_handle_line(const char *line);

/* App 连接状态变化时调用：断开要让动作停下来 */
void ble_cmd_on_disconnect(void);

/* 当前模式：0=平衡（移动+腿高），1=腿部独立 */
int  ble_cmd_get_mode(void);

/* 周期任务：发状态帧 S（5Hz）。需要在 app_main 里 create_task 启动。 */
void ble_cmd_status_task(void *arg);

/* ★ v2 (C9)：阻塞动作（H/L/R）的 worker。
 *   GATT 写回调只记"最新目标"并唤醒它，真正的 leg_motion_* 在这里做，
 *   这样 20Hz 的 V 不会被 H 的 ~1s 阻塞拖死。
 *   在 app_main 的 BLE 初始化之后调用一次。 */
void ble_cmd_worker_start(void);

/* 心跳看门狗用：最后一次收到 V/H 的时间（由 main.c 读） */
bool ble_cmd_link_alive(int within_ms);

#ifdef __cplusplus
}
#endif
#endif /* BLE_CMD_H */

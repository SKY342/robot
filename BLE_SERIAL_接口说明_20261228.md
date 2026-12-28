# BLE 串口镜像 · 固件侧实现说明（2026-12-28）

> 依据 App 侧约定：`E:\self_software\BLEwifi\ESP32端接口约定-串口镜像FFE3-20261228.md`
> 状态：**已实现，编译通过（`pio run -j 1` SUCCESS，0 warning）；未烧机实测。**
> 改动：`robot/lib/ble_link/{gatt_svc.c,gatt_svc.h,gap.c,ble_link.c,ble_link.h}`、
>       `robot/lib/ble_cmd/ble_cmd.c`、`robot/lib/ble_serial/`（新增）、`robot/src/main.cpp`

---

## 1. 三件事的完成情况

| # | 要求 | 状态 |
|---|---|---|
| 1 | **蓝牙常开** | ✅ `app_main` 里 `console_init(); ble_link_init(); ble_serial_init();` 放在 `#if APP_ROLE` 分支**之前**，所以 FOC 台架 / 旧调试台 / jump_lab 任何入口都有 BLE |
| 2 | **串口输出 → BLE** | ✅ 新增 **FFE3 = Notify**，console 原始输出字节流（printf / ESP_LOG 都走 stdout，被统一的 tee 截到） |
| 3 | **BLE → 串口输入** | ✅ 走 FFE1 的 `T <text>`，已加转义 `\r \n \t \\` → `console_inject` |

⚠ 早先我一度做了「FFE3 写 / FFE4 通知」的方案；看到这份约定后**已全部改成约定的 FFE3 Notify 方案**，FFE4 不存在。

---

## 2. GATT 一览（服务仍是 FFE0）

| 特征 | UUID | 属性 | 方向 | 说明 |
|---|---|---|---|---|
| FFE1 | `0000FFE1-0000-1000-8000-00805F9B34FB` | Write / WriteNoRsp | App→ESP32 | v2 协议指令（V/H/L/S/R/J/M/Q/**T**） |
| FFE2 | `0000FFE2-…` | Read + Notify | ESP32→App | v2 协议应答 S/A/E/M（**末尾有 \n**） |
| **FFE3** | `0000FFE3-0000-1000-8000-00805F9B34FB` | **Notify** | ESP32→App | **串口输出镜像**：原始字节流，无前缀、无 \n、不按行、不分帧 |

- FFE3 订阅方式同 FFE2：写 CCCD 0x2902 = 0x0001。
- 固件在 `BLE_GAP_EVENT_SUBSCRIBE` 里跟踪 FFE3 订阅状态；**断连/重连后要重新订阅**（固件已自动清状态）。
- **分片**：按当前 ATT MTU 自动切（每块 ≤ MTU−3，封顶 240 字节），块间 **5 ms**。
- ⚠ 一条通知可能从**半个汉字**开始（下一条接上）→ App 按字节流累计后再 UTF-8 解码。

---

## 3. 行为细节（固件侧已做）

| 项 | 行为 |
|---|---|
| 何时发 | 只有 **已连接 && FFE3 已订阅** 才发 |
| 未订阅时 | 输出照样进 **4 KB 环形缓冲**（满了丢最旧）→ **订阅后立刻补发最近的输出**（开机菜单、无换行提示符都能看到） |
| 断连 | 订阅状态清掉（要重订阅）；环形缓冲保留 → 重连再订阅还能看到最近一段 |
| printf 会不会被卡 | 不会：`tee_write()` 只做「写回 /dev/console + 入环」立刻返回；另有 `bleser` 任务负责 drain |
| UART 原路 | 不受影响：tee 先 `write(/dev/console)`（原样），再入环 |
| 防递归 | 发送期间置 mute 标志 → NimBLE 的 ESP_LOG 不再回灌环 |
| 显著改动 | `ble_link_init()` 从 `#if USE_OLD_DEBUG_UI` 里移出，提到公共初始化（`APP_ROLE==2` 的 FOC 台架入口现在也开 BLE） |

---

## 4. 接口函数（固件 C API，软件端不直接调，供对接）

### 4.1 `ble_serial.h`（新，robot/lib/ble_serial/）

```c
void ble_serial_init(void);
/* 安装 stdout 镜像（VFS /bletee） + 起 bleser 发送任务。
 * 必须在 console_init() 之后、ble_link_init() 之后调用一次。 */
```

### 4.2 `ble_link.h`（应用层用）

```c
bool ble_link_console_ready(void);
/* 已连接 且 FFE3 已订阅 */

int  ble_link_console_send(const char *data, int len);
/* 原样字节 → FFE3 通知；不加换行；按 MTU 自动分片；
 * 返回成功提交的字节数（0 = 没就绪 / 未发出去） */
```

### 4.3 `gatt_svc.h`（底层，给 ble_link 用）

```c
bool gatt_svc_console_ready(void);
int  gatt_svc_console_send(const char *data, int len);  /* 单条通知，len ≤ mtu−3 */
uint16_t gatt_svc_mtu(void);                            /* 当前 ATT MTU，未连 = 23 */
```

（v2 的老接口不变：`ble_link_send()` 仍带 \n → 别拿它当镜像。镜像用的是
`ble_link_console_send()` → `gatt_svc_console_send()` → `send_notification()`。）

### 4.4 `T` 转义（ble_cmd.c）

```
T 120\r   → 注入 "120" + 回车（= 串口里打完 120 按回车）
T \r      → 只注入回车
T 3       → 注入 "3"（旧行为不变）
```

支持 `\r` `\n` `\t` `\\`；其它 `\x` 原样保留两个字符。

---

## 5. 上电后的串口日志新增（确认固件生效）

```
[ble_serial] 串口镜像就绪：FFE3 通知=console 输出镜像；串口输入走 FFE1 的 T <text>
```
以及 GATT 就绪日志变成了 `FFE0 服务 / FFE1+FFE2 指令协议 / FFE3 串口镜像(Notify)`。

---

## 6. 未验证 / 待办

- ❌ **未烧机实测**（只做过编译级自检：`pio run -j 1` SUCCESS，0 warning）。
- ❌ FFE3 订阅靠 `BLE_GAP_EVENT_SUBSCRIBE → gatt_svc_gap_event_handler`（gap.c 已转发）。
- ❌ 真实吞吐/MTU 分片/断连重订阅，需要实机（明天原位测试）。

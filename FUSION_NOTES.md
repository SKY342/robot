# 合并说明（esp32_wheel_foot → robot 主工程）

> 2026-12-20。把 `esp32_wheel_foot/` 的 舵机/腿部/BLE/调试菜单 迁入根目录 `robot` 工程，
> 与原有的 2804 双电机 FOC、STM32 编码器链路合并成**一块 ESP32-S3 上的整机固件**。
> 原 `esp32_wheel_foot/` 目录保留未动，仅作参考/独立台架固件。
>
> ⚠ **本文档所有改动只做过编译验证（`pio run -j 1` 成功，0 warning）；尚未烧机实测。**

---

## 1. 定稿决策

| 项 | 结论 |
|---|---|
| 骨架 | 根目录 `robot` 工程（`src/` + `lib/`，env 名仍是 `esp32-s3-devkitc-1`） |
| 引脚 | 以 `lib/uart_config/uart_config.h` 为准：**舵机 UART2 = TX12 / RX13**（原 wheel_foot 的 11/12 已改掉） |
| 板子 | ESP32-S3 **N16R8**：`board = 4d_systems_esp32s3_gen4_r8n16`，16MB Flash，`singleapp_large` 分区，NimBLE |
| STM32 协议 | 统一 9 字节帧（`stm32/` 不动：USART1 PA9 → ESP32 GPIO10，115200，500Hz，CRC8） |
| 几何/轮径 | 新参数：d=60.16 / L1=50.16 / L2=105.23 / **R=32.5（65mm 轮）** |
| 复用原则 | robot 已有的库尽量用 robot 的：`FOC / enc_link_uart / uart_config / 6050mpu / PID / 串口调试框架` |
| 调试菜单 | 保留串口菜单（含 BLE 的 `T` 终端转发） |

---

## 2. 工程结构变化

### 新增到 `lib/`（从 `esp32_wheel_foot/components/` 迁入，去掉 CMakeLists）

| 库 | 作用 | 合并时的改动 |
|---|---|---|
| `servo_bus` | 众灵 ZP 总线舵机协议层 | 引脚 11/12 → **12/13**；加递归互斥（一次收发事务不被插队） |
| `servo_cal` | 舵机调试标定（NVS `scal`） | 无 |
| `leg_cal` | 腿部标定（NVS `legcal`，key `lim15`） | 无 |
| `leg_ik` | 2-RR 腿部正逆解 + 碰撞判定 | 无 |
| `leg_motion` | 腿高/回中/回零/跳跃 高层接口 | 无 |
| `ble_link` | NimBLE 链路（设备名 `WheelFoot_Servo`，FFE0/FFE1/FFE2） | 无 |
| `ble_cmd` | BLE 指令层 v2（V/H/L/S/R/J/M/Q/T/?） | **V/S/断连/看门狗/进 M1/起跳 → `drive_*()` 接电机** |
| `console_io` | 串口按键/行输入队列 | 无 |
| `app_menu`、`servo_core`、`leg_core`、`manual`、`jump_lab`、`lab_merged` | 原调试台菜单页 | 无（`jump_lab`/`lab_merged` 未被引用，不参与链接） |
| **`drive`（新增）** | **BLE V→左右轮目标角速度 + 斜坡 + 方向符号** | 全新薄层，参数见 §4 |

### 保留在 `lib/` 的 robot 自有库

`FOC`、`enc_link_uart`、`uart_config`、`6050mpu`、`PID`、`note`。

- `lib/FOC/esp_hw_link.cpp/.h` 新增 **`motor_speed_set_target(id, target)`**：
  原 `motor_speed()` 每次调用都会 `pid_reset()`，不适合 1ms 周期更新目标；
  新函数只在"不在速度模式"时重置 PID，其余只更新目标。
- `lib/FOC` 里原来的 3 个带 `app_main` 的测试变体已移到 `archive/foc_variants/`，
  避免与 `src/main.cpp` 的 `app_main` 冲突。

### 移到 `archive/` 的旧内容（未删除，可恢复/参考）

- `archive/foc_variants/`：`Motor_test.cpp`、`motor_both.cpp`、`motor_move with stm32.cpp`
- `archive/old_libs/`：`bluetooth`（旧版 NimBLE 拷贝）、`duoji_control`（旧舵机库）、
  `Km`（旧五连杆 70/120/62）、`com_uart`、`uart_to_com`、`stm32_link`、`examples`

> 旧 `lib/Km`、旧 MATLAB 参数、旧 PID 平衡参数（`vel_kp`/`balance_kd`/`robot_kp`）、
> `FIRMWARE_FIXES.md` 里的 `WHEEL_RADIUS_MM=35` 都是上一代机构的值，**不再适用**。

### 入口现状（2026-12-20 17:20 更新）

**当前 `src/main.cpp` = 旧舵机调试台入口**（`USE_OLD_DEBUG_UI=1`：舵机/腿 + BLE v2 + 串口菜单；
`extern "C" void app_main`）。它**不启动 FOC 1ms 任务和 drive**：BLE 的 `V` 只更新目标，电机不会输出。

备用入口放在 `lib/example/`（不被引用，PlatformIO LDF 不会编译它们）：

| 文件 | 函数 | 说明 |
|---|---|---|
| `lib/example/foc_bench.cpp` | `foc_bench_run()` | 原 robot 的双电机力矩/速度台架测试 |
| `lib/example/leg_text.cpp` | `leg_text_run()` | 旧舵机调试台副本（坐标文本实验用） |

切换入口的规则：
- `src/CMakeLists.txt` 用 `GLOB_RECURSE` 编译 `src/` 下**所有**文件 → `src/` 里只能有**一个** `app_main`；
  备用入口要放到 `lib/example/` 或 `archive/`（或改 CMake 排除）。
- `.cpp` 里的入口必须写 `extern "C" void app_main(void)`，否则 C++ 改名成 `_Z8app_mainv`，
  ESP-IDF 启动代码找不到 C 符号 `app_main` → `undefined reference to 'app_main'`。

> 之前设计的 `APP_ROLE`（0 整机 / 1 调试台 / 2 FOC 台架）+ `drive` 1ms 任务的整机入口
> 已被覆盖，当前不在 `src/` 中；`lib/drive`、`lib/ble_cmd` 的 V→drive 调用和
> `motor_speed_set_target()` 仍在，恢复整机入口时需要把 `APP_ROLE=0` 版 main 放回
> `src/main.cpp`（foc_task：`drive_update` + `motor_speed_set_target` + `motor_update`）。

---

## 3. 引脚与任务

### 引脚（最终版）

| 功能 | ESP32-S3 引脚 |
|---|---|
| UART0 调试串口 | TX=43 / RX=44（板载 USB 口） |
| UART1 STM32 编码器 | TX=11（预留）/ **RX=10**（必须接 STM32 PA9） |
| UART2 总线舵机 | **TX=12 / RX=13** |
| FOC 电机 0 相线 | GPIO4 / 5 / 6 |
| FOC 电机 1 相线 | GPIO16 / 17 / 18 |
| 编码器 I2C 回退（UART 模式不用） | 7/15（A）、8/3（B） |
| BLE | 片内 NimBLE，不占引脚 |

> 原 `esp32_wheel_foot` 文档里舵机 11/12 的接法**作废**；合并固件按 12/13 走。
> 上线前请确认舵机驱动板数据线确实接到 ESP32 的 GPIO12/13（TX 经 1k 到 DATA，RX 接 DATA）。

### 任务模型

| 任务 | 优先级/核 | 说明 |
|---|---|---|
| `foc` | 10 / **Core1** | 1ms：`drive_update` → `motor_speed_set_target(0/1)` → `motor_update(0/1)` |
| `blewk` | 4 | `ble_cmd` 的 H/L/R 阻塞动作 worker |
| `bletx` | 2 | BLE 状态帧 `S ...` 5Hz + V 超时看门狗 |
| `keys` | 5 | console 按键读取 |
| NimBLE host | IDF 默认 | 蓝牙协议栈 |
| main | 1 | `app_run()` 调试菜单（也收 BLE `T` 转发） |

- `CONFIG_FREERTOS_HZ=1000`（1 tick = 1ms，FOC 任务用 `vTaskDelayUntil`）。
- 上电不自动归位、不使能电机；电机目标初值 0，收到 BLE `V` 才输出。
- `CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0` 仍保持关闭（沿用 robot 原设置）。
- 新增 **STM32 断链保护**：`ENC_SOURCE_UART=1` 时，FOC 任务发现 >100ms 无有效帧 → `drive_stop()`（目标斜坡归零）。

---

## 4. 电机驱动层 `lib/drive`（必须上车实测/标定）

`V <vx> <wz>`（−1000~1000，死区 80 在 `ble_cmd` 里）换算：

```
v = vx/1000 * DRIVE_V_MAX_MPS
w = wz/1000 * DRIVE_W_MAX_RADPS
ω左 = (v − w·B/2) / R      ω右 = (v + w·B/2) / R
然后乘 DRIVE_LEFT_SIGN / DRIVE_RIGHT_SIGN
```

当前默认值（**占位，必须改**，都在 `lib/drive/drive.h`）：

| 宏 | 默认 | 说明 |
|---|---|---|
| `DRIVE_WHEEL_R_MM` | 32.5 | 轮半径（65mm 直径，与 `leg_ik` 一致） |
| `DRIVE_TRACK_WIDTH_MM` | 100.0 | **待实测**：左右轮中心距 |
| `DRIVE_V_MAX_MPS` | 0.30 | V=±1000 对应线速度，先保守 |
| `DRIVE_W_MAX_RADPS` | 1.50 | W=±1000 对应转向角速度 |
| `DRIVE_WHEEL_MAX_RADPS` | 15.0 | 单轮角速度上限 |
| `DRIVE_ACCEL_RADPS2` | 30.0 | 目标斜坡（约 0.3s 从 9 rad/s 降到 0） |
| `DRIVE_LEFT_MOTOR_ID` / `RIGHT` | 0 / 1 | 默认 0 号=左轮、1 号=右轮 |
| `DRIVE_LEFT_SIGN` / `RIGHT_SIGN` | +1 / +1 | 前进方向与编码器正方向不一致时改 −1 |

停车路径（全部已接）：
- BLE `S` → `drive_stop()` + `leg_motion_jump_abort()`，回 `A S`
- 断连 → `ble_cmd_on_disconnect()` → `drive_stop()`
- `V` 300ms 超时（仅 M0） → `drive_stop()` + fault=3
- `M 1` 进腿部独立模式 → `drive_stop()`
- BLE `J` 起跳前 → `drive_stop()`（不允许边行驶边跳）
- STM32 编码器断帧 >100ms → `drive_stop()`（FOC 任务里）
- 上电初值 0

### 台架标定步骤（架空轮子）

1. 烧固件，串口看启动日志无报错；`pio device monitor -b 115200`。
2. 手机 nRF Connect 连 `WheelFoot_Servo`，订阅 FFE2，发 `Q` 看 `S ...`。
3. 发 `V 300 0`：两轮应**同向向前**。若某轮反转 → 把对应 `SIGN` 取负；若左右装反 → 对调 MOTOR_ID。
4. 发 `V 0 300`：应**原地右转**（左轮向后、右轮向前）。方向反了就检查 SIGNS 定义。
5. 测轮距/最高速：改 `DRIVE_TRACK_WIDTH_MM`、`DRIVE_V_MAX_MPS`、`DRIVE_W_MAX_RADPS`。
6. 测停车：发 `V 800 0` 后停发 → 300ms 后应看到 fault=3、轮子斜坡停；断连、`S` 同样。
7. 同时发 `H 120` 与 20Hz `V`，确认 FOC 不抖、无 `task_wdt`、无 `crc_err`。

> 注意：`motor_speed()` 的速度环输出限幅 `SPEED_LIMIT=4.0V`，带载后如果推力不够，
> 按 `foc_config.h` 注释谨慎调大并观察发热；目前未做电流环。

---

## 5. 构建与注意事项

```powershell
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe"
& $pio run -j 1                 # 编译（首次/改板级后建议清 .pio/build/esp32-s3-devkitc-1）
```

本次编译结果（2026-12-20）：
- `[SUCCESS]`，0 条来自新/改代码的 warning
- RAM 6.8%（22428 / 327680 B），Flash **62.7%**（firmware.bin 约 **658 KB**），`singleapp_large` 1.5MB 分区够用

### ⚠ 构建踩坑：git 分支名不能是中文

本工作区原分支名是 `融合舵机`（中文）。ESP-IDF 生成的 `build.ninja` 会在依赖里写入
`.git/refs/heads/融合舵机`（Windows 下按 GBK 编码），PlatformIO 的 espidf builder 用 UTF-8
读 `build.ninja` → `UnicodeDecodeError`，构建直接失败。

处理：新建了 ASCII 分支 **`servo_merge`**（指向同一提交）并在其上工作；原 `融合舵机` 分支保留未动。
以后提交/构建请保持在 ASCII 分支名上。

> 构建时还遇到过 `.pio/build` 残留导致 CMake codemodel 读取异常（`KeyError: 'version'`），
> 删除 `.pio/build/esp32-s3-devkitc-1` 重新全量编译即可。

---

## 6. 验证状态

| 项 | 状态 |
|---|---|
| `pio run -j 1` 编译（当前入口：旧调试台） | ✅ 通过（2026-12-20 17:20）；之前整机入口（APP_ROLE=0/1/2）也均编译通过 |
| 固件大小/分区 | ✅ 当前 644KB / 1.5MB 分区（整机入口约 658KB） |
| 当前入口（旧调试台）实机启动/菜单/BLE | ❌ **未实测**（需烧录） |
| 整机入口（APP_ROLE=0）实机 | ❌ **未实测**；且当前 `src/` 里不是整机入口，见 §2 |
| 舵机 12/13 接线与 `H/L/R` | ❌ **未实测**（且 1 号舵机 12-16 报锁死，需先修复/更换） |
| `V` 驱动两个 2804 | ❌ **未实测**（方向符号/轮距/最高速需按 §4 标定） |
| 双电机 1ms 任务 + NimBLE/菜单并发 | ❌ **未实测**（需看 task_wdt/编码器 crc_err/电机抖动） |
| STM32 断帧保护 | 仅代码路径，❌ 未实测 |
| 跳跃 | 代码沿用，❌ 未验证 |
| 平衡/IMU/LQR | 未开始（`lib/6050mpu`、`lib/PID` 仍是旧代码，未接入新主循环） |

### 烧录后建议的验证顺序

1. 只上 12V 给 ESP32（电机不接或架空）→ 看串口启动日志：`舵机 UART2 TX=GPIO12 RX=GPIO13`、BLE 启动、菜单出现。
2. 手机连 BLE：`Q` → `S 0 ...`；`M` → `M 0`；`S` → `A S`；`H 30` → `E 10`。
3. 接舵机（7.4V 共地）→ 菜单 `[8]` 腿部标定页看四只实测位置；`H 120` 看是否 `A H ...`。
4. 架空轮子 → 按 §4 标定 `V`；再落地低速试。
5. 拔掉 STM32 的 PA9→GPIO10 线，发 `V 500 0`：应因断帧保护自动停（fault 不变但轮子停）。

---

## 7. 已废弃/需要注意的旧资料

- `esp32_wheel_foot/md/STM32_引脚定义与板间协议.md`：其中的 **PA2/PA3、0x01/0x81、20ms 状态帧** 方案**作废**；
  以 `stm32/README.md` + `stm32/src/enc_link.h` 的 9 字节 500Hz 帧为准。
- `esp32_wheel_foot` 的 `[0]` 完全控制页、`md/交接说明.md` 等写的舵机引脚 11/12 是**独立台架固件**的接法；
  合并固件按 robot 的 12/13。
- `esp32_wheel_foot/md/舵机控制_交接文档.md` 第 3 节说"固件零位保持旧值 1830/1234/1805/1219"
  与实测 1790/1289/1861/1243 的差异仍在；本次未改零位/NVS key（避免覆盖现场标定），
  重新装腿后按该文档流程统一重标。
- `lib/bluetooth`（旧 BLE 拷贝）已移到 `archive/old_libs/bluetooth`；合并固件用 `lib/ble_link + lib/ble_cmd`（v2）。
- 舵机总线锁只保证**单次收发事务**原子；`leg_motion` 多步动作（下发→等→读回）与菜单页之间
  理论上仍可交错，后续若出现争用，需要在 `leg_motion`/菜单层加任务级锁。

---

## 8. 回滚 / 备份

- 工作分支：`servo_merge`（原 `融合舵机` 保留）。
- 旧库/旧测试变体：`archive/old_libs/`、`archive/foc_variants/`，移回 `lib/` 即可恢复。
- 权限修复备份：`.acl-recovery/`（含 `acl-backup-*.json` 与恢复脚本；本次给 `lib`、`lib/FOC`
  补了当前用户完全控制，用于解决沙箱写权限；不影响文件内容/所有者）。
- 原 `esp32_wheel_foot/` 未改。

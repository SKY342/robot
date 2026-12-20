#include "app_menu.h"

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "servo_bus.h"
#include "servo_cal.h"
#include "servo_core.h"
#include "leg_core.h"
#include "leg_cal.h"
#include "console_io.h"
#include "manual.h"

#define APP_VER "3.2"

static void print_menu(void)
{
    printf("\n---------------- 舵机调试台  v%s ----------------\n", APP_VER);
    printf("  [1] 调零        选舵机(同腿两只一起松力矩) -> 手掰 -> 锁住记角度\n");
    printf("                  p = 把当前位置设为这只舵机的【上电自启位置】\n");
    printf("  [2] 回0位       四只回各自零位 / n 输入任意编码跑到那个点\n");
    printf("  [3] 模式设定    选舵机 -> 设模式 1~8（只设模式，不转）\n");
    printf("  [4] 跳跃测试    选舵机 -> 回1500 -> 马达模式 -> 转一圈 -> 停 -> 回模式1 -> 回1500\n");
    printf("  [5] 改编号      旧ID(255=广播) -> 新ID / 半恢复出厂(PCLEO)\n");
    printf("  [6~9] 旧页保留  蓝牙 / 跳跃模拟 / 腿部标定 / 完全控制（暂不常用）\n");
    printf("--------------------------------------------------\n");
    printf("  [t] 微调：原始编码点动 / 去 1200·1800 / 写开机位(PCSD)\n");
    printf("  [f] ★急救：把四只舵机强制切回舵机模式1（马达模式卡住时用）\n");
    printf("  [i] 使用说明   [h] 重印菜单\n");
    printf("--------------------------------------------------\n");
    printf("按键 > ");
}

static void print_banner(void)
{
    printf("\n");
    printf("==============================================================\n");
    printf("  轮足机器人 · 舵机调试台  v%s\n", APP_VER);
    printf("  UART2  TX=GPIO%d  RX=GPIO%d  %d 8N1   GND 必须共地\n",
           SERVO_TX_GPIO, SERVO_RX_GPIO, SERVO_BAUD);
    printf("  上电不自检 / 不自动归位 / 不使能电机（动作全部由菜单或 App 触发）\n");
    printf("==============================================================\n");
    printf("  第一次用？按 i 看使用说明\n");
}

void app_run(void)
{
    print_banner();
    print_menu();

    for (;;) {
        char c;
        if (!console_read_key(&c, 3600000)) continue;

        switch (c) {
        case '1': servo_page_zero();      break;
        case '2': servo_page_center();    break;
        case '3': servo_page_mode();      break;   /* 只设模式，不转 */
        case '4': servo_page_jump1();     break;   /* 单只舵机跳跃测试 */
        case '5': servo_page_service();   break;   /* 改编号 / 半恢复出厂 */
        case '6': servo_page_ble();       break;
        case '7': servo_page_jump();      break;
        case '8': leg_page_calib();       break;
        case '9': leg_page_control();     break;
        case 't': servo_page_tune();      break;
        case 'f': {
            /* ★ 急救键：解暂停 -> 切回舵机模式。
             *
             * 什么时候用：跳跃/马达实验后舵机一直转、wasd 失效、
             *             怀疑哪只卡在马达模式了 —— 按一下这个。
             *
             * ★ 只做两件事：PDCT 解冻 + PMOD1 切回舵机模式。
             *   不加 PDST：PDST 是「停止，松力矩」，力矩一松腿会在自重下
             *   掉一截，位置就变了。舵机本来就是锁着的，不需要再刹。
             *   恢复走 no_stop 版，那一版开头不发 PDST。 */
            /* 逐只发 PDCT 而不是用 {} 批量：
             * 花括号批量对 PDPT/PDST/PULR 实测有效，但对 PDCT 没验证过；
             * 急救这次就是来验证「是不是暂停卡住」的，批量万一不生效
             * 会把原因误判成「不是暂停问题」。逐只发还能拿到每只的回包结果。 */
            printf("\n[急救] 1/2 四只逐只继续（PDCT 解除暂停）...\n");
            int resumed = 0;
            for (uint8_t id = 1; id <= 4; id++) {
                servo_err_t e = servo_resume(id);
                printf("[急救]   %u 号 PDCT -> %s\n",
                       (unsigned)id, servo_err_name(e));
                if (e == SERVO_OK) resumed++;
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            printf("[急救]   PDCT 回包 %d/4（回包不代表一定动了，只代表它听见了）\n",
                   resumed);
            vTaskDelay(pdMS_TO_TICKS(120));

            printf("[急救] 2/2 把四只舵机切回舵机模式 1（保力矩，不发 PDST）...\n");
            int n = servo_recover_to_servo_mode_no_stop();
            printf("[急救] 完成：%d/4 只现在处于舵机模式\n", n);

            /* ★ 模式变过 -> 舵机内部启动位(PCSD)失效，必须重写。
             * 因为 PCSD 存的是 PWM 数值，模式一换含义全变。 */
            if (servo_last_recover_switched_mode()) {
                leg_cal_force_boot_rewrite();
                printf("[急救] 模式变更 -> 标记启动位失效\n");
                printf("[急救] ★ 请断电再上电，让它自动重写启动位并归位\n");
            }
            if (n == 4) {
                printf("[急救] 全部正常，可以继续调试\n");
            } else {
                printf("[急救] ⚠ 还有 %d 只没切回来。\n", 4 - n);
                printf("[急救]   请断电重启，或到 [3] 马达模式页逐只手动切。\n");
                printf("[急救]   注意：模式存在舵机 EEPROM，断电不会丢。\n");
            }
            break;
        }
        case 'i': manual_show();          break;
        case 'h':                         break;
        default:
            printf("\n[!] 主菜单不认 '%c'，可用：1~9 / t / f / i / h\n", c);
            break;
        }
        print_menu();
    }
}

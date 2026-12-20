#ifndef SERVO_CORE_H
#define SERVO_CORE_H

#ifdef __cplusplus
extern "C" {
#endif

/* 上电纠偏：把四只舵机摆到 leg_cal 里记录的零位，连发两次并核对补发。
 * 放在 servo_bus_init() 之后、ble_link_init() 之前调用。 */
void servo_core_powerup_zero(void);

/* 功能页，各自循环到按对应键返回 */
void servo_page_zero(void);     /* [1] 调零（同腿成对松力矩） */
void servo_page_center(void);   /* [2] 全部回机械零位 */
void servo_page_motor(void);    /* [3-旧] 马达模式试用（菜单已不再挂这个） */
void servo_page_mode(void);     /* [3] 模式设定：只设模式，不转 */
void servo_page_jump1(void);    /* [4] 单只舵机跳跃测试（原总线探测页） */
void servo_page_probe(void);    /* [4] 总线探测 / 读电压 */
void servo_page_service(void);  /* [5] 舵机维护：改 ID / 半恢复出厂 */
void servo_page_ble(void);      /* [6] 蓝牙 */
void servo_page_jump(void);     /* [7] 跳跃模拟（台架极端工况） */
void servo_page_tune(void);     /* [t] 微调：原始 PWM 点动 / 写开机位(PCSD) */

#ifdef __cplusplus
}
#endif
#endif /* SERVO_CORE_H */

#ifndef MOTOR_DEBUG_H
#define MOTOR_DEBUG_H

#ifdef __cplusplus
extern "C" {
#endif

/* [2] 电机调试的三个页（各自循环到按 q 返回）。
 *   2.1 编码器读取   motor_debug_page_encoder()  → 两路 rad/s
 *   2.2 陀螺仪读取   motor_debug_page_gyro()     → roll/pitch/yaw (度)
 *   2.3 双电机闭环   motor_debug_page_drive()    → PID 速度环
 * 三个页第一次用会惰性初始化：enc_init()（UART1 编码器帧）；
 * 2.3 还会调 motor_foc_init()；2.2 调 mpu6050_init()。 */
void motor_debug_page_encoder(void);
void motor_debug_page_gyro(void);
void motor_debug_page_drive(void);

#ifdef __cplusplus
}
#endif
#endif /* MOTOR_DEBUG_H */

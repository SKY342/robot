#ifndef JUMP_LAB_H
#define JUMP_LAB_H

#ifdef __cplusplus
extern "C" {
#endif

/* 跳跃实验台（单舵机台架）。
 *
 * 这是**替代旧调试台**的新入口：上电直接进这一页，不再做上电自检、
 * 不再归位、不初始化运动层。旧调试台（app_run）代码原样保留，
 * 只要把 main.c 最后一行换回 app_run() 就能切回去。
 *
 * 只依赖 servo_bus + console_io，不碰 leg_cal / leg_ik / leg_motion。 */
void jump_lab_run(void);

#ifdef __cplusplus
}
#endif
#endif /* JUMP_LAB_H */

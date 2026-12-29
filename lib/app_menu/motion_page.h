#ifndef MOTION_PAGE_H
#define MOTION_PAGE_H

#ifdef __cplusplus
extern "C" {
#endif

/* [1.5] 带舵机相对位置模型的运动控制页（leg_motion 高层接口的菜单壳）。
 * 循环到按 q 返回，不返回其它值。 */
void motion_page_run(void);

#ifdef __cplusplus
}
#endif
#endif /* MOTION_PAGE_H */

#ifndef LEG_CORE_H
#define LEG_CORE_H

#ifdef __cplusplus
extern "C" {
#endif

/* [8] 腿部标定 / 限位 / 镜像 的交互页，按 0 返回 */
void leg_page_calib(void);

/* [9] 四舵机完全控制（闭环）：wasd 正解 / xy 逆解 / 同步 / 回零 / 修正
 *   每次动作前先读回实测位置，绝不盲推。 */
void leg_page_control(void);

#ifdef __cplusplus
}
#endif
#endif /* LEG_CORE_H */

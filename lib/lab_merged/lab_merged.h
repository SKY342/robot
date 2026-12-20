#ifndef LAB_MERGED_H
#define LAB_MERGED_H

#ifdef __cplusplus
extern "C" {
#endif

/* 合并调试台（2026-12-08）。
 *
 * 目的：把「花括号批量指令验证」和「单只舵机顺序指令 + 指令延时」
 *       做成可复现的测试页，同时保留旧台的三项核心功能：
 *       改编号 / 模式切换 / 零位设定。
 *
 * 不依赖 jump_lab，jump_lab.c 一行没改 —— 切回旧程序只需改 main.c 的 APP_ENTRY。
 */
void lab_merged_run(void);

#ifdef __cplusplus
}
#endif
#endif /* LAB_MERGED_H */

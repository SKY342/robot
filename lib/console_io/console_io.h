#ifndef CONSOLE_IO_H
#define CONSOLE_IO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 把 stdout 设为无缓冲，并起一个任务阻塞读 stdin 单字节（按一下就有反应，不用回车） */
void console_init(void);

/* 读一个按键（已转小写、已过滤 CR/LF）。超时返回 false。 */
bool console_read_key(char *c, uint32_t timeout_ms);

/* 原样读一个字节：不过滤 CR/LF、不改大小写、不回显。
 * 只在按键诊断页用，用来确认终端到底发了什么字节。 */
bool console_read_raw(char *c, uint32_t timeout_ms);

/* **外部输入注入**：把别的通道（蓝牙）收到的字符塞进按键队列。
 * 和串口来的字符完全同权 —— 这样手机连上就能操作同一套菜单。
 * 返回 true = 入队成功（队列满会丢，返回 false）。 */
bool console_inject(const char *s);
bool console_inject_byte(char c);

/* 读一整行（回车结束）。边收边回显，支持退格。用于原始命令调试页。 */
bool console_read_line(char *buf, size_t sz, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
#endif /* CONSOLE_IO_H */

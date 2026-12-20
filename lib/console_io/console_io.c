#include "console_io.h"

#include <stdio.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static QueueHandle_t s_keys;

/* 原样入队：不过滤、不改大小写，行输入和单键输入共用一条队列 */
static void key_task(void *arg)
{
    (void)arg;

    for (;;) {
        uint8_t b = 0;
        int n = read(STDIN_FILENO, &b, 1);
        if (n == 1) {
            char ch = (char)b;
            xQueueSend(s_keys, &ch, pdMS_TO_TICKS(200));
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

static bool raw_get(char *c, uint32_t timeout_ms)
{
    if (!s_keys || !c) return false;
    char v = 0;
    if (xQueueReceive(s_keys, &v, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        *c = v;
        return true;
    }
    return false;
}

void console_init(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    s_keys = xQueueCreate(64, sizeof(char));
    xTaskCreate(key_task, "keys", 3072, NULL, 5, NULL);
}

bool console_read_key(char *c, uint32_t timeout_ms)
{
    if (!c) return false;
    for (;;) {
        char v = 0;
        if (!raw_get(&v, timeout_ms)) return false;
        if (v == '\r' || v == '\n') continue;
        if (v >= 'A' && v <= 'Z') v = (char)(v - 'A' + 'a');   /* 菜单键统一小写 */
        *c = v;
        return true;
    }
}

/* 行输入。
 * 结束条件有三个：
 *   1) 收到 \r 或 \n（正常的回车）
 *   2) 已经打了字，然后静默 AUTO_COMMIT_MS 毫秒 —— 自动当成回车
 *   3) 一个字都没打，静默 timeout_ms 毫秒 —— 返回 false
 * 为什么要第 2 条：很多串口工具（含 VSCode 那个 Serial Monitor）的
 * "行结束符"下拉框可以是 None，或者回车只发 \r、被 IDF 的 CRLF 转换吞掉，
 * 结果就是程序在等一个永远不来的换行 —— 现象是界面卡在 "xxx > " 不动。
 * 加上静默自动提交以后，打一个数字停一下就能过。 */
bool console_read_raw(char *c, uint32_t timeout_ms)
{
    if (!c) return false;
    return raw_get(c, timeout_ms);
}

bool console_inject_byte(char c)
{
    if (!s_keys) return false;
    return (xQueueSend(s_keys, &c, 0) == pdTRUE);
}

bool console_inject(const char *s)
{
    if (!s || !s_keys) return false;
    bool all = true;
    for (const char *p = s; *p; p++) {
        if (!console_inject_byte(*p)) all = false;
    }
    return all;
}

/* ★ 排掉紧跟在后头的 CR/LF。
 *
 * 为什么必须做：串口工具发回车是 CR+LF **两个字节**。
 * read_line 在第一个 \r 处就结束，剩下的 \n 留在队列里 ——
 * 下一个提示符刚一打印出来就读到它，于是"按了回车但一个字都没输"。
 * 实测症状：改编号时输入 255 之后，新 ID 那一步直接报"没读到数字，已取消"。
 *
 * 只丢 CR/LF/退格，其它字节原样塞回队列，不吞用户真正按的键。 */
static void console_drain_eol(void)
{
    for (int i = 0; i < 4; i++) {
        char c = 0;
        if (!raw_get(&c, 30)) return;
        if (c == '\r' || c == '\n' || c == 8 || c == 127) continue;
        (void)xQueueSend(s_keys, &c, 0);      /* 不是换行：塞回队列 */
        return;
    }
}

bool console_read_line(char *buf, size_t sz, uint32_t timeout_ms)
{
    if (!buf || sz < 2) return false;

    size_t   i = 0;
    uint32_t idle = 0;
    bool     auto_done = false;
    const uint32_t AUTO_COMMIT_MS = 800;

    for (;;) {
        char v = 0;
        if (!raw_get(&v, 50)) {
            idle += 50;
            if (i > 0 && idle >= AUTO_COMMIT_MS) {
                auto_done = true;
                break;
            }
            if (i == 0 && idle >= timeout_ms) return false;
            continue;
        }
        idle = 0;

        if (v == '\r' || v == '\n') {
            break;
        }
        if (v == 8 || v == 127) {               /* 退格 */
            if (i > 0) {
                i--;
                printf("\b \b");
            }
            continue;
        }
        if (v >= 32 && v < 127) {               /* 只收可见 ASCII */
            if (i < sz - 1) {
                buf[i++] = v;
                printf("%c", v);                /* 设备端回显，否则看不见自己打的字 */
            }
        }
    }

    buf[i] = '\0';
    printf("\n");
    if (auto_done) printf("  （没收到回车，按静默 %u ms 自动提交）\n", (unsigned)AUTO_COMMIT_MS);

    /* ★ 收完必须排掉紧随的 CR/LF，否则下一个输入会被它当场提交成空行 */
    console_drain_eol();
    return true;
}

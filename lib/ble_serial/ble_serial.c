/* ============================================================
 *  BLE 串口透传（2026-12-28）
 *
 *  - 输出方向：把 stdout 从 /dev/console 改为本文件注册的 VFS /bletee/out。
 *    tee_write() 先把每个字节原样写回 /dev/console（UART 不受影响），
 *    再放进环形缓冲；out_task 按 ATT MTU 分片，从 FFE4 通知发出去。
 *  - 输入方向（v2.3 双端约定）：FFE4 写来的原始字节 → console_inject_byte
 *    （同一条 s_keys 队列，和串口敲键同权）。老的 FFE1 T <text> 仍保留作回退。
 *
 *  ⚠ 只在 ble_link_is_connected() 时攒输出；断开自动清空，
 *    避免重连后先收到一堆旧日志。
 * ============================================================ */

#include "ble_serial.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>

#include "esp_vfs.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ble_link.h"
#include "console_io.h"

#define TEE_BASE   "/bletee"
#define TEE_FILE   "/bletee/out"
#define RING_SIZE  8192

static int s_console_fd = -1;

/* stdout 镜像环形缓冲（满了丢最旧的） */
static char s_ring[RING_SIZE];
static int  s_head = 0;      /* 读位置 */
static int  s_tail = 0;      /* 写位置 */
static int  s_count = 0;
static portMUX_TYPE s_ring_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_out_task = NULL;
static volatile bool s_mute = false;   /* 发送期间：别把 NimBLE 的 log 再灌回环 */

/* ---------------- 环形缓冲 ---------------- */

static void ring_push(const char *d, int n)
{
    if (n <= 0) return;

    portENTER_CRITICAL(&s_ring_mux);
    for (int i = 0; i < n; i++) {
        if (s_count >= RING_SIZE) {
            s_head = (s_head + 1) % RING_SIZE;   /* 满：丢最旧的 */
            s_count--;
        }
        s_ring[s_tail] = d[i];
        s_tail = (s_tail + 1) % RING_SIZE;
        s_count++;
    }
    portEXIT_CRITICAL(&s_ring_mux);
}

static int ring_peek(char *buf, int max)
{
    if (!buf || max <= 0) return 0;

    portENTER_CRITICAL(&s_ring_mux);
    int n = (s_count < max) ? s_count : max;
    for (int i = 0; i < n; i++) {
        buf[i] = s_ring[(s_head + i) % RING_SIZE];
    }
    portEXIT_CRITICAL(&s_ring_mux);
    return n;
}

static void ring_consume(int n)
{
    if (n <= 0) return;
    portENTER_CRITICAL(&s_ring_mux);
    if (n > s_count) n = s_count;
    s_head = (s_head + n) % RING_SIZE;
    s_count -= n;
    portEXIT_CRITICAL(&s_ring_mux);
}

/* ---------------- VFS tee ---------------- */

static ssize_t tee_write(int fd, const void *data, size_t size)
{
    (void)fd;
    if (size == 0) return 0;

    /* 1) 原样写 UART 控制台（原来怎样还怎样） */
    if (s_console_fd >= 0) {
        (void)write(s_console_fd, data, size);
    }

    /* 2) 入环 → 等 FFE3 订阅后由 out_task 发出。
     *    （未订阅/没连时也攒着 → 订阅后能被"补发"看到最近的输出）
     *    s_mute：发送路径里 NimBLE 的日志不再回灌，避免自激。 */
    if (!s_mute) {
        ring_push((const char *)data, (int)size);
    }
    return (ssize_t)size;
}

static int tee_open(const char *path, int flags, int mode)
{
    (void)path; (void)flags; (void)mode;
    return 0;      /* 局部 fd；VFS 会换算成全局 fd */
}

static int tee_close(int fd)
{
    (void)fd;
    return 0;
}

static int tee_fstat(int fd, struct stat *st)
{
    (void)fd;
    if (st) {
        memset(st, 0, sizeof(*st));
        st->st_mode = S_IFCHR;
    }
    return 0;
}

/* ---------------- BLE 串口发送任务 ---------------- */

static void out_task(void *arg)
{
    (void)arg;
    char buf[256];

    for (;;) {
        if (!ble_link_console_ready()) {
            /* 没连 / FFE3 还没订阅：不丢环（订阅后补发最近的输出） */
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        int n = ring_peek(buf, (int)sizeof(buf));
        if (n <= 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        s_mute = true;
        int sent = ble_link_console_send(buf, n);
        s_mute = false;

        if (sent > 0) {
            ring_consume(sent);
            vTaskDelay(pdMS_TO_TICKS(5));      /* 块间 5ms（约定建议 5~10ms） */
        } else if (sent == 0) {
            /* 还没就绪（刚断？）→ 等一会 */
            vTaskDelay(pdMS_TO_TICKS(20));
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));     /* 失败：歇一下再试 */
        }
    }
}

/* ---------------- ★ 2026-12-28 v2.3：FFE4 串口输入 ---------------- */

static void on_console_input(const char *data, int len)
{
    if (!data || len <= 0) return;
    for (int i = 0; i < len; i++) {
        (void)console_inject_byte(data[i]);   /* 和串口敲键同一条队列 */
    }
}

/* ---------------- init ---------------- */

void ble_serial_init(void)
{
    /* 0) 输入：FFE4 原始字节 → console 按键队列（v2.3 双端约定） */
    ble_link_console_set_input_callback(on_console_input);

    /* 1) 输出：发送任务（FFE3 Notify 镜像） */
    if (s_out_task == NULL) {
        xTaskCreate(out_task, "bleser", 3072, NULL, 3, &s_out_task);
    }

    /* 3) stdout 镜像：注册 tee VFS，然后把 stdout 指过去 */
    s_console_fd = open("/dev/console", O_WRONLY);
    if (s_console_fd < 0) {
        printf("[ble_serial] 打不开 /dev/console (%d) → 不装 stdout 镜像（BLE 串口输入仍可用）\n",
               s_console_fd);
        return;
    }

    esp_vfs_t vfs = {0};
    vfs.flags = ESP_VFS_FLAG_DEFAULT;
    vfs.open  = tee_open;
    vfs.close = tee_close;
    vfs.write = tee_write;
    vfs.fstat = tee_fstat;

    esp_err_t err = esp_vfs_register(TEE_BASE, &vfs, NULL);
    if (err != ESP_OK) {
        printf("[ble_serial] esp_vfs_register 失败: %d\n", (int)err);
        return;
    }

    if (freopen(TEE_FILE, "w", stdout) == NULL) {
        printf("[ble_serial] freopen(%s) 失败 → 不装 stdout 镜像\n", TEE_FILE);
        return;
    }
    setvbuf(stdout, NULL, _IONBF, 0);   /* freopen 后重新设成无缓冲 */

    printf("\n[ble_serial] 串口桥就绪：FFE3 通知=串口输出镜像；FFE4 写=串口输入（T <text> 为老固件回退）\n");
}

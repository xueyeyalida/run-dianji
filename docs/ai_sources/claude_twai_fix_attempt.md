以下仅给出 `main/twai_bus.h`、`main/twai_bus.c` 的完整替换内容，以及 `main/CMakeLists.txt` 的最小变更；`dm_link.c`、`dm_link.h`、`main.c` 等无需改动。

**说明**
- `twai_bus.h` 仍提供 `twai_message_t`（`dm_link.c` 直接使用其 `identifier / extd / data_length_code / data` 字段）。该类型由 legacy `driver/twai.h` 头文件提供；这里只借用结构体定义，不再调用任何 legacy `twai_*_v2` 函数。这样 `dm_link.c` 可以完全不动，也不会出现类型重复定义。
- 已按附件中的 `esp_twai.h`、`esp_twai_onchip.h`、`esp_twai_types.h`、`twai_types.h` 核对的字段/符号：
  - `twai_onchip_node_config_t`: `io_cfg.tx/rx/quanta_clk_out/bus_off_indicator`、`clk_src`、`bit_timing.bitrate`、`data_timing`、`timestamp_resolution_hz`、`fail_retry_cnt`、`tx_queue_depth`、`intr_priority`、`flags.enable_self_test/enable_loopback/enable_listen_only/no_receive_rtr/sleep_allow_pd/enable_scheduled_tx`
  - `twai_frame_t`: `header.id/dlc/ide/rtr/fdf/brs/esi`、`buffer`、`buffer_len`、`tx_queue_priority`
  - `twai_event_callbacks_t`: `on_rx_done`、`on_state_change`
  - 函数：`twai_new_node_onchip`、`twai_node_register_event_callbacks`、`twai_node_config_mask_filter`、`twai_node_enable`、`twai_node_disable`、`twai_node_delete`、`twai_node_transmit`、`twai_node_receive_from_isr`、`twai_node_get_info`、`twai_node_recover`
  - 类型/宏：`twai_mask_filter_config_t`（`id/mask/is_ext/no_classic/no_fd/dual_filter`）、`twai_node_status_t.state`、`twai_node_record_t.bus_err_num`、`TWAI_ERROR_BUS_OFF`、`TWAI_FRAME_MAX_LEN`、`TWAI_STD_ID_MASK`、`TWAI_EXT_ID_MASK`、`TWAI_CLK_SRC_DEFAULT`
- 接收改为：`on_rx_done` 中断回调内调用 `twai_node_receive_from_isr()`，把标准帧转成 `twai_message_t` 后通过 `xQueueSendFromISR()` 放入内部队列；`twai_bus_receive()` 从该队列取帧，超时返回 `ESP_ERR_TIMEOUT`，与原接口语义一致。
- 发送使用 `twai_node_transmit()`，`ide=0` 标准帧；`timeout_ms` 作为 TX 队列满时的等待时间。发送缓冲区使用静态缓冲 + 互斥锁，避免多任务并发覆盖，并保证传入驱动的 buffer 在调用期间有效（驱动会把帧拷入内部 TX 队列，队列深度由 `tx_queue_depth=8` 配置）。

---

### `main/twai_bus.h`

```c
#pragma once
/*
 * CAN1 = ESP32-C5 的第二个 TWAI 控制器（controller_id = 1）。
 * TX = GPIO9, RX = GPIO10, 1Mbps, CAN2.0 标准帧。
 *
 * 底层已切换到 ESP-IDF 6.x 新 TWAI 驱动（esp_twai.h / esp_twai_onchip.h）。
 * 对上层（dm_link.c）的接口保持不变。
 */
#include <stdint.h>
#include "esp_err.h"
/*
 * 仅为了沿用 legacy 的 twai_message_t 结构体定义（dm_link.c 直接使用其
 * identifier / extd / data_length_code / data 字段）。
 * 本工程不再调用任何 legacy twai_* 函数。
 */
#include "driver/twai.h"

esp_err_t twai_bus_init(int tx_gpio, int rx_gpio);
esp_err_t twai_bus_send(uint32_t id, const uint8_t *data, uint8_t len, uint32_t timeout_ms);
esp_err_t twai_bus_receive(twai_message_t *msg, uint32_t timeout_ms);
```

---

### `main/twai_bus.c`

```c
#include "twai_bus.h"

#include <string.h>
#include <limits.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_attr.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"

static const char *TAG = "twai_bus";

#define TWAI_BUS_BITRATE_HZ      1000000
#define TWAI_BUS_TX_QUEUE_DEPTH  8
#define TWAI_BUS_RX_QUEUE_DEPTH  32

static twai_node_handle_t s_node = NULL;
static QueueHandle_t s_rx_queue = NULL;
static SemaphoreHandle_t s_tx_mutex = NULL;
static uint8_t s_tx_buf[TWAI_FRAME_MAX_LEN];
static volatile bool s_bus_off = false;

/* ------------------------------------------------------------------ */
/* ISR 回调：只做取帧 + 入队，不能阻塞                                  */
/* ------------------------------------------------------------------ */

static IRAM_ATTR bool twai_bus_rx_done_cb(twai_node_handle_t handle,
                                          const twai_rx_done_event_data_t *edata,
                                          void *user_ctx)
{
    (void)edata;
    (void)user_ctx;

    uint8_t recv_buff[TWAI_FRAME_MAX_LEN];
    twai_frame_t rx_frame = {
        .buffer = recv_buff,
        .buffer_len = sizeof(recv_buff),
    };

    if (twai_node_receive_from_isr(handle, &rx_frame) != ESP_OK) {
        return false;
    }

    uint16_t len = rx_frame.header.dlc;
    if (rx_frame.header.fdf) {
        len = twaifd_dlc2len(rx_frame.header.dlc);
    }
    if (len > TWAI_FRAME_MAX_LEN) {
        len = TWAI_FRAME_MAX_LEN;
    }

    twai_message_t msg = {0};
    if (rx_frame.header.ide) {
        msg.extd = 1;
        msg.identifier = rx_frame.header.id & TWAI_EXT_ID_MASK;
    } else {
        msg.extd = 0;
        msg.identifier = rx_frame.header.id & TWAI_STD_ID_MASK;
    }
    msg.rtr = rx_frame.header.rtr ? 1U : 0U;
    msg.data_length_code = (uint8_t)len;
    for (uint16_t i = 0; i < len; i++) {
        msg.data[i] = recv_buff[i];
    }

    BaseType_t woken = pdFALSE;
    if (s_rx_queue != NULL) {
        xQueueSendFromISR(s_rx_queue, &msg, &woken);
    }
    return woken == pdTRUE;
}

static IRAM_ATTR bool twai_bus_state_change_cb(twai_node_handle_t handle,
                                               const twai_state_change_event_data_t *edata,
                                               void *user_ctx)
{
    (void)handle;
    (void)user_ctx;
    if (edata != NULL && edata->new_sta == TWAI_ERROR_BUS_OFF) {
        s_bus_off = true;
    }
    return false;
}

/* ------------------------------------------------------------------ */
/* bus-off 恢复（任务上下文调用）                                       */
/* ------------------------------------------------------------------ */

static void twai_bus_check_recover(void)
{
    if (!s_bus_off || s_node == NULL) {
        return;
    }

    twai_node_status_t status = {0};
    twai_node_record_t record = {0};
    if (twai_node_get_info(s_node, &status, &record) != ESP_OK) {
        return;
    }

    if (status.state != TWAI_ERROR_BUS_OFF) {
        s_bus_off = false;
        return;
    }

    esp_err_t err = twai_node_recover(s_node);
    if (err == ESP_OK) {
        ESP_LOGW(TAG, "检测到 bus-off，已发起恢复 (bus_err_num=%lu)",
                 (unsigned long)record.bus_err_num);
        s_bus_off = false;
    } else if (err == ESP_ERR_INVALID_STATE) {
        /* 可能已不在 bus-off，或恢复流程已经启动 */
        s_bus_off = false;
    } else {
        ESP_LOGW(TAG, "twai_node_recover 失败: %s", esp_err_to_name(err));
    }
}

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

esp_err_t twai_bus_init(int tx_gpio, int rx_gpio)
{
    if (s_node != NULL) {
        ESP_LOGW(TAG, "TWAI 已初始化，忽略重复调用");
        return ESP_OK;
    }

    s_rx_queue = xQueueCreate(TWAI_BUS_RX_QUEUE_DEPTH, sizeof(twai_message_t));
    if (s_rx_queue == NULL) {
        ESP_LOGE(TAG, "创建 RX 队列失败");
        return ESP_ERR_NO_MEM;
    }

    s_tx_mutex = xSemaphoreCreateMutex();
    if (s_tx_mutex == NULL) {
        ESP_LOGE(TAG, "创建 TX 互斥锁失败");
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        return ESP_ERR_NO_MEM;
    }

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = (gpio_num_t)tx_gpio,
            .rx = (gpio_num_t)rx_gpio,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .clk_src = TWAI_CLK_SRC_DEFAULT,
        .bit_timing = {
            .bitrate = TWAI_BUS_BITRATE_HZ,
        },
        .data_timing = {0},
        .timestamp_resolution_hz = 0,
        .fail_retry_cnt = -1,
        .tx_queue_depth = TWAI_BUS_TX_QUEUE_DEPTH,
        .intr_priority = 0,
        .flags = {
            .enable_self_test = 0,
            .enable_loopback = 0,
            .enable_listen_only = 0,
            .no_receive_rtr = 1,
            .sleep_allow_pd = 0,
            .enable_scheduled_tx = 0,
        },
    };

    esp_err_t err = twai_new_node_onchip(&cfg, &s_node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_new_node_onchip 失败: %s", esp_err_to_name(err));
        s_node = NULL;
        goto fail;
    }

    twai_event_callbacks_t cbs = {
        .on_rx_done = twai_bus_rx_done_cb,
        .on_state_change = twai_bus_state_change_cb,
    };
    err = twai_node_register_event_callbacks(s_node, &cbs, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_node_register_event_callbacks 失败: %s", esp_err_to_name(err));
        goto fail_node;
    }

    /*
     * 标准帧全接收：
     *   mask = 0     -> ID 位全部不关心
     *   is_ext = 0   -> 仅标准 11 位帧
     *   no_fd = 1    -> 仅经典 CAN 帧（排除 FD 帧）
     */
    twai_mask_filter_config_t filter = {
        .id = 0,
        .mask = 0,
        .is_ext = 0,
        .no_classic = 0,
        .no_fd = 1,
        .dual_filter = 0,
    };
    err = twai_node_config_mask_filter(s_node, 0, &filter);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_node_config_mask_filter 失败: %s", esp_err_to_name(err));
        goto fail_node;
    }

    err = twai_node_enable(s_node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_node_enable 失败: %s", esp_err_to_name(err));
        goto fail_node;
    }

    ESP_LOGI(TAG, "TWAI(CAN1) 已启动: TX=GPIO%d RX=GPIO%d %d bps 标准帧",
             tx_gpio, rx_gpio, TWAI_BUS_BITRATE_HZ);
    return ESP_OK;

fail_node:
    twai_node_disable(s_node);
    twai_node_delete(s_node);
    s_node = NULL;
fail:
    vSemaphoreDelete(s_tx_mutex);
    s_tx_mutex = NULL;
    vQueueDelete(s_rx_queue);
    s_rx_queue = NULL;
    return err;
}

/* ------------------------------------------------------------------ */
/* 发送                                                                */
/* ------------------------------------------------------------------ */

esp_err_t twai_bus_send(uint32_t id, const uint8_t *data, uint8_t len, uint32_t timeout_ms)
{
    if (s_node == NULL || s_tx_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (len > TWAI_FRAME_MAX_LEN) {
        len = TWAI_FRAME_MAX_LEN;
    }
    if (len > 0 && data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    twai_bus_check_recover();

    int timeout = (timeout_ms > (uint32_t)INT32_MAX) ? -1 : (int)timeout_ms;

    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);

    if (len > 0) {
        memcpy(s_tx_buf, data, len);
    }

    twai_frame_t frame = {
        .header = {
            .id = id & TWAI_STD_ID_MASK,
            .dlc = len,
            .ide = 0,       /* 标准 11 位帧 */
            .rtr = 0,
            .fdf = 0,
            .brs = 0,
            .esi = 0,
        },
        .buffer = s_tx_buf,
        .buffer_len = len,
        .tx_queue_priority = 0,
    };

    esp_err_t err = twai_node_transmit(s_node, &frame, timeout);

    xSemaphoreGive(s_tx_mutex);
    return err;
}

/* ------------------------------------------------------------------ */
/* 接收                                                                */
/* ------------------------------------------------------------------ */

esp_err_t twai_bus_receive(twai_message_t *msg, uint32_t timeout_ms)
{
    if (s_node == NULL || s_rx_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (msg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_bus_off) {
        twai_bus_check_recover();
    }

    TickType_t ticks = (timeout_ms == UINT32_MAX) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    if (xQueueReceive(s_rx_queue, msg, ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}
```

---

### `main/CMakeLists.txt`（仅增加 `esp_driver_twai`）

```cmake
idf_component_register(
    SRCS
        "main.c"
        "dm_motor.c"
        "twai_bus.c"
        "dm_link.c"
        "console_cmds.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_driver_twai
        console
        esp_timer
)
```

补充说明：`twai_bus_send()` 现在返回的是“帧已成功放入驱动 TX 队列”的结果（`timeout_ms` 用于队列满时等待），不再像 legacy `twai_transmit` 那样等到总线发送完成；`dm_link.c` 的寄存器读靠随后等待应答超时判断，控制任务忽略返回值，因此行为不受影响。

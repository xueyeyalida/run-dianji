### `twai_bus.h`

```c
#pragma once

/*
 * CAN1：ESP32-C5，使用 ESP-IDF 6.1.1 新版 TWAI 驱动。
 * TX = GPIO9，RX = GPIO10，1Mbps，CAN 2.0 标准数据帧。
 */

#include <stdint.h>
#include "esp_err.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 上层接收接口兼容类型。
 * 保留 dm_link.c 使用的 twai_message_t 类型及字段。
 */
typedef struct {
    uint32_t identifier;
    uint8_t data_length_code;
    uint8_t data[8];
    uint8_t extd;
    uint8_t rtr;
} twai_message_t;

esp_err_t twai_bus_init(int tx_gpio, int rx_gpio);

esp_err_t twai_bus_send(uint32_t id,
                        const uint8_t *data,
                        uint8_t len,
                        uint32_t timeout_ms);

esp_err_t twai_bus_receive(twai_message_t *msg,
                           uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
```

### `twai_bus.c`

```c
#include "twai_bus.h"

#include <stdbool.h>
#include <limits.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_attr.h"
#include "esp_log.h"

#define TWAI_BITRATE        1000000
#define RX_QUEUE_DEPTH      32
#define TX_QUEUE_DEPTH      8

/*
 * TX 驱动队列 8 帧，加上硬件正在发送的 1 帧。
 * 每个槽独立保存帧描述符和数据，直到 TX 完成回调。
 */
#define TX_SLOT_COUNT       (TX_QUEUE_DEPTH + 1)

static const char *TAG = "twai_bus";

static twai_node_handle_t s_bus = NULL;
static QueueHandle_t s_rx_queue = NULL;
static QueueHandle_t s_tx_free_queue = NULL;
static SemaphoreHandle_t s_tx_mutex = NULL;

typedef struct {
    twai_frame_t frame;
    uint8_t data[TWAI_FRAME_MAX_LEN];
} tx_slot_t;

static DRAM_ATTR tx_slot_t s_tx_slots[TX_SLOT_COUNT];

/*
 * 毫秒转换为 FreeRTOS ticks，向上取整。
 * 保证非零超时在低 tick 频率下至少等待一个 tick。
 */
static TickType_t timeout_to_ticks(uint32_t timeout_ms)
{
    if (timeout_ms == UINT32_MAX) {
        return portMAX_DELAY;
    }

    uint64_t ticks =
        ((uint64_t)timeout_ms * configTICK_RATE_HZ + 999ULL)
        / 1000ULL;

    if (ticks >= portMAX_DELAY) {
        return portMAX_DELAY - 1;
    }

    return (TickType_t)ticks;
}

static TickType_t remaining_ticks(TickType_t start,
                                  TickType_t total)
{
    if (total == portMAX_DELAY) {
        return portMAX_DELAY;
    }

    TickType_t elapsed = xTaskGetTickCount() - start;

    return elapsed >= total ? 0 : total - elapsed;
}

static int remaining_ms(TickType_t start, uint32_t timeout_ms)
{
    if (timeout_ms == UINT32_MAX) {
        return -1;
    }

    uint64_t elapsed_ms =
        (uint64_t)(xTaskGetTickCount() - start)
        * 1000ULL / configTICK_RATE_HZ;

    if (elapsed_ms >= timeout_ms) {
        return 0;
    }

    uint32_t remain = timeout_ms - elapsed_ms;

    return remain > INT_MAX ? INT_MAX : (int)remain;
}

/* ------------------------------------------------------------------
 * RX 完成回调：ISR 上下文。
 * 仅接收 CAN 2.0 标准数据帧，通过队列按值传递给 RX 任务。
 * ------------------------------------------------------------------ */

static bool IRAM_ATTR rx_done_cb(
    twai_node_handle_t handle,
    const twai_rx_done_event_data_t *edata,
    void *user_ctx)
{
    (void)edata;

    QueueHandle_t queue = (QueueHandle_t)user_ctx;

    uint8_t rx_buffer[TWAI_FRAME_MAX_LEN];

    twai_frame_t rx_frame = {
        .buffer = rx_buffer,
        .buffer_len = sizeof(rx_buffer),
    };

    if (twai_node_receive_from_isr(handle, &rx_frame) != ESP_OK) {
        return false;
    }

    if (rx_frame.header.ide ||
        rx_frame.header.rtr ||
        rx_frame.header.fdf ||
        rx_frame.header.id > TWAI_STD_ID_MASK ||
        rx_frame.header.dlc > TWAI_FRAME_MAX_DLC) {
        return false;
    }

    twai_message_t msg = {0};

    msg.identifier = rx_frame.header.id;
    msg.data_length_code = (uint8_t)rx_frame.header.dlc;
    msg.extd = 0;
    msg.rtr = 0;

    for (uint8_t i = 0; i < msg.data_length_code; ++i) {
        msg.data[i] = rx_buffer[i];
    }

    BaseType_t high_task_woken = pdFALSE;

    /* RX 队列满时丢弃当前帧，ISR 内不阻塞。 */
    xQueueSendFromISR(queue, &msg, &high_task_woken);

    return high_task_woken == pdTRUE;
}

/* ------------------------------------------------------------------
 * TX 完成回调：ISR 上下文。
 * 发送完成或最终发送失败后，将对应 TX 槽归还空闲队列。
 * ------------------------------------------------------------------ */

static bool IRAM_ATTR tx_done_cb(
    twai_node_handle_t handle,
    const twai_tx_done_event_data_t *edata,
    void *user_ctx)
{
    (void)handle;
    (void)user_ctx;

    BaseType_t high_task_woken = pdFALSE;

    for (unsigned i = 0; i < TX_SLOT_COUNT; ++i) {
        if (edata->done_tx_frame == &s_tx_slots[i].frame) {
            tx_slot_t *slot = &s_tx_slots[i];

            xQueueSendFromISR(
                s_tx_free_queue,
                &slot,
                &high_task_woken);

            break;
        }
    }

    return high_task_woken == pdTRUE;
}

/* ------------------------------------------------------------------
 * 总线状态检查及 Bus-off 恢复。
 * 由发送任务调用，调用时持有 s_tx_mutex。
 * ------------------------------------------------------------------ */

static esp_err_t check_bus_state(void)
{
    twai_node_status_t status = {0};

    esp_err_t err = twai_node_get_info(s_bus, &status, NULL);
    if (err != ESP_OK) {
        return err;
    }

    if (status.state == TWAI_ERROR_BUS_OFF) {
        twai_node_recover(s_bus);
        return ESP_ERR_INVALID_STATE;
    }

    return ESP_OK;
}

/* ------------------------------------------------------------------
 * 初始化
 * ------------------------------------------------------------------ */

esp_err_t twai_bus_init(int tx_gpio, int rx_gpio)
{
    if (s_bus != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (tx_gpio != GPIO_NUM_9 || rx_gpio != GPIO_NUM_10) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = ESP_OK;

    s_rx_queue = xQueueCreate(
        RX_QUEUE_DEPTH, sizeof(twai_message_t));

    s_tx_free_queue = xQueueCreate(
        TX_SLOT_COUNT, sizeof(tx_slot_t *));

    s_tx_mutex = xSemaphoreCreateMutex();

    if (!s_rx_queue || !s_tx_free_queue || !s_tx_mutex) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    memset(s_tx_slots, 0, sizeof(s_tx_slots));

    for (unsigned i = 0; i < TX_SLOT_COUNT; ++i) {
        tx_slot_t *slot = &s_tx_slots[i];

        slot->frame.buffer = slot->data;

        xQueueSend(s_tx_free_queue, &slot, 0);
    }

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = GPIO_NUM_9,
            .rx = GPIO_NUM_10,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing = {
            .bitrate = TWAI_BITRATE,
        },
        .fail_retry_cnt = 3,
        .tx_queue_depth = TX_QUEUE_DEPTH,
        .flags = {
            .enable_self_test = 0,
            .enable_loopback = 0,
            .enable_listen_only = 0,
            .no_receive_rtr = 1,
        },
    };

    err = twai_new_node_onchip(&cfg, &s_bus);
    if (err != ESP_OK) {
        goto fail;
    }

    twai_event_callbacks_t callbacks = {
        .on_rx_done = rx_done_cb,
        .on_tx_done = tx_done_cb,
    };

    err = twai_node_register_event_callbacks(
        s_bus, &callbacks, s_rx_queue);

    if (err != ESP_OK) {
        goto fail;
    }

    /*
     * 接收全部 11 位标准 CAN 2.0 数据帧。
     * 包括电机反馈及寄存器应答。
     */
    twai_mask_filter_config_t filter = {
        .id = 0,
        .mask = 0,
        .is_ext = 0,
        .no_classic = 0,
        .no_fd = 1,
        .dual_filter = 0,
    };

    err = twai_node_config_mask_filter(s_bus, 0, &filter);
    if (err != ESP_OK) {
        goto fail;
    }

    err = twai_node_enable(s_bus);
    if (err != ESP_OK) {
        goto fail;
    }

    ESP_LOGI(TAG,
             "CAN1 已启动: TX=GPIO%d RX=GPIO%d 1Mbps 标准帧",
             tx_gpio, rx_gpio);

    return ESP_OK;

fail:
    ESP_LOGE(TAG, "TWAI 初始化失败: %s", esp_err_to_name(err));

    if (s_bus) {
        twai_node_delete(s_bus);
        s_bus = NULL;
    }

    if (s_rx_queue) {
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
    }

    if (s_tx_free_queue) {
        vQueueDelete(s_tx_free_queue);
        s_tx_free_queue = NULL;
    }

    if (s_tx_mutex) {
        vSemaphoreDelete(s_tx_mutex);
        s_tx_mutex = NULL;
    }

    return err;
}

/* ------------------------------------------------------------------
 * 发送标准 CAN 2.0 数据帧。
 * 支持控制任务和控制台任务并发调用。
 * ESP_OK 表示驱动已接受发送请求。
 * ------------------------------------------------------------------ */

esp_err_t twai_bus_send(uint32_t id,
                        const uint8_t *data,
                        uint8_t len,
                        uint32_t timeout_ms)
{
    if (s_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (id > TWAI_STD_ID_MASK || (len > 0 && data == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 保留原接口对长度超过 8 字节的处理方式。 */
    if (len > TWAI_FRAME_MAX_LEN) {
        len = TWAI_FRAME_MAX_LEN;
    }

    TickType_t start = xTaskGetTickCount();
    TickType_t timeout_ticks = timeout_to_ticks(timeout_ms);

    if (xSemaphoreTake(s_tx_mutex, timeout_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = check_bus_state();

    if (err != ESP_OK) {
        xSemaphoreGive(s_tx_mutex);
        return err;
    }

    tx_slot_t *slot = NULL;

    if (xQueueReceive(
            s_tx_free_queue,
            &slot,
            remaining_ticks(start, timeout_ticks)) != pdTRUE) {

        xSemaphoreGive(s_tx_mutex);
        return ESP_ERR_TIMEOUT;
    }

    /*
     * 帧描述符与 payload 均存放于静态 TX 槽。
     * twai_bus_send 返回后仍然有效，直到 TX 完成回调归还槽。
     */
    slot->frame = (twai_frame_t) {
        .header = {
            .id = id,
            .dlc = len,
            .ide = 0,
            .rtr = 0,
            .fdf = 0,
            .brs = 0,
        },
        .buffer = slot->data,
        .buffer_len = len,
    };

    if (len > 0) {
        memcpy(slot->data, data, len);
    }

    /* 新 API 的发送超时单位为毫秒。 */
    err = twai_node_transmit(
        s_bus,
        &slot->frame,
        remaining_ms(start, timeout_ms));

    if (err != ESP_OK) {
        /* 驱动未接受发送请求，立即归还 TX 槽。 */
        xQueueSend(s_tx_free_queue, &slot, 0);
    }

    xSemaphoreGive(s_tx_mutex);

    return err;
}

/* ------------------------------------------------------------------
 * 接收标准 CAN 2.0 数据帧。
 * 在任务上下文等待 RX 队列，兼容原有 dm_link.c。
 * ------------------------------------------------------------------ */

esp_err_t twai_bus_receive(twai_message_t *msg,
                           uint32_t timeout_ms)
{
    if (s_bus == NULL || s_rx_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (msg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (xQueueReceive(s_rx_queue,
                      msg,
                      timeout_to_ticks(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}
```

### `main/CMakeLists.txt`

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

### 说明

- 已根据附件头文件核对全部新 API 函数签名、配置字段、帧字段、回调签名及 `TWAI_ERROR_BUS_OFF` 状态枚举。
- RX 使用 32 帧 FreeRTOS 队列。TX 使用 9 个静态发送槽，由发送完成回调释放，保证帧描述符与数据的生命周期。
- `fail_retry_cnt = 3`，避免无 ACK 时无限重发。
- 新 API 自动分配硬件控制器，附件中的配置结构没有 `controller_id` 字段。本工程仅创建一个 TWAI 节点。
- 三个 `twai_bus_*` 接口及 `dm_link.c` 调用方式保持不变。
- 已依据附件进行代码核对，尚未实际编译或上板验证。

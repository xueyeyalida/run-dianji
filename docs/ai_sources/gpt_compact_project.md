### `CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dm_mit_min)
```

### `sdkconfig.defaults`

```ini
CONFIG_IDF_TARGET="esp32c5"
CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y
CONFIG_SPIRAM=n
CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y
CONFIG_ESP_CONSOLE_SECONDARY_NONE=y
CONFIG_FREERTOS_HZ=1000
```

### `main/CMakeLists.txt`

```cmake
idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES driver console
)
```

### `main/main.c`

```c
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/twai.h"
#include "esp_console.h"
#include "esp_log.h"

#define ESC_ID          1
#define MST_ID          0
#define CAN_TX          GPIO_NUM_9
#define CAN_RX          GPIO_NUM_10
#define CONTROLLER_ID   0       // CAN1：第一个 TWAI 控制器

#define REG_CTRL_MODE   0x0A
#define REG_PMAX        0x15
#define REG_VMAX        0x16
#define REG_TMAX        0x17
#define REG_ESC_ID      0x08
#define REG_MST_ID      0x07
#define REG_CAN_ID      0x7FF

#define CMD_ENABLE      0xFC
#define CMD_DISABLE     0xFD
#define CMD_ZERO        0xFE
#define CMD_CLEAR_ERR   0xFB    // J 系列明确支持，S 系列需实测确认

#define CONTROL_MS      5
#define ONLINE_MS       500
#define SPIN_LIMIT      0.5f

static const char *TAG = "DM";
static twai_handle_t can;
static SemaphoreHandle_t lock;

static float pmax = 12.5f;
static float vmax = 30.0f;
static float tmax = 10.0f;

static bool enabled = false;
static float target_vel = 0.0f;

static struct {
    bool received;
    TickType_t tick;
    float pos, vel, torque;
    uint8_t id, err, mos, rotor;
} fb;

static float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

static uint16_t float_to_uint(float x, float lo, float hi, int bits)
{
    const uint32_t max = (1U << bits) - 1;
    return (uint16_t)((clamp(x, lo, hi) - lo) * max /
                      (hi - lo) + 0.5f);
}

static float uint_to_float(uint16_t x, float lo, float hi, int bits)
{
    return lo + (hi - lo) * x / ((1U << bits) - 1);
}

static esp_err_t can_send(uint32_t id, const uint8_t *data, uint8_t len)
{
    twai_message_t msg = {
        .identifier = id,
        .data_length_code = len,
        .flags = TWAI_MSG_FLAG_NONE,
    };
    memcpy(msg.data, data, len);
    return twai_transmit_v2(can, &msg, pdMS_TO_TICKS(2));
}

static esp_err_t motor_command(uint8_t cmd)
{
    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[7] = cmd;
    return can_send(ESC_ID, d, sizeof(d));
}

static esp_err_t motor_mit(float p, float v, float kp,
                           float kd, float torque)
{
    uint16_t pu = float_to_uint(p, -pmax, pmax, 16);
    uint16_t vu = float_to_uint(v, -vmax, vmax, 12);
    uint16_t ku = float_to_uint(kp, 0, 500, 12);
    uint16_t du = float_to_uint(kd, 0, 5, 12);
    uint16_t tu = float_to_uint(torque, -tmax, tmax, 12);

    uint8_t d[8] = {
        pu >> 8,
        pu & 0xFF,
        vu >> 4,
        ((vu & 0x0F) << 4) | (ku >> 8),
        ku & 0xFF,
        du >> 4,
        ((du & 0x0F) << 4) | (tu >> 8),
        tu & 0xFF,
    };

    return can_send(ESC_ID, d, sizeof(d));
}

static void parse_feedback(const twai_message_t *msg)
{
    if (msg->extd || msg->rtr ||
        msg->identifier != MST_ID || msg->data_length_code != 8)
        return;

    const uint8_t *d = msg->data;
    if ((d[0] & 0x0F) != (ESC_ID & 0x0F))
        return;

    uint16_t p = ((uint16_t)d[1] << 8) | d[2];
    uint16_t v = ((uint16_t)d[3] << 4) | (d[4] >> 4);
    uint16_t t = ((uint16_t)(d[4] & 0x0F) << 8) | d[5];

    fb.id = d[0] & 0x0F;
    fb.err = d[0] >> 4;
    fb.pos = uint_to_float(p, -pmax, pmax, 16);
    fb.vel = uint_to_float(v, -vmax, vmax, 12);
    fb.torque = uint_to_float(t, -tmax, tmax, 12);
    fb.mos = d[6];
    fb.rotor = d[7];
    fb.tick = xTaskGetTickCount();
    fb.received = true;
}

static bool reg_read(uint8_t rid, uint32_t *value)
{
    uint8_t d[4] = {
        ESC_ID & 0xFF, ESC_ID >> 8, 0x33, rid
    };

    if (can_send(REG_CAN_ID, d, sizeof(d)) != ESP_OK)
        return false;

    TickType_t start = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(150);
    twai_message_t msg;

    for (;;) {
        TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= timeout)
            return false;

        if (twai_receive_v2(can, &msg, timeout - elapsed) != ESP_OK)
            return false;

        if (!msg.extd && !msg.rtr &&
            msg.identifier == MST_ID &&
            msg.data_length_code == 8 &&
            msg.data[0] == (ESC_ID & 0xFF) &&
            msg.data[1] == (ESC_ID >> 8) &&
            msg.data[2] == 0x33 &&
            msg.data[3] == rid) {
            memcpy(value, &msg.data[4], sizeof(*value));
            return true;
        }

        parse_feedback(&msg);
    }
}

static esp_err_t reg_write(uint8_t rid, uint32_t value)
{
    uint8_t d[8] = {
        ESC_ID & 0xFF, ESC_ID >> 8, 0x55, rid
    };
    memcpy(&d[4], &value, sizeof(value));
    return can_send(REG_CAN_ID, d, sizeof(d));
}

static void read_limit(uint8_t rid, float *limit, const char *name)
{
    uint32_t raw;
    float value;

    if (reg_read(rid, &raw)) {
        memcpy(&value, &raw, sizeof(value));
        if (isfinite(value) && value > 0) {
            *limit = value;
            ESP_LOGI(TAG, "%s = %.3f", name, *limit);
            return;
        }
    }

    ESP_LOGW(TAG, "%s read failed, fallback %.3f", name, *limit);
}

static void can_init(void)
{
    twai_general_config_t general =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);

    general.controller_id = CONTROLLER_ID;
    general.tx_queue_len = 8;
    general.rx_queue_len = 32;

    twai_timing_config_t timing = TWAI_TIMING_CONFIG_1MBITS();
    twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ESP_ERROR_CHECK(twai_driver_install_v2(
        &general, &timing, &filter, &can));
    ESP_ERROR_CHECK(twai_start_v2(can));

    ESP_LOGI(TAG, "CAN1: GPIO9/10, 1 Mbps");
}

static void control_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    twai_message_t msg;

    for (;;) {
        xSemaphoreTake(lock, portMAX_DELAY);

        while (twai_receive_v2(can, &msg, 0) == ESP_OK)
            parse_feedback(&msg);

        twai_status_info_t status;
        if (twai_get_status_info_v2(can, &status) == ESP_OK) {
            if (status.state == TWAI_STATE_BUS_OFF) {
                enabled = false;
                target_vel = 0;
                twai_initiate_recovery_v2(can);
            } else if (status.state == TWAI_STATE_STOPPED) {
                enabled = false;
                target_vel = 0;
                if (twai_start_v2(can) == ESP_OK)
                    motor_command(CMD_DISABLE);
            } else if (status.state == TWAI_STATE_RUNNING) {
                if (enabled)
                    motor_mit(0, target_vel, 0, 0.5f, 0);
                else
                    motor_mit(0, 0, 0, 0, 0);
            }
        }

        xSemaphoreGive(lock);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_MS));
    }
}

static int cmd_status(int argc, char **argv)
{
    xSemaphoreTake(lock, portMAX_DELAY);

    bool online = fb.received &&
        xTaskGetTickCount() - fb.tick < pdMS_TO_TICKS(ONLINE_MS);

    printf("ESC=%d MST=%d enabled=%d online=%d target=%.3f rad/s\n",
           ESC_ID, MST_ID, enabled, online, target_vel);

    printf("PMAX=%.3f VMAX=%.3f TMAX=%.3f\n", pmax, vmax, tmax);

    if (fb.received) {
        printf("ID=%u ERR=0x%X POS=%.3f rad VEL=%.3f rad/s "
               "TORQUE=%.3f Nm MOS=%u C ROTOR=%u C\n",
               fb.id, fb.err, fb.pos, fb.vel, fb.torque,
               fb.mos, fb.rotor);
    } else {
        puts("No motor feedback");
    }

    twai_status_info_t s;
    if (twai_get_status_info_v2(can, &s) == ESP_OK) {
        printf("CAN state=%d TEC=%" PRIu32 " REC=%" PRIu32 "\n",
               s.state, s.tx_error_counter, s.rx_error_counter);
    }

    xSemaphoreGive(lock);
    return 0;
}

static int cmd_enable(int argc, char **argv)
{
    xSemaphoreTake(lock, portMAX_DELAY);

    target_vel = 0;
    esp_err_t err = motor_command(CMD_ENABLE);
    enabled = err == ESP_OK;

    xSemaphoreGive(lock);

    printf("enable: %s\n", esp_err_to_name(err));
    return err == ESP_OK ? 0 : 1;
}

static int cmd_disable(int argc, char **argv)
{
    xSemaphoreTake(lock, portMAX_DELAY);

    enabled = false;
    target_vel = 0;
    esp_err_t err = motor_command(CMD_DISABLE);

    xSemaphoreGive(lock);

    printf("disable: %s\n", esp_err_to_name(err));
    return err == ESP_OK ? 0 : 1;
}

static int cmd_spin(int argc, char **argv)
{
    if (argc != 2) {
        puts("Usage: spin <rad/s>");
        return 1;
    }

    char *end;
    float v = strtof(argv[1], &end);
    if (end == argv[1] || *end != '\0' || !isfinite(v)) {
        puts("Invalid velocity");
        return 1;
    }

    xSemaphoreTake(lock, portMAX_DELAY);

    if (!enabled) {
        xSemaphoreGive(lock);
        puts("Run enable first");
        return 1;
    }

    target_vel = clamp(v, -SPIN_LIMIT, SPIN_LIMIT);
    v = target_vel;

    xSemaphoreGive(lock);

    printf("target = %.3f rad/s\n", v);
    return 0;
}

static int cmd_stop(int argc, char **argv)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    target_vel = 0;
    xSemaphoreGive(lock);

    puts("target = 0 rad/s");
    return 0;
}

static void register_cmd(const char *name, const char *help,
                         esp_console_cmd_func_t func)
{
    const esp_console_cmd_t cmd = {
        .command = name,
        .help = help,
        .func = func,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
}

static void console_init(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    esp_console_dev_usb_serial_jtag_config_t usb =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();

    cfg.prompt = "dm> ";
    cfg.max_cmdline_length = 128;

    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(
        &usb, &cfg, &repl));

    ESP_ERROR_CHECK(esp_console_register_help_command());

    register_cmd("status",  "Show motor and CAN status", cmd_status);
    register_cmd("enable",  "Enable motor at zero speed", cmd_enable);
    register_cmd("disable", "Disable motor output", cmd_disable);
    register_cmd("spin",    "spin <rad/s>, limited to +/-0.5", cmd_spin);
    register_cmd("stop",    "Set target velocity to zero", cmd_stop);

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}

void app_main(void)
{
    lock = xSemaphoreCreateMutex();
    configASSERT(lock != NULL);

    can_init();

    if (motor_command(CMD_DISABLE) != ESP_OK)
        ESP_LOGW(TAG, "Initial disable TX failed");

    vTaskDelay(pdMS_TO_TICKS(20));

    read_limit(REG_PMAX, &pmax, "PMAX");
    read_limit(REG_VMAX, &vmax, "VMAX");
    read_limit(REG_TMAX, &tmax, "TMAX");

    uint32_t mode = 0;
    if (reg_write(REG_CTRL_MODE, 1) != ESP_OK ||
        !reg_read(REG_CTRL_MODE, &mode) || mode != 1)
        ESP_LOGW(TAG, "MIT mode write/readback failed");
    else
        ESP_LOGI(TAG, "MIT mode confirmed");

    if (motor_command(CMD_DISABLE) != ESP_OK)
        ESP_LOGW(TAG, "Final disable TX failed");

    enabled = false;
    target_vel = 0;
    fb.received = false;

    BaseType_t ok = xTaskCreate(
        control_task, "mit_200hz", 4096, NULL, 5, NULL);
    configASSERT(ok == pdPASS);

    console_init();
}
```

### 构建、烧录、测试

```bash
# 使用 ESP-IDF v6.1.1（以上代码未经本机编译验证）
. ~/esp/esp-idf/export.sh
idf.py set-target esp32c5
idf.py build
# GPIO9/10 接外置 CAN 收发器，电机独立供电，共地，CAN 总线两端各 120Ω
idf.py -p /dev/ttyACM0 flash monitor
```

```text
dm> help
dm> status
dm> enable
dm> spin 0.3
dm> stop
dm> disable
```

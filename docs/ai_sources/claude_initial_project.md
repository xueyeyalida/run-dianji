# 达妙电机 MIT 最小驱动工程（T‑0008，Claude 版本）

> 本工程只做“让一台达妙电机转起来”这一件事：CAN1 初始化、MIT 协议编解码、周期控制任务、USB Serial/JTAG 串口命令、反馈解析。示教/回放/多电机/Flash/L12 等均不在范围内。
> 代码由我（Claude）独立产出，未与另一模型的版本对齐文件结构，整合由第三方负责。

---

## 1. 文件树

```
dm_mit_min/
├── CMakeLists.txt
├── sdkconfig.defaults
└── main/
    ├── CMakeLists.txt
    ├── main.c
    ├── dm_motor.h
    ├── dm_motor.c
    ├── twai_bus.h
    ├── twai_bus.c
    ├── dm_link.h
    ├── dm_link.c
    ├── console_cmds.h
    └── console_cmds.c
```

---

## 2. 各文件完整代码

### `CMakeLists.txt`（工程根目录）

```cmake
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dm_mit_min)
```

### `sdkconfig.defaults`

```ini
# ---- 串口控制台：走 USB Serial/JTAG（板上 UART0 引脚被 SPI 占用，不能当控制台） ----
CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y
CONFIG_ESP_CONSOLE_SECONDARY_NONE=y

# ---- Flash/PSRAM：保守按 4MB Flash、无 PSRAM 配置（ESP32-C5-WROOM-1 具体型号未知）----
CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y
CONFIG_ESPTOOLPY_FLASHSIZE="4MB"
CONFIG_SPIRAM=n

# ---- FreeRTOS tick 调到 1kHz，保证 200Hz 控制任务周期稳定（5ms 粒度）----
CONFIG_FREERTOS_HZ=1000

# ---- 日志级别，调试期间给 INFO/WARN 即可看到探测结果 ----
CONFIG_LOG_DEFAULT_LEVEL_INFO=y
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
        console
        esp_timer
)
```

### `main/dm_motor.h`

```c
#pragma once
/*
 * 达妙 DM 新协议（MIT 模式）纯编解码函数。
 * 本文件不持有任何状态、不碰 CAN，只做比特搬运，方便单独测试。
 *
 * 参考（本轮未逐条核对手册原文，按社区广泛使用的达妙官方示例代码核对过字节序）：
 *  - https://wiki.openelab.io/robotics/damiao/damiao-dm-s3519-1ec-v1.1-motor-instruction-manual
 *  - https://wiki.openelab.io/robotics/damiao/damiao-dm-s2325-1ec-v1.0-motor-instruction-manual
 *  - https://wiki.openelab.io/robotics/damiao/damiao-dm-j4340p-2ec-v1.1-motor-instruction-manual
 *  - https://wiki.openelab.io/robotics/damiao/damiao-dm-j6248p-2ec-motor-instruction-manual
 */

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t esc_id;   // 下发 MIT/特殊命令帧时使用的 StdId（电机侧命令 ID）
    uint32_t mst_id;   // 电机反馈帧使用的 StdId

    // 以下量程来自电机寄存器 0x15/0x16/0x17 (PMAX/VMAX/TMAX)，读取失败则用默认值。
    // 协议规定 Kp∈[0,500]、Kd∈[0,5] 是固定量程，不随电机型号变化。
    float p_max;
    float v_max;
    float t_max;
    float kp_max;
    float kd_max;

    bool enabled;           // 本机单方面假设的使能状态（基于我们发过的帧，不保证与电机内部状态一致）
    bool online;            // 最近 500ms 内是否收到过反馈帧
    int64_t last_fb_time_us;

    // 最近一次反馈解析结果
    uint8_t fb_id;
    uint8_t fb_err;         // 0=失能 1=使能 5/6/8/9/A/B/C/D/E=故障（具体含义见手册）
    float pos;               // rad（减速后，输出轴）
    float vel;               // rad/s
    float torque;            // N*m
    uint8_t t_mos;           // 摄氏度
    uint8_t t_rotor;         // 摄氏度
} dm_motor_t;

void dm_motor_init_defaults(dm_motor_t *m, uint32_t esc_id, uint32_t mst_id);

// 按当前 m->p_max/v_max/t_max/kp_max/kd_max 把 5 个物理量打包成 8 字节 MIT 帧
void dm_motor_pack_mit(const dm_motor_t *m, float p_des, float v_des,
                        float kp, float kd, float t_ff, uint8_t out[8]);

// 解析 8 字节反馈帧，写回 m 的 fb_* / pos / vel / torque / t_mos / t_rotor
void dm_motor_unpack_fb(dm_motor_t *m, const uint8_t data[8]);

// 特殊命令帧（StdId = esc_id），J 系列手册明确列出；S 系列网页版说明书未展开此节，
// 按同协议族处理，务必上电实测确认。
void dm_motor_build_enable(uint8_t out[8]);
void dm_motor_build_disable(uint8_t out[8]);
void dm_motor_build_zero(uint8_t out[8]);
void dm_motor_build_clear_err(uint8_t out[8]);

// 0x7FF 寄存器访问帧（新协议）
#define DM_REG_ADDR 0x7FF

enum {
    DM_RID_MST_ID    = 0x07,
    DM_RID_ESC_ID    = 0x08,
    DM_RID_TIMEOUT   = 0x09,
    DM_RID_CTRL_MODE = 0x0A,
    DM_RID_Gr        = 0x14,
    DM_RID_PMAX      = 0x15,
    DM_RID_VMAX      = 0x16,
    DM_RID_TMAX      = 0x17,
    DM_RID_SW_VER    = 0x0E,
    DM_RID_CAN_BR    = 0x23,
};

void dm_reg_build_read(uint32_t target_canid, uint8_t rid, uint8_t out[8]);
void dm_reg_build_write_f32(uint32_t target_canid, uint8_t rid, float value, uint8_t out[8]);
void dm_reg_build_write_u32(uint32_t target_canid, uint8_t rid, uint32_t value, uint8_t out[8]);
void dm_reg_build_save(uint32_t target_canid, uint8_t out[8]);
```

### `main/dm_motor.c`

```c
#include "dm_motor.h"
#include <string.h>

static uint16_t float_to_uint(float x, float x_min, float x_max, int bits)
{
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    float span = x_max - x_min;
    float scale = (float)((1u << bits) - 1);
    return (uint16_t)((x - x_min) * scale / span);
}

static float uint_to_float(uint32_t x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float scale = (float)((1u << bits) - 1);
    return ((float)x_int) * span / scale + x_min;
}

void dm_motor_init_defaults(dm_motor_t *m, uint32_t esc_id, uint32_t mst_id)
{
    memset(m, 0, sizeof(*m));
    m->esc_id = esc_id;
    m->mst_id = mst_id;

    // 0x7FF 读取失败时的兜底量程，务必在真机上用寄存器读数替换或人工核对手册！
    m->p_max = 12.5f;
    m->v_max = 30.0f;
    m->t_max = 10.0f;
    m->kp_max = 500.0f;
    m->kd_max = 5.0f;

    m->enabled = false;
    m->online = false;
}

void dm_motor_pack_mit(const dm_motor_t *m, float p_des, float v_des,
                        float kp, float kd, float t_ff, uint8_t out[8])
{
    uint16_t pos_u = float_to_uint(p_des, -m->p_max, m->p_max, 16);
    uint16_t vel_u = float_to_uint(v_des, -m->v_max, m->v_max, 12);
    uint16_t kp_u  = float_to_uint(kp,     0.0f,      m->kp_max, 12);
    uint16_t kd_u  = float_to_uint(kd,     0.0f,      m->kd_max, 12);
    uint16_t tff_u = float_to_uint(t_ff,  -m->t_max,  m->t_max,  12);

    // 字节布局与达妙官方示例代码一致：
    // D0 = pos[15:8]              D1 = pos[7:0]
    // D2 = vel[11:4]              D3 = vel[3:0]<<4 | kp[11:8]
    // D4 = kp[7:0]                D5 = kd[11:4]
    // D6 = kd[3:0]<<4 | tff[11:8] D7 = tff[7:0]
    out[0] = (uint8_t)(pos_u >> 8);
    out[1] = (uint8_t)(pos_u & 0xFF);
    out[2] = (uint8_t)(vel_u >> 4);
    out[3] = (uint8_t)(((vel_u & 0x0F) << 4) | (kp_u >> 8));
    out[4] = (uint8_t)(kp_u & 0xFF);
    out[5] = (uint8_t)(kd_u >> 4);
    out[6] = (uint8_t)(((kd_u & 0x0F) << 4) | (tff_u >> 8));
    out[7] = (uint8_t)(tff_u & 0xFF);
}

void dm_motor_unpack_fb(dm_motor_t *m, const uint8_t data[8])
{
    m->fb_id  = data[0] & 0x0F;
    m->fb_err = (data[0] >> 4) & 0x0F;

    uint16_t pos_u = ((uint16_t)data[1] << 8) | data[2];
    uint16_t vel_u = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    uint16_t tor_u = (((uint16_t)data[4] & 0x0F) << 8) | data[5];

    m->pos    = uint_to_float(pos_u, -m->p_max, m->p_max, 16);
    m->vel    = uint_to_float(vel_u, -m->v_max, m->v_max, 12);
    m->torque = uint_to_float(tor_u, -m->t_max, m->t_max, 12);
    m->t_mos   = data[6];
    m->t_rotor = data[7];
}

static void build_special(uint8_t last_byte, uint8_t out[8])
{
    memset(out, 0xFF, 7);
    out[7] = last_byte;
}

void dm_motor_build_enable(uint8_t out[8])    { build_special(0xFC, out); }
void dm_motor_build_disable(uint8_t out[8])   { build_special(0xFD, out); }
void dm_motor_build_zero(uint8_t out[8])      { build_special(0xFE, out); }
void dm_motor_build_clear_err(uint8_t out[8]) { build_special(0xFB, out); }

void dm_reg_build_read(uint32_t target_canid, uint8_t rid, uint8_t out[8])
{
    out[0] = (uint8_t)(target_canid & 0xFF);
    out[1] = (uint8_t)((target_canid >> 8) & 0xFF);
    out[2] = 0x33;
    out[3] = rid;
    out[4] = out[5] = out[6] = out[7] = 0;
}

void dm_reg_build_write_f32(uint32_t target_canid, uint8_t rid, float value, uint8_t out[8])
{
    out[0] = (uint8_t)(target_canid & 0xFF);
    out[1] = (uint8_t)((target_canid >> 8) & 0xFF);
    out[2] = 0x55;
    out[3] = rid;
    memcpy(&out[4], &value, 4);
}

void dm_reg_build_write_u32(uint32_t target_canid, uint8_t rid, uint32_t value, uint8_t out[8])
{
    out[0] = (uint8_t)(target_canid & 0xFF);
    out[1] = (uint8_t)((target_canid >> 8) & 0xFF);
    out[2] = 0x55;
    out[3] = rid;
    memcpy(&out[4], &value, 4);
}

void dm_reg_build_save(uint32_t target_canid, uint8_t out[8])
{
    out[0] = (uint8_t)(target_canid & 0xFF);
    out[1] = (uint8_t)((target_canid >> 8) & 0xFF);
    out[2] = 0xAA;
    out[3] = 0x01;
    out[4] = out[5] = out[6] = out[7] = 0;
}
```

### `main/twai_bus.h`

```c
#pragma once
/*
 * CAN1 = ESP32-C5 的第二个 TWAI 控制器（controller_id = 1）。
 * TX = GPIO9, RX = GPIO10, 1Mbps, CAN2.0 标准帧。
 */
#include <stdint.h>
#include "esp_err.h"
#include "driver/twai.h"

esp_err_t twai_bus_init(int tx_gpio, int rx_gpio);
esp_err_t twai_bus_send(uint32_t id, const uint8_t *data, uint8_t len, uint32_t timeout_ms);
esp_err_t twai_bus_receive(twai_message_t *msg, uint32_t timeout_ms);
```

### `main/twai_bus.c`

```c
#include "twai_bus.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "soc/soc_caps.h"

static const char *TAG = "twai_bus";

/*
 * !!! 本文件是本工程里最可能需要对照本机 v6.1.1 头文件修改的地方 !!!
 *
 * ESP32-C5 有 2 个 TWAI 控制器。ESP-IDF 的"legacy" TWAI 驱动（driver/twai.h）
 * 在支持多控制器的芯片（C6/C5/P4 等）上通过 `_v2` 系列函数 + `twai_handle_t` 句柄
 * 区分控制器实例：
 *   twai_driver_install_v2() / twai_start_v2() / twai_transmit_v2() /
 *   twai_receive_v2() / twai_stop_v2() / twai_driver_uninstall_v2()
 * 并通过 twai_general_config_t.controller_id 字段选择用哪个控制器
 * （仅当 SOC_TWAI_CONTROLLER_NUM > 1 时存在该字段）。
 *
 * 如果编译时报 controller_id 不存在 / 找不到 _v2 符号，请打开：
 *   C:\esp\v6.1.1\esp-idf\components\esp_driver_twai\include\driver\twai.h
 * 核对真实字段名和函数签名，并同步修改本文件。
 */

static twai_handle_t s_bus = NULL;

esp_err_t twai_bus_init(int tx_gpio, int rx_gpio)
{
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(tx_gpio, rx_gpio, TWAI_MODE_NORMAL);

#if SOC_TWAI_CONTROLLER_NUM > 1
    g_config.controller_id = 1;  // 选择 CAN1（第二路 TWAI），CAN2 本阶段不使用
#else
    ESP_LOGE(TAG, "该芯片只有 1 个 TWAI 控制器，无法选用 controller_id=1(CAN1)");
    return ESP_ERR_NOT_SUPPORTED;
#endif

    // 1Mbps 定时参数；接收全部帧（电机反馈 ID、0x7FF 寄存器应答 ID 都要收到）
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install_v2(&g_config, &t_config, &f_config, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_driver_install_v2 失败: %s", esp_err_to_name(err));
        return err;
    }

    err = twai_start_v2(s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_start_v2 失败: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "TWAI1(CAN1) 已启动: TX=GPIO%d RX=GPIO%d 1Mbps 标准帧", tx_gpio, rx_gpio);
    return ESP_OK;
}

esp_err_t twai_bus_send(uint32_t id, const uint8_t *data, uint8_t len, uint32_t timeout_ms)
{
    twai_message_t msg = {0};
    msg.identifier = id;
    msg.extd = 0;   // 标准帧
    msg.rtr = 0;
    if (len > 8) len = 8;
    msg.data_length_code = len;
    memcpy(msg.data, data, len);
    // 注意：所有发送都在任务上下文调用（控制任务 / 控制台任务），不在中断里发送。
    return twai_transmit_v2(s_bus, &msg, pdMS_TO_TICKS(timeout_ms));
}

esp_err_t twai_bus_receive(twai_message_t *msg, uint32_t timeout_ms)
{
    return twai_receive_v2(s_bus, msg, pdMS_TO_TICKS(timeout_ms));
}
```

### `main/dm_link.h`

```c
#pragma once
/*
 * dm_link：把 twai_bus（裸总线）+ dm_motor（纯编解码）粘合成一个可用的
 * "单电机 MIT 控制链路"：收发任务、线程安全的状态、同步的寄存器读写。
 */
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "dm_motor.h"

// 初始化 CAN1 + 探测电机量程 + 尝试切 MIT 模式。上电后电机保持失能状态。
esp_err_t dm_link_init(int tx_gpio, int rx_gpio, uint32_t esc_id, uint32_t mst_id);

// 启动周期控制任务（发送 MIT 帧），单独调用，方便先 init 再决定控制频率。
void dm_link_start(uint32_t ctrl_rate_hz);

// 特殊命令帧
void dm_link_enable(void);
void dm_link_disable(void);     // 同时把控制目标清零
void dm_link_zero_position(void);
void dm_link_clear_error(void);

// 设置周期任务要发送的 MIT 目标量（内部会对 v_des 做限幅）
void dm_link_set_target(float p_des, float v_des, float kp, float kd, float t_ff);

// 线程安全地拷贝一份当前电机状态
void dm_link_get_status(dm_motor_t *out);

// 0x7FF 寄存器同步读写（阻塞，仅用于初始化/调试，不在 200Hz 热路径里调用）
bool dm_link_reg_read_raw(uint8_t rid, uint8_t raw_out[4]);
bool dm_link_reg_write_f32(uint8_t rid, float value);
bool dm_link_reg_write_u32(uint8_t rid, uint32_t value);
bool dm_link_reg_save(void); // 仅在失能状态下调用才有意义，见手册

// 速度安全限幅
void dm_link_set_spin_limit(float max_abs_rad_s);
float dm_link_get_spin_limit(void);
```

### `main/dm_link.c`

```c
#include "dm_link.h"
#include "twai_bus.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "dm_link";

static dm_motor_t s_motor;
static SemaphoreHandle_t s_motor_mutex;

typedef struct {
    float p_des, v_des, kp, kd, t_ff;
} ctrl_target_t;

static ctrl_target_t s_target;
static SemaphoreHandle_t s_target_mutex;

static float s_spin_limit = 0.5f; // rad/s，默认安全上限，见 README

// 0x7FF 寄存器读同步机制
static volatile bool s_reg_waiting = false;
static uint8_t s_reg_resp[4];
static SemaphoreHandle_t s_reg_sem;

// ---------------------------------------------------------------------
// rx_task：唯一的 CAN 接收方。区分"寄存器应答"和"正常 MIT 反馈"：
// 若刚发出一次寄存器读请求（s_reg_waiting==true），下一帧来自 mst_id 的
// 数据当作寄存器应答处理；否则当作正常电机反馈处理。
// ---------------------------------------------------------------------
static void rx_task(void *arg)
{
    (void)arg;
    twai_message_t msg;
    for (;;) {
        esp_err_t err = twai_bus_receive(&msg, 1000);
        if (err == ESP_OK) {
            if (!msg.extd && msg.data_length_code == 8 &&
                msg.identifier == s_motor.mst_id) {
                if (s_reg_waiting) {
                    memcpy(s_reg_resp, &msg.data[4], 4);
                    s_reg_waiting = false;
                    xSemaphoreGive(s_reg_sem);
                } else {
                    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
                    dm_motor_unpack_fb(&s_motor, msg.data);
                    s_motor.online = true;
                    s_motor.last_fb_time_us = esp_timer_get_time();
                    xSemaphoreGive(s_motor_mutex);
                }
            }
            // 其他 ID（例如总线上其它设备）忽略
        } else {
            // 接收超时：检查反馈是否过期（超过 500ms 判定离线）
            xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
            if (s_motor.online &&
                (esp_timer_get_time() - s_motor.last_fb_time_us) > 500000) {
                s_motor.online = false;
                ESP_LOGW(TAG, "电机反馈超时(>500ms)，标记为离线");
            }
            xSemaphoreGive(s_motor_mutex);
        }
    }
}

// ---------------------------------------------------------------------
// ctrl_task：固定周期发送 MIT 帧。FreeRTOS 任务 + vTaskDelayUntil，不忙等。
// ---------------------------------------------------------------------
static void ctrl_task(void *arg)
{
    uint32_t rate_hz = (uint32_t)(uintptr_t)arg;
    TickType_t period = pdMS_TO_TICKS(1000 / rate_hz);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        float p, v, kp, kd, tff;
        xSemaphoreTake(s_target_mutex, portMAX_DELAY);
        p = s_target.p_des; v = s_target.v_des;
        kp = s_target.kp;   kd = s_target.kd; tff = s_target.t_ff;
        xSemaphoreGive(s_target_mutex);

        uint8_t frame[8];
        uint32_t esc_id;
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        dm_motor_pack_mit(&s_motor, p, v, kp, kd, tff, frame);
        esc_id = s_motor.esc_id;
        xSemaphoreGive(s_motor_mutex);

        twai_bus_send(esc_id, frame, 8, 2);

        vTaskDelayUntil(&last_wake, period);
    }
}

esp_err_t dm_link_init(int tx_gpio, int rx_gpio, uint32_t esc_id, uint32_t mst_id)
{
    esp_err_t err = twai_bus_init(tx_gpio, rx_gpio);
    if (err != ESP_OK) return err;

    dm_motor_init_defaults(&s_motor, esc_id, mst_id);

    s_motor_mutex = xSemaphoreCreateMutex();
    s_target_mutex = xSemaphoreCreateMutex();
    s_reg_sem = xSemaphoreCreateBinary();

    memset(&s_target, 0, sizeof(s_target)); // 上电目标全 0：p=0 v=0 kp=0 kd=0 t_ff=0，零输出

    xTaskCreate(rx_task, "dm_rx", 4096, NULL, 10, NULL);
    vTaskDelay(pdMS_TO_TICKS(50)); // 等总线/任务起来

    uint8_t raw[4];
    float val;

    if (dm_link_reg_read_raw(DM_RID_PMAX, raw)) {
        memcpy(&val, raw, 4);
        s_motor.p_max = val;
        ESP_LOGI(TAG, "读取 PMAX = %.4f", val);
    } else {
        ESP_LOGW(TAG, "读取 PMAX 失败，使用默认值 %.3f，请务必核对电机手册/铭牌", s_motor.p_max);
    }

    if (dm_link_reg_read_raw(DM_RID_VMAX, raw)) {
        memcpy(&val, raw, 4);
        s_motor.v_max = val;
        ESP_LOGI(TAG, "读取 VMAX = %.4f", val);
    } else {
        ESP_LOGW(TAG, "读取 VMAX 失败，使用默认值 %.3f，请务必核对电机手册/铭牌", s_motor.v_max);
    }

    if (dm_link_reg_read_raw(DM_RID_TMAX, raw)) {
        memcpy(&val, raw, 4);
        s_motor.t_max = val;
        ESP_LOGI(TAG, "读取 TMAX = %.4f", val);
    } else {
        ESP_LOGW(TAG, "读取 TMAX 失败，使用默认值 %.3f，请务必核对电机手册/铭牌", s_motor.t_max);
    }

    // 切 MIT 模式前先失能一次更安全
    dm_link_disable();
    vTaskDelay(pdMS_TO_TICKS(10));

    if (!dm_link_reg_write_u32(DM_RID_CTRL_MODE, 1)) {
        ESP_LOGW(TAG, "写 CTRL_MODE=1(MIT) 失败，请确认电机当前控制模式是否已是 MIT");
    } else {
        ESP_LOGI(TAG, "已尝试将 CTRL_MODE 写为 1 (MIT)");
    }

    ESP_LOGW(TAG, "上电默认失能电机 (ESC_ID=0x%02X MST_ID=0x%02X)。"
                  "请先用 'enable' 命令手动使能，再用 spin/pos 下发目标。",
             (unsigned)esc_id, (unsigned)mst_id);
    return ESP_OK;
}

void dm_link_start(uint32_t ctrl_rate_hz)
{
    xTaskCreate(ctrl_task, "dm_ctrl", 4096, (void *)(uintptr_t)ctrl_rate_hz, 10, NULL);
    ESP_LOGI(TAG, "控制任务已启动，频率 = %u Hz", (unsigned)ctrl_rate_hz);
}

void dm_link_enable(void)
{
    uint8_t frame[8];
    dm_motor_build_enable(frame);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    uint32_t esc_id = s_motor.esc_id;
    s_motor.enabled = true; // 乐观假设，真实状态以反馈帧 fb_err 为准
    xSemaphoreGive(s_motor_mutex);
    twai_bus_send(esc_id, frame, 8, 20);
    ESP_LOGI(TAG, "已发送使能帧 (FF..FC)");
}

void dm_link_disable(void)
{
    uint8_t frame[8];
    dm_motor_build_disable(frame);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    uint32_t esc_id = s_motor.esc_id;
    s_motor.enabled = false;
    xSemaphoreGive(s_motor_mutex);
    twai_bus_send(esc_id, frame, 8, 20);

    // 失能的同时把控制目标清零，避免再次使能后残留一个非零目标
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    memset(&s_target, 0, sizeof(s_target));
    xSemaphoreGive(s_target_mutex);

    ESP_LOGI(TAG, "已发送失能帧 (FF..FD)，控制目标已清零");
}

void dm_link_zero_position(void)
{
    uint8_t frame[8];
    dm_motor_build_zero(frame);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    uint32_t esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);
    twai_bus_send(esc_id, frame, 8, 20);
    ESP_LOGW(TAG, "已发送'当前位置存零'帧 (FF..FE)，请确认这是你想要的物理动作");
}

void dm_link_clear_error(void)
{
    uint8_t frame[8];
    dm_motor_build_clear_err(frame);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    uint32_t esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);
    twai_bus_send(esc_id, frame, 8, 20);
    ESP_LOGI(TAG, "已发送清错帧 (FF..FB)");
}

void dm_link_set_target(float p_des, float v_des, float kp, float kd, float t_ff)
{
    if (v_des > s_spin_limit) v_des = s_spin_limit;
    if (v_des < -s_spin_limit) v_des = -s_spin_limit;

    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    s_target.p_des = p_des;
    s_target.v_des = v_des;
    s_target.kp = kp;
    s_target.kd = kd;
    s_target.t_ff = t_ff;
    xSemaphoreGive(s_target_mutex);
}

void dm_link_get_status(dm_motor_t *out)
{
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    *out = s_motor;
    xSemaphoreGive(s_motor_mutex);
}

bool dm_link_reg_read_raw(uint8_t rid, uint8_t raw_out[4])
{
    uint8_t frame[8];
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    dm_reg_build_read(esc_id, rid, frame);

    s_reg_waiting = true;
    if (twai_bus_send(DM_REG_ADDR, frame, 8, 20) != ESP_OK) {
        s_reg_waiting = false;
        return false;
    }
    if (xSemaphoreTake(s_reg_sem, pdMS_TO_TICKS(100)) != pdTRUE) {
        s_reg_waiting = false;
        return false;
    }
    memcpy(raw_out, s_reg_resp, 4);
    return true;
}

bool dm_link_reg_write_f32(uint8_t rid, float value)
{
    uint8_t frame[8];
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    dm_reg_build_write_f32(esc_id, rid, value, frame);
    return twai_bus_send(DM_REG_ADDR, frame, 8, 20) == ESP_OK;
}

bool dm_link_reg_write_u32(uint8_t rid, uint32_t value)
{
    uint8_t frame[8];
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    dm_reg_build_write_u32(esc_id, rid, value, frame);
    return twai_bus_send(DM_REG_ADDR, frame, 8, 20) == ESP_OK;
}

bool dm_link_reg_save(void)
{
    uint8_t frame[8];
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    dm_reg_build_save(esc_id, frame);
    // 手册：仅失能状态下有效，写内部 Flash 最长 30ms
    return twai_bus_send(DM_REG_ADDR, frame, 8, 50) == ESP_OK;
}

void dm_link_set_spin_limit(float max_abs_rad_s)
{
    if (max_abs_rad_s < 0) max_abs_rad_s = -max_abs_rad_s;
    s_spin_limit = max_abs_rad_s;
}

float dm_link_get_spin_limit(void)
{
    return s_spin_limit;
}
```

### `main/console_cmds.h`

```c
#pragma once
void console_cmds_register(void);
```

### `main/console_cmds.c`

```c
#include "console_cmds.h"
#include "dm_link.h"

#include <stdio.h>
#include <stdlib.h>
#include "esp_console.h"
#include "esp_timer.h"

static const char *HELP_TEXT =
    "可用命令:\n"
    "  help                 显示本帮助\n"
    "  status               打印电机最近反馈状态\n"
    "  enable               发送使能帧\n"
    "  disable              发送失能帧（同时清零控制目标）\n"
    "  spin <rad/s>         恒速转动: kp=0 kd=0.5 v_des=<值>（需先 enable）\n"
    "  stop                 速度目标归零 + kd=0.5 阻尼保持（不发失能帧）\n"
    "  pos <rad>            MIT 位置控制: kp=5.0 kd=0.5 p_des=<值>\n"
    "  zero                 [危险] 当前位置存零 (FF..FE)\n"
    "  clearerr             发送清错帧 (FF..FB)\n"
    "  setid <esc> <mst>    写 ESC_ID/MST_ID 并保存（请先确保电机已失能）\n"
    "说明: 未实现 scan（按 ID 扫描总线上的电机），建议用达妙官方上位机配置 ID。\n";

static int cmd_help(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("%s", HELP_TEXT);
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_motor_t m;
    dm_link_get_status(&m);
    int64_t now = esp_timer_get_time();

    printf("ESC_ID=0x%02X MST_ID=0x%02X  online=%s  本机假设已使能=%s\n",
           (unsigned)m.esc_id, (unsigned)m.mst_id,
           m.online ? "yes" : "no", m.enabled ? "yes" : "no");
    printf("反馈: fb_id=%u  fb_err=%u (0=失能 1=使能 其余为故障码)\n",
           m.fb_id, m.fb_err);
    printf("pos=%.4f rad   vel=%.4f rad/s   torque=%.4f N*m\n",
           m.pos, m.vel, m.torque);
    printf("T_MOS=%u C   T_Rotor=%u C\n", m.t_mos, m.t_rotor);
    if (m.last_fb_time_us > 0) {
        printf("距最近一次反馈: %.3f s\n", (now - m.last_fb_time_us) / 1e6);
    } else {
        printf("距最近一次反馈: 尚未收到过反馈\n");
    }
    printf("量程: PMAX=%.3f VMAX=%.3f TMAX=%.3f   spin限幅=%.3f rad/s\n",
           m.p_max, m.v_max, m.t_max, dm_link_get_spin_limit());
    return 0;
}

static int cmd_enable(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_enable();
    printf("已发送使能帧\n");
    return 0;
}

static int cmd_disable(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_disable();
    printf("已发送失能帧，控制目标已清零\n");
    return 0;
}

static int cmd_spin(int argc, char **argv)
{
    if (argc != 2) { printf("用法: spin <rad/s>\n"); return 1; }
    float v = strtof(argv[1], NULL);
    float limit = dm_link_get_spin_limit();
    float clamped = v;
    if (clamped > limit) clamped = limit;
    if (clamped < -limit) clamped = -limit;

    dm_link_set_target(0.0f, clamped, 0.0f, 0.5f, 0.0f);
    printf("目标速度 = %.3f rad/s (请求 %.3f, 限幅 %.3f), kp=0 kd=0.5\n",
           clamped, v, limit);
    printf("提醒: 若电机未使能，该目标不会使其转动，请先执行 enable\n");
    return 0;
}

static int cmd_stop(int argc, char **argv)
{
    (void)argc; (void)argv;
    // 设计选择: stop 不发失能帧，只把速度目标归零并保持小阻尼(kd=0.5)，
    // 这样电机以可控方式减速而不是突然失去所有电气阻尼；如需断电级安全，
    // 请显式执行 disable。
    dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    printf("stop: 速度目标已归零，kd=0.5 阻尼保持。如需彻底断开控制请执行 disable\n");
    return 0;
}

static int cmd_pos(int argc, char **argv)
{
    if (argc != 2) { printf("用法: pos <rad>\n"); return 1; }
    float p = strtof(argv[1], NULL);
    // kp=5.0 是一个保守的默认位置刚度，具体是否合适取决于电机/负载，必要时自行调整。
    dm_link_set_target(p, 0.0f, 5.0f, 0.5f, 0.0f);
    printf("目标位置 = %.3f rad (kp=5.0 kd=0.5)\n", p);
    printf("提醒: 若电机未使能，该目标不会使其转动，请先执行 enable\n");
    return 0;
}

static int cmd_zero(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_zero_position();
    return 0;
}

static int cmd_clearerr(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_clear_error();
    return 0;
}

static int cmd_setid(int argc, char **argv)
{
    if (argc != 3) {
        printf("用法: setid <esc_id> <mst_id>  (十进制或 0x 前缀十六进制)\n");
        return 1;
    }
    uint32_t esc = strtoul(argv[1], NULL, 0);
    uint32_t mst = strtoul(argv[2], NULL, 0);

    printf("准备写入 ESC_ID=0x%02X MST_ID=0x%02X 并保存。\n"
           "务必确认电机当前已失能，且这是你想要的改动！\n",
           (unsigned)esc, (unsigned)mst);

    bool ok1 = dm_link_reg_write_u32(DM_RID_ESC_ID, esc);
    bool ok2 = dm_link_reg_write_u32(DM_RID_MST_ID, mst);
    bool ok3 = dm_link_reg_save();

    printf("写ESC_ID=%s  写MST_ID=%s  保存=%s\n",
           ok1 ? "ok" : "fail", ok2 ? "ok" : "fail", ok3 ? "ok" : "fail");
    printf("注意: 写完后固件里配置的 esc_id/mst_id 不会自动跟着变，"
           "需要重新编译烧录(修改 main.c 里的 DEFAULT_ESC_ID/DEFAULT_MST_ID)"
           "或后续版本加入运行期重新绑定。\n");
    return 0;
}

static void register_cmd(const char *name, const char *help, esp_console_cmd_func_t func)
{
    const esp_console_cmd_t cmd = {
        .command = name,
        .help = help,
        .hint = NULL,
        .func = func,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
}

void console_cmds_register(void)
{
    register_cmd("help", "显示帮助", &cmd_help);
    register_cmd("status", "打印电机状态", &cmd_status);
    register_cmd("enable", "发送使能帧", &cmd_enable);
    register_cmd("disable", "发送失能帧", &cmd_disable);
    register_cmd("spin", "spin <rad/s> 恒速转动", &cmd_spin);
    register_cmd("stop", "速度目标归零+阻尼保持", &cmd_stop);
    register_cmd("pos", "pos <rad> 位置控制", &cmd_pos);
    register_cmd("zero", "[危险] 当前位置存零", &cmd_zero);
    register_cmd("clearerr", "发送清错帧", &cmd_clearerr);
    register_cmd("setid", "setid <esc> <mst> 改写ID并保存", &cmd_setid);
}
```

### `main/main.c`

```c
#include <stdio.h>
#include "esp_log.h"
#include "esp_console.h"
#include "dm_link.h"
#include "console_cmds.h"

// ---- 硬件/协议默认配置 ----
#define CAN1_TX_GPIO   9
#define CAN1_RX_GPIO  10
#define DEFAULT_ESC_ID 0x01
#define DEFAULT_MST_ID 0x00
#define CTRL_RATE_HZ   200
#define DEFAULT_SPIN_LIMIT_RAD_S 0.5f

static const char *TAG = "app_main";

void app_main(void)
{
    ESP_LOGI(TAG, "T-0008 达妙 MIT 最小驱动 (CAN1=GPIO9/10, 1Mbps)");

    esp_err_t err = dm_link_init(CAN1_TX_GPIO, CAN1_RX_GPIO,
                                  DEFAULT_ESC_ID, DEFAULT_MST_ID);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "dm_link_init 失败: %s，系统停止", esp_err_to_name(err));
        return;
    }

    dm_link_set_spin_limit(DEFAULT_SPIN_LIMIT_RAD_S);
    dm_link_start(CTRL_RATE_HZ);

    // ---- USB Serial/JTAG 控制台 ----
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "dm>";
    repl_config.max_cmdline_length = 256;

    esp_console_dev_usb_serial_jtag_config_t hw_config =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw_config, &repl_config, &repl));

    console_cmds_register();

    ESP_ERROR_CHECK(esp_console_start_repl(repl));

    ESP_LOGW(TAG, "上电默认失能电机。输入 help 查看命令；enable 之后再 spin/pos。");
}
```

---

## 3. 编译 / 烧录 / 串口命令

```bash
# 假设 ESP-IDF v6.1.1 已 export 到当前 shell（如未 export，先执行 C:\esp\v6.1.1\esp-idf\export.bat）
cd dm_mit_min
idf.py set-target esp32c5
idf.py build

# 烧录（PORT 换成实际串口号，例如 COM7）
idf.py -p PORT flash

# 打开 monitor（USB Serial/JTAG 控制台，Ctrl+] 退出）
idf.py -p PORT monitor
```

monitor 里敲 `help` 回车看命令列表，典型测试顺序：`status` → `enable` → `spin 0.3` → `status` → `stop` → `disable`。

---

## 4. 硬件测试步骤

1. **接线确认（断电状态下做）**
   - 主控板 CN4（GH1.25 2pin）→ 电机 CAN_H/CAN_L，注意不要接反。
   - 确认电机端（或总线末端）已有 120Ω 终端电阻；主控板上 R26 已经是一个 120Ω，总线两端合计应为 ~60Ω（两个 120Ω 并联），不要在中间再接第三个电阻。
   - 主控板与电机**共地**（CAN 收发器 SN65HVD230 是 3.3V 非隔离型，GND 必须共用，否则通信不稳定甚至损坏收发器）。
   - 电机动力供电（24V，按电机实际工作电压核对铭牌）**先不接**，先只接 CAN 和逻辑电（若电机 CAN 收发电路需要单独供电）。
2. **先通电子系统，不给电机上高压电**
   - 给主控板上电，`idf.py monitor` 看日志：应看到 `TWAI1(CAN1) 已启动`，以及 PMAX/VMAX/TMAX 读取成功或警告。
   - 若此时电机动力完全未上电，寄存器读取大概率会失败（电机 MCU 没工作），这是预期的——先确认 CAN 收发器本身工作正常（可以先用一个 USB-CAN 分析仪接在总线上观察我们发出的帧）。
3. **电机侧上电（24V）**
   - 确认电机 ESC_ID/MST_ID 出厂默认值是否为 1/0（达妙出厂默认通常是 1/0，但务必用达妙上位机或手册核实，不要假设）。
   - 重启主控板，观察日志里 PMAX/VMAX/TMAX 是否读取成功；若失败，先怀疑 ID 不是 1/0，或波特率不是 1Mbps。
4. **功能性测试（由弱到强）**
   - `status`：确认 online 变为 yes、fb_err 显示合理值（失能应为 0）。
   - `enable`：发送使能帧，`status` 确认 fb_err 变为 1（使能），注意先把电机架空/脱离负载，第一次测试不要带载。
   - `spin 0.1`：给一个很小的速度，确认电机低速平稳转动，观察有无异响/过流/过温。
   - 确认没问题后再逐步加大到 `spin 0.3`、再到你需要的实际速度（默认限幅 0.5 rad/s，如需更大需改 `DEFAULT_SPIN_LIMIT_RAD_S` 并重新评估安全性）。
   - `stop` / `disable`：确认都能让电机停下来。
   - 可选：`pos 0`、`pos 0.5` 测试位置模式；`clearerr` 测试清错；`setid` **先不要在真实在用的电机上测试**，建议先拿一个电机单独验证。

---

## 5. 不确定点 / 必须实测确认

1. **使能帧是否真的是 `FF FF FF FF FF FF FF FC`**：这是 J 系列手册明确写的；S 系列（S3519/S2325）网页版说明书没有展开这一节，按同协议族（新协议）处理，但务必用抓包/上位机交叉验证，不行就改用达妙上位机配置后再接本程序只做控制。
2. **ESC_ID/MST_ID 出厂默认值**：代码默认 `ESC_ID=1, MST_ID=0`，这是常见默认但不是我能保证的事实，请先用达妙上位机或手册确认，不一致时改 `main.c` 里的宏。
3. **0x7FF 写寄存器是否有应答**：代码里写寄存器（`dm_link_reg_write_*`）只检查 CAN 发送是否成功，不等应答帧确认写入生效（手册未明确写操作是否回复）。若实测发现写后有应答帧，可以仿照 `dm_link_reg_read_raw` 加一个等待确认的逻辑。
4. **`TWAI_GENERAL_CONFIG_DEFAULT` + `controller_id` 字段 / `_v2` 系列函数**（`main/twai_bus.c`）：这是我按对 IDF v5.3+ 多控制器 TWAI 支持的记忆写的，字段名/函数名在不同 IDF 小版本间可能有出入。**这是编译时第一个要核对的地方**——如果报错，去 `C:\esp\v6.1.1\esp-idf\components\esp_driver_twai\include\driver\twai.h` 看真实签名，必要时改用新的 `twai_node_*`（`driver/twai_onchip.h`）节点式 API 重写 `twai_bus.c`。
5. **`TWAI_TIMING_CONFIG_1MBITS()` 宏在 esp32c5 上是否直接可用**：多数芯片都有这个便捷宏，但新芯片有时需要手动算 brp/tseg，如果编译报该宏未定义，需要查 `twai_types.h` 里 esp32c5 支持的宏名或手动配置 `twai_timing_config_t`。
6. **`esp_console_new_repl_usb_serial_jtag` 的头文件/宏名**：按 IDF v5.x 一贯的 USB-Serial-JTOG REPL API 写的，v6.1.1 若有重命名需要同步调整 `main.c`。
7. **MIT 帧字节序**：采用了社区广泛验证、与达妙官方示例代码一致的字节布局（见 `dm_motor.c` 注释），与本任务 `mit_min_brief.md` 里那句"D3 高 4 位 = Kp 高 4 位"的文字描述字面对不上（我代码里是 D3 高 4 位=v_des 低 4 位、D3 低 4 位=Kp 高 4 位）。我判断 brief 原文描述有歧义/笔误，采用了更可信的官方示例字节序，但这是一个必须上电实测核对的点（比如先用已知 p_des/v_des 发一帧，用示波器/CAN 分析仪抓总线原始字节核对）。
8. **反馈帧 D0 的 ID/ERR 位序**（低 4 位=ID，高 4 位=ERR）：按 brief 原文实现，与常见社区实现一致，置信度较高，但仍建议第一次联调时打印原始 `data[0]` 核对。
9. **上电默认失能 vs 自动使能**：本工程选择"上电默认失能，需手动 `enable`"，认为这是更安全的默认行为；如果该机构后续要求上电自动使能，需要在 `dm_link_init` 末尾显式调用一次 `dm_link_enable()`，并相应调整安全评审。

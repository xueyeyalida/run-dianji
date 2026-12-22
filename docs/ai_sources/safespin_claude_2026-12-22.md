下面是本次修改涉及的 **4 个文件的完整内容**（`main/dm_link.h`、`main/dm_link.c`、`main/console_cmds.c`、`main/main.c`），其余文件（`dm_motor.*`、`twai_bus.*`、`CMakeLists.txt`、`sdkconfig.defaults`）未改动，不再重复输出。

## 改动摘要

1. **新增 `safespin` 串口命令**（`console_cmds.c` + `dm_link.*`）：
   - 前置检查：`ranges_ok=true` 且电机 `online` 才允许，否则直接拒绝并打印原因。
   - **安全策略（已按安全原则选定）**：若调用时电机已处于使能状态，`safespin` 会**先自动 `disable`**（清零目标、复位），再重新 `enable`，保证测试总是从“已知的零目标、刚确认过的使能”状态开始，不会在未知残留目标上直接叠加速度指令。`enable` 后会检查本机侧 `enabled` 标志，若因发送失败等原因未成功使能，测试直接中止，不会盲目继续。
   - 速度固定限制到 **0.2 rad/s**（内部有 `SAFE_SPIN_MAX_RAD_S` 常量，调用方传大于此值的数也会被截断），kd=0.5 阻尼，运行固定 **3000ms**（`SAFE_SPIN_DURATION_MS`），用 50ms 为周期轮询状态，不会无限转。
   - 运行期间每 50ms 检查一次：电机离线、`enabled` 被 ctrl_task 的看门狗强制置 false（即触发了反馈超时/故障安全停止）、反馈故障码 `fb_err>=5`、以及新增的**连续发送失败计数**（`dm_link_tx_healthy()`，ctrl_task 里统计 MIT 帧连续发送失败次数，超过阈值视为发送异常）。任一条件触发立即中止循环。
   - 无论正常跑满 3 秒还是中途中止，结束时都会**先把目标清零、再发送失能帧**，然后把结果（成功/中止原因）通过 `msg` 缓冲区返回给调用方打印，回到正常待机（`enable`/`disable`/`spin` 等命令不受影响，仍可照常使用）。
   - `rx_task`/`ctrl_task` 在 `safespin` 执行期间照常运行（它本身跑在串口命令的任务里用 `vTaskDelay` 轮询，不占用或阻塞控制/接收任务），满足“串口命令阻塞几秒，但 rx_task/ctrl_task 仍需运行”的要求。

2. **新增编译宏 `AUTO_SPIN_TEST`**（默认 `0`，在 `main.c` 顶部定义，可通过 `-D` 或改源码设为 `1`）：
   - 为 `0` 时行为与之前完全一致：上电默认失能，等待手动命令。
   - 为 `1` 时，`dm_link_start()` 之后、控制台起来之前，会在满足 `online && ranges_ok` 的条件下自动跑一次与 `safespin` 完全相同的 0.2 rad/s / 3 秒安全测试，结束后自动失能并打印结果，然后照常进入正常待机、等待手动操作。**不满足条件则跳过，不改变默认失能语义**。

3. **ctrl_task 新增发送健康度统计**：连续发送失败次数计数器，供 `safespin`/`AUTO_SPIN_TEST` 在运行期间判断“发送失败”并立即停转；不影响原有限频日志逻辑。

---

### 文件 `main/dm_link.h`

```c
#pragma once
/*
 * dm_link：把 twai_bus（裸总线）+ dm_motor（纯编解码）粘合成一个可用的
 * "单电机 MIT 控制链路"：收发任务、线程安全的状态、同步的寄存器读写。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "dm_motor.h"

// 初始化 CAN1 + 探测电机量程 + 尝试切 MIT 模式。上电后电机保持失能状态。
// 若互斥锁/信号量/任务创建失败，返回非 ESP_OK；调用方不应继续启动控制任务。
esp_err_t dm_link_init(int tx_gpio, int rx_gpio, uint32_t esc_id, uint32_t mst_id);

// 启动周期控制任务（发送 MIT 帧），单独调用，方便先 init 再决定控制频率。
void dm_link_start(uint32_t ctrl_rate_hz);

// 特殊命令帧
// enable 会校验 ranges_ok（量程/模式已确认），不满足则拒绝并打印原因，不会发送使能帧。
void dm_link_enable(void);
void dm_link_disable(void);     // 同时把控制目标清零
void dm_link_zero_position(void);
void dm_link_clear_error(void);

// 设置周期任务要发送的 MIT 目标量（内部会对 v_des 做限幅）。
// 失能时该目标不会被真正发送给电机：ctrl_task 在 enabled==false 时强制发送零增益帧。
void dm_link_set_target(float p_des, float v_des, float kp, float kd, float t_ff);

// 线程安全地拷贝一份当前电机状态
void dm_link_get_status(dm_motor_t *out);

// 0x7FF 寄存器同步读写（阻塞，仅用于初始化/调试，不在 200Hz 热路径里调用）
bool dm_link_reg_read_raw(uint8_t rid, uint8_t raw_out[4]);
bool dm_link_reg_write_f32(uint8_t rid, float value);
bool dm_link_reg_write_u32(uint8_t rid, uint32_t value);
bool dm_link_reg_save(void); // 仅在失能状态下调用才有意义，见手册

// 修改 ESC_ID/MST_ID 并保存。要求电机当前“失能且在线”，否则直接拒绝。
// 写完 ESC_ID 后会立即同步内部缓存，再用新 ID 寻址写 MST_ID/保存。
// msg 用于返回成功/失败的详细原因，便于 CLI 打印；返回 true 表示三步全部确认完成。
bool dm_link_setid(uint32_t new_esc_id, uint32_t new_mst_id, char *msg, size_t msg_len);

// 速度安全限幅
void dm_link_set_spin_limit(float max_abs_rad_s);
float dm_link_get_spin_limit(void);

// ---------------------------------------------------------------------
// 安全低速转动测试（"safespin"）。
//
// 行为（供 console_cmds.c 的 `safespin` 命令及可选的 AUTO_SPIN_TEST 调用）：
//  1. 前置检查：ranges_ok==true 且电机 online==true，否则直接拒绝；
//  2. 若调用时电机已处于使能状态，先自动 disable（清零目标、复位），
//     再重新 enable，保证测试总是从"已知的零目标+刚确认过的使能"状态开始；
//  3. enable 后校验本机 enabled 标志，若未成功使能则直接中止；
//  4. 以 speed_rad_s（内部会先截断到 SAFE_SPIN_MAX_RAD_S 以内）、
//     kp=0 kd=0.5 恒速转动，运行最多 duration_ms 毫秒；
//  5. 期间每 50ms 轮询一次：电机离线 / 被看门狗强制失能(反馈超时或故障触发
//     的安全停止) / 反馈故障码>=5 / ctrl_task 连续发送失败过多，
//     任一条件满足立即中止循环；
//  6. 无论正常跑满还是中途中止，结束时都先清零目标、再发送失能帧；
//  7. 结果（成功或中止原因）写入 msg，返回 true 表示"全程 3 秒内无任何
//     异常触发中止"，返回 false 表示被拒绝执行或中途中止。
//
// 本函数内部用 vTaskDelay 轮询，会阻塞调用它的任务（console 命令任务，
// 或 app_main 在 AUTO_SPIN_TEST 下的初始化流程），但不会阻塞 rx_task/ctrl_task。
// ---------------------------------------------------------------------
#define SAFE_SPIN_MAX_RAD_S   0.2f
#define SAFE_SPIN_DURATION_MS 3000u

bool dm_link_run_safe_spin_test(float speed_rad_s, uint32_t duration_ms,
                                 char *msg, size_t msg_len);

// ctrl_task 内 MIT 控制帧的连续发送失败计数是否仍在可接受范围内。
// safespin 测试期间用它判断"发送持续失败"并提前中止；正常使用（spin/pos
// 等）不依赖该函数，仅用于安全测试的看门狗判断。
bool dm_link_tx_healthy(void);

```

### 文件 `main/dm_link.c`

```c
#include "dm_link.h"
#include "twai_bus.h"

#include <string.h>
#include <stdio.h>
#include <math.h>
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

// ctrl_task 里 MIT 控制帧连续发送失败计数。用于 safespin 等安全测试判断
// "发送持续失败"并提前中止；不影响原有限频日志逻辑。
#define TX_FAIL_STREAK_ABORT_THRESHOLD 10 // 200Hz 下约 50ms 连续失败
static volatile uint32_t s_ctrl_send_fail_streak = 0;

// ---------------------------------------------------------------------
// 0x7FF 寄存器事务：用 s_reg_mutex 把"发请求->等应答"整个过程串行化，
// 避免并发的读/写/存互相干扰；s_reg_waiting/s_reg_wait_* 只在持有
// s_reg_mutex 期间有效，rx_task 据此严格校验应答帧内容（目标ID+0x33+RID），
// 而不是仅凭"下一帧来自 mst_id"就当作应答。
//
// 读、写、存都会经过这个等待窗口（即使写/存操作不对回包内容做强校验、
// 返回值仍只取决于 CAN 发送是否成功）：这是因为电机对写命令可能也会回一帧
// 与读应答同格式的确认帧（data[2]==0x33），如果写操作不占用这个等待窗口，
// 这类确认帧会被 rx_task 误当成"正常电机反馈"解析，可能把 data[0](目标ID
// 低字节)误读成 (err<<4|id)，在 ID 取值不巧时把它当成故障码触发
// force_safe_stop()，并把 pos/vel/torque 解析成乱码、错误刷新 online 状态。
// 具体设备对写命令是否回包、回包格式未经实机确认，所以这里只是"预留等待
// 窗口把潜在确认帧过滤掉"，不对内容做强校验、不改变函数原有的返回语义。
// ---------------------------------------------------------------------
static SemaphoreHandle_t s_reg_mutex;
static SemaphoreHandle_t s_reg_sem;
static volatile bool s_reg_waiting = false;
static volatile uint32_t s_reg_wait_target = 0;
static volatile uint8_t s_reg_wait_rid = 0;
static uint8_t s_reg_resp[4];

static int64_t s_last_send_fail_log_us = 0;

// ---------------------------------------------------------------------
// 强制安全停止：清零目标 + 标记失能（本机侧）。用于反馈超时/故障码触发，
// 要求用户显式重新 enable 才能恢复运动，不会在通信恢复后自动继续运动。
// ---------------------------------------------------------------------
static void force_safe_stop(const char *reason)
{
    bool was_enabled;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    was_enabled = s_motor.enabled;
    s_motor.enabled = false;
    xSemaphoreGive(s_motor_mutex);

    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    memset(&s_target, 0, sizeof(s_target));
    xSemaphoreGive(s_target_mutex);

    if (was_enabled) {
        ESP_LOGE(TAG, "%s，已强制清零目标并标记失能，需重新手动 enable 才能继续运动", reason);
    }
}

// ---------------------------------------------------------------------
// rx_task：唯一的 CAN 接收方。严格区分"寄存器应答"和"正常 MIT 反馈"：
// 只有在 s_reg_waiting==true 且帧内容(目标ID/0x33/RID)完全匹配时才当作
// 寄存器应答，否则一律按正常反馈处理。
// 注意：读、写、存寄存器均会在各自函数里打开 s_reg_waiting 窗口，
// 所以写/存操作期间飘回的确认帧也会被这里拦下，不会污染正常反馈路径。
// ---------------------------------------------------------------------
static void rx_task(void *arg)
{
    (void)arg;
    twai_message_t msg;
    for (;;) {
        esp_err_t err = twai_bus_receive(&msg, 1000);
        if (err != ESP_OK) {
            continue; // 反馈超时的判定独立放在 ctrl_task 里，不依赖这里的超时分支
        }
        if (msg.extd || msg.data_length_code != 8) {
            continue;
        }

        uint32_t mst_id_snapshot;
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        mst_id_snapshot = s_motor.mst_id;
        xSemaphoreGive(s_motor_mutex);

        if (msg.identifier != mst_id_snapshot) {
            continue; // 其他 ID（总线上其它设备）忽略
        }

        bool is_reg_resp = false;
        if (s_reg_waiting) {
            uint32_t resp_target = (uint32_t)msg.data[0] | ((uint32_t)msg.data[1] << 8);
            if (msg.data[2] == 0x33 &&
                msg.data[3] == s_reg_wait_rid &&
                resp_target == s_reg_wait_target) {
                is_reg_resp = true;
            }
        }

        if (is_reg_resp) {
            memcpy(s_reg_resp, &msg.data[4], 4);
            s_reg_waiting = false;
            xSemaphoreGive(s_reg_sem);
            continue;
        }

        // s_reg_waiting==true 但帧内容不匹配时，仍有可能是寄存器通道上的
        // 其它杂项回包（例如写操作的确认帧格式与预期不完全一致）。为避免
        // 把这类帧误当成电机运动反馈解析，这里统一吞掉、不进入下面的反馈
        // 处理分支；真正的电机反馈在没有寄存器事务进行时不会被影响。
        if (s_reg_waiting) {
            continue;
        }

        // 正常反馈帧
        uint8_t fb_id_nibble = msg.data[0] & 0x0F;
        uint8_t expect_nibble = (uint8_t)(mst_id_snapshot & 0x0F);
        if (fb_id_nibble != expect_nibble) {
            ESP_LOGW(TAG, "反馈帧ID低4位(%u)与MST_ID低4位(%u)不符，仍按反馈处理",
                     fb_id_nibble, expect_nibble);
        }

        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        dm_motor_unpack_fb(&s_motor, msg.data);
        bool was_offline = !s_motor.online;
        s_motor.online = true;
        s_motor.last_fb_time_us = esp_timer_get_time();
        uint8_t err_code = s_motor.fb_err;
        xSemaphoreGive(s_motor_mutex);

        if (was_offline) {
            ESP_LOGI(TAG, "收到电机反馈，标记为在线");
        }
        if (err_code >= 5) {
            char reason[64];
            snprintf(reason, sizeof(reason), "电机反馈故障码=0x%X", err_code);
            force_safe_stop(reason);
        }
    }
}

// ---------------------------------------------------------------------
// ctrl_task：固定周期发送 MIT 帧。FreeRTOS 任务 + vTaskDelayUntil，不忙等。
// 每周期独立用时间戳检查反馈是否超过 500ms 未更新（不依赖 rx_task 的接收
// 超时分支）；失能状态下强制发送零增益帧，不依赖目标是否已被清零。
// ---------------------------------------------------------------------
static void ctrl_task(void *arg)
{
    uint32_t rate_hz = (uint32_t)(uintptr_t)arg;
    TickType_t period = pdMS_TO_TICKS(1000 / rate_hz);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        // 反馈超时看门狗
        bool was_online;
        int64_t last_fb;
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        was_online = s_motor.online;
        last_fb = s_motor.last_fb_time_us;
        xSemaphoreGive(s_motor_mutex);

        if (was_online && last_fb != 0 &&
            (esp_timer_get_time() - last_fb) > 500000) {
            xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
            s_motor.online = false;
            xSemaphoreGive(s_motor_mutex);
            force_safe_stop("电机反馈超时(>500ms)");
        }

        bool enabled;
        uint32_t esc_id;
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        enabled = s_motor.enabled;
        esc_id = s_motor.esc_id;
        xSemaphoreGive(s_motor_mutex);

        float p, v, kp, kd, tff;
        if (enabled) {
            xSemaphoreTake(s_target_mutex, portMAX_DELAY);
            p = s_target.p_des; v = s_target.v_des;
            kp = s_target.kp;   kd = s_target.kd; tff = s_target.t_ff;
            xSemaphoreGive(s_target_mutex);
        } else {
            // 失能时绝不发送非零运动目标：无论目标是否被清干净，这里强制归零。
            p = v = kp = kd = tff = 0.0f;
        }

        uint8_t frame[8];
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        dm_motor_pack_mit(&s_motor, p, v, kp, kd, tff, frame);
        xSemaphoreGive(s_motor_mutex);

        esp_err_t err = twai_bus_send(esc_id, frame, 8, 2);
        if (err != ESP_OK) {
            s_ctrl_send_fail_streak++;
            int64_t now = esp_timer_get_time();
            if (now - s_last_send_fail_log_us > 1000000) {
                ESP_LOGW(TAG, "控制帧发送失败: %s", esp_err_to_name(err));
                s_last_send_fail_log_us = now;
            }
        } else {
            s_ctrl_send_fail_streak = 0;
        }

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
    s_reg_mutex = xSemaphoreCreateMutex();
    s_reg_sem = xSemaphoreCreateBinary();

    if (!s_motor_mutex || !s_target_mutex || !s_reg_mutex || !s_reg_sem) {
        ESP_LOGE(TAG, "创建互斥锁/信号量失败，初始化中止");
        return ESP_ERR_NO_MEM;
    }

    memset(&s_target, 0, sizeof(s_target)); // 上电目标全 0：p=0 v=0 kp=0 kd=0 t_ff=0

    if (xTaskCreate(rx_task, "dm_rx", 4096, NULL, 10, NULL) != pdPASS) {
        ESP_LOGE(TAG, "创建 rx_task 失败，初始化中止");
        return ESP_FAIL;
    }
    vTaskDelay(pdMS_TO_TICKS(50)); // 等总线/任务起来

    // 先确保失能，再读寄存器/写模式，更安全
    dm_link_disable();
    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t raw[4];
    float val;
    bool p_ok = false, v_ok = false, t_ok = false;

    if (dm_link_reg_read_raw(DM_RID_PMAX, raw)) {
        memcpy(&val, raw, 4);
        if (isfinite(val) && val > 0.0f) {
            s_motor.p_max = val; p_ok = true;
            ESP_LOGI(TAG, "读取 PMAX = %.4f", val);
        } else {
            ESP_LOGE(TAG, "PMAX 读数非法(%.4f)", val);
        }
    } else {
        ESP_LOGE(TAG, "读取 PMAX 失败");
    }

    if (dm_link_reg_read_raw(DM_RID_VMAX, raw)) {
        memcpy(&val, raw, 4);
        if (isfinite(val) && val > 0.0f) {
            s_motor.v_max = val; v_ok = true;
            ESP_LOGI(TAG, "读取 VMAX = %.4f", val);
        } else {
            ESP_LOGE(TAG, "VMAX 读数非法(%.4f)", val);
        }
    } else {
        ESP_LOGE(TAG, "读取 VMAX 失败");
    }

    if (dm_link_reg_read_raw(DM_RID_TMAX, raw)) {
        memcpy(&val, raw, 4);
        if (isfinite(val) && val > 0.0f) {
            s_motor.t_max = val; t_ok = true;
            ESP_LOGI(TAG, "读取 TMAX = %.4f", val);
        } else {
            ESP_LOGE(TAG, "TMAX 读数非法(%.4f)", val);
        }
    } else {
        ESP_LOGE(TAG, "读取 TMAX 失败");
    }

    bool ranges_ok = p_ok && v_ok && t_ok;
    if (!ranges_ok) {
        ESP_LOGE(TAG, "量程未能从电机确认读取，安全策略：禁止 enable。"
                      "请检查接线/电源/ID是否正确后重启主控重新探测。");
    }

    if (!dm_link_reg_write_u32(DM_RID_CTRL_MODE, 1)) {
        ESP_LOGE(TAG, "写 CTRL_MODE=1(MIT) 失败");
        ranges_ok = false;
    } else {
        uint8_t mode_raw[4];
        uint32_t mode_val = 0xFFFFFFFF;
        if (dm_link_reg_read_raw(DM_RID_CTRL_MODE, mode_raw)) {
            memcpy(&mode_val, mode_raw, 4);
        }
        if (mode_val == 1) {
            ESP_LOGI(TAG, "CTRL_MODE 已确认为 1 (MIT)");
        } else {
            ESP_LOGE(TAG, "CTRL_MODE 读回值=%u，与期望值1不符，禁止使能", (unsigned)mode_val);
            ranges_ok = false;
        }
    }

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_motor.ranges_ok = ranges_ok;
    xSemaphoreGive(s_motor_mutex);

    ESP_LOGW(TAG, "上电默认失能电机 (ESC_ID=0x%02X MST_ID=0x%02X) ranges_ok=%s。"
                  "请先用 'enable' 命令手动使能，再用 spin/pos 下发目标。",
             (unsigned)esc_id, (unsigned)mst_id, ranges_ok ? "yes" : "no");
    return ESP_OK;
}

void dm_link_start(uint32_t ctrl_rate_hz)
{
    if (xTaskCreate(ctrl_task, "dm_ctrl", 4096, (void *)(uintptr_t)ctrl_rate_hz, 10, NULL) != pdPASS) {
        ESP_LOGE(TAG, "创建 ctrl_task 失败，电机将不会收到周期控制帧！");
        return;
    }
    ESP_LOGI(TAG, "控制任务已启动，频率 = %u Hz", (unsigned)ctrl_rate_hz);
}

void dm_link_enable(void)
{
    bool ranges_ok;
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    ranges_ok = s_motor.ranges_ok;
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    if (!ranges_ok) {
        ESP_LOGE(TAG, "拒绝使能: 量程/模式未确认(ranges_ok=false)，存在安全风险。"
                      "请检查电机在线状态、接线，必要时重启主控重新探测后再试。");
        return;
    }

    // 使能前清零控制目标，避免残留非零目标
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    memset(&s_target, 0, sizeof(s_target));
    xSemaphoreGive(s_target_mutex);

    uint8_t frame[8];
    dm_motor_build_enable(frame);
    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "使能帧发送失败: %s，未标记为已使能", esp_err_to_name(err));
        return;
    }

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_motor.enabled = true; // 乐观假设，真实状态以反馈帧 fb_err 为准
    xSemaphoreGive(s_motor_mutex);
    ESP_LOGI(TAG, "已发送使能帧 (FF..FC)");
}

void dm_link_disable(void)
{
    // 先在本机侧标记失能：下一个控制周期起 ctrl_task 会强制发零增益帧，
    // 立刻停止真实运动输出，不等失能帧真正发送成功。
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_motor.enabled = false;
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    memset(&s_target, 0, sizeof(s_target));
    xSemaphoreGive(s_target_mutex);

    uint8_t frame[8];
    dm_motor_build_disable(frame);
    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "失能帧发送失败: %s（本机侧已标记失能、已清零目标）", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "已发送失能帧 (FF..FD)，控制目标已清零");
    }
}

void dm_link_zero_position(void)
{
    uint8_t frame[8];
    dm_motor_build_zero(frame);
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "存零帧发送失败: %s", esp_err_to_name(err));
        return;
    }
    ESP_LOGW(TAG, "已发送'当前位置存零'帧 (FF..FE)，请确认这是你想要的物理动作");
}

void dm_link_clear_error(void)
{
    uint8_t frame[8];
    dm_motor_build_clear_err(frame);
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "清错帧发送失败: %s", esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "已发送清错帧 (FF..FB)");
}

void dm_link_set_target(float p_des, float v_des, float kp, float kd, float t_ff)
{
    if (v_des > s_spin_limit) v_des = s_spin_limit;
    if (v_des < -s_spin_limit) v_des = -s_spin_limit;

    bool enabled;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    enabled = s_motor.enabled;
    xSemaphoreGive(s_motor_mutex);
    if (!enabled) {
        ESP_LOGW(TAG, "电机当前未使能，目标已记录但 ctrl_task 不会真正输出，请先 enable");
    }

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

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    // 清理可能残留的信号量，避免上一次超时事务的信号误触发本次等待
    xSemaphoreTake(s_reg_sem, 0);

    s_reg_wait_target = esc_id;
    s_reg_wait_rid = rid;
    s_reg_waiting = true;

    dm_reg_build_read(esc_id, rid, frame);

    if (twai_bus_send(DM_REG_ADDR, frame, 8, 20) != ESP_OK) {
        s_reg_waiting = false;
        xSemaphoreGive(s_reg_mutex);
        return false;
    }

    bool got = (xSemaphoreTake(s_reg_sem, pdMS_TO_TICKS(100)) == pdTRUE);
    s_reg_waiting = false;
    if (got) {
        memcpy(raw_out, s_reg_resp, 4);
    }
    xSemaphoreGive(s_reg_mutex);
    return got;
}

// ---------------------------------------------------------------------
// 以下三个"写类"寄存器函数的返回值语义保持不变：仍然只代表 CAN 帧是否
// 发送成功，不对电机是否真的回了确认帧、回帧格式做强假设（这部分协议
// 细节未经实机确认，不在这里臆造）。
// 但发送后会打开与读操作相同的 s_reg_waiting 等待窗口、短暂等待，
// 目的只是：如果电机真的回了一帧确认/回显，让 rx_task 把它当成寄存器
// 通道流量过滤掉，不要被误当成正常 MIT 反馈解析（见上面 rx_task 的注释），
// 避免出现"写ID/写模式/保存之后，状态显示或 setid 的在线判断被一帧误读
// 的'反馈'弄乱，甚至误触发 force_safe_stop"的问题。
// ---------------------------------------------------------------------

bool dm_link_reg_write_f32(uint8_t rid, float value)
{
    uint8_t frame[8];
    uint32_t esc_id;

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    xSemaphoreTake(s_reg_sem, 0); // 清理可能残留的信号量
    s_reg_wait_target = esc_id;
    s_reg_wait_rid = rid;
    s_reg_waiting = true;

    dm_reg_build_write_f32(esc_id, rid, value, frame);
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 20);

    // 不关心是否真的等到了确认帧，只是把等待窗口内可能出现的回包吸收掉，
    // 避免污染 rx_task 的正常反馈处理路径。
    xSemaphoreTake(s_reg_sem, pdMS_TO_TICKS(50));
    s_reg_waiting = false;

    xSemaphoreGive(s_reg_mutex);
    return err == ESP_OK;
}

bool dm_link_reg_write_u32(uint8_t rid, uint32_t value)
{
    uint8_t frame[8];
    uint32_t esc_id;

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    xSemaphoreTake(s_reg_sem, 0);
    s_reg_wait_target = esc_id;
    s_reg_wait_rid = rid;
    s_reg_waiting = true;

    dm_reg_build_write_u32(esc_id, rid, value, frame);
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 20);

    xSemaphoreTake(s_reg_sem, pdMS_TO_TICKS(50));
    s_reg_waiting = false;

    xSemaphoreGive(s_reg_mutex);
    return err == ESP_OK;
}

bool dm_link_reg_save(void)
{
    uint8_t frame[8];
    uint32_t esc_id;

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    // 保存命令的回包操作码未经实机确认（可能是 0x33 回显，也可能没有回包），
    // 这里用一个不会与读/写 rid 混淆的哨兵值占住等待窗口，仅用于在
    // rx_task 里把期间收到的任何"等待中但不完全匹配"的帧吞掉，不代表
    // 真的能按这个 rid 校验到保存确认。
    xSemaphoreTake(s_reg_sem, 0);
    s_reg_wait_target = esc_id;
    s_reg_wait_rid = 0xFF;
    s_reg_waiting = true;

    dm_reg_build_save(esc_id, frame);
    // 手册：仅失能状态下有效，写内部 Flash 最长 30ms
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 50);

    // 等待窗口覆盖手册里"最长 30ms"的写 Flash 时间，吸收期间可能出现的回包。
    xSemaphoreTake(s_reg_sem, pdMS_TO_TICKS(50));
    s_reg_waiting = false;

    xSemaphoreGive(s_reg_mutex);
    return err == ESP_OK;
}

bool dm_link_setid(uint32_t new_esc_id, uint32_t new_mst_id, char *msg, size_t msg_len)
{
    bool enabled, online;
    uint32_t old_esc;

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    enabled = s_motor.enabled;
    online = s_motor.online;
    old_esc = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    if (enabled) {
        snprintf(msg, msg_len, "拒绝: 电机当前处于使能状态，请先执行 disable");
        return false;
    }
    if (!online) {
        snprintf(msg, msg_len, "拒绝: 电机当前离线，无法确认设置是否生效");
        return false;
    }
    if (new_esc_id == 0 || new_esc_id > 0x7FE || new_mst_id > 0x7FE) {
        snprintf(msg, msg_len, "拒绝: ID 超出合法范围(1..0x7FE)");
        return false;
    }

    if (!dm_link_reg_write_u32(DM_RID_ESC_ID, new_esc_id)) {
        snprintf(msg, msg_len, "写 ESC_ID 失败，设置未生效");
        return false;
    }

    // 写成功后立即同步缓存：后续寄存器帧的目标ID字段(data[0:2])必须用新ID，
    // 否则电机已不认旧ID，写 MST_ID/保存会被电机忽略（这是之前版本的 bug）。
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_motor.esc_id = new_esc_id;
    xSemaphoreGive(s_motor_mutex);

    if (!dm_link_reg_write_u32(DM_RID_MST_ID, new_mst_id)) {
        snprintf(msg, msg_len,
                 "ESC_ID 已改为0x%02X，但 MST_ID 写入失败；电机当前处于不一致状态，"
                 "请用新 ESC_ID 重新操作或断电重试",
                 (unsigned)new_esc_id);
        return false;
    }

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_motor.mst_id = new_mst_id;
    s_motor.online = false; // 旧反馈作废，强制等待新ID下的反馈重新确认在线
    s_motor.last_fb_time_us = 0;
    xSemaphoreGive(s_motor_mutex);

    if (!dm_link_reg_save()) {
        snprintf(msg, msg_len,
                 "ESC_ID/MST_ID 已写为0x%02X/0x%02X，但保存(AA)失败，断电后可能回退，"
                 "请重新执行 setid 或确认后再试",
                 (unsigned)new_esc_id, (unsigned)new_mst_id);
        return false;
    }

    snprintf(msg, msg_len,
             "成功: ESC_ID 0x%02X -> 0x%02X, MST_ID -> 0x%02X 已写入并保存",
             (unsigned)old_esc, (unsigned)new_esc_id, (unsigned)new_mst_id);
    return true;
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

bool dm_link_tx_healthy(void)
{
    return s_ctrl_send_fail_streak < TX_FAIL_STREAK_ABORT_THRESHOLD;
}

bool dm_link_run_safe_spin_test(float speed_rad_s, uint32_t duration_ms,
                                 char *msg, size_t msg_len)
{
    dm_motor_t m;
    dm_link_get_status(&m);

    if (!m.ranges_ok) {
        snprintf(msg, msg_len,
                 "拒绝: 量程/模式未确认(ranges_ok=false)，禁止执行安全转动测试");
        return false;
    }
    if (!m.online) {
        snprintf(msg, msg_len, "拒绝: 电机当前离线，禁止执行安全转动测试");
        return false;
    }

    if (speed_rad_s < 0.0f) speed_rad_s = -speed_rad_s;
    if (speed_rad_s > SAFE_SPIN_MAX_RAD_S) speed_rad_s = SAFE_SPIN_MAX_RAD_S;
    if (duration_ms == 0) duration_ms = SAFE_SPIN_DURATION_MS;

    // 若当前已使能，先自动 disable 复位目标，保证测试总是从已知的零目标状态开始，
    // 而不是在未知残留目标上直接叠加新的速度指令。
    if (m.enabled) {
        ESP_LOGW(TAG, "safespin: 电机当前已使能，先自动 disable 复位后再重新 enable");
        dm_link_disable();
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    ESP_LOGI(TAG, "safespin: 准备以 %.3f rad/s 运行 %u ms（安全限速 %.3f rad/s）",
             speed_rad_s, (unsigned)duration_ms, (double)SAFE_SPIN_MAX_RAD_S);

    dm_link_enable();
    vTaskDelay(pdMS_TO_TICKS(20));

    dm_link_get_status(&m);
    if (!m.enabled) {
        snprintf(msg, msg_len, "安全转动测试中止: enable 未成功，电机仍为失能，未下发任何转速");
        return false;
    }

    dm_link_set_target(0.0f, speed_rad_s, 0.0f, 0.5f, 0.0f);
    ESP_LOGI(TAG, "safespin: 已使能，开始低速转动...");

    const TickType_t step = pdMS_TO_TICKS(50);
    uint32_t elapsed_ms = 0;
    bool aborted = false;
    char abort_reason[64] = {0};

    while (elapsed_ms < duration_ms) {
        vTaskDelay(step);
        elapsed_ms += 50;

        dm_link_get_status(&m);

        if (!m.online) {
            snprintf(abort_reason, sizeof(abort_reason), "电机离线");
            aborted = true;
            break;
        }
        if (!m.enabled) {
            snprintf(abort_reason, sizeof(abort_reason),
                     "电机已被强制标记失能(反馈超时或故障触发了安全停止)");
            aborted = true;
            break;
        }
        if (m.fb_err >= 5) {
            snprintf(abort_reason, sizeof(abort_reason), "反馈故障码=0x%X", m.fb_err);
            aborted = true;
            break;
        }
        if (!dm_link_tx_healthy()) {
            snprintf(abort_reason, sizeof(abort_reason), "控制帧连续发送失败");
            aborted = true;
            break;
        }
    }

    // 无论正常跑满还是中途中止，统一：先清零目标，再发送失能帧。
    dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(20));
    dm_link_disable();

    if (aborted) {
        snprintf(msg, msg_len,
                 "安全转动测试已中止: %s；已清零目标并失能，回到正常待机",
                 abort_reason);
        ESP_LOGE(TAG, "safespin: %s", msg);
        return false;
    }

    snprintf(msg, msg_len,
             "安全转动测试完成: 以 %.3f rad/s 运行 %u ms，期间未触发任何异常；"
             "已清零目标并失能，回到正常待机",
             speed_rad_s, (unsigned)duration_ms);
    ESP_LOGI(TAG, "safespin: %s", msg);
    return true;
}

```

### 文件 `main/console_cmds.c`

```c
#include "console_cmds.h"
#include "dm_link.h"

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "esp_console.h"
#include "esp_timer.h"

static const char *HELP_TEXT =
    "可用命令(help 为 console 组件内置命令):\n"
    "  status               打印电机最近反馈状态\n"
    "  enable               发送使能帧（量程/模式未确认时会被拒绝）\n"
    "  disable              发送失能帧（同时清零控制目标）\n"
    "  spin <rad/s>         恒速转动: kp=0 kd=0.5 v_des=<值>（需先 enable）\n"
    "  stop                 速度目标归零 + kd=0.5 阻尼保持（不发失能帧）\n"
    "  pos <rad>            MIT 位置控制: kp=5.0 kd=0.5 p_des=<值>，按PMAX限幅\n"
    "  zero                 [危险] 当前位置存零 (FF..FE)\n"
    "  clearerr             发送清错帧 (FF..FB)\n"
    "  setid <esc> <mst>    写 ESC_ID/MST_ID 并保存，要求电机当前失能且在线\n"
    "  safespin              安全低速转动测试: 0.2 rad/s 运行3秒后自动停止失能\n"
    "说明: 未实现 scan（按 ID 扫描总线上的电机），建议用达妙官方上位机配置 ID。\n";

static int cmd_help2(int argc, char **argv)
{
    // 额外提供更详细的中文帮助；真正的 "help" 命令由
    // esp_console_register_help_command() 注册，这里改名避免重复注册冲突。
    (void)argc; (void)argv;
    printf("%s", HELP_TEXT);
    return 0;
}

static bool parse_float_strict(const char *s, float *out)
{
    if (!s || !*s) {
        return false;
    }
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0') {
        return false; // 空输入或存在尾随非法字符
    }
    if (!isfinite(v)) {
        return false; // 拒绝 NaN / Inf
    }
    *out = v;
    return true;
}

static int cmd_status(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_motor_t m;
    dm_link_get_status(&m);
    int64_t now = esp_timer_get_time();

    printf("ESC_ID=0x%02X MST_ID=0x%02X  online=%s  本机假设已使能=%s  量程/模式已确认=%s\n",
           (unsigned)m.esc_id, (unsigned)m.mst_id,
           m.online ? "yes" : "no", m.enabled ? "yes" : "no",
           m.ranges_ok ? "yes" : "no");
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
    return 0;
}

static int cmd_disable(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_disable();
    return 0;
}

static int cmd_spin(int argc, char **argv)
{
    if (argc != 2) { printf("用法: spin <rad/s>\n"); return 1; }

    float v;
    if (!parse_float_strict(argv[1], &v)) {
        printf("参数非法: 必须是有限数字(不接受空输入/NaN/Inf/多余字符)\n");
        return 1;
    }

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

    float p;
    if (!parse_float_strict(argv[1], &p)) {
        printf("参数非法: 必须是有限数字(不接受空输入/NaN/Inf/多余字符)\n");
        return 1;
    }

    dm_motor_t m;
    dm_link_get_status(&m);
    float limit = (m.p_max > 0.0f) ? m.p_max : 0.0f;
    float clamped = p;
    if (limit > 0.0f) {
        if (clamped > limit) clamped = limit;
        if (clamped < -limit) clamped = -limit;
    }

    printf("[风险提示] 位置控制没有独立限速，机构惯性/负载可能导致过冲，"
           "请先空载、小幅度测试\n");
    // kp=5.0 是一个保守的默认位置刚度，具体是否合适取决于电机/负载，必要时自行调整。
    dm_link_set_target(clamped, 0.0f, 5.0f, 0.5f, 0.0f);
    printf("目标位置 = %.3f rad (请求 %.3f, PMAX限幅 %.3f) kp=5.0 kd=0.5\n",
           clamped, p, limit);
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

    char *end1 = NULL, *end2 = NULL;
    long esc = strtol(argv[1], &end1, 0);
    long mst = strtol(argv[2], &end2, 0);
    if (*end1 != '\0' || *end2 != '\0' || esc <= 0 || esc > 0x7FE || mst < 0 || mst > 0x7FE) {
        printf("参数非法: esc_id 须为 1..0x7FE，mst_id 须为 0..0x7FE，且不能有多余字符\n");
        return 1;
    }

    printf("准备写入 ESC_ID=0x%02lX MST_ID=0x%02lX 并保存，前提是电机当前已失能且在线。\n",
           (unsigned long)esc, (unsigned long)mst);

    char msg[160];
    bool ok = dm_link_setid((uint32_t)esc, (uint32_t)mst, msg, sizeof(msg));
    printf("%s\n", msg);
    if (ok) {
        printf("注意: 固件里配置的 DEFAULT_ESC_ID/DEFAULT_MST_ID 不会自动跟着变，"
               "需要修改 main.c 重新编译烧录，或后续版本加入运行期重新绑定。\n");
    }
    return ok ? 0 : 1;
}

static int cmd_safespin(int argc, char **argv)
{
    (void)argc; (void)argv;

    dm_motor_t m;
    dm_link_get_status(&m);

    printf("safespin: 检查中... online=%s ranges_ok=%s\n",
           m.online ? "yes" : "no", m.ranges_ok ? "yes" : "no");

    if (!m.ranges_ok || !m.online) {
        printf("safespin 拒绝执行: 需要 online=yes 且 ranges_ok=yes。"
               "请检查接线/供电/CAN总线，必要时重启主控重新探测。\n");
        return 1;
    }

    if (m.enabled) {
        printf("safespin: 电机当前已处于使能状态，将先自动 disable 复位，"
               "再重新 enable 后开始测试。\n");
    }

    printf("safespin: 即将以 %.2f rad/s 恒速转动 %u ms（固定安全限速，"
           "与全局 spin 限幅 %.2f rad/s 无关），结束后自动清零并失能。\n",
           (double)SAFE_SPIN_MAX_RAD_S, (unsigned)SAFE_SPIN_DURATION_MS,
           (double)dm_link_get_spin_limit());

    char msg[160];
    bool ok = dm_link_run_safe_spin_test(SAFE_SPIN_MAX_RAD_S, SAFE_SPIN_DURATION_MS,
                                          msg, sizeof(msg));
    printf("%s\n", msg);
    return ok ? 0 : 1;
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
    // console 组件自带 "help" 命令（列出所有已注册命令及其 help 字段），
    // 不再手动注册同名命令，避免重复注册；详细中文说明放在 "cmdlist" 里。
    ESP_ERROR_CHECK(esp_console_register_help_command());

    register_cmd("cmdlist", "打印中文命令清单", &cmd_help2);
    register_cmd("status", "打印电机状态", &cmd_status);
    register_cmd("enable", "发送使能帧", &cmd_enable);
    register_cmd("disable", "发送失能帧", &cmd_disable);
    register_cmd("spin", "spin <rad/s> 恒速转动", &cmd_spin);
    register_cmd("stop", "速度目标归零+阻尼保持", &cmd_stop);
    register_cmd("pos", "pos <rad> 位置控制", &cmd_pos);
    register_cmd("zero", "[危险] 当前位置存零", &cmd_zero);
    register_cmd("clearerr", "发送清错帧", &cmd_clearerr);
    register_cmd("setid", "setid <esc> <mst> 改写ID并保存", &cmd_setid);
    register_cmd("safespin", "安全低速转动测试(0.2rad/s, 3秒, 自动停)", &cmd_safespin);
}

```

### 文件 `main/main.c`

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

// ---- 可选: 上电自动安全转动测试 ----
// 默认必须为 0，保持"上电默认失能、需手动 enable"的行为不变。
// 设为 1 时，在控制任务启动、量程/模式探测完成后，若 online && ranges_ok，
// 会自动跑一次与串口 "safespin" 命令完全相同的 0.2 rad/s / 3 秒安全测试，
// 结束后自动清零目标并失能，再进入正常待机（之后仍需手动 enable 才能再转）。
#ifndef AUTO_SPIN_TEST
#define AUTO_SPIN_TEST 0
#endif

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

#if AUTO_SPIN_TEST
    {
        dm_motor_t m;
        dm_link_get_status(&m);
        if (m.online && m.ranges_ok) {
            ESP_LOGW(TAG, "AUTO_SPIN_TEST=1: 满足 online&&ranges_ok，"
                          "自动执行一次安全低速转动测试(%.2f rad/s, %u ms)",
                     (double)SAFE_SPIN_MAX_RAD_S, (unsigned)SAFE_SPIN_DURATION_MS);
            char msg[160];
            bool ok = dm_link_run_safe_spin_test(SAFE_SPIN_MAX_RAD_S,
                                                  SAFE_SPIN_DURATION_MS,
                                                  msg, sizeof(msg));
            ESP_LOGW(TAG, "AUTO_SPIN_TEST 结果(%s): %s", ok ? "成功" : "中止", msg);
        } else {
            ESP_LOGW(TAG, "AUTO_SPIN_TEST=1 但条件不满足(online=%s ranges_ok=%s)，跳过自动测试",
                     m.online ? "yes" : "no", m.ranges_ok ? "yes" : "no");
        }
    }
#endif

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

    ESP_LOGW(TAG, "上电默认失能电机。输入 help 查看命令；enable 之后再 spin/pos，"
                  "或输入 safespin 做一次 0.2rad/s/3秒的安全低速转动测试。");
}

```

---

**使用方式**：烧录后在 `dm>` 提示符下输入 `safespin` 即可完成“检查 online/ranges_ok → (如已使能则先复位) → enable → 0.2 rad/s 转 3 秒 → 自动清零+失能”的完整安全测试；若需要上电自检，可在构建时定义 `-DAUTO_SPIN_TEST=1`（例如在 `main/CMakeLists.txt` 对应 target 加 `target_compile_definitions(${COMPONENT_LIB} PRIVATE AUTO_SPIN_TEST=1)`，或 `idf.py` 构建命令里传编译参数），默认仍为 0，不影响现有上电默认失能行为。

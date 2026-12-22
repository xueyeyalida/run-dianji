## 发现的问题

通读本轮代码，`dm_motor.*`、`twai_bus.*`、`console_cmds.c`、`main.c` 中上次修复的内容（寄存器读校验、量程校验、失能门控、500ms独立超时、TX槽生命周期、CLI校验等）复查后未发现新问题，逻辑自洽。

但 `dm_link.c` 中仍有一处**此前两轮复核都没有覆盖到的真实问题**：

**寄存器“写”操作（`dm_link_reg_write_f32`/`dm_link_reg_write_u32`/`dm_link_reg_save`）完全没有进入 `s_reg_waiting` 保护窗口。**

- 这三个函数只是把帧发出去、凭 CAN 发送是否成功就返回，从不设置 `s_reg_waiting/s_reg_wait_target/s_reg_wait_rid`。
- 达妙寄存器写命令（`0x55`）在很多实现里电机会回一帧确认（格式与读响应一致：`data[2]=0x33`），这帧会从 `mst_id` 发回来。
- 此时 `rx_task` 里 `s_reg_waiting==false`，这帧不会被识别成寄存器应答，会直接掉进“正常反馈帧”分支，被 `dm_motor_unpack_fb()` 当成电机反馈解析：
  - `data[0]` 其实是目标 CANID 低字节，被当成 `(err<<4)|id` 解析。只要目标 ID 恰好落在某个范围（例如 ID 高字节组合使高 4 位 ≥5），`fb_err` 就会被误判为故障码，从而触发 `force_safe_stop()`——在电机本来没有任何故障的情况下强制清目标/标记失能。
  - 同时会把 `pos/vel/torque` 解析成乱码，并把 `online` 和 `last_fb_time_us` 错误刷新，污染 `status` 显示，也可能让 `setid` 里“电机当前在线”这个判断被一帧假反馈错误地改变。
- 这个问题主要出现在 `dm_link_init()` 写 `CTRL_MODE` 之后、以及 `setid` 写 `ESC_ID/MST_ID/save` 这三步之后——正好是本工程里仅有的几处会调用“写寄存器”的地方。

由于设备对“写”命令是否真的回包、回包用什么操作码，手册/文档里没有确认，不应该臆造协议细节去做强确认校验（那样一旦猜错格式，反而会让 `setid`/初始化在真机上必定超时失败）。因此采取**保守修复**：写操作也套用和读操作一样的 `s_reg_mutex` + `s_reg_waiting` 窗口，发送后留一个短暂的等待窗（50ms，覆盖手册里"写 Flash 最长 30ms"的量级），把期间可能飘回来的确认帧正确地从"反馈"通道里摘除掉；但**不改变返回值语义**——仍然只以 CAN 发送是否成功作为返回依据，不对回包内容做强假设，避免引入新的"写入其实成功但因为没收到预期格式的回包而被误判失败"的回归。

这样既堵住了"写操作的确认帧被误当反馈解析、可能误触发安全停机/污染遥测"的问题，又不对未经实机确认的协议细节下结论。

其余检查项（200Hz任务、互斥锁/信号量创建检查、TWAI bus-off恢复限流、TX槽归还、CLI输入校验、CTRL_MODE读回确认、setid地址同步等）本轮复核未发现新错误或回归。

---

## 文件 `main/dm_link.c`（仅此文件需要修改）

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
            int64_t now = esp_timer_get_time();
            if (now - s_last_send_fail_log_us > 1000000) {
                ESP_LOGW(TAG, "控制帧发送失败: %s", esp_err_to_name(err));
                s_last_send_fail_log_us = now;
            }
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
```

---

## 仍待实机验证的风险（未改动，仅提醒）

- 写/存寄存器命令电机是否真的会回确认帧、回帧格式是否确为 `0x33` 回显——这点协议细节本轮和之前都未经手册或实测确认，上面的修复是保守的"防御性过滤"，不是协议确认，请上电后留意 `setid`/初始化日志是否有异常的"反馈"噪声。
- S 系列特殊帧（`FF..FC/FD/FE/FB`）、0x7FF 寄存器帧在 S3519/S2325 上的实际兼容性。
- `TIMEOUT` 寄存器（RID `0x09`）当前未读取/设置，主控断电场景下电机侧的看门狗行为依赖电机出厂默认值，建议首测前确认。
- bus-off 后 `twai_node_recover()` 的真实恢复耗时与行为，仅靠静态分析无法验证。

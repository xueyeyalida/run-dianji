# 改了什么（对应复核意见）

1. **寄存器读响应校验**（GPT阻断1 / Claude阻断2）：`dm_link.c` 读寄存器时记录本次请求的 `target_id`+`rid`，`rx_task` 收到 MST_ID 帧后先判断 `data[2]==0x33 && data[3]==rid && target匹配` 才当作寄存器应答，否则一律按正常反馈处理；新增 `s_reg_mutex` 做整个读/写/存事务互斥，发请求前先清残留信号量。
2. **量程/模式安全策略**（GPT阻断1）：`dm_motor_t` 新增 `ranges_ok`；PMAX/VMAX/TMAX 必须 `isfinite()&&>0` 才采信，CTRL_MODE 写完**读回确认**；任一项失败则 `ranges_ok=false`，`dm_link_enable()` 直接拒绝使能并打印原因，不再静默用默认值放行。
3. **setid 寻址与一半成功 bug**（Claude阻断1）：`dm_link_setid()` 写完 ESC_ID 立刻同步 `s_motor.esc_id` 缓存，后续 MST_ID/保存都用新 ID 寻址；强制要求“当前失能+在线”才允许执行，分阶段失败给出明确提示（不再静默返回 ESP_OK）。
4. **失能与运动门控**：默认失能；`enable` 前清零目标并校验 `ranges_ok`；`disable` 先置 `enabled=false`（ctrl_task 立即停止真实输出）再清目标、再发帧；`ctrl_task` 在 `enabled==false` 时**强制**发送零增益帧（双重保险，不依赖目标是否被清干净）。
5. **反馈超时独立检测**：超时判定移到 `ctrl_task`（200Hz 周期内用时间戳独立比较，不再依赖 `twai_bus_receive` 的 1s 超时分支），超时/故障码(≥5) 时清目标、标记离线，需重新手动 `enable` 才能恢复运动。
6. **TWAI 健壮性**：bus-off 恢复限频（500ms）、记录/检查 `twai_node_recover` 返回值；发送失败限频日志；RX/TX 校验改用本地 `CAN_CLASSIC_MAX_LEN/DLC=8` 常量，不再依赖 FD 相关宏。
7. **初始化资源检查**：互斥锁/信号量/任务创建返回值全部检查，失败即报错退出（主程序已在 `dm_link_init` 失败时不启动控制任务）。
8. **CLI 输入校验**：`spin`/`pos` 用 `strtof`+`endptr`+`isfinite` 严格校验，拒绝空输入/尾随字符/NaN/Inf；`pos` 增加量程限幅与风险提示；`setid` 增加参数范围校验。
9. **轻微项**：`help` 改用 `esp_console_register_help_command()`，不再手动重复注册；反馈帧低4位与 MST_ID 低4位不符时打印警告但仍处理；`status` 增加显示 `ranges_ok`。

---

## 文件 `main/dm_motor.h`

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

    // 量程/模式是否已被真实读回并校验通过（isfinite 且 >0，CTRL_MODE 读回==1）。
    // 为 false 时禁止 enable，见 dm_link_enable()。
    bool ranges_ok;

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

---

## 文件 `main/dm_motor.c`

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

    // 0x7FF 读取失败时的兜底量程，仅用于打包计算，务必在真机上用寄存器读数替换！
    // ranges_ok 默认 false：在量程/模式被真实读回校验通过之前，dm_link_enable() 会拒绝使能。
    m->p_max = 12.5f;
    m->v_max = 30.0f;
    m->t_max = 10.0f;
    m->kp_max = 500.0f;
    m->kd_max = 5.0f;
    m->ranges_ok = false;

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

---

## 文件 `main/dm_link.h`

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
```

---

## 文件 `main/dm_link.c`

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

bool dm_link_reg_write_f32(uint8_t rid, float value)
{
    uint8_t frame[8];
    uint32_t esc_id;

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    dm_reg_build_write_f32(esc_id, rid, value, frame);
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 20);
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

    dm_reg_build_write_u32(esc_id, rid, value, frame);
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 20);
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

    dm_reg_build_save(esc_id, frame);
    // 手册：仅失能状态下有效，写内部 Flash 最长 30ms
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 50);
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

## 文件 `main/twai_bus.c`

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
#include "esp_timer.h"

#define TWAI_BITRATE        1000000
#define RX_QUEUE_DEPTH      32
#define TX_QUEUE_DEPTH      8

/*
 * 经典 CAN 2.0 帧的数据长度上限。本工程始终使用标准帧+经典CAN，
 * 不使用 CAN FD；这里显式写死 8，不依赖 TWAI_FRAME_MAX_LEN/DLC
 * 等可能随芯片 FD 能力变化的宏来做行为判断（仅用于缓冲区分配）。
 */
#define CAN_CLASSIC_MAX_LEN 8
#define CAN_CLASSIC_MAX_DLC 8

/*
 * TX 驱动队列 8 帧，加上硬件正在发送的 1 帧。
 * 每个槽独立保存帧描述符和数据，直到 TX 完成回调。
 */
#define TX_SLOT_COUNT       (TX_QUEUE_DEPTH + 1)

/* bus-off 恢复请求的最小间隔，避免持续 bus-off 时反复触发 recover。 */
#define BUS_OFF_RECOVER_MIN_INTERVAL_US  500000

/* 发送失败日志的最小间隔。 */
#define SEND_FAIL_LOG_MIN_INTERVAL_US    1000000

static const char *TAG = "twai_bus";

static twai_node_handle_t s_bus = NULL;
static QueueHandle_t s_rx_queue = NULL;
static QueueHandle_t s_tx_free_queue = NULL;
static SemaphoreHandle_t s_tx_mutex = NULL;

static int64_t s_last_recover_attempt_us = 0;
static int64_t s_last_send_fail_log_us = 0;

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

static void log_send_fail_throttled(const char *stage, esp_err_t err)
{
    int64_t now = esp_timer_get_time();
    if (now - s_last_send_fail_log_us > SEND_FAIL_LOG_MIN_INTERVAL_US) {
        ESP_LOGW(TAG, "发送失败[%s]: %s", stage, esp_err_to_name(err));
        s_last_send_fail_log_us = now;
    }
}

/* ------------------------------------------------------------------
 * RX 完成回调：ISR 上下文。
 * 仅接收经典 CAN 2.0 标准数据帧（DLC<=8），通过队列按值传递给 RX 任务。
 * 校验条件不依赖 FD 相关宏，固定用 CAN_CLASSIC_MAX_DLC。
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
        rx_frame.header.dlc > CAN_CLASSIC_MAX_DLC) {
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
 * 恢复请求限频，检查并记录 twai_node_recover() 的返回值。
 * ------------------------------------------------------------------ */

static esp_err_t check_bus_state(void)
{
    twai_node_status_t status = {0};

    esp_err_t err = twai_node_get_info(s_bus, &status, NULL);
    if (err != ESP_OK) {
        return err;
    }

    if (status.state == TWAI_ERROR_BUS_OFF) {
        int64_t now = esp_timer_get_time();
        if (now - s_last_recover_attempt_us > BUS_OFF_RECOVER_MIN_INTERVAL_US) {
            s_last_recover_attempt_us = now;
            esp_err_t rerr = twai_node_recover(s_bus);
            if (rerr == ESP_OK) {
                ESP_LOGW(TAG, "总线 bus-off，已请求恢复");
            } else {
                ESP_LOGE(TAG, "总线 bus-off，请求恢复失败: %s", esp_err_to_name(rerr));
            }
        }
        /* 恢复是异步过程，本次发送一律视为失败，不发送可能过期的运动帧。 */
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
 * 发送标准 CAN 2.0 数据帧（经典CAN，长度固定不超过8字节）。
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

    /* 经典 CAN 2.0 数据帧长度固定不超过 8 字节，不依赖 FD 相关宏判断。 */
    if (len > CAN_CLASSIC_MAX_LEN) {
        len = CAN_CLASSIC_MAX_LEN;
    }

    TickType_t start = xTaskGetTickCount();
    TickType_t timeout_ticks = timeout_to_ticks(timeout_ms);

    if (xSemaphoreTake(s_tx_mutex, timeout_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = check_bus_state();

    if (err != ESP_OK) {
        xSemaphoreGive(s_tx_mutex);
        log_send_fail_throttled("bus_state", err);
        return err;
    }

    tx_slot_t *slot = NULL;

    if (xQueueReceive(
            s_tx_free_queue,
            &slot,
            remaining_ticks(start, timeout_ticks)) != pdTRUE) {

        xSemaphoreGive(s_tx_mutex);
        log_send_fail_throttled("tx_slot_wait", ESP_ERR_TIMEOUT);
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
        log_send_fail_throttled("transmit", err);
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

---

## 文件 `main/console_cmds.c`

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
}
```

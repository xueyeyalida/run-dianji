/*
 * dm_link.c — CAN 多轴链路(达妙 MIT/速度模式)
 * 编写/修改日期:
 *   2026-12-22 首版; 2026-12-24~2026-12-28 多轴/组控制/安全/重探测/回滚迭代;
 *   2027-01-02 底盘适配: 按轴 ctrl_mode(速度模式3)、12 轴、掩码使能/失能、单轴目标、
 *              按轴实际速度上限 dm_link_set_axis_spin_limit()(b0d32ee / decc498)
 */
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

// 控制/回放/正弦/多圈/遥测都依赖 pdMS_TO_TICKS(5)；tick<1000Hz 时它等于 0，
// ctrl_task 会被悄悄降成 100Hz，其余任务变成忙循环。
_Static_assert(configTICK_RATE_HZ >= 1000,
               "需要 CONFIG_FREERTOS_HZ>=1000 才能保证 200Hz 控制周期");

typedef struct {
    float p_des, v_des, kp, kd, t_ff;
} ctrl_target_t;

typedef struct {
    dm_motor_t motor;
    ctrl_target_t target;
    uint8_t ctrl_mode;   // 1=MIT；3=速度模式（0x200+ID，float v_des）
} dm_axis_state_t;

static dm_axis_state_t s_axes[DM_LINK_MAX_AXES];
static uint8_t s_axis_count = 0;
static uint8_t s_active_axis = 0;          // 由 s_motor_mutex 保护
static SemaphoreHandle_t s_motor_mutex;    // 保护 s_axes[].motor、s_active_axis、s_ctrl_started
static SemaphoreHandle_t s_target_mutex;   // 保护 s_axes[].target
static SemaphoreHandle_t s_axis_mutex;     // 递归锁：串行化“选轴+多步操作”，防止多步操作中途换轴
static bool s_ctrl_started = false;        // 由 s_motor_mutex 保护
static volatile bool s_estop_latched = false; // 全轴急停锁存；只有显式 clear 才解除
// 急停请求位：在取得锁之前立即可见，使使能等待/控制任务尽快响应；
// 与锁存位分开，避免“等待轴锁期间新帧仍不断发出”。
static volatile bool s_estop_request = false;
static bool dm_link_disable_axis(uint8_t axis);
// 急停位由控制台/控制/接收任务共享，统一使用原子读写，避免跨核缓存时序。
static inline bool estop_latched_load(void)
{
    return __atomic_load_n(&s_estop_latched, __ATOMIC_SEQ_CST);
}
static inline void estop_latched_store(bool value)
{
    __atomic_store_n(&s_estop_latched, value, __ATOMIC_SEQ_CST);
}
static inline bool estop_request_load(void)
{
    return __atomic_load_n(&s_estop_request, __ATOMIC_SEQ_CST);
}
static inline void estop_request_store(bool value)
{
    __atomic_store_n(&s_estop_request, value, __ATOMIC_SEQ_CST);
}
// turnsall 启动/运行期间由 disable 命令触发的取消请求；下一次 turnsall 开始时清除。
static volatile bool s_turns_all_cancel = false;

static float s_spin_limit = 0.5f; // rad/s，默认安全上限，见 README
// 按轴实际速度上限(rad/s): 0=沿用全局 s_spin_limit(调试单轴安全上限);
// 底盘模块在 chassis_init() 里给 8 个底盘轴设置各自电机 VMAX, 否则全向轮正常轮速(>0.75rad/s)
// 会被全局 0.5 上限误判超速而失能.
static float s_axis_spin_limit[DM_LINK_MAX_AXES] = {0};

// ctrl_task 里每个轴的 MIT 控制帧连续发送失败计数。用于 safespin 等安全测试
// 判断"发送持续失败"并提前中止；不影响原有限频日志逻辑。
#define TX_FAIL_STREAK_ABORT_THRESHOLD 10 // 200Hz 下约 50ms 连续失败
static volatile uint32_t s_tx_fail_streak[DM_LINK_MAX_AXES];
// 最近一次组目标选中的轴掩码；非零表示总控组处于活动状态。
static volatile uint16_t s_group_active_mask = 0;
static volatile bool s_group_fault_latched = false;
// 组位置会话：每次组位置/组速度/停止/失能/故障都会更换，防止旧轨迹 worker
// 用相同 mask 覆盖新目标。位置组只允许本会话的 update 更新。
static volatile uint32_t s_group_session = 0;
static volatile bool s_group_position_active = false;

// 失能确认状态：发送失能帧后等待反馈 fb_err==0；控制周期按20ms间隔补发，
// 避免单帧丢失时本机显示失能而驱动器仍保持使能。
static volatile bool s_disable_pending[DM_LINK_MAX_AXES];
static int64_t s_disable_last_send_us[DM_LINK_MAX_AXES];

static void dm_link_disable_retry(uint8_t axis);

// 安全位置保持（速度伺服外环）状态；只在 s_target_mutex 内读写。
static bool s_pos_servo[DM_LINK_MAX_AXES];
static float s_pos_target[DM_LINK_MAX_AXES];
static float s_pos_kp[DM_LINK_MAX_AXES];
static float s_pos_kd[DM_LINK_MAX_AXES];

// 受控 MIT 位置实验在 ctrl_task 中的安全状态。active 置位期间，控制周期
// 负责超速/反馈/位移/截止时间的撤销；motion worker 负责 p_m 读取和结果。
static volatile bool s_mitpos_active[DM_LINK_MAX_AXES];
static volatile bool s_mitpos_abort[DM_LINK_MAX_AXES];
static volatile float s_mitpos_start_pos[DM_LINK_MAX_AXES];
static volatile int64_t s_mitpos_deadline_us[DM_LINK_MAX_AXES];
static char s_mitpos_reason[DM_LINK_MAX_AXES][96];
// 写侧验证门：首次或 PMAX 变化后，只允许 target≈current、低 kp、短时；
// 只有该零位移自检成功后才允许 ±0.2rad 的步进实验。它不是对 p_des 语义的
// 最终证明，但能阻止未经验证直接发大步进/高 kp。
static volatile bool s_mitpos_zero_verified[DM_LINK_MAX_AXES];
// 连续超速计数：实际反馈速度超过 spin 限幅的 1.5 倍时，连续 5 个控制
// 周期（约 25ms）触发本轴安全停止，防止速度环/力矩指令导致失控。
#define ACTUAL_SPEED_LIMIT_FACTOR 1.5f
#define ACTUAL_SPEED_ABORT_CYCLES 5u
// 组位置保持/轨迹的跟随误差上限；超过则整组故障撤销。占位默认值。
#define GROUP_POSITION_ERROR_LIMIT_RAD 0.35f
static volatile uint32_t s_overspeed_streak[DM_LINK_MAX_AXES];

static float pos_wrap_delta(float dp, float pmax)
{
    if (!isfinite(dp) || !isfinite(pmax) || pmax <= 0.0f) return dp;
    if (dp >= -pmax && dp <= pmax) return dp;
    float span = 2.0f * pmax;
    if (!isfinite(span) || span <= 0.0f) return dp;
    float r = fmodf(dp + pmax, span);
    if (r < 0.0f) r += span;
    return r - pmax;
}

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
//
// 事务序号 s_reg_wait_seq/s_reg_got_seq 与 s_reg_mux 临界区保证：
// rx_task 的“匹配应答并写结果”与事务的“超时放弃”是原子判定，上一事务
// 残留的信号量、窗口关闭后才到达的迟到应答都不会被误认为当前事务的应答。
// ---------------------------------------------------------------------
static SemaphoreHandle_t s_reg_mutex;
static SemaphoreHandle_t s_reg_sem;
static portMUX_TYPE s_reg_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_reg_waiting = false;
static volatile uint32_t s_reg_wait_target = 0;
static volatile uint8_t s_reg_wait_rid = 0;
static volatile uint8_t s_reg_wait_axis = 0;
static volatile uint32_t s_reg_wait_seq = 0;
static volatile uint32_t s_reg_got_seq = 0;
static uint8_t s_reg_resp[4];
// 保存参数(0xAA)的应答格式是 MST_ID + 0xAA 0x01，不是普通寄存器 0x33。
static volatile bool s_reg_save_ok = false;
static volatile dm_save_result_t s_last_save_result = DM_SAVE_FAILED;

// 迟到应答宽限期：事务结束后这段时间内，来自同一轴、且完整匹配
// (0x33 + 目标ID + RID) 的帧仍按寄存器流量丢弃，避免读超时后才到的
// 应答被解析成正常反馈（污染 pos/vel/online，甚至误触发 force_safe_stop）。
#define REG_LATE_REPLY_GRACE_US 100000
static volatile bool s_reg_grace_active = false;
static volatile int64_t s_reg_grace_until_us = 0;
static volatile uint8_t s_reg_grace_axis = 0;
static volatile uint32_t s_reg_grace_target = 0;
static volatile uint8_t s_reg_grace_rid = 0;

static int64_t s_last_send_fail_log_us[DM_LINK_MAX_AXES];

static void axis_lock(void)
{
    xSemaphoreTakeRecursive(s_axis_mutex, portMAX_DELAY);
}

static void axis_unlock(void)
{
    xSemaphoreGiveRecursive(s_axis_mutex);
}

// 调用方应持有 s_target_mutex（或处在目标提交流程中）。
static void group_position_invalidate_locked(void)
{
    s_group_position_active = false;
    s_group_session++;
}

static bool link_ready(void)
{
    return s_motor_mutex != NULL && s_axis_count > 0;
}

// 取一次当前轴快照并保证在有效范围内（线程安全）。
static uint8_t snapshot_active_axis(void)
{
    uint8_t axis = 0;
    if (!s_motor_mutex) return 0;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    if (s_axis_count > 0 && s_active_axis < s_axis_count) {
        axis = s_active_axis;
    }
    xSemaphoreGive(s_motor_mutex);
    return axis;
}

// 调用方必须持有 s_motor_mutex。检查 new_esc/new_mst 是否与其它轴的
// ESC_ID/MST_ID 冲突（rx_task 靠 MST_ID 分发反馈、发送用 ESC_ID 寻址）。
static bool id_conflicts_locked(uint8_t axis, uint32_t new_esc, uint32_t new_mst)
{
    for (uint8_t i = 0; i < s_axis_count; i++) {
        if (i == axis) continue;
        uint32_t e = s_axes[i].motor.esc_id;
        uint32_t m = s_axes[i].motor.mst_id;
        if (new_esc == e || new_esc == m || new_mst == e || new_mst == m) {
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------------
// 强制安全停止：清零目标 + 标记失能（本机侧）。用于反馈超时/故障码触发，
// 要求用户显式重新 enable 才能恢复运动，不会在通信恢复后自动继续运动。
// ---------------------------------------------------------------------
static void force_safe_stop(uint8_t axis, const char *reason)
{
    if (axis >= s_axis_count) return;
    bool was_enabled;
    uint32_t esc_id = 0;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    was_enabled = s_axes[axis].motor.enabled;
    s_axes[axis].motor.enabled = false;
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
    s_pos_servo[axis] = false;
    if (s_group_active_mask != 0 || s_group_position_active) {
        group_position_invalidate_locked();
    }
    xSemaphoreGive(s_target_mutex);

    // 反馈故障/超时路径也必须真正发送失能帧，不能只清本机标志。
    uint8_t frame[8];
    dm_motor_build_disable(frame);
    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (was_enabled) {
        ESP_LOGE(TAG, "轴%u: %s，已强制清零目标并发送失能帧(%s)，"
                      "需重新手动 enable 才能继续运动",
                 (unsigned)axis, reason, (err == ESP_OK) ? "OK" : "失败");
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

        // 保存参数应答可能在 MST_ID 或 ESC_ID 上返回，且格式是 0xAA 0x01，
        // 在按轴分派前先识别，避免非 MST_ID 的应答被当成“其它设备”丢弃。
        if (s_reg_waiting && s_reg_wait_rid == 0xFF &&
            msg.data[2] == 0xAA && msg.data[3] == 0x01) {
            taskENTER_CRITICAL(&s_reg_mux);
            if (s_reg_waiting) {
                s_reg_save_ok = true;
                s_reg_got_seq = s_reg_wait_seq;
                s_reg_waiting = false;
            }
            taskEXIT_CRITICAL(&s_reg_mux);
            xSemaphoreGive(s_reg_sem);
            continue;
        }

        // 按 CAN 帧 ID 找对应轴；没有匹配的帧（其它设备）直接忽略。
        int axis = -1;
        uint32_t esc_id_snapshot = 0;
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        for (uint8_t i = 0; i < s_axis_count; i++) {
            if (msg.identifier == s_axes[i].motor.mst_id) {
                axis = (int)i;
                esc_id_snapshot = s_axes[i].motor.esc_id;
                break;
            }
        }
        xSemaphoreGive(s_motor_mutex);
        if (axis < 0) {
            continue;
        }

        bool is_reg_resp = false;
        bool swallow = false;
        bool is_late = false;
        const uint32_t resp_target = (uint32_t)msg.data[0] | ((uint32_t)msg.data[1] << 8);
        const int64_t now_us = esp_timer_get_time();
        taskENTER_CRITICAL(&s_reg_mux);
        if (s_reg_waiting && (uint8_t)axis == s_reg_wait_axis) {
            if (s_reg_wait_rid == 0xFF &&
                msg.data[2] == 0xAA &&
                msg.data[3] == 0x01 &&
                resp_target == s_reg_wait_target) {
                s_reg_save_ok = true;
                s_reg_got_seq = s_reg_wait_seq;
                s_reg_waiting = false;
                is_reg_resp = true;
            } else if (msg.data[2] == 0x33 &&
                msg.data[3] == s_reg_wait_rid &&
                resp_target == s_reg_wait_target) {
                memcpy(s_reg_resp, &msg.data[4], 4);
                s_reg_got_seq = s_reg_wait_seq;
                s_reg_waiting = false;
                is_reg_resp = true;
            } else {
                swallow = true;
            }
        } else if (s_reg_grace_active && (uint8_t)axis == s_reg_grace_axis) {
            if (now_us <= s_reg_grace_until_us &&
                ((msg.data[2] == 0x33 &&
                  msg.data[3] == s_reg_grace_rid &&
                  resp_target == s_reg_grace_target) ||
                 (s_reg_grace_rid == 0xFF &&
                  msg.data[2] == 0xAA &&
                  msg.data[3] == 0x01))) {
                is_late = true;
            }
            if (now_us > s_reg_grace_until_us || is_late) {
                s_reg_grace_active = false;
            }
        }
        taskEXIT_CRITICAL(&s_reg_mux);

        if (is_reg_resp) {
            xSemaphoreGive(s_reg_sem);
            continue;
        }

        // 等待中但内容不匹配的帧、以及事务窗口外迟到的寄存器应答，统一吞掉。
        if (swallow || is_late) {
            continue;
        }

        // 正常反馈帧
        // 反馈帧 CAN 帧ID是 MST_ID，数据 D[0] 低4位是电机/驱动器自身的
        // ESC_ID（手册："ID 表示控制器的ID"），不是 MST_ID。
        uint8_t fb_id_nibble = msg.data[0] & 0x0F;
        uint8_t expect_nibble = (uint8_t)(esc_id_snapshot & 0x0F);
        if (fb_id_nibble != expect_nibble) {
            // 每个反馈帧都会走到这里(200Hz×轴数)，必须限频，避免日志阻塞 rx_task。
            static int64_t s_nibble_warn_us[DM_LINK_MAX_AXES];
            if (s_nibble_warn_us[axis] == 0 || now_us - s_nibble_warn_us[axis] > 5000000) {
                s_nibble_warn_us[axis] = now_us;
                ESP_LOGW(TAG, "轴%d: 反馈帧数据ID低4位(%u)与ESC_ID低4位(%u)不符，仍按反馈处理"
                              "(该警告每 5 秒最多一次)",
                         axis, fb_id_nibble, expect_nibble);
            }
        }

        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        dm_motor_unpack_fb(&s_axes[axis].motor, msg.data);
        bool was_offline = !s_axes[axis].motor.online;
        s_axes[axis].motor.online = true;
        s_axes[axis].motor.last_fb_time_us = esp_timer_get_time();
        uint8_t err_code = s_axes[axis].motor.fb_err;
        xSemaphoreGive(s_motor_mutex);

        if (was_offline) {
            ESP_LOGI(TAG, "轴%d: 收到电机反馈，标记为在线", axis);
        }
        if (err_code >= 5) {
            char reason[64];
            snprintf(reason, sizeof(reason), "电机反馈故障码=0x%X", err_code);
            force_safe_stop((uint8_t)axis, reason);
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
    if (period == 0) period = 1;
    const int64_t period_us = (int64_t)period * 1000000 / configTICK_RATE_HZ;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        // 整轮发送与全轴目标提交互斥，避免在轮次中间切换目标，
        // 也避免清零后仍从上一轮快照发送运动帧。
        xSemaphoreTake(s_target_mutex, portMAX_DELAY);
        // 本周期发送时间预算：所有轴共享 period，避免多轴时逐轴 2ms 超时
        // 叠加拖垮控制周期（保留 1ms 余量；超预算后改为非阻塞尝试）。
        const int64_t cycle_deadline_us = esp_timer_get_time() + period_us - 1000;
        bool need_disable[DM_LINK_MAX_AXES] = {false};

        // 组总控故障监视：只要组内有一个选中轴离线/失能/故障，
        // 就把整组轴标为待失能，不让其它轴继续执行组目标。
        if (s_group_active_mask != 0 && !s_group_fault_latched) {
            bool group_fault = false;
            uint8_t fault_axis = 0;
            for (uint8_t axis = 0; axis < s_axis_count; axis++) {
                if (!(s_group_active_mask & (1u << axis))) continue;
                dm_motor_t gm;
                dm_link_get_status_axis(axis, &gm);
                if (!gm.online || !gm.enabled || gm.fb_err >= 5) {
                    group_fault = true;
                    fault_axis = axis;
                    break;
                }
            }
            if (group_fault) {
                s_group_fault_latched = true;
                group_position_invalidate_locked();
                for (uint8_t axis = 0; axis < s_axis_count; axis++) {
                    if (s_group_active_mask & (1u << axis)) {
                        need_disable[axis] = true;
                    }
                }
                ESP_LOGE(TAG, "组故障: 轴%u 离线/失能/故障，整组 %u 轴停止",
                         (unsigned)fault_axis, (unsigned)s_group_active_mask);
            }
        }

        // 每个轴独立检查反馈超时，并发送自己的 MIT 帧；一个轴离线不阻断其它轴。
        for (uint8_t axis = 0; axis < s_axis_count; axis++) {
            // 反馈超时检查与置失能在同一把锁内完成，消除“检查后 rx 又刷新反馈”
            // 的 TOCTOU，避免误停刚恢复反馈的健康轴。
            bool timed_out = false;
            bool was_enabled = false;
            bool enabled;
            bool online_fb;
            uint8_t fb_err_fb;
            uint32_t esc_id;
            float vel;
            float pos_fb = 0.0f;
            float pmax_fb = 0.0f;
            xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
            int64_t last_fb = s_axes[axis].motor.last_fb_time_us;
            if (s_axes[axis].motor.online && last_fb != 0 &&
                (esp_timer_get_time() - last_fb) > 500000) {
                s_axes[axis].motor.online = false;
                was_enabled = s_axes[axis].motor.enabled;
                s_axes[axis].motor.enabled = false;
                timed_out = true;
            }
            enabled = s_axes[axis].motor.enabled;
            online_fb = s_axes[axis].motor.online;
            fb_err_fb = s_axes[axis].motor.fb_err;
            esc_id = s_axes[axis].motor.esc_id;
            vel = s_axes[axis].motor.vel;
            pos_fb = s_axes[axis].motor.pos;
            pmax_fb = s_axes[axis].motor.p_max;
            xSemaphoreGive(s_motor_mutex);

            if (s_disable_pending[axis] && online_fb && fb_err_fb == 0) {
                s_disable_pending[axis] = false;
            }
            if (s_disable_pending[axis]) {
                need_disable[axis] = true;
            }

            if (timed_out) {
                memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
                s_pos_servo[axis] = false;
                need_disable[axis] = true;
                if (was_enabled) {
                    ESP_LOGE(TAG, "轴%u: 电机反馈超时(>500ms)，将清除目标并发送失能帧，需重新手动 enable 才能继续运动",
                             (unsigned)axis);
                }
            }

            // 实际速度超限保护。spin 只钳制 v_des；这里用反馈速度约束真实
            // 运动，避免纯速度/力矩指令造成持续超速。短暂尖峰需要连续多个
            // 控制周期才触发，降低反馈量化噪声误停。
            // 按轴上限: 底盘轴用各自 VMAX(见 s_axis_spin_limit), 其它轴用全局安全上限.
            float axis_spin_lim = (s_axis_spin_limit[axis] > 0.0f)
                                      ? s_axis_spin_limit[axis] : s_spin_limit;
            if (enabled && fabsf(vel) > axis_spin_lim * ACTUAL_SPEED_LIMIT_FACTOR) {
                if (++s_overspeed_streak[axis] >= ACTUAL_SPEED_ABORT_CYCLES) {
                    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
                    s_axes[axis].motor.enabled = false;
                    xSemaphoreGive(s_motor_mutex);
                    memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
                    s_pos_servo[axis] = false;
                    enabled = false;
                    s_overspeed_streak[axis] = 0;
                    need_disable[axis] = true;
                    ESP_LOGE(TAG, "轴%u: 实际速度超限(%.3f rad/s > %.3f rad/s)，将清除目标并发送失能帧",
                             (unsigned)axis, (double)vel,
                             (double)(axis_spin_lim * ACTUAL_SPEED_LIMIT_FACTOR));
                }
            } else {
                s_overspeed_streak[axis] = 0;
            }

            // 受控 MIT 位置实验的最终安全撤销放在 200Hz 控制周期：
            // 截止时间、反馈新鲜度、失能/故障、超速、相对初始位置位移。
            if (s_mitpos_active[axis]) {
                const char *why = NULL;
                int64_t now_ms = esp_timer_get_time();
                if (now_ms >= s_mitpos_deadline_us[axis]) {
                    why = "实验超时";
                } else if (estop_latched_load() || estop_request_load()) {
                    why = "急停锁存/请求";
                } else if (!online_fb || !enabled || fb_err_fb != 1) {
                    why = "离线/失能/故障";
                } else if (last_fb == 0 || (now_ms - last_fb) > 150000) {
                    why = "反馈不新鲜";
                } else if (fabsf(vel) > s_spin_limit) {
                    why = "实际速度超限";
                } else if (fabsf(pos_fb - s_mitpos_start_pos[axis]) > 0.25f) {
                    why = "相对初始位置位移超限";
                }
                if (why != NULL) {
                    s_mitpos_abort[axis] = true;
                    s_mitpos_active[axis] = false;
                    snprintf(s_mitpos_reason[axis], sizeof(s_mitpos_reason[axis]),
                             "%s", why);
                    memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
                    s_pos_servo[axis] = false;
                    enabled = false;
                    need_disable[axis] = true;
                    ESP_LOGE(TAG,
                             "轴%u: MIT位置实验安全撤销(%s)，清除目标并发送失能帧",
                             (unsigned)axis, why);
                }
            }

            if (s_group_position_active &&
                (s_group_active_mask & (1u << axis))) {
                const char *why = NULL;
                int64_t now_gp = esp_timer_get_time();
                if (estop_latched_load() || estop_request_load()) {
                    why = "急停";
                } else if (!online_fb || !enabled || fb_err_fb != 1) {
                    why = "离线/失能/故障";
                } else if (last_fb == 0 || (now_gp - last_fb) > 150000) {
                    why = "反馈不新鲜";
                } else {
                    float err = pos_wrap_delta(s_axes[axis].target.p_des - pos_fb,
                                               pmax_fb);
                    if (fabsf(err) > GROUP_POSITION_ERROR_LIMIT_RAD) {
                        why = "组位置跟随误差超限";
                    }
                }
                if (why != NULL) {
                    s_group_fault_latched = true;
                    group_position_invalidate_locked();
                    for (uint8_t ga = 0; ga < s_axis_count; ga++) {
                        if (s_group_active_mask & (1u << ga)) {
                            need_disable[ga] = true;
                            memset(&s_axes[ga].target, 0,
                                   sizeof(s_axes[ga].target));
                            s_pos_servo[ga] = false;
                        }
                    }
                    ESP_LOGE(TAG,
                             "轴%u: 组位置安全撤销(%s)，整组 mask=0x%02X 清除目标",
                             (unsigned)axis, why, (unsigned)s_group_active_mask);
                }
            }

            float p, v, kp, kd, tff;
            if (enabled && !estop_latched_load() && !estop_request_load()) {
                if (s_pos_servo[axis]) {
                    // 安全位置保持：不用驱动器位置环。位置误差转成速度目标，
                    // MIT 帧仍为 kp=0，力矩/速度环不会使用 p_des 分支。
                    float err = pos_wrap_delta(s_pos_target[axis] - pos_fb, pmax_fb);
                    // 0.002rad 死区，避免反馈量化噪声持续推动；到达附近后
                    // 只保留 kd 的速度阻尼。
                    if (fabsf(err) < 0.002f) err = 0.0f;
                    v = s_pos_kp[axis] * err;
                    if (v > s_spin_limit) v = s_spin_limit;
                    if (v < -s_spin_limit) v = -s_spin_limit;
                    p = 0.0f;
                    kp = 0.0f;
                    kd = s_pos_kd[axis];
                    tff = 0.0f;
                } else {
                    p = s_axes[axis].target.p_des; v = s_axes[axis].target.v_des;
                    kp = s_axes[axis].target.kp;   kd = s_axes[axis].target.kd;
                    tff = s_axes[axis].target.t_ff;
                }
            } else {
                // 失能时绝不发送非零运动目标：无论目标是否被清干净，这里强制归零。
                p = v = kp = kd = tff = 0.0f;
            }

            if (need_disable[axis]) {
                continue; // 本周期不发送 MIT 帧，统一在释放目标锁后发失能帧
            }

            uint8_t frame[8];
            uint32_t send_id = esc_id;
            uint8_t ctrl_mode;
            xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
            ctrl_mode = s_axes[axis].ctrl_mode;
            if (ctrl_mode == 3) {
                // 速度模式：控制帧 ID=0x200+ESC_ID，D[0..3]=float v_des (rad/s)
                memset(frame, 0, sizeof(frame));
                memcpy(frame, &v, sizeof(v));
                if (0x200u + esc_id <= 0x7FFu) send_id = 0x200u + esc_id;
            } else {
                dm_motor_pack_mit(&s_axes[axis].motor, p, v, kp, kd, tff, frame);
            }
            xSemaphoreGive(s_motor_mutex);

            int64_t remain_us = cycle_deadline_us - esp_timer_get_time();
            uint32_t send_timeout_ms = 2;
            if (remain_us <= 0) {
                send_timeout_ms = 0;
            } else if (remain_us < 2000) {
                send_timeout_ms = (uint32_t)(remain_us / 1000);
            }

            esp_err_t err = twai_bus_send(send_id, frame, 8, send_timeout_ms);
            if (err != ESP_OK) {
                s_tx_fail_streak[axis]++;
                int64_t now = esp_timer_get_time();
                if (now - s_last_send_fail_log_us[axis] > 1000000) {
                    ESP_LOGW(TAG, "轴%u 控制帧发送失败: %s", axis, esp_err_to_name(err));
                    s_last_send_fail_log_us[axis] = now;
                }
            } else {
                s_tx_fail_streak[axis] = 0;
            }
        }
        xSemaphoreGive(s_target_mutex);

        // 超速/反馈超时后真正发送 FF..FD；不能在持有 s_target_mutex 时调用
        // dm_link_disable_axis，否则会重复取锁而死锁。
        for (uint8_t axis = 0; axis < s_axis_count; axis++) {
            if (!need_disable[axis]) continue;
            if (s_disable_pending[axis]) {
                dm_link_disable_retry(axis);
            } else {
                (void)dm_link_disable_axis(axis);
            }
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

// 初始化失败时回滚：删除已创建的锁/信号量、反初始化 TWAI、恢复“未初始化”状态。
static void dm_link_cleanup_partial(void)
{
    if (s_reg_sem) { vSemaphoreDelete(s_reg_sem); s_reg_sem = NULL; }
    if (s_reg_mutex) { vSemaphoreDelete(s_reg_mutex); s_reg_mutex = NULL; }
    if (s_target_mutex) { vSemaphoreDelete(s_target_mutex); s_target_mutex = NULL; }
    if (s_axis_mutex) { vSemaphoreDelete(s_axis_mutex); s_axis_mutex = NULL; }
    if (s_motor_mutex) { vSemaphoreDelete(s_motor_mutex); s_motor_mutex = NULL; }
    twai_bus_deinit();
    s_axis_count = 0;
    s_active_axis = 0;
    s_ctrl_started = false;
    estop_latched_store(false);
    s_reg_waiting = false;
    s_reg_grace_active = false;
}

esp_err_t dm_link_init_axes(int tx_gpio, int rx_gpio,
                            const dm_axis_cfg_t *axes, size_t count)
{
    if (!axes || count == 0 || count > DM_LINK_MAX_AXES) {
        ESP_LOGE(TAG, "轴配置非法: 数量必须在 1..%d 之间", DM_LINK_MAX_AXES);
        return ESP_ERR_INVALID_ARG;
    }
    for (size_t i = 0; i < count; i++) {
        if (axes[i].esc_id == 0 || axes[i].esc_id > 0x7FE ||
            axes[i].mst_id > 0x7FE) {
            ESP_LOGE(TAG, "轴%u ID 非法: ESC=0x%X MST=0x%X",
                     (unsigned)i, (unsigned)axes[i].esc_id, (unsigned)axes[i].mst_id);
            return ESP_ERR_INVALID_ARG;
        }
        for (size_t j = 0; j < i; j++) {
            // 控制帧按 ESC_ID 发送、反馈帧按 MST_ID 分发；ESC 与 MST 交叉相同
            // 也会让帧被错误归属到另一轴，这里按整体不重复校验。
            if (axes[i].esc_id == axes[j].esc_id ||
                axes[i].esc_id == axes[j].mst_id ||
                axes[i].mst_id == axes[j].esc_id ||
                axes[i].mst_id == axes[j].mst_id) {
                ESP_LOGE(TAG, "轴%u 与轴%u ID 重复，无法区分收发帧", (unsigned)i, (unsigned)j);
                return ESP_ERR_INVALID_ARG;
            }
        }
    }
    if (s_motor_mutex || s_target_mutex || s_axis_mutex ||
        s_reg_mutex || s_reg_sem) {
        ESP_LOGE(TAG, "dm_link 已初始化，不能重复初始化");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = twai_bus_init(tx_gpio, rx_gpio);
    if (err != ESP_OK) return err;

    s_motor_mutex = xSemaphoreCreateMutex();
    s_target_mutex = xSemaphoreCreateMutex();
    s_axis_mutex = xSemaphoreCreateRecursiveMutex();
    s_reg_mutex = xSemaphoreCreateMutex();
    s_reg_sem = xSemaphoreCreateBinary();
    if (!s_motor_mutex || !s_target_mutex || !s_axis_mutex ||
        !s_reg_mutex || !s_reg_sem) {
        ESP_LOGE(TAG, "创建互斥锁/信号量失败，初始化中止");
        dm_link_cleanup_partial();
        return ESP_ERR_NO_MEM;
    }

    memset(s_axes, 0, sizeof(s_axes));
    for (uint8_t i = 0; i < (uint8_t)count; i++) {
        dm_motor_init_defaults(&s_axes[i].motor, axes[i].esc_id, axes[i].mst_id);
        memset(&s_axes[i].target, 0, sizeof(s_axes[i].target));
        s_axes[i].ctrl_mode = (axes[i].ctrl_mode == 3) ? 3 : 1;
        s_tx_fail_streak[i] = 0;
        s_last_send_fail_log_us[i] = 0;
    }
    s_active_axis = 0;
    s_ctrl_started = false;
    // rx_task 需要 s_axis_count 来分发反馈，所以创建任务前先赋值；
    // 创建失败时 cleanup_partial 会把它复位为 0，保持“0=未初始化”的契约。
    s_axis_count = (uint8_t)count;

    if (xTaskCreate(rx_task, "dm_rx", 4096, NULL, 10, NULL) != pdPASS) {
        ESP_LOGE(TAG, "创建 rx_task 失败，初始化中止");
        dm_link_cleanup_partial();
        return ESP_FAIL;
    }
    vTaskDelay(pdMS_TO_TICKS(50)); // 等总线/任务起来

    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        axis_lock();
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        s_active_axis = axis;
        xSemaphoreGive(s_motor_mutex);

        // 先确保失能，再读寄存器/写模式，更安全
        dm_link_disable();
        vTaskDelay(pdMS_TO_TICKS(10));

        uint8_t raw[4];
        float val;
        float p_val = 0.0f, v_val = 0.0f, t_val = 0.0f;
        bool p_ok = false, v_ok = false, t_ok = false;

        if (dm_link_reg_read_raw(DM_RID_PMAX, raw)) {
            memcpy(&val, raw, 4);
            if (isfinite(val) && val > 0.0f) {
                p_val = val; p_ok = true;
                ESP_LOGI(TAG, "轴%u 读取 PMAX = %.4f", (unsigned)axis, val);
            } else {
                ESP_LOGE(TAG, "轴%u PMAX 读数非法(%.4f)", (unsigned)axis, val);
            }
        } else {
            ESP_LOGE(TAG, "轴%u 读取 PMAX 失败", (unsigned)axis);
        }

        if (dm_link_reg_read_raw(DM_RID_VMAX, raw)) {
            memcpy(&val, raw, 4);
            if (isfinite(val) && val > 0.0f) {
                v_val = val; v_ok = true;
                ESP_LOGI(TAG, "轴%u 读取 VMAX = %.4f", (unsigned)axis, val);
            } else {
                ESP_LOGE(TAG, "轴%u VMAX 读数非法(%.4f)", (unsigned)axis, val);
            }
        } else {
            ESP_LOGE(TAG, "轴%u 读取 VMAX 失败", (unsigned)axis);
        }

        if (dm_link_reg_read_raw(DM_RID_TMAX, raw)) {
            memcpy(&val, raw, 4);
            if (isfinite(val) && val > 0.0f) {
                t_val = val; t_ok = true;
                ESP_LOGI(TAG, "轴%u 读取 TMAX = %.4f", (unsigned)axis, val);
            } else {
                ESP_LOGE(TAG, "轴%u TMAX 读数非法(%.4f)", (unsigned)axis, val);
            }
        } else {
            ESP_LOGE(TAG, "轴%u 读取 TMAX 失败", (unsigned)axis);
        }

        // rx_task 可能正在用 p_max/v_max/t_max 解包反馈，这里加锁一次性提交量程。
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        if (p_ok) s_axes[axis].motor.p_max = p_val;
        if (v_ok) s_axes[axis].motor.v_max = v_val;
        if (t_ok) s_axes[axis].motor.t_max = t_val;
        xSemaphoreGive(s_motor_mutex);

        bool ranges_ok = p_ok && v_ok && t_ok;
        if (!ranges_ok) {
            ESP_LOGE(TAG, "轴%u 量程未能从电机确认读取，安全策略：禁止 enable。"
                          "请检查接线/电源/ID是否正确后重启主控重新探测。",
                     (unsigned)axis);
        }

        uint32_t want_mode = s_axes[axis].ctrl_mode;
        if (!dm_link_reg_write_u32(DM_RID_CTRL_MODE, want_mode)) {
            ESP_LOGE(TAG, "轴%u 写 CTRL_MODE=%u 失败", (unsigned)axis, (unsigned)want_mode);
            ranges_ok = false;
        } else {
            uint8_t mode_raw[4];
            uint32_t mode_val = 0xFFFFFFFF;
            if (dm_link_reg_read_raw(DM_RID_CTRL_MODE, mode_raw)) {
                memcpy(&mode_val, mode_raw, 4);
            }
            if (mode_val == want_mode) {
                ESP_LOGI(TAG, "轴%u CTRL_MODE 已确认为 %u (%s)", (unsigned)axis,
                         (unsigned)want_mode, want_mode == 3 ? "速度模式" : "MIT");
            } else {
                ESP_LOGE(TAG, "轴%u CTRL_MODE 读回值=%u，与期望值%u不符，禁止使能",
                         (unsigned)axis, (unsigned)mode_val, (unsigned)want_mode);
                ranges_ok = false;
            }
        }

        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        s_axes[axis].motor.ranges_ok = ranges_ok;
        xSemaphoreGive(s_motor_mutex);

        ESP_LOGW(TAG, "轴%u 上电默认失能 (ESC_ID=0x%02X MST_ID=0x%02X) ranges_ok=%s",
                 (unsigned)axis, (unsigned)axes[axis].esc_id,
                 (unsigned)axes[axis].mst_id, ranges_ok ? "yes" : "no");
        axis_unlock();
    }

    // 电机可能比主控晚上电；对未读回量程的轴延迟后重试，避免必须重启主控。
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (m.ranges_ok) continue;
        for (int attempt = 0; attempt < 4; attempt++) {
            vTaskDelay(pdMS_TO_TICKS(500));
            xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
            s_active_axis = axis;
            xSemaphoreGive(s_motor_mutex);
            char retry_msg[160] = {0};
            bool ok = dm_link_reprobe_ranges(retry_msg, sizeof(retry_msg));
            if (ok) {
                ESP_LOGI(TAG, "轴%u 延迟重探测成功: %s", (unsigned)axis, retry_msg);
                break;
            }
            ESP_LOGW(TAG, "轴%u 延迟重探测失败(%d/4): %s",
                     (unsigned)axis, attempt + 1, retry_msg);
        }
    }

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_active_axis = 0;
    xSemaphoreGive(s_motor_mutex);
    ESP_LOGW(TAG, "多轴框架已初始化，共 %u 个轴；当前命令作用于轴0，可用 axis 命令切换。"
                  "请先 enable，再用 spin/pos/mit 下发目标。",
             (unsigned)s_axis_count);
    return ESP_OK;
}

esp_err_t dm_link_init(int tx_gpio, int rx_gpio, uint32_t esc_id, uint32_t mst_id)
{
    dm_axis_cfg_t cfg = { .esc_id = esc_id, .mst_id = mst_id };
    return dm_link_init_axes(tx_gpio, rx_gpio, &cfg, 1);
}

uint8_t dm_link_get_axis_count(void)
{
    return s_axis_count;
}

uint8_t dm_link_get_active_axis(void)
{
    return snapshot_active_axis();
}

bool dm_link_select_axis(uint8_t axis)
{
    if (!link_ready()) {
        return false;
    }
    axis_lock();
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    bool ok = axis < s_axis_count;
    if (ok) {
        s_active_axis = axis;
    }
    xSemaphoreGive(s_motor_mutex);
    axis_unlock();
    return ok;
}

void dm_link_start(uint32_t ctrl_rate_hz)
{
    if (!link_ready()) {
        ESP_LOGE(TAG, "dm_link 尚未初始化，拒绝启动控制任务");
        return;
    }
    if (ctrl_rate_hz == 0 || ctrl_rate_hz > 1000) {
        ESP_LOGE(TAG, "控制频率非法(%u Hz)，必须在 1..1000 Hz 之间",
                 (unsigned)ctrl_rate_hz);
        return;
    }
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    if (s_ctrl_started) {
        xSemaphoreGive(s_motor_mutex);
        ESP_LOGW(TAG, "控制任务已在运行，忽略重复启动");
        return;
    }
    if (xTaskCreate(ctrl_task, "dm_ctrl", 4096, (void *)(uintptr_t)ctrl_rate_hz, 10, NULL) != pdPASS) {
        xSemaphoreGive(s_motor_mutex);
        ESP_LOGE(TAG, "创建 ctrl_task 失败，电机将不会收到周期控制帧！");
        return;
    }
    s_ctrl_started = true;
    xSemaphoreGive(s_motor_mutex);
    ESP_LOGI(TAG, "控制任务已启动，频率 = %u Hz", (unsigned)ctrl_rate_hz);
}

static bool dm_link_timeout_ok(uint8_t axis)
{
    uint8_t raw[4] = {0};
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_TIMEOUT, raw)) {
        ESP_LOGE(TAG, "轴%u 使能拒绝: 读取TIMEOUT失败", (unsigned)axis);
        return false;
    }
    uint32_t timeout_ms = 0;
    memcpy(&timeout_ms, raw, sizeof(timeout_ms));
    if (timeout_ms < DM_TIMEOUT_MIN_MS || timeout_ms > DM_TIMEOUT_MAX_MS) {
        ESP_LOGE(TAG,
                 "轴%u 使能拒绝: 驱动器TIMEOUT=%u ms不安全；先 timeout 400 save",
                 (unsigned)axis, (unsigned)timeout_ms);
        return false;
    }
    return true;
}

static void dm_link_enable_axis(uint8_t axis)
{
    if (!link_ready() || axis >= s_axis_count) {
        ESP_LOGE(TAG, "dm_link 尚未初始化，拒绝使能");
        return;
    }
    if (s_disable_pending[axis]) {
        ESP_LOGE(TAG, "轴%u 拒绝使能: 上一次失能尚未确认(fb_err!=0)", (unsigned)axis);
        return;
    }
    if (!dm_link_timeout_ok(axis)) {
        return;
    }
    // 整个使能确认过程固定作用于本次操作的轴，避免中途换轴。
    axis_lock();

    if (estop_latched_load() || estop_request_load()) {
        ESP_LOGE(TAG, "轴%u 拒绝使能: 全轴急停仍处于锁存/请求状态，请先执行 estop clear",
                 (unsigned)axis);
        axis_unlock();
        return;
    }

    bool ranges_ok;
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    ranges_ok = s_axes[axis].motor.ranges_ok;
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    if (!ranges_ok) {
        ESP_LOGE(TAG, "拒绝使能: 量程/模式未确认(ranges_ok=false)，存在安全风险。"
                      "请检查电机在线状态、接线，必要时重启主控重新探测后再试。");
        axis_unlock();
        return;
    }

    // 使能前清零控制目标，避免残留非零目标
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
    s_pos_servo[axis] = false;
    xSemaphoreGive(s_target_mutex);

    if (estop_latched_load() || estop_request_load()) {
        ESP_LOGE(TAG, "轴%u 拒绝使能: 发送使能帧前检测到急停锁存/请求", (unsigned)axis);
        axis_unlock();
        return;
    }

    uint8_t frame[8];
    dm_motor_build_enable(frame);
    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "使能帧发送失败: %s，未标记为已使能", esp_err_to_name(err));
        axis_unlock();
        return;
    }

    // 不再乐观置位：等待反馈帧确认 fb_err==1（最多 500ms）。
    // 期间保持本机 enabled=false，ctrl_task 只会发零增益帧；若反馈一直不回来，
    // 说明电机没有真正进入使能/通信有问题，此时必须保持失能。
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.enabled = false;
    xSemaphoreGive(s_motor_mutex);

    bool confirmed = false;
    dm_motor_t m;
    for (int i = 0; i < 50; i++) {
        if (estop_latched_load() || estop_request_load()) {
            ESP_LOGE(TAG, "轴%u 使能确认被急停打断", (unsigned)axis);
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        if (estop_latched_load() || estop_request_load()) {
            ESP_LOGE(TAG, "轴%u 使能确认被急停打断", (unsigned)axis);
            break;
        }
        dm_link_get_status_axis(axis, &m);
        if (m.online && m.fb_err == 1) {
            confirmed = true;
            break;
        }
    }

    if (confirmed) {
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        if (estop_latched_load() || estop_request_load()) {
            confirmed = false;
            s_axes[axis].motor.enabled = false;
        } else {
            s_axes[axis].motor.enabled = true;
            s_disable_pending[axis] = false;
        }
        xSemaphoreGive(s_motor_mutex);
        if (confirmed) {
            ESP_LOGI(TAG, "轴%u 已发送使能帧 (FF..FC)，反馈确认 fb_err=1", (unsigned)axis);
        }
    }
    if (!confirmed) {
        uint8_t dis[8];
        dm_motor_build_disable(dis);
        esp_err_t derr = twai_bus_send(esc_id, dis, 8, 20);
        if (derr != ESP_OK) {
            ESP_LOGW(TAG, "轴%u 使能未确认，补发失能帧也失败: %s",
                     (unsigned)axis, esp_err_to_name(derr));
        } else {
            ESP_LOGW(TAG, "轴%u 使能未确认，已补发失能帧确保硬件失能", (unsigned)axis);
        }
        ESP_LOGE(TAG, "轴%u 使能未获反馈确认(fb_err!=1/离线或急停锁存)，保持失能；请检查 CAN/供电/ID",
                 (unsigned)axis);
    }
    axis_unlock();
}

void dm_link_enable(void)
{
    if (!link_ready()) {
        ESP_LOGE(TAG, "dm_link 尚未初始化，拒绝使能");
        return;
    }
    dm_link_enable_axis(snapshot_active_axis());
}

static bool dm_link_disable_axis(uint8_t axis)
{
    if (!link_ready() || axis >= s_axis_count) {
        ESP_LOGW(TAG, "dm_link 尚未初始化，失能/清零请求被忽略");
        return false;
    }
    axis_lock();
    // 先在同一 target→motor 边界内标记失能并清零目标，确保 ctrl_task
    // 不会在“已失能但旧目标还在”的窗口里继续发非零帧。
    uint32_t esc_id;
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.enabled = false;
    esc_id = s_axes[axis].motor.esc_id;
    memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
    s_pos_servo[axis] = false;
    if (s_mitpos_active[axis]) {
        s_mitpos_abort[axis] = true;
        s_mitpos_active[axis] = false;
        snprintf(s_mitpos_reason[axis], sizeof(s_mitpos_reason[axis]),
                 "外部失能");
    }
    if (s_group_active_mask != 0 || s_group_position_active) {
        group_position_invalidate_locked();
    }
    xSemaphoreGive(s_motor_mutex);
    xSemaphoreGive(s_target_mutex);

    uint8_t frame[8];
    dm_motor_build_disable(frame);
    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "失能帧发送失败: %s（本机侧已标记失能、已清零目标）", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "轴%u 已发送失能帧 (FF..FD)，控制目标已清零", (unsigned)axis);
    }
    s_disable_pending[axis] = true;
    s_disable_last_send_us[axis] = esp_timer_get_time();
    axis_unlock();
    return err == ESP_OK;
}

// 控制周期补发失能帧；不改变本机已置的失能/目标状态。
static void dm_link_disable_retry(uint8_t axis)
{
    if (!link_ready() || axis >= s_axis_count) return;
    int64_t now = esp_timer_get_time();
    if (now - s_disable_last_send_us[axis] < 20000) return;
    s_disable_last_send_us[axis] = now;

    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);
    uint8_t frame[8];
    dm_motor_build_disable(frame);
    (void)twai_bus_send(esc_id, frame, 8, 2);
}

void dm_link_disable(void)
{
    if (!link_ready()) {
        ESP_LOGW(TAG, "dm_link 尚未初始化，失能/清零请求被忽略");
        return;
    }
    (void)dm_link_disable_axis(snapshot_active_axis());
}

void dm_link_estop_all(void)
{
    // 请求位必须在取得任何锁之前立即可见；使能确认循环会检查它。
    estop_request_store(true);
    if (!link_ready()) {
        estop_latched_store(true);
        estop_request_store(false);
        ESP_LOGW(TAG, "全轴急停已锁存（dm_link 尚未初始化）");
        return;
    }

    s_group_active_mask = 0;
    s_group_fault_latched = false;
    group_position_invalidate_locked();
    // 先取得轴锁和整轮目标锁，再置锁存位；这样急停生效前已经进入
    // 控制周期的那一帧可以完成，但锁存之后 ctrl_task 不能再发送新帧。
    // axis_lock 同时阻止 enable/disable 与急停交错。
    axis_lock();
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    estop_latched_store(true);

    uint8_t frame[8];
    dm_motor_build_disable(frame);
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        uint32_t esc_id;
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        s_axes[axis].motor.enabled = false;
        esc_id = s_axes[axis].motor.esc_id;
        xSemaphoreGive(s_motor_mutex);

        memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
        s_pos_servo[axis] = false;
        esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
        s_disable_pending[axis] = true;
        s_disable_last_send_us[axis] = esp_timer_get_time();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "轴%u 急停失能帧发送失败: %s", (unsigned)axis, esp_err_to_name(err));
        }
    }
    xSemaphoreGive(s_target_mutex);
    axis_unlock();
    estop_request_store(false);
    ESP_LOGW(TAG, "estop: 全轴急停已锁存，所有轴目标清零并保持失能；输入 estop clear 才能解除");
}

bool dm_link_clear_estop(void)
{
    if (!link_ready() || estop_request_load()) {
        return false;
    }
    axis_lock();
    bool any_enabled = false;
    bool feedback_ok = true;
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        if (s_axes[axis].motor.enabled) {
            any_enabled = true;
        }
        if (!s_axes[axis].motor.online || s_axes[axis].motor.fb_err != 0) {
            feedback_ok = false;
        }
        xSemaphoreGive(s_motor_mutex);
    }
    // 不能只用本机 enabled 标志解除急停：失能帧可能发送失败、轴离线，
    // 或驱动器仍回报 fb_err=1。必须所有轴都有有效失能反馈。
    if (!any_enabled && feedback_ok) {
        for (uint8_t axis = 0; axis < s_axis_count; axis++) {
            s_disable_pending[axis] = false;
        }
        estop_latched_store(false);
    } else {
        estop_latched_store(true);
    }
    axis_unlock();
    return !any_enabled && feedback_ok;
}

bool dm_link_is_estopped(void)
{
    return estop_latched_load() || estop_request_load();
}

void dm_link_zero_position(void)
{
    if (!link_ready()) {
        ESP_LOGE(TAG, "dm_link 尚未初始化，存零请求被忽略");
        return;
    }
    axis_lock();
    uint8_t axis = snapshot_active_axis();
    uint8_t frame[8];
    dm_motor_build_zero(frame);
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "存零帧发送失败: %s", esp_err_to_name(err));
        axis_unlock();
        return;
    }
    ESP_LOGW(TAG, "轴%u 已发送'当前位置存零'帧 (FF..FE)，请确认这是你想要的物理动作",
             (unsigned)axis);
    axis_unlock();
}

void dm_link_clear_error(void)
{
    if (!link_ready()) {
        ESP_LOGE(TAG, "dm_link 尚未初始化，清错请求被忽略");
        return;
    }
    axis_lock();
    uint8_t axis = snapshot_active_axis();
    uint8_t frame[8];
    dm_motor_build_clear_err(frame);
    uint32_t esc_id;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    esp_err_t err = twai_bus_send(esc_id, frame, 8, 20);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "清错帧发送失败: %s", esp_err_to_name(err));
        axis_unlock();
        return;
    }
    ESP_LOGI(TAG, "轴%u 已发送清错帧 (FF..FB)", (unsigned)axis);
    axis_unlock();
}

// 调用方必须持有 s_target_mutex；不改变当前轴选择。
static void set_target_axis_locked(uint8_t axis, float p, float v,
                                   float kp, float kd, float tff)
{
    if (s_mitpos_active[axis]) {
        s_mitpos_abort[axis] = true;
        s_mitpos_active[axis] = false;
        snprintf(s_mitpos_reason[axis], sizeof(s_mitpos_reason[axis]),
                 "被其他控制目标接管");
    }
    s_pos_servo[axis] = false;
    s_axes[axis].target.p_des = p;
    s_axes[axis].target.v_des = v;
    s_axes[axis].target.kp = kp;
    s_axes[axis].target.kd = kd;
    s_axes[axis].target.t_ff = tff;
}

void dm_link_set_target(float p_des, float v_des, float kp, float kd, float t_ff)
{
    if (!link_ready()) {
        ESP_LOGW(TAG, "dm_link 尚未初始化，目标设置被忽略");
        return;
    }
    if (!isfinite(p_des) || !isfinite(v_des) || !isfinite(kp) ||
        !isfinite(kd) || !isfinite(t_ff)) {
        ESP_LOGE(TAG, "拒绝设置非有限控制目标(p=%.3f v=%.3f kp=%.3f kd=%.3f tff=%.3f)",
                 (double)p_des, (double)v_des, (double)kp, (double)kd, (double)t_ff);
        return;
    }
    // 先固定本次目标作用的轴，再校验 TMAX 并提交；避免“按高 TMAX 轴校验、
    // 按另一轴提交”的选轴竞态。
    axis_lock();
    if (estop_latched_load() || estop_request_load()) {
        ESP_LOGW(TAG, "急停锁存/请求中，忽略控制目标设置");
        axis_unlock();
        return;
    }
    // 位置模式硬封禁（命令行之外的最后一道保护）。
    if (kp > 0.0f) {
        ESP_LOGE(TAG, "MIT 位置模式已暂时封禁，拒绝 kp=%.3f 的目标", (double)kp);
        axis_unlock();
        return;
    }
    if (kp < 0.0f || kd < 0.0f || kd > 5.0f) {
        ESP_LOGE(TAG, "拒绝非法增益 kp=%.3f kd=%.3f", (double)kp, (double)kd);
        axis_unlock();
        return;
    }
    uint8_t axis = snapshot_active_axis();
    float tmax = 0.0f;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    tmax = s_axes[axis].motor.t_max;
    xSemaphoreGive(s_motor_mutex);
    if (fabsf(t_ff) > tmax) {
        ESP_LOGE(TAG, "拒绝 |t_ff|=%.3f 超过 TMAX=%.3f", (double)fabsf(t_ff), (double)tmax);
        axis_unlock();
        return;
    }
    // 纯力矩判定按实际编码阈值保守处理：12-bit KD 量化下 0.001 可能编码为 0。
    if (kp == 0.0f && kd < 0.002f && fabsf(t_ff) > 0.5f) {
        ESP_LOGE(TAG, "纯力矩模式 |t_ff| 限制为 0.5Nm，拒绝 %.3f", (double)t_ff);
        axis_unlock();
        return;
    }
    if (v_des > s_spin_limit) v_des = s_spin_limit;
    if (v_des < -s_spin_limit) v_des = -s_spin_limit;

    bool enabled;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    enabled = s_axes[axis].motor.enabled;
    xSemaphoreGive(s_motor_mutex);
    if (!enabled) {
        ESP_LOGW(TAG, "轴%u 当前未使能，目标已记录但 ctrl_task 不会真正输出，请先 enable",
                 (unsigned)axis);
    }

    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    set_target_axis_locked(axis, p_des, v_des, kp, kd, t_ff);
    s_group_active_mask = 0;
    s_group_fault_latched = false;
    group_position_invalidate_locked();
    xSemaphoreGive(s_target_mutex);
    axis_unlock();
}

bool dm_link_set_target_axis(uint8_t axis, float p_des, float v_des,
                             float kp, float kd, float t_ff)
{
    if (!link_ready() || axis >= s_axis_count) return false;
    if (!isfinite(p_des) || !isfinite(v_des) || !isfinite(kp) ||
        !isfinite(kd) || !isfinite(t_ff)) return false;
    if (kp != 0.0f) return false;           // 位置环硬封禁
    if (kd < 0.0f || kd > 5.0f) return false;
    if (estop_latched_load() || estop_request_load()) return false;
    float tmax = 0.0f, vmax = 0.0f;
    bool enabled = false;
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    tmax = s_axes[axis].motor.t_max;
    vmax = s_axes[axis].motor.v_max;
    enabled = s_axes[axis].motor.enabled;
    xSemaphoreGive(s_motor_mutex);
    if (!enabled) return false;
    if (fabsf(t_ff) > tmax) return false;
    if (kd < 0.002f && fabsf(t_ff) > 0.5f) return false;
    if (vmax > 0.0f && fabsf(v_des) > vmax) {
        v_des = v_des > 0.0f ? vmax : -vmax;
    }
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    if (s_group_active_mask != 0 || s_group_position_active ||
        estop_latched_load() || estop_request_load()) {
        xSemaphoreGive(s_target_mutex);
        return false;
    }
    set_target_axis_locked(axis, 0.0f, v_des, 0.0f, kd, t_ff);
    xSemaphoreGive(s_target_mutex);
    return true;
}

bool dm_link_set_position_servo(float target_rad, float kp_outer, float kd,
                                char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "位置保持拒绝: dm_link 尚未初始化");
        return false;
    }
    if (!isfinite(target_rad) || !isfinite(kp_outer) || !isfinite(kd) ||
        kp_outer < 0.1f || kp_outer > 20.0f || kd < 0.001f || kd > 5.0f) {
        snprintf(msg, msg_len, "位置保持拒绝: 参数非法(kp_outer 0.1~20, kd 0.001~5)");
        return false;
    }
    axis_lock();
    if (estop_latched_load() || estop_request_load()) {
        axis_unlock();
        snprintf(msg, msg_len, "位置保持拒绝: 急停锁存/请求中");
        return false;
    }
    uint8_t axis = snapshot_active_axis();
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);
    if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err >= 5) {
        axis_unlock();
        snprintf(msg, msg_len,
                 "位置保持拒绝: 轴%u 必须在线、量程确认、已使能且无故障", (unsigned)axis);
        return false;
    }
    if (fabsf(target_rad) > m.p_max) {
        axis_unlock();
        snprintf(msg, msg_len, "位置保持拒绝: 目标 %.3f 超出 ±PMAX=%.3f",
                 (double)target_rad, (double)m.p_max);
        return false;
    }
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    if (s_group_active_mask != 0) {
        xSemaphoreGive(s_target_mutex);
        axis_unlock();
        snprintf(msg, msg_len,
                 "位置保持拒绝: 当前有活动组目标；先 all stop / all disable，再接管单轴");
        return false;
    }
    s_pos_servo[axis] = true;
    s_pos_target[axis] = target_rad;
    s_pos_kp[axis] = kp_outer;
    s_pos_kd[axis] = kd;
    // 静态 MIT 位置目标清零；位置保持只通过 v_des 外环实现。
    memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
    xSemaphoreGive(s_target_mutex);
    axis_unlock();
    snprintf(msg, msg_len,
             "安全位置保持已启动: 轴%u target=%.3f kp_outer=%.2f kd=%.2f；"
             "MIT p_des=0 kp=0，stop/disable/estop 可清除",
             (unsigned)axis, (double)target_rad, (double)kp_outer, (double)kd);
    return true;
}

bool dm_link_enable_all(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "组使能拒绝: dm_link 尚未初始化");
        return false;
    }
    if (s_axis_count < 1) {
        snprintf(msg, msg_len, "组使能拒绝: 没有运行轴");
        return false;
    }
    s_group_active_mask = 0;
    s_group_fault_latched = false;
    group_position_invalidate_locked();
    if (estop_latched_load() || estop_request_load()) {
        snprintf(msg, msg_len, "组使能拒绝: 急停锁存/请求中");
        return false;
    }

    // 先整体预检，避免“前一轴已使能、后一轴失败”的半使能状态。
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok || m.fb_err >= 5) {
            snprintf(msg, msg_len,
                     "组使能拒绝: 轴%u 未就绪(online=%s ranges_ok=%s fb_err=%u)",
                     (unsigned)axis, m.online ? "yes" : "no",
                     m.ranges_ok ? "yes" : "no", (unsigned)m.fb_err);
            return false;
        }
        if (m.enabled) {
            snprintf(msg, msg_len,
                     "组使能拒绝: 轴%u 已使能；请先 all disable 再统一使能",
                     (unsigned)axis);
            return false;
        }
        if (s_disable_pending[axis]) {
            snprintf(msg, msg_len,
                     "组使能拒绝: 轴%u 上一次失能尚未确认(fb_err!=0)",
                     (unsigned)axis);
            return false;
        }
        if (!dm_link_timeout_ok(axis)) {
            snprintf(msg, msg_len,
                     "组使能拒绝: 轴%u TIMEOUT不在 %u..%u ms；先 timeout 400 save",
                     (unsigned)axis, (unsigned)DM_TIMEOUT_MIN_MS,
                     (unsigned)DM_TIMEOUT_MAX_MS);
            return false;
        }
    }

    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        dm_link_enable_axis(axis);
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.enabled) {
            (void)dm_link_disable_all(NULL, 0);
            snprintf(msg, msg_len, "组使能失败: 轴%u 未获反馈确认；已尝试失能全部轴",
                     (unsigned)axis);
            return false;
        }
    }
    snprintf(msg, msg_len, "全部 %u 轴已使能并获反馈确认", (unsigned)s_axis_count);
    return true;
}

bool dm_link_disable_all(char *msg, size_t msg_len)
{
    if (!link_ready()) {
        if (msg && msg_len) snprintf(msg, msg_len, "组失能: dm_link 尚未初始化");
        return false;
    }
    bool all_ok = true;
    s_group_active_mask = 0;
    s_group_fault_latched = false;
    group_position_invalidate_locked();
    uint8_t failed = 0xFF;
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!dm_link_disable_axis(axis)) {
            all_ok = false;
            if (failed == 0xFF) failed = axis;
        }
    }
    if (msg && msg_len) {
        if (all_ok) {
            snprintf(msg, msg_len, "全部 %u 轴已发送失能帧", (unsigned)s_axis_count);
        } else {
            snprintf(msg, msg_len, "组失能: 轴%u 失能帧发送失败，其余轴已处理",
                     (unsigned)failed);
        }
    }
    return all_ok;
}

bool dm_link_enable_mask(uint16_t mask, char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "掩码使能拒绝: dm_link 尚未初始化");
        return false;
    }
    if (mask == 0) {
        snprintf(msg, msg_len, "掩码使能拒绝: mask=0");
        return false;
    }
    for (uint8_t axis = 0; axis < DM_LINK_MAX_AXES; axis++) {
        if ((mask & (1u << axis)) && axis >= s_axis_count) {
            snprintf(msg, msg_len, "掩码使能拒绝: mask 包含不存在的轴%u(当前%u轴)",
                     (unsigned)axis, (unsigned)s_axis_count);
            return false;
        }
    }
    if (estop_latched_load() || estop_request_load()) {
        snprintf(msg, msg_len, "掩码使能拒绝: 急停锁存/请求中");
        return false;
    }
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(mask & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok || m.fb_err >= 5) {
            snprintf(msg, msg_len,
                     "掩码使能拒绝: 轴%u 未就绪(online=%s ranges_ok=%s fb_err=%u)",
                     (unsigned)axis, m.online ? "yes" : "no",
                     m.ranges_ok ? "yes" : "no", (unsigned)m.fb_err);
            return false;
        }
        if (m.enabled) {
            snprintf(msg, msg_len, "掩码使能拒绝: 轴%u 已使能；请先失能", (unsigned)axis);
            return false;
        }
        if (s_disable_pending[axis]) {
            snprintf(msg, msg_len,
                     "掩码使能拒绝: 轴%u 上一次失能尚未确认(fb_err!=0)", (unsigned)axis);
            return false;
        }
        if (!dm_link_timeout_ok(axis)) {
            snprintf(msg, msg_len,
                     "掩码使能拒绝: 轴%u TIMEOUT不在 %u..%u ms；先 timeout 400 save",
                     (unsigned)axis, (unsigned)DM_TIMEOUT_MIN_MS,
                     (unsigned)DM_TIMEOUT_MAX_MS);
            return false;
        }
    }
    uint16_t enabled_mask = 0;
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(mask & (1u << axis))) continue;
        dm_link_enable_axis(axis);
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.enabled) {
            char dummy[8];
            (void)dm_link_disable_mask(enabled_mask, dummy, sizeof(dummy));
            snprintf(msg, msg_len, "掩码使能失败: 轴%u 未获反馈确认；已失能此前已使能的轴",
                     (unsigned)axis);
            return false;
        }
        enabled_mask |= (uint16_t)(1u << axis);
    }
    snprintf(msg, msg_len, "掩码 0x%04X 的轴已使能并获反馈确认", (unsigned)mask);
    return true;
}

bool dm_link_disable_mask(uint16_t mask, char *msg, size_t msg_len)
{
    if (!link_ready()) {
        if (msg && msg_len) snprintf(msg, msg_len, "掩码失能: dm_link 尚未初始化");
        return false;
    }
    if (mask == 0) {
        if (msg && msg_len) snprintf(msg, msg_len, "掩码失能: mask=0");
        return false;
    }
    bool all_ok = true;
    uint8_t failed = 0xFF;
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(mask & (1u << axis))) continue;
        if (!dm_link_disable_axis(axis)) {
            all_ok = false;
            if (failed == 0xFF) failed = axis;
        }
    }
    if (msg && msg_len) {
        if (all_ok) snprintf(msg, msg_len, "掩码 0x%04X 的轴已发送失能帧", (unsigned)mask);
        else snprintf(msg, msg_len, "掩码失能: 轴%u 失能帧发送失败，其余轴已处理",
                      (unsigned)failed);
    }
    return all_ok;
}

bool dm_link_stop_all(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "组停止: dm_link 尚未初始化");
        return false;
    }
    if (estop_latched_load() || estop_request_load()) {
        snprintf(msg, msg_len, "组停止拒绝: 急停锁存/请求中");
        return false;
    }
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        set_target_axis_locked(axis, 0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    }
    s_group_active_mask = 0;
    s_group_fault_latched = false;
    group_position_invalidate_locked();
    xSemaphoreGive(s_target_mutex);
    snprintf(msg, msg_len, "全部 %u 轴速度目标已归零（保持使能）", (unsigned)s_axis_count);
    return true;
}

void dm_link_group_status(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return;
    size_t used = (size_t)snprintf(msg, msg_len,
                                   "组: 状态=%s mask=0x%02X 轴数=%u 急停=%s\n",
                                   dm_link_group_state_name(dm_link_get_group_state()),
                                   (unsigned)dm_link_get_group_mask(),
                                   (unsigned)s_axis_count,
                                   (estop_latched_load() || estop_request_load()) ? "ON" : "OFF");
    for (uint8_t axis = 0; axis < s_axis_count && used < msg_len; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        used += (size_t)snprintf(msg + used, msg_len - used,
                                 " 轴%u: online=%s enabled=%s fb_err=%u pos=%.3f\n",
                                 (unsigned)axis, m.online ? "yes" : "no",
                                 m.enabled ? "yes" : "no", (unsigned)m.fb_err,
                                 (double)m.pos);
    }
}

bool dm_link_set_group_target(const dm_link_group_target_t *target,
                              char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0 || !target) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "组目标拒绝: dm_link 尚未初始化");
        return false;
    }
    if (target->mask == 0) {
        snprintf(msg, msg_len, "组目标拒绝: mask=0");
        return false;
    }
    for (uint8_t axis = 0; axis < DM_LINK_MAX_AXES; axis++) {
        if ((target->mask & (1u << axis)) && axis >= s_axis_count) {
            snprintf(msg, msg_len, "组目标拒绝: mask 包含不存在的轴%u", (unsigned)axis);
            return false;
        }
    }
    if (estop_latched_load() || estop_request_load()) {
        snprintf(msg, msg_len, "组目标拒绝: 急停锁存/请求中");
        return false;
    }

    axis_lock();
    if (estop_latched_load() || estop_request_load()) {
        axis_unlock();
        snprintf(msg, msg_len, "组目标拒绝: 急停锁存/请求中");
        return false;
    }
    if (s_group_active_mask != 0 && s_group_active_mask != target->mask) {
        axis_unlock();
        snprintf(msg, msg_len,
                 "组目标拒绝: 已有组目标 mask=0x%02X，换 mask 前先 all stop",
                 (unsigned)s_group_active_mask);
        return false;
    }
    float v_clamped[DM_LINK_MAX_AXES] = {0};
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(target->mask & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err >= 5) {
            axis_unlock();
            snprintf(msg, msg_len,
                     "组目标拒绝: 轴%u 未就绪(online=%s ranges=%s enabled=%s fb_err=%u)",
                     (unsigned)axis, m.online ? "yes" : "no",
                     m.ranges_ok ? "yes" : "no", m.enabled ? "yes" : "no",
                     (unsigned)m.fb_err);
            return false;
        }
        if (s_mitpos_active[axis]) {
            axis_unlock();
            snprintf(msg, msg_len, "组目标拒绝: 轴%u 正在单轴位置实验", (unsigned)axis);
            return false;
        }
        float p = target->p[axis], v = target->v[axis];
        float kp = target->kp[axis], kd = target->kd[axis], tff = target->t_ff[axis];
        if (!isfinite(p) || !isfinite(v) || !isfinite(kp) ||
            !isfinite(kd) || !isfinite(tff)) {
            axis_unlock();
            snprintf(msg, msg_len, "组目标拒绝: 轴%u 有非有限参数", (unsigned)axis);
            return false;
        }
        if (kp != 0.0f) {
            axis_unlock();
            snprintf(msg, msg_len, "组目标拒绝: 轴%u MIT 位置模式已封禁(kp=%.3f)",
                     (unsigned)axis, (double)kp);
            return false;
        }
        if (kd < 0.0f || kd > 5.0f || fabsf(p) > m.p_max ||
            fabsf(tff) > m.t_max ||
            (kd < 0.002f && fabsf(tff) > 0.5f)) {
            axis_unlock();
            snprintf(msg, msg_len, "组目标拒绝: 轴%u 参数/限幅非法", (unsigned)axis);
            return false;
        }
        if (v > s_spin_limit) v = s_spin_limit;
        if (v < -s_spin_limit) v = -s_spin_limit;
        v_clamped[axis] = v;
    }

    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (target->mask & (1u << axis)) {
            set_target_axis_locked(axis, target->p[axis], v_clamped[axis],
                                   0.0f, target->kd[axis], target->t_ff[axis]);
        }
    }
    s_group_active_mask = target->mask;
    s_group_fault_latched = false;
    s_group_position_active = false;
    s_group_session++;
    xSemaphoreGive(s_target_mutex);
    axis_unlock();
    snprintf(msg, msg_len, "组目标已提交: mask=0x%02X", (unsigned)target->mask);
    return true;
}

const char *dm_link_group_state_name(dm_link_group_state_t state)
{
    switch (state) {
    case DM_GROUP_IDLE: return "IDLE";
    case DM_GROUP_RUNNING: return "RUNNING";
    case DM_GROUP_FAULT: return "FAULT";
    case DM_GROUP_ESTOP: return "ESTOP";
    default: return "UNKNOWN";
    }
}

uint16_t dm_link_get_group_mask(void)
{
    return s_group_active_mask;
}

bool dm_link_get_position_verified(uint8_t axis)
{
    return axis < s_axis_count && s_mitpos_zero_verified[axis];
}

bool dm_link_set_group_position(const dm_link_group_target_t *target,
                                uint32_t *session_out,
                                char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0 || !target) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "组位置拒绝: dm_link 尚未初始化");
        return false;
    }
    if (target->mask == 0) {
        snprintf(msg, msg_len, "组位置拒绝: mask=0");
        return false;
    }
    for (uint8_t axis = 0; axis < DM_LINK_MAX_AXES; axis++) {
        if ((target->mask & (1u << axis)) && axis >= s_axis_count) {
            snprintf(msg, msg_len, "组位置拒绝: mask 包含不存在的轴%u", (unsigned)axis);
            return false;
        }
    }
    if (estop_latched_load() || estop_request_load()) {
        snprintf(msg, msg_len, "组位置拒绝: 急停锁存/请求中");
        return false;
    }
    if (s_group_fault_latched) {
        snprintf(msg, msg_len, "组位置拒绝: 组故障锁存中，先 all stop / all disable");
        return false;
    }
    if (s_group_active_mask != 0 && s_group_active_mask != target->mask) {
        snprintf(msg, msg_len,
                 "组位置拒绝: 已有组目标 mask=0x%02X，换 mask 前先 all stop",
                 (unsigned)s_group_active_mask);
        return false;
    }
    uint32_t entry_session = s_group_session;

    // 阻塞读取放在 axis_lock 外；随后提交时再复核一次关键状态。
    int64_t now = esp_timer_get_time();
    float pm_snapshot[DM_LINK_MAX_AXES] = {0};
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(target->mask & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err != 1 ||
            m.last_fb_time_us == 0 || (now - m.last_fb_time_us) > 150000) {
            snprintf(msg, msg_len,
                     "组位置拒绝: 轴%u 必须在线、量程确认、已使能、fb_err=1且反馈新鲜",
                     (unsigned)axis);
            return false;
        }
        if (!s_mitpos_zero_verified[axis]) {
            snprintf(msg, msg_len,
                     "组位置拒绝: 轴%u 尚未完成写侧零位自检；先 mitpos target=current",
                     (unsigned)axis);
            return false;
        }
        float p = target->p[axis], v = target->v[axis];
        float kp = target->kp[axis], kd = target->kd[axis], tff = target->t_ff[axis];
        if (!isfinite(p) || !isfinite(v) || !isfinite(kp) || !isfinite(kd) ||
            !isfinite(tff) || kp < 0.1f || kp > 10.0f || kd < 0.05f || kd > 5.0f ||
            fabsf(p) > m.p_max - 0.05f || fabsf(tff) > m.t_max) {
            snprintf(msg, msg_len,
                     "组位置拒绝: 轴%u 参数/限幅非法(kp 0.1~10, kd 0.05~5, |tff|<=TMAX, |p|<PMAX)",
                     (unsigned)axis);
            return false;
        }
        uint8_t raw[4];
        if (!dm_link_reg_read_raw_axis(axis, DM_RID_PM, raw)) {
            snprintf(msg, msg_len, "组位置拒绝: 轴%u 读取 p_m 失败", (unsigned)axis);
            return false;
        }
        memcpy(&pm_snapshot[axis], raw, sizeof(pm_snapshot[axis]));
        if (!isfinite(pm_snapshot[axis]) ||
            fabsf(pm_snapshot[axis] - m.pos) > 0.05f) {
            snprintf(msg, msg_len,
                     "组位置拒绝: 轴%u p_m=%.3f 与反馈pos=%.3f 不同坐标",
                     (unsigned)axis, (double)pm_snapshot[axis], (double)m.pos);
            return false;
        }
        if (s_mitpos_active[axis]) {
            snprintf(msg, msg_len, "组位置拒绝: 轴%u 正在单轴位置实验", (unsigned)axis);
            return false;
        }
    }

    axis_lock();
    if (estop_latched_load() || estop_request_load() || s_group_fault_latched ||
        s_group_session != entry_session) {
        axis_unlock();
        snprintf(msg, msg_len, "组位置拒绝: 提交前状态改变(急停/组故障/组会话已更换)");
        return false;
    }
    now = esp_timer_get_time();
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(target->mask & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err != 1 ||
            m.last_fb_time_us == 0 || (now - m.last_fb_time_us) > 150000 ||
            !s_mitpos_zero_verified[axis] || s_mitpos_active[axis] ||
            fabsf(pm_snapshot[axis] - m.pos) > 0.05f) {
            axis_unlock();
            snprintf(msg, msg_len, "组位置拒绝: 轴%u 提交前变为未就绪/坐标变化",
                     (unsigned)axis);
            return false;
        }
    }

    uint32_t session = 0;
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(target->mask & (1u << axis))) continue;
        set_target_axis_locked(axis, target->p[axis], target->v[axis],
                               target->kp[axis], target->kd[axis], target->t_ff[axis]);
    }
    s_group_active_mask = target->mask;
    s_group_fault_latched = false;
    s_group_position_active = true;
    session = ++s_group_session;
    xSemaphoreGive(s_target_mutex);
    axis_unlock();
    if (session_out) *session_out = session;
    snprintf(msg, msg_len,
             "组位置已提交: mask=0x%02X session=%u（MIT kp>0，持续保持，不自动失能）",
             (unsigned)target->mask, (unsigned)session);
    return true;
}

bool dm_link_update_group_position(const dm_link_group_target_t *target,
                                   uint32_t session,
                                   char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0 || !target) return false;
    if (!link_ready() || target->mask == 0) {
        snprintf(msg, msg_len, "组位置更新拒绝: 未初始化或 mask=0");
        return false;
    }
    if (estop_latched_load() || estop_request_load()) {
        snprintf(msg, msg_len, "组位置更新拒绝: 急停");
        return false;
    }
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(target->mask & (1u << axis))) continue;
        if (!isfinite(target->p[axis]) || !isfinite(target->v[axis]) ||
            !isfinite(target->kp[axis]) || !isfinite(target->kd[axis]) ||
            !isfinite(target->t_ff[axis]) ||
            target->kp[axis] < 0.1f || target->kp[axis] > 10.0f ||
            target->kd[axis] < 0.05f || target->kd[axis] > 5.0f) {
            snprintf(msg, msg_len, "组位置更新拒绝: 参数非法");
            return false;
        }
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        int64_t now = esp_timer_get_time();
        if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err != 1 ||
            m.last_fb_time_us == 0 || (now - m.last_fb_time_us) > 150000 ||
            fabsf(target->p[axis]) > m.p_max - 0.05f ||
            fabsf(target->t_ff[axis]) > m.t_max ||
            fabsf(target->v[axis]) > s_spin_limit) {
            snprintf(msg, msg_len, "组位置更新拒绝: 轴%u 状态/限幅/新鲜度非法",
                     (unsigned)axis);
            return false;
        }
    }
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    if (!s_group_position_active || s_group_session != session ||
        s_group_active_mask != target->mask || s_group_fault_latched) {
        xSemaphoreGive(s_target_mutex);
        snprintf(msg, msg_len, "组位置更新拒绝: 会话/组目标已改变或故障");
        return false;
    }
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(target->mask & (1u << axis))) continue;
        set_target_axis_locked(axis, target->p[axis], target->v[axis],
                               target->kp[axis], target->kd[axis], target->t_ff[axis]);
    }
    xSemaphoreGive(s_target_mutex);
    return true;
}

dm_link_group_state_t dm_link_get_group_state(void)
{
    if (estop_latched_load() || estop_request_load()) {
        return DM_GROUP_ESTOP;
    }
    if (s_group_fault_latched) {
        return DM_GROUP_FAULT;
    }
    if (s_group_active_mask == 0) {
        return DM_GROUP_IDLE;
    }
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        if (!(s_group_active_mask & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.enabled || m.fb_err >= 5) {
            return DM_GROUP_FAULT;
        }
    }
    return DM_GROUP_RUNNING;
}

void dm_link_get_status_axis(uint8_t axis, dm_motor_t *out)
{
    if (!out) {
        return;
    }
    if (!s_motor_mutex || axis >= s_axis_count) {
        memset(out, 0, sizeof(*out));
        return;
    }
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    *out = s_axes[axis].motor;
    xSemaphoreGive(s_motor_mutex);
}

void dm_link_get_status(dm_motor_t *out)
{
    if (!out) {
        return;
    }
    dm_link_get_status_axis(snapshot_active_axis(), out);
}

// 新增：供遥测/调试只读访问当前控制目标快照。与 ctrl_task 共用 s_target_mutex，
// 不改变 target 的生产者/消费者关系，只是多一个只读读者，不影响 200Hz 热路径。
void dm_link_get_target_axis(uint8_t axis, dm_target_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!link_ready() || axis >= s_axis_count) {
        return;
    }
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    out->p_des = s_axes[axis].target.p_des;
    out->v_des = s_axes[axis].target.v_des;
    out->kp    = s_axes[axis].target.kp;
    out->kd    = s_axes[axis].target.kd;
    out->t_ff  = s_axes[axis].target.t_ff;
    xSemaphoreGive(s_target_mutex);
}

void dm_link_get_target(dm_target_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!link_ready()) {
        return;
    }
    dm_link_get_target_axis(snapshot_active_axis(), out);
}

// ---------------------------------------------------------------------
// 寄存器事务内部辅助（调用方必须持有 s_reg_mutex）。
// ---------------------------------------------------------------------
static void reg_clear_sem(void)
{
    while (xSemaphoreTake(s_reg_sem, 0) == pdTRUE) {
    }
}

static uint32_t reg_open(uint8_t axis, uint32_t target, uint8_t rid)
{
    reg_clear_sem();
    uint32_t seq = ++s_reg_wait_seq;
    taskENTER_CRITICAL(&s_reg_mux);
    s_reg_wait_target = target;
    s_reg_wait_axis = axis;
    s_reg_wait_rid = rid;
    s_reg_wait_seq = seq;
    s_reg_waiting = true;
    s_reg_save_ok = false;
    s_reg_grace_active = false;
    taskEXIT_CRITICAL(&s_reg_mux);
    return seq;
}

static bool reg_wait(uint32_t seq, uint32_t timeout_ms)
{
    TickType_t wait_ticks = pdMS_TO_TICKS(timeout_ms);
    if (wait_ticks == 0) {
        wait_ticks = 1;
    }
    TickType_t start = xTaskGetTickCount();
    for (;;) {
        TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= wait_ticks) {
            return false;
        }
        if (xSemaphoreTake(s_reg_sem, wait_ticks - elapsed) != pdTRUE) {
            return false;
        }
        taskENTER_CRITICAL(&s_reg_mux);
        bool ok = (s_reg_got_seq == seq);
        taskEXIT_CRITICAL(&s_reg_mux);
        if (ok) {
            return true;
        }
        // 残留信号量造成的假唤醒：继续等剩余时间。
    }
}

static void reg_close(uint32_t seq, uint8_t axis, uint32_t target, uint8_t rid,
                      bool sent_ok, bool got_reply)
{
    (void)got_reply;
    bool responded;
    taskENTER_CRITICAL(&s_reg_mux);
    if (s_reg_waiting && s_reg_wait_seq == seq) {
        s_reg_waiting = false;
    }
    responded = (s_reg_got_seq == seq);
    taskEXIT_CRITICAL(&s_reg_mux);

    if (sent_ok && !responded) {
        // 没等到应答：开一个迟到应答宽限期，之后到达的匹配应答按寄存器流量丢弃。
        int64_t until = esp_timer_get_time() + REG_LATE_REPLY_GRACE_US;
        taskENTER_CRITICAL(&s_reg_mux);
        s_reg_grace_active = true;
        s_reg_grace_axis = axis;
        s_reg_grace_target = target;
        s_reg_grace_rid = rid;
        s_reg_grace_until_us = until;
        taskEXIT_CRITICAL(&s_reg_mux);
    }
}

bool dm_link_reg_read_raw_axis(uint8_t axis, uint8_t rid, uint8_t raw_out[4])
{
    if (!raw_out || !s_reg_mutex || !s_motor_mutex) {
        return false;
    }
    uint8_t frame[8];
    uint32_t esc_id;

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    if (axis >= s_axis_count) {
        xSemaphoreGive(s_motor_mutex);
        xSemaphoreGive(s_reg_mutex);
        return false;
    }
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    uint32_t seq = reg_open(axis, esc_id, rid);
    dm_reg_build_read(esc_id, rid, frame);
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 20);
    bool got = (err == ESP_OK) && reg_wait(seq, 100);
    reg_close(seq, axis, esc_id, rid, err == ESP_OK, got);
    if (got) {
        memcpy(raw_out, s_reg_resp, 4);
    }
    xSemaphoreGive(s_reg_mutex);
    return got;
}

bool dm_link_reg_read_raw(uint8_t rid, uint8_t raw_out[4])
{
    return dm_link_reg_read_raw_axis(snapshot_active_axis(), rid, raw_out);
}

// ---------------------------------------------------------------------
// 以下三个"写类"寄存器函数的返回值语义保持不变：仍然只代表 CAN 帧是否
// 发送成功，不对电机是否真的回了确认帧、回帧格式做强假设（这部分协议
// 细节未经实机确认，不在这里臆造）。
// 但发送后会打开与读操作相同的等待窗口、短暂等待，
// 目的只是：如果电机真的回了一帧确认/回显，让 rx_task 把它当成寄存器
// 通道流量过滤掉，不要被误当成正常 MIT 反馈解析（见上面 rx_task 的注释），
// 避免出现"写ID/写模式/保存之后，状态显示或 setid 的在线判断被一帧误读
// 的'反馈'弄乱，甚至误触发 force_safe_stop"的问题。
// ---------------------------------------------------------------------

bool dm_link_reg_write_f32(uint8_t rid, float value)
{
    if (!s_reg_mutex || !s_motor_mutex) {
        return false;
    }
    uint8_t frame[8];
    uint8_t axis;
    uint32_t esc_id;

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    if (s_axis_count == 0) {
        xSemaphoreGive(s_motor_mutex);
        xSemaphoreGive(s_reg_mutex);
        return false;
    }
    axis = s_active_axis;
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    uint32_t seq = reg_open(axis, esc_id, rid);
    dm_reg_build_write_f32(esc_id, rid, value, frame);
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 20);
    bool got = (err == ESP_OK) && reg_wait(seq, 50);
    reg_close(seq, axis, esc_id, rid, err == ESP_OK, got);
    xSemaphoreGive(s_reg_mutex);
    return err == ESP_OK;
}

bool dm_link_reg_write_u32(uint8_t rid, uint32_t value)
{
    if (!s_reg_mutex || !s_motor_mutex) {
        return false;
    }
    uint8_t frame[8];
    uint8_t axis;
    uint32_t esc_id;

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    if (s_axis_count == 0) {
        xSemaphoreGive(s_motor_mutex);
        xSemaphoreGive(s_reg_mutex);
        return false;
    }
    axis = s_active_axis;
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    uint32_t seq = reg_open(axis, esc_id, rid);
    dm_reg_build_write_u32(esc_id, rid, value, frame);
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 20);
    bool got = (err == ESP_OK) && reg_wait(seq, 50);
    reg_close(seq, axis, esc_id, rid, err == ESP_OK, got);
    xSemaphoreGive(s_reg_mutex);
    return err == ESP_OK;
}

bool dm_link_reg_save(void)
{
    if (!s_reg_mutex || !s_motor_mutex) {
        s_last_save_result = DM_SAVE_FAILED;
        return false;
    }
    uint8_t frame[8];
    uint8_t axis;
    uint32_t esc_id;

    xSemaphoreTake(s_reg_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    if (s_axis_count == 0) {
        xSemaphoreGive(s_motor_mutex);
        xSemaphoreGive(s_reg_mutex);
        s_last_save_result = DM_SAVE_FAILED;
        return false;
    }
    axis = s_active_axis;
    esc_id = s_axes[axis].motor.esc_id;
    xSemaphoreGive(s_motor_mutex);

    // 保存命令的手册应答为 MST_ID 上的 0xAA 0x01；rx_task 在 rid=0xFF
    // 等待窗口内识别它并置 s_reg_save_ok。返回 false 表示没有收到保存应答。
    uint32_t seq = reg_open(axis, esc_id, 0xFF);
    dm_reg_build_save(esc_id, frame);
    // 手册：仅失能状态下有效，写内部 Flash 最长 30ms。
    // 实测部分 DM3520 固件保存成功但不返回 AA01；这里等待应答用于日志，
    // 最终以“保存帧已发送”为准，持久化需要断电重启验证。
    esp_err_t err = twai_bus_send(DM_REG_ADDR, frame, 8, 50);
    bool got = (err == ESP_OK) && reg_wait(seq, 100);
    bool save_ack = false;
    taskENTER_CRITICAL(&s_reg_mux);
    save_ack = s_reg_save_ok;
    taskEXIT_CRITICAL(&s_reg_mux);
    if (err == ESP_OK && !save_ack) {
        ESP_LOGW(TAG, "保存参数未收到 AA01 应答；已发送保存帧，需断电验证");
    }
    reg_close(seq, axis, esc_id, 0xFF, err == ESP_OK, got);
    xSemaphoreGive(s_reg_mutex);
    s_last_save_result = (err != ESP_OK) ? DM_SAVE_FAILED :
                         (save_ack ? DM_SAVE_ACKED : DM_SAVE_SENT_UNVERIFIED);
    return err == ESP_OK;
}

dm_save_result_t dm_link_reg_save_result(void)
{
    return s_last_save_result;
}

static bool pmax_read_axis(uint8_t axis, float *out)
{
    uint8_t raw[4] = {0};
    if (!out || !dm_link_reg_read_raw_axis(axis, DM_RID_PMAX, raw)) return false;
    memcpy(out, raw, sizeof(*out));
    return isfinite(*out) && *out >= 1.0f && *out <= 100.0f;
}

static void pmax_invalidate_cache(uint8_t axis, float p_max)
{
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.p_max = p_max;
    s_axes[axis].motor.online = false;
    s_axes[axis].motor.last_fb_time_us = 0;
    s_axes[axis].motor.ranges_ok = false;
    xSemaphoreGive(s_motor_mutex);
}

static bool pmax_wait_fresh_feedback(uint8_t axis, int64_t since_us, uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t wait = pdMS_TO_TICKS(timeout_ms);
    while ((xTaskGetTickCount() - start) < wait) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (m.online && m.last_fb_time_us > since_us && m.fb_err < 5) return true;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return false;
}

bool dm_link_test_set_pmax(float new_pmax, bool save_flash,
                           char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "PMAX 测试拒绝: dm_link 尚未初始化");
        return false;
    }
    if (!isfinite(new_pmax) || new_pmax < 1.0f || new_pmax > 100.0f) {
        snprintf(msg, msg_len, "PMAX 测试拒绝: 值必须在 1..100 rad");
        return false;
    }
    axis_lock();
    if (estop_latched_load() || estop_request_load()) {
        axis_unlock();
        snprintf(msg, msg_len, "PMAX 测试拒绝: 急停锁存/请求中");
        return false;
    }
    if (s_group_active_mask != 0) {
        axis_unlock();
        snprintf(msg, msg_len, "PMAX 测试拒绝: 当前有活动组目标，先停止组");
        return false;
    }
    uint8_t axis = snapshot_active_axis();
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);
    int64_t now_us = esp_timer_get_time();
    if (!m.online || !m.ranges_ok || m.enabled || m.fb_err != 0 ||
        m.last_fb_time_us == 0 || (now_us - m.last_fb_time_us) > 150000) {
        axis_unlock();
        snprintf(msg, msg_len,
                 "PMAX 测试拒绝: 轴%u 必须在线、量程已确认、失能、fb_err=0且反馈足够新",
                 (unsigned)axis);
        return false;
    }
    float old_pmax = 0.0f;
    if (!pmax_read_axis(axis, &old_pmax)) {
        axis_unlock();
        snprintf(msg, msg_len, "PMAX 测试: 读取旧 PMAX 失败或值非法");
        return false;
    }
    if (fabsf(old_pmax - m.p_max) > 0.01f) {
        axis_unlock();
        snprintf(msg, msg_len,
                 "PMAX 测试拒绝: 寄存器PMAX=%.3f 与缓存PMAX=%.3f 不一致",
                 (double)old_pmax, (double)m.p_max);
        return false;
    }
    if (fabsf(new_pmax - old_pmax) < 0.001f) {
        bool saved = true;
        if (save_flash) saved = dm_link_reg_save();
        axis_unlock();
        snprintf(msg, msg_len, "PMAX 配置: 已经是 %.3f，%s",
                 (double)old_pmax,
                 save_flash ? (saved ? "保存参数已发送（断电验证）" : "保存Flash失败")
                            : "未保存Flash");
        return save_flash ? saved : true;
    }

    bool ok = dm_link_reg_write_f32(DM_RID_PMAX, new_pmax);
    float readback = old_pmax;
    if (ok && !pmax_read_axis(axis, &readback)) ok = false;
    if (!ok || fabsf(readback - new_pmax) > 0.01f) {
        // 写或读回失败：尝试恢复旧值；恢复后也必须有效读回并收到新量程反馈。
        bool restore_written = dm_link_reg_write_f32(DM_RID_PMAX, old_pmax);
        float restored = old_pmax;
        bool restored_readback = pmax_read_axis(axis, &restored);
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        s_axes[axis].motor.p_max = (restored_readback && restored > 0.0f) ? restored : old_pmax;
        s_axes[axis].motor.online = false;
        s_axes[axis].motor.last_fb_time_us = 0;
        s_axes[axis].motor.ranges_ok = false;
        xSemaphoreGive(s_motor_mutex);
        int64_t t0 = esp_timer_get_time();
        bool fresh = pmax_wait_fresh_feedback(axis, t0, 300);
        if (fresh && restore_written && restored_readback) {
            xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
            s_axes[axis].motor.ranges_ok = true;
            xSemaphoreGive(s_motor_mutex);
        }
        s_mitpos_zero_verified[axis] = false;
        axis_unlock();
        snprintf(msg, msg_len,
                 "PMAX 测试失败: 写入%.3f 回读%.3f；恢复旧值%s，"
                 "恢复读回%s(%.3f)，新量程反馈%s",
                 (double)new_pmax, (double)readback,
                 restore_written ? "已发送" : "发送失败",
                 restored_readback ? "有效" : "失败", (double)restored,
                 fresh ? "已收到" : "未收到");
        return false;
    }

    pmax_invalidate_cache(axis, readback);
    int64_t t0 = esp_timer_get_time();
    bool fresh = pmax_wait_fresh_feedback(axis, t0, 300);
    if (!fresh) {
        axis_unlock();
        snprintf(msg, msg_len,
                 "PMAX 测试失败: PMAX 已读回%.3f，但未收到新量程下的新鲜反馈；"
                 "本机量程保持未确认", (double)readback);
        return false;
    }
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.ranges_ok = true;
    xSemaphoreGive(s_motor_mutex);
    s_mitpos_zero_verified[axis] = false;
    bool saved = false;
    if (save_flash) {
        saved = dm_link_reg_save();
    }
    axis_unlock();
    if (save_flash && !saved) {
        snprintf(msg, msg_len,
                 "PMAX 已改为 %.3f（读回 %.3f，新量程反馈已收到），但保存Flash失败；"
                 "当前RAM为%.3f，掉电可能回退",
                 (double)new_pmax, (double)readback, (double)new_pmax);
        return false;
    }
    snprintf(msg, msg_len,
             "PMAX 配置: 轴%u %.3f -> %.3f（读回 %.3f，新量程反馈已收到）；%s",
             (unsigned)axis, (double)old_pmax, (double)new_pmax, (double)readback,
             save_flash ? "保存参数已发送（断电验证）" : "仅RAM，未保存Flash");
    return true;
}

bool dm_link_reprobe_ranges(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "重新探测拒绝: dm_link 尚未初始化");
        return false;
    }
    axis_lock();
    if (estop_latched_load() || estop_request_load()) {
        axis_unlock();
        snprintf(msg, msg_len, "重新探测拒绝: 急停锁存/请求中");
        return false;
    }
    uint8_t axis = snapshot_active_axis();
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);
    if (!m.online || m.enabled) {
        axis_unlock();
        snprintf(msg, msg_len, "重新探测拒绝: 轴%u 必须在线且失能", (unsigned)axis);
        return false;
    }
    uint8_t raw[4];
    float p_val = 0.0f, v_val = 0.0f, t_val = 0.0f;
    bool p_ok = false, v_ok = false, t_ok = false;
    if (dm_link_reg_read_raw_axis(axis, DM_RID_PMAX, raw)) {
        memcpy(&p_val, raw, sizeof(p_val));
        p_ok = isfinite(p_val) && p_val >= 1.0f && p_val <= 100.0f;
    }
    if (dm_link_reg_read_raw_axis(axis, DM_RID_VMAX, raw)) {
        memcpy(&v_val, raw, sizeof(v_val));
        v_ok = isfinite(v_val) && v_val > 0.0f;
    }
    if (dm_link_reg_read_raw_axis(axis, DM_RID_TMAX, raw)) {
        memcpy(&t_val, raw, sizeof(t_val));
        t_ok = isfinite(t_val) && t_val > 0.0f;
    }
    bool mode_ok = false;
    uint32_t want_mode = s_axes[axis].ctrl_mode ? s_axes[axis].ctrl_mode : 1;
    if (dm_link_reg_write_u32(DM_RID_CTRL_MODE, want_mode)) {
        uint8_t mode_raw[4] = {0};
        if (dm_link_reg_read_raw_axis(axis, DM_RID_CTRL_MODE, mode_raw)) {
            uint32_t mode = 0xFFFFFFFF;
            memcpy(&mode, mode_raw, sizeof(mode));
            mode_ok = (mode == want_mode);
        }
    }
    if (!p_ok || !v_ok || !t_ok || !mode_ok) {
        xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
        s_axes[axis].motor.ranges_ok = false;
        xSemaphoreGive(s_motor_mutex);
        axis_unlock();
        snprintf(msg, msg_len,
                 "重新探测失败: P=%s V=%s T=%s MODE=%s；需要检查轴%u连接/供电",
                 p_ok ? "ok" : "fail", v_ok ? "ok" : "fail",
                 t_ok ? "ok" : "fail", mode_ok ? "ok" : "fail",
                 (unsigned)axis);
        return false;
    }

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.p_max = p_val;
    s_axes[axis].motor.v_max = v_val;
    s_axes[axis].motor.t_max = t_val;
    s_axes[axis].motor.online = false;
    s_axes[axis].motor.last_fb_time_us = 0;
    s_axes[axis].motor.ranges_ok = false;
    xSemaphoreGive(s_motor_mutex);
    s_mitpos_zero_verified[axis] = false;
    int64_t t0 = esp_timer_get_time();
    bool fresh = pmax_wait_fresh_feedback(axis, t0, 300);
    if (!fresh) {
        axis_unlock();
        snprintf(msg, msg_len, "重新探测失败: 量程读回有效，但未收到新反馈");
        return false;
    }
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.ranges_ok = true;
    xSemaphoreGive(s_motor_mutex);
    axis_unlock();
    snprintf(msg, msg_len,
             "重新探测成功: 轴%u PMAX=%.3f VMAX=%.3f TMAX=%.3f，MODE=1，反馈已更新",
             (unsigned)axis, (double)p_val, (double)v_val, (double)t_val);
    return true;
}

bool dm_link_run_position_mit_test(uint8_t axis, float target_pm, float kp, float kd,
                                   uint32_t duration_ms,
                                   char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!link_ready() || axis >= s_axis_count) {
        snprintf(msg, msg_len, "MIT位置实验拒绝: dm_link 尚未初始化或轴号非法");
        return false;
    }
    if (!isfinite(target_pm) || !isfinite(kp) || !isfinite(kd) ||
        kp < 0.1f || kp > 5.0f || kd < 0.05f || kd > 5.0f ||
        duration_ms < 200u || duration_ms > 5000u) {
        snprintf(msg, msg_len,
                 "MIT位置实验拒绝: 目标/kp/kd/时长非法(kp 0.1~5, kd 0.05~5, 200~5000ms)");
        return false;
    }
    axis_lock();
    if (estop_latched_load() || estop_request_load()) {
        axis_unlock();
        snprintf(msg, msg_len, "MIT位置实验拒绝: 急停锁存/请求中");
        return false;
    }
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);
    int64_t now_us = esp_timer_get_time();
    if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err != 1 ||
        m.last_fb_time_us == 0 || (now_us - m.last_fb_time_us) > 150000) {
        axis_unlock();
        snprintf(msg, msg_len,
                 "MIT位置实验拒绝: 轴%u 必须在线、量程确认、已使能、fb_err=1且反馈新鲜",
                 (unsigned)axis);
        return false;
    }
    if (fabsf(target_pm) > m.p_max - 0.05f) {
        axis_unlock();
        snprintf(msg, msg_len, "MIT位置实验拒绝: 目标 %.3f 太接近 ±PMAX=%.3f 边界",
                 (double)target_pm, (double)m.p_max);
        return false;
    }
    uint8_t raw[4];
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_PM, raw)) {
        axis_unlock();
        snprintf(msg, msg_len, "MIT位置实验拒绝: 读取 p_m 失败");
        return false;
    }
    float p_m = 0.0f;
    memcpy(&p_m, raw, sizeof(p_m));
    if (!isfinite(p_m)) {
        axis_unlock();
        snprintf(msg, msg_len, "MIT位置实验拒绝: p_m 非法");
        return false;
    }
    if (fabsf(p_m - m.pos) > 0.05f) {
        axis_unlock();
        snprintf(msg, msg_len,
                 "MIT位置实验拒绝: p_m=%.3f 与反馈pos=%.3f 不同坐标（差%.3f）；"
                 "先用 pmax 25/50 并重新确认映射",
                 (double)p_m, (double)m.pos, (double)(p_m - m.pos));
        return false;
    }
    if (fabsf(target_pm - p_m) > 0.2f) {
        axis_unlock();
        snprintf(msg, msg_len, "MIT位置实验拒绝: 目标距离当前 p_m 超过 0.2rad");
        return false;
    }
    bool zero_target = fabsf(target_pm - p_m) <= 0.02f;
    if (!s_mitpos_zero_verified[axis]) {
        if (!zero_target) {
            axis_unlock();
            snprintf(msg, msg_len,
                     "MIT位置实验拒绝: 该轴尚未完成写侧零位自检；先做 target=current、"
                     "kp<=0.5、时长<=1000ms");
            return false;
        }
        if (kp > 0.5f || duration_ms > 1000u) {
            axis_unlock();
            snprintf(msg, msg_len,
                     "MIT位置实验拒绝: 首次零位自检限制 kp<=0.5、时长<=1000ms");
            return false;
        }
    }

    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    if (s_group_active_mask != 0) {
        xSemaphoreGive(s_target_mutex);
        axis_unlock();
        snprintf(msg, msg_len,
                 "MIT位置实验拒绝: 当前有活动组目标；先 all stop / all disable，再接管单轴");
        return false;
    }
    s_pos_servo[axis] = false;
    memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
    set_target_axis_locked(axis, target_pm, 0.0f, kp, kd, 0.0f);
    s_mitpos_start_pos[axis] = m.pos;
    s_mitpos_deadline_us[axis] = esp_timer_get_time() +
                                  (int64_t)duration_ms * 1000 + 250000;
    s_mitpos_abort[axis] = false;
    s_mitpos_reason[axis][0] = '\0';
    s_mitpos_active[axis] = true;
    xSemaphoreGive(s_target_mutex);
    axis_unlock();

    int64_t start_us = esp_timer_get_time();
    int64_t next_pm_us = start_us + 50000;
    float start_pos = m.pos;
    TickType_t last_wake = xTaskGetTickCount();
    float max_vel = 0.0f;
    bool aborted = false;
    char reason[160] = {0};
    while ((esp_timer_get_time() - start_us) / 1000 < (int64_t)duration_ms) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
        dm_link_get_status_axis(axis, &m);
        int64_t now = esp_timer_get_time();
        if (s_mitpos_abort[axis]) {
            snprintf(reason, sizeof(reason), "控制周期撤销: %s",
                     s_mitpos_reason[axis][0] ? s_mitpos_reason[axis] : "unknown");
            aborted = true;
            break;
        }
        if (dm_link_is_estopped()) {
            snprintf(reason, sizeof(reason), "急停锁存");
            aborted = true;
            break;
        }
        if (!m.online || !m.enabled || m.fb_err != 1 ||
            m.last_fb_time_us == 0 || (now - m.last_fb_time_us) > 150000) {
            snprintf(reason, sizeof(reason), "离线/失能/故障/反馈不新鲜");
            aborted = true;
            break;
        }
        if (!dm_link_tx_healthy(axis)) {
            snprintf(reason, sizeof(reason), "控制帧发送失败");
            aborted = true;
            break;
        }
        if (fabsf(m.pos - start_pos) > 0.25f) {
            snprintf(reason, sizeof(reason), "相对初始位置位移超限 %.3f",
                     (double)(m.pos - start_pos));
            aborted = true;
            break;
        }
        if (fabsf(m.vel) > max_vel) max_vel = fabsf(m.vel);
        if (fabsf(m.vel) > s_spin_limit) {
            snprintf(reason, sizeof(reason), "实际速度超限 %.3f", (double)m.vel);
            aborted = true;
            break;
        }
        if (now >= next_pm_us) {
            next_pm_us = now + 50000;
            memset(raw, 0, sizeof(raw));
            if (!dm_link_reg_read_raw_axis(axis, DM_RID_PM, raw)) {
                snprintf(reason, sizeof(reason), "p_m 读取失败");
                aborted = true;
                break;
            }
            memcpy(&p_m, raw, sizeof(p_m));
            if (!isfinite(p_m) || fabsf(p_m - m.pos) > 0.1f) {
                snprintf(reason, sizeof(reason), "p_m/pos 坐标不一致");
                aborted = true;
                break;
            }
        }
    }

    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    memset(&s_axes[axis].target, 0, sizeof(s_axes[axis].target));
    s_pos_servo[axis] = false;
    s_mitpos_active[axis] = false;
    s_mitpos_abort[axis] = false;
    xSemaphoreGive(s_target_mutex);
    bool disable_sent = dm_link_disable_axis(axis);
    bool disable_confirmed = false;
    int64_t off_start = esp_timer_get_time();
    while ((esp_timer_get_time() - off_start) < 300000) {
        dm_link_get_status_axis(axis, &m);
        if (m.online && !m.enabled && m.fb_err == 0) {
            disable_confirmed = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (aborted) {
        s_mitpos_zero_verified[axis] = false;
        snprintf(msg, msg_len,
                 "MIT位置实验中止: %s；目标已清零，失能发送%s，失能确认%s；"
                 "p_m=%.3f pos=%.3f max|vel|=%.3f",
                 reason, disable_sent ? "成功" : "失败",
                 disable_confirmed ? "yes" : "no",
                 (double)p_m, (double)m.pos, (double)max_vel);
        return false;
    }
    if (zero_target && disable_confirmed &&
        fabsf(m.pos - start_pos) <= 0.02f &&
        fabsf(p_m - m.pos) <= 0.05f) {
        s_mitpos_zero_verified[axis] = true;
    }
    snprintf(msg, msg_len,
             "MIT位置实验完成: 轴%u target=%.3f kp=%.2f kd=%.2f %.0fms；"
             "p_m=%.3f pos=%.3f max|vel|=%.3f；失能确认=%s；零位自检=%s",
             (unsigned)axis, (double)target_pm, (double)kp, (double)kd,
             (double)duration_ms, (double)p_m, (double)m.pos, (double)max_vel,
             disable_confirmed ? "yes" : "no",
             s_mitpos_zero_verified[axis] ? "通过" : "未通过");
    return true;
}

static bool dm_link_setid_restore(uint8_t axis, uint32_t old_esc, uint32_t old_mst)
{
    bool ok = true;
    // 当前 ESC 可能是新ID；先用当前 ESC 把 MST 写回旧值，再把 ESC 写回旧值。
    if (!dm_link_reg_write_u32(DM_RID_MST_ID, old_mst)) {
        ok = false;
    }
    if (!dm_link_reg_write_u32(DM_RID_ESC_ID, old_esc)) {
        ok = false;
    }
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.esc_id = old_esc;
    s_axes[axis].motor.mst_id = old_mst;
    s_axes[axis].motor.online = false;
    s_axes[axis].motor.last_fb_time_us = 0;
    xSemaphoreGive(s_motor_mutex);
    if (ok) {
        (void)dm_link_reg_save();
    }
    return ok;
}

bool dm_link_setid_restore_ids(uint32_t old_esc_id, uint32_t old_mst_id,
                               char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!link_ready()) {
        snprintf(msg, msg_len, "回滚拒绝: dm_link 尚未初始化");
        return false;
    }
    if (old_esc_id == 0 || old_esc_id > 0x7FE || old_mst_id > 0x7FE) {
        snprintf(msg, msg_len, "回滚拒绝: 旧ID范围非法");
        return false;
    }
    axis_lock();
    uint8_t axis = snapshot_active_axis();
    bool ok = dm_link_setid_restore(axis, old_esc_id, old_mst_id);
    axis_unlock();
    snprintf(msg, msg_len,
             ok ? "电机端ID已恢复到旧值0x%02X/0x%02X，需断电确认"
                : "电机端ID回滚失败，可能仍是不一致状态，请断电/单轴修复",
             (unsigned)old_esc_id, (unsigned)old_mst_id);
    return ok;
}

bool dm_link_setid(uint32_t new_esc_id, uint32_t new_mst_id, char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) {
        return false;
    }
    if (!link_ready()) {
        snprintf(msg, msg_len, "拒绝: dm_link 尚未初始化");
        return false;
    }
    if (new_esc_id == 0 || new_esc_id > 0x7FE || new_mst_id > 0x7FE) {
        snprintf(msg, msg_len, "拒绝: ID 超出合法范围(1..0x7FE)");
        return false;
    }

    // 整个三步（写 ESC/写 MST/保存）固定作用于同一个轴。
    axis_lock();
    uint8_t axis = snapshot_active_axis();

    bool enabled, online, conflict;
    uint32_t old_esc, old_mst;

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    enabled = s_axes[axis].motor.enabled;
    online = s_axes[axis].motor.online;
    old_esc = s_axes[axis].motor.esc_id;
    old_mst = s_axes[axis].motor.mst_id;
    conflict = id_conflicts_locked(axis, new_esc_id, new_mst_id);
    xSemaphoreGive(s_motor_mutex);

    if (enabled) {
        snprintf(msg, msg_len, "拒绝: 电机当前处于使能状态，请先执行 disable");
        goto fail;
    }
    if (s_disable_pending[axis]) {
        snprintf(msg, msg_len, "拒绝: 失能尚未确认(fb_err!=0)，不能改ID");
        goto fail;
    }
    if (!online) {
        snprintf(msg, msg_len, "拒绝: 电机当前离线，无法确认设置是否生效");
        goto fail;
    }
    if (conflict) {
        snprintf(msg, msg_len,
                 "拒绝: 新 ID (ESC=0x%02X MST=0x%02X) 与其它已配置轴冲突，"
                 "会破坏反馈分发，未写入任何寄存器",
                 (unsigned)new_esc_id, (unsigned)new_mst_id);
        goto fail;
    }

    if (!dm_link_reg_write_u32(DM_RID_ESC_ID, new_esc_id)) {
        snprintf(msg, msg_len, "写 ESC_ID 失败，设置未生效");
        goto fail;
    }

    // 写成功后立即同步缓存：后续寄存器帧的目标ID字段(data[0:2])必须用新ID，
    // 否则电机已不认旧ID，写 MST_ID/保存会被电机忽略（这是之前版本的 bug）。
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.esc_id = new_esc_id;
    xSemaphoreGive(s_motor_mutex);

    if (!dm_link_reg_write_u32(DM_RID_MST_ID, new_mst_id)) {
        bool restored = dm_link_setid_restore(axis, old_esc, old_mst);
        snprintf(msg, msg_len,
                 "ESC_ID 已改为0x%02X，但 MST_ID 写入失败；%s",
                 (unsigned)new_esc_id,
                 restored ? "已尝试回滚旧ID，需断电确认" :
                            "回滚失败，电机可能处于不一致状态，请断电/单轴修复");
        goto fail;
    }

    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    s_axes[axis].motor.mst_id = new_mst_id;
    s_axes[axis].motor.online = false; // 旧反馈作废，强制等待新ID下的反馈重新确认在线
    s_axes[axis].motor.last_fb_time_us = 0;
    xSemaphoreGive(s_motor_mutex);

    if (!dm_link_reg_save()) {
        bool restored = dm_link_setid_restore(axis, old_esc, old_mst);
        snprintf(msg, msg_len,
                 "ESC_ID/MST_ID 已写为0x%02X/0x%02X，但保存(AA)发送失败；%s",
                 (unsigned)new_esc_id, (unsigned)new_mst_id,
                 restored ? "已尝试回滚旧ID并保存，需断电确认" :
                            "回滚失败，电机可能处于不一致状态，请断电/单轴修复");
        goto fail;
    }

    snprintf(msg, msg_len,
             "成功: 轴%u ESC_ID 0x%02X -> 0x%02X, MST_ID -> 0x%02X 已写入并保存",
             (unsigned)axis, (unsigned)old_esc, (unsigned)new_esc_id,
             (unsigned)new_mst_id);
    axis_unlock();
    return true;

fail:
    axis_unlock();
    return false;
}

bool dm_link_set_axis_spin_limit(uint8_t axis, float max_abs_rad_s)
{
    if (axis >= DM_LINK_MAX_AXES || !isfinite(max_abs_rad_s) || max_abs_rad_s < 0.0f) {
        return false;
    }
    s_axis_spin_limit[axis] = max_abs_rad_s;
    return true;
}

void dm_link_set_spin_limit(float max_abs_rad_s)
{
    if (!isfinite(max_abs_rad_s)) {
        ESP_LOGE(TAG, "拒绝设置非有限 spin 限幅，保持 %.3f rad/s", (double)s_spin_limit);
        return;
    }
    if (max_abs_rad_s < 0) max_abs_rad_s = -max_abs_rad_s;
    s_spin_limit = max_abs_rad_s;
}

float dm_link_get_spin_limit(void)
{
    return s_spin_limit;
}

bool dm_link_tx_healthy(uint8_t axis)
{
    if (!link_ready() || axis >= s_axis_count || axis >= DM_LINK_MAX_AXES) {
        return false;
    }
    return s_tx_fail_streak[axis] < TX_FAIL_STREAK_ABORT_THRESHOLD;
}

bool dm_link_run_safe_spin_test(float speed_rad_s, uint32_t duration_ms,
                                 char *msg, size_t msg_len)
{
    uint8_t axis = snapshot_active_axis();
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);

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

    dm_link_set_target(0.0f, speed_rad_s, 0.0f, SAFE_SPIN_KD, 0.0f);
    ESP_LOGI(TAG, "safespin: 已使能，开始低速转动...");

    const TickType_t step = pdMS_TO_TICKS(50);
    uint32_t elapsed_ms = 0;
    bool aborted = false;
    char abort_reason[96] = {0};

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
        if (!dm_link_tx_healthy(axis)) {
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

bool dm_link_run_sine_test(float amplitude_rad, float frequency_hz,
                           uint32_t duration_ms, float kp, float kd,
                           float t_ff, char *msg, size_t msg_len)
{
    uint8_t axis = snapshot_active_axis();
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);

    if (!m.ranges_ok) {
        snprintf(msg, msg_len,
                 "拒绝正弦测试: 量程/模式未确认(ranges_ok=false)");
        return false;
    }
    if (!m.online) {
        snprintf(msg, msg_len, "拒绝正弦测试: 电机当前离线");
        return false;
    }
    if (kp > 0.0f) {
        snprintf(msg, msg_len, "拒绝正弦测试: MIT 位置模式已暂时封禁(kp=%.3f)", (double)kp);
        return false;
    }

    if (!isfinite(amplitude_rad) || !isfinite(frequency_hz) ||
        !isfinite(kp) || !isfinite(kd) || !isfinite(t_ff)) {
        snprintf(msg, msg_len, "拒绝正弦测试: 参数不是有限数");
        return false;
    }
    if (amplitude_rad < 0.0f) amplitude_rad = -amplitude_rad;
    if (amplitude_rad <= 0.0f || amplitude_rad > SAFE_SINE_MAX_AMP_RAD) {
        snprintf(msg, msg_len,
                 "拒绝正弦测试: 幅值必须在 (0, %.2f] rad 之间",
                 (double)SAFE_SINE_MAX_AMP_RAD);
        return false;
    }
    if (frequency_hz < SAFE_SINE_MIN_FREQ_HZ ||
        frequency_hz > SAFE_SINE_MAX_FREQ_HZ) {
        snprintf(msg, msg_len,
                 "拒绝正弦测试: 频率必须在 %.2f~%.2f Hz 之间",
                 (double)SAFE_SINE_MIN_FREQ_HZ,
                 (double)SAFE_SINE_MAX_FREQ_HZ);
        return false;
    }
    if (duration_ms < SAFE_SINE_MIN_DURATION_MS ||
        duration_ms > SAFE_SINE_MAX_DURATION_MS) {
        snprintf(msg, msg_len,
                 "拒绝正弦测试: 时长必须在 %u~%u ms 之间",
                 (unsigned)SAFE_SINE_MIN_DURATION_MS,
                 (unsigned)SAFE_SINE_MAX_DURATION_MS);
        return false;
    }
    if (kp < 0.0f || kp > 500.0f) {
        snprintf(msg, msg_len, "拒绝正弦测试: kp 必须在 0~500 之间");
        return false;
    }
    if (kd < 0.0f || kd > 5.0f) {
        snprintf(msg, msg_len, "拒绝正弦测试: kd 必须在 0~5 之间");
        return false;
    }
    if (fabsf(t_ff) > m.t_max) {
        snprintf(msg, msg_len,
                 "拒绝正弦测试: |t_ff| 不能超过当前 TMAX=%.3f Nm",
                 (double)m.t_max);
        return false;
    }

    const float omega = 2.0f * 3.14159265358979323846f * frequency_hz;
    const float peak_v = amplitude_rad * omega;
    if (peak_v > dm_link_get_spin_limit()) {
        snprintf(msg, msg_len,
                 "拒绝正弦测试: 峰值速度 %.3f rad/s 超过 spin 限幅 %.3f rad/s；"
                 "请降低幅值或频率",
                 (double)peak_v, (double)dm_link_get_spin_limit());
        return false;
    }
    if (fabsf(m.pos) + amplitude_rad > m.p_max) {
        snprintf(msg, msg_len,
                 "拒绝正弦测试: 当前中心位置 %.3f 与幅值 %.3f 会超过 PMAX=%.3f；"
                 "请先回到中间位置或减小幅值",
                 (double)m.pos, (double)amplitude_rad, (double)m.p_max);
        return false;
    }

    if (m.enabled) {
        ESP_LOGW(TAG, "sine: 电机当前已使能，先自动 disable 复位后再重新 enable");
        dm_link_disable();
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    dm_link_enable();
    vTaskDelay(pdMS_TO_TICKS(20));

    dm_link_get_status(&m);
    if (!m.enabled) {
        snprintf(msg, msg_len,
                 "正弦测试中止: enable 未获得反馈确认，电机仍为失能，未下发任何目标");
        return false;
    }

    const float center = m.pos;
    if (fabsf(center) + amplitude_rad > m.p_max) {
        dm_link_disable();
        snprintf(msg, msg_len,
                 "正弦测试中止: 使能后当前位置 %.3f 与幅值 %.3f 超出 PMAX=%.3f",
                 (double)center, (double)amplitude_rad, (double)m.p_max);
        return false;
    }

    ESP_LOGI(TAG, "sine: 幅值=%.3f rad, 频率=%.3f Hz, 峰值速度=%.3f rad/s, "
                  "kp=%.3f kd=%.3f, 时长=%u ms, 中心=%.3f rad",
             (double)amplitude_rad, (double)frequency_hz, (double)peak_v,
             (double)kp, (double)kd, (unsigned)duration_ms, (double)center);

    const int64_t start_us = esp_timer_get_time();
    const int64_t end_us = start_us + (int64_t)duration_ms * 1000;
    const TickType_t step = pdMS_TO_TICKS(5);
    TickType_t last_wake = xTaskGetTickCount();
    bool aborted = false;
    char abort_reason[96] = {0};

    while (esp_timer_get_time() < end_us) {
        const float t = (float)(esp_timer_get_time() - start_us) * 1e-6f;
        const float phase = omega * t;
        const float p_des = center + amplitude_rad * sinf(phase);
        const float v_des = amplitude_rad * omega * cosf(phase);

        dm_link_set_target(p_des, v_des, kp, kd, t_ff);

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
        if (!dm_link_tx_healthy(axis)) {
            snprintf(abort_reason, sizeof(abort_reason), "控制帧连续发送失败");
            aborted = true;
            break;
        }

        vTaskDelayUntil(&last_wake, step);
    }

    // 无论正常跑满还是中止，都先清零目标，再发送失能帧。
    dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(20));
    dm_link_disable();

    if (aborted) {
        snprintf(msg, msg_len,
                 "正弦测试已中止: %s；已清零目标并失能，回到正常待机",
                 abort_reason);
        ESP_LOGE(TAG, "sine: %s", msg);
        return false;
    }

    snprintf(msg, msg_len,
             "正弦测试完成: 幅值=%.3f rad, 频率=%.3f Hz, 时长=%u ms；"
             "已清零目标并失能，回到正常待机",
             (double)amplitude_rad, (double)frequency_hz, (unsigned)duration_ms);
    ESP_LOGI(TAG, "sine: %s", msg);
    return true;
}

bool dm_link_run_turn_test(float turns, float speed_rad_s, uint32_t timeout_ms,
                           char *msg, size_t msg_len)
{
    uint8_t axis = snapshot_active_axis();
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);

    if (!m.ranges_ok) {
        snprintf(msg, msg_len, "拒绝多圈测试: 量程/模式未确认(ranges_ok=false)");
        return false;
    }
    if (!m.online) {
        snprintf(msg, msg_len, "拒绝多圈测试: 电机当前离线");
        return false;
    }
    if (!isfinite(turns) || !isfinite(speed_rad_s)) {
        snprintf(msg, msg_len, "拒绝多圈测试: 参数不是有限数");
        return false;
    }
    if (turns < SAFE_TURN_MIN_TURNS || turns > SAFE_TURN_MAX_TURNS) {
        snprintf(msg, msg_len, "拒绝多圈测试: 圈数必须在 %.1f~%.1f 之间",
                 (double)SAFE_TURN_MIN_TURNS, (double)SAFE_TURN_MAX_TURNS);
        return false;
    }
    float speed_abs = fabsf(speed_rad_s);
    if (speed_abs < 0.05f || speed_abs > dm_link_get_spin_limit()) {
        snprintf(msg, msg_len,
                 "拒绝多圈测试: 速度绝对值必须在 0.05~%.3f rad/s 之间",
                 (double)dm_link_get_spin_limit());
        return false;
    }
    if (timeout_ms < 1000u || timeout_ms > SAFE_TURN_MAX_DURATION_MS) {
        snprintf(msg, msg_len, "拒绝多圈测试: 超时参数超出范围");
        return false;
    }

    if (m.enabled) {
        ESP_LOGW(TAG, "turns: 电机当前已使能，先自动 disable 复位后再重新 enable");
        dm_link_disable();
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    dm_link_enable();
    vTaskDelay(pdMS_TO_TICKS(20));
    dm_link_get_status(&m);
    if (!m.enabled) {
        snprintf(msg, msg_len,
                 "多圈测试中止: enable 未获得反馈确认，电机仍为失能");
        return false;
    }

    const float target_rad = turns * 2.0f * 3.14159265358979323846f;
    const float dir = (speed_rad_s >= 0.0f) ? 1.0f : -1.0f;
    const float p_span = 2.0f * m.p_max;
    const int64_t start_us = esp_timer_get_time();
    const int64_t timeout_us = (int64_t)timeout_ms * 1000;
    const TickType_t step = pdMS_TO_TICKS(5);
    TickType_t last_wake = xTaskGetTickCount();
    float prev_pos = m.pos;
    float total_rad = 0.0f;
    bool aborted = false;
    char abort_reason[96] = {0};

    ESP_LOGI(TAG, "turns: 目标 %.3f 圈(%.3f rad), speed=%.3f rad/s, kd=%.3f",
             (double)turns, (double)target_rad, (double)speed_rad_s,
             (double)SAFE_SPIN_KD);

    dm_link_set_target(0.0f, speed_rad_s, 0.0f, SAFE_SPIN_KD, 0.0f);

    while (total_rad < target_rad) {
        vTaskDelayUntil(&last_wake, step);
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
        if (!dm_link_tx_healthy(axis)) {
            snprintf(abort_reason, sizeof(abort_reason), "控制帧连续发送失败");
            aborted = true;
            break;
        }
        if (esp_timer_get_time() - start_us > timeout_us) {
            snprintf(abort_reason, sizeof(abort_reason), "超过最大测试时间");
            aborted = true;
            break;
        }

        // MIT 位置反馈映射范围是 [-PMAX, +PMAX]；多圈转动越过边界时
        // 可能回绕。用相邻帧差分展开，累计真实转过的角度。
        float dp = m.pos - prev_pos;
        if (p_span > 0.0f) {
            if (dp > m.p_max) dp -= p_span;
            if (dp < -m.p_max) dp += p_span;
        }
        total_rad += dp * dir;
        prev_pos = m.pos;
    }

    dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(20));
    dm_link_disable();

    if (aborted) {
        snprintf(msg, msg_len,
                 "多圈测试已中止: %s；已清零目标并失能，回到正常待机",
                 abort_reason);
        ESP_LOGE(TAG, "turns: %s", msg);
        return false;
    }

    snprintf(msg, msg_len,
             "多圈测试完成: 目标 %.2f 圈，累计 %.2f 圈，速度 %.3f rad/s，"
             "用时 %.2f 秒；已清零目标并失能",
             (double)turns, (double)(total_rad / (2.0f * 3.14159265358979323846f)),
             (double)speed_rad_s,
             (double)((esp_timer_get_time() - start_us) / 1000000.0));
    ESP_LOGI(TAG, "turns: %s", msg);
    return true;
}

// 多轴同时转动测试：所有轴必须已经失能且在安全状态，全部使能成功后才
// 在同一轮 ctrl_task 周期里下发相同的速度目标。任何轴异常都整组停机。
static const char *turnsall_fault(uint8_t axis, const dm_motor_t *m, bool running)
{
    if (estop_latched_load()) return "全轴急停已锁存";
    if (!m->ranges_ok) return "量程或模式未确认";
    if (m->last_fb_time_us != 0 &&
        esp_timer_get_time() - m->last_fb_time_us > 500000) {
        return "反馈超时";
    }
    if (!m->online) return "离线";
    if (!dm_link_tx_healthy(axis)) return "控制帧连续发送失败";
    if (running) {
        if (m->fb_err >= 5) return "电机反馈故障";
        if (!m->enabled || m->fb_err != 1) return "未确认使能或使能丢失";
    } else {
        if (m->enabled || m->fb_err == 1) return "轴已使能，请先失能";
        if (m->fb_err != 0) return "失能状态反馈异常";
    }
    return NULL;
}

bool dm_link_turns_all_ready(char *msg, size_t msg_len)
{
    if (!link_ready()) {
        snprintf(msg, msg_len, "多轴测试拒绝，没有已配置轴");
        return false;
    }
    if (s_axis_count < 2) {
        snprintf(msg, msg_len, "多轴测试拒绝，至少需要两轴，单轴请用 turns");
        return false;
    }
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        const char *reason = turnsall_fault(axis, &m, false);
        if (reason) {
            snprintf(msg, msg_len, "多轴测试拒绝，轴%u %s（fb_err=%u）",
                     (unsigned)axis, reason, (unsigned)m.fb_err);
            return false;
        }
    }
    return true;
}

void dm_link_turns_all_cancel(void)
{
    s_turns_all_cancel = true;
}

void dm_link_turns_all_reset_cancel(void)
{
    s_turns_all_cancel = false;
}

bool dm_link_run_turns_all_test_speeds(float turns, const float *speeds,
                                       uint32_t timeout_ms,
                                       char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0 || !speeds) {
        return false;
    }
    if (!isfinite(turns) || turns < SAFE_TURN_MIN_TURNS ||
        turns > SAFE_TURN_MAX_TURNS) {
        snprintf(msg, msg_len, "多轴测试拒绝，圈数必须在 0.1~5.0 之间");
        return false;
    }
    const uint8_t count = s_axis_count;
    const float spin_limit = dm_link_get_spin_limit();
    for (uint8_t axis = 0; axis < count; axis++) {
        if (!isfinite(speeds[axis]) || fabsf(speeds[axis]) < 0.05f ||
            fabsf(speeds[axis]) > spin_limit) {
            snprintf(msg, msg_len,
                     "多轴测试拒绝，轴%u速度 %.3f 超出 ±(0.05~%.3f) rad/s",
                     (unsigned)axis, (double)speeds[axis], (double)spin_limit);
            return false;
        }
    }
    if (timeout_ms < 1000u || timeout_ms > SAFE_TURN_MAX_DURATION_MS) {
        snprintf(msg, msg_len, "多轴测试拒绝，超时参数超出范围");
        return false;
    }
    const float max_run_s = (float)SAFE_TURN_MAX_DURATION_MS / 1000.0f;
    for (uint8_t axis = 0; axis < count; axis++) {
        const float nominal_s = turns * 6.2831853f / fabsf(speeds[axis]);
        if (nominal_s >= max_run_s) {
            snprintf(msg, msg_len,
                     "多轴测试拒绝，轴%u预计 %.1f 秒超过 %.0f 秒运行上限",
                     (unsigned)axis, (double)nominal_s, (double)max_run_s);
            return false;
        }
    }
    if (!dm_link_turns_all_ready(msg, msg_len)) {
        return false;
    }
    s_group_active_mask = 0;
    s_group_fault_latched = false;
    group_position_invalidate_locked();

    const float target_rad = turns * 6.2831853f;
    float prev_pos[DM_LINK_MAX_AXES] = {0};
    float total_rad[DM_LINK_MAX_AXES] = {0};
    bool reached[DM_LINK_MAX_AXES] = {0};
    int64_t last_progress_us[DM_LINK_MAX_AXES] = {0};
    float last_progress_rad[DM_LINK_MAX_AXES] = {0};
    int64_t start_us = 0;
    bool ok = false;

    // 顺序使能每一轴；任何一轴失败都进入 stop，把已经使能的轴全部失能。
    for (uint8_t axis = 0; axis < count; axis++) {
        if (s_turns_all_cancel) {
            snprintf(msg, msg_len, "多轴测试已取消（disable）");
            goto stop;
        }
        dm_link_enable_axis(axis);
        if (s_turns_all_cancel) {
            snprintf(msg, msg_len, "多轴测试已取消（disable）");
            goto stop;
        }
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        const char *reason = turnsall_fault(axis, &m, true);
        if (reason) {
            snprintf(msg, msg_len, "多轴使能失败，轴%u %s（fb_err=%u）",
                     (unsigned)axis, reason, (unsigned)m.fb_err);
            goto stop;
        }
    }
    if (s_turns_all_cancel) {
        snprintf(msg, msg_len, "多轴测试已取消（disable）");
        goto stop;
    }

    // ctrl_task 在整轮发送期间持有 s_target_mutex；这里一次提交所有轴的
    // 目标，避免第一轴已经启动、后续轴还没拿到目标的错位。
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    for (uint8_t axis = 0; axis < count; axis++) {
        const dm_motor_t *m = &s_axes[axis].motor;
        const char *reason = turnsall_fault(axis, m, true);
        if (reason) {
            snprintf(msg, msg_len, "多轴启动中止，轴%u %s", (unsigned)axis, reason);
            xSemaphoreGive(s_motor_mutex);
            xSemaphoreGive(s_target_mutex);
            goto stop;
        }
        prev_pos[axis] = m->pos;
    }
    for (uint8_t axis = 0; axis < count; axis++) {
        set_target_axis_locked(axis, 0.0f, speeds[axis], 0.0f, SAFE_SPIN_KD, 0.0f);
    }
    start_us = esp_timer_get_time();
    for (uint8_t axis = 0; axis < count; axis++) {
        last_progress_us[axis] = start_us;
    }
    xSemaphoreGive(s_motor_mutex);
    xSemaphoreGive(s_target_mutex);

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
        if (s_turns_all_cancel) {
            snprintf(msg, msg_len, "多轴测试已取消（disable）");
            break;
        }
        bool all_done = true;
        uint8_t pending_axis = 0;
        for (uint8_t axis = 0; axis < count; axis++) {
            dm_motor_t m;
            dm_link_get_status_axis(axis, &m);
            const char *reason = turnsall_fault(axis, &m, true);
            if (reason) {
                snprintf(msg, msg_len, "多轴测试中止，轴%u %s（fb_err=%u）",
                         (unsigned)axis, reason, (unsigned)m.fb_err);
                goto stop;
            }
            if (reached[axis]) {
                continue;
            }
            float dp = m.pos - prev_pos[axis];
            if (m.p_max > 0.0f) {
                if (dp > m.p_max) dp -= 2.0f * m.p_max;
                if (dp < -m.p_max) dp += 2.0f * m.p_max;
            }
            total_rad[axis] += (speeds[axis] < 0.0f) ? -dp : dp;
            prev_pos[axis] = m.pos;
            int64_t now_us = esp_timer_get_time();
            // 按累计进展判断，不能按单次 5ms 增量判断：0.3rad/s 的
            // 单次增量约 0.0015rad，永远达不到 0.002rad 的阈值。
            if (total_rad[axis] - last_progress_rad[axis] > 0.002f) {
                last_progress_rad[axis] = total_rad[axis];
                last_progress_us[axis] = now_us;
            } else if (now_us - last_progress_us[axis] > 3000000 &&
                       total_rad[axis] < target_rad) {
                // 命令速度非零但该轴 3 秒内没有累计 0.002rad 进展：
                // 可能是卡死、负载过大或力矩饱和。整组停止。
                snprintf(msg, msg_len, "多轴测试中止，轴%u 3秒无位置进展",
                         (unsigned)axis);
                goto stop;
            }
            if (total_rad[axis] >= target_rad) {
                // 逐轴速度不同时，先达标的轴必须立即撤掉速度；否则快轴
                // 会一直转到最慢轴完成或超时。
                xSemaphoreTake(s_target_mutex, portMAX_DELAY);
                set_target_axis_locked(axis, 0.0f, 0.0f, 0.0f, SAFE_SPIN_KD, 0.0f);
                xSemaphoreGive(s_target_mutex);
                reached[axis] = true;
            } else {
                all_done = false;
                pending_axis = axis;
            }
        }
        if (all_done) {
            if (s_turns_all_cancel) {
                snprintf(msg, msg_len, "多轴测试已取消（disable）");
                break;
            }
            if (estop_latched_load()) {
                snprintf(msg, msg_len, "多轴测试完成前检测到急停锁存");
                break;
            }
            snprintf(msg, msg_len, "多轴测试完成，%u 轴均达到 %.2f 圈",
                     (unsigned)count, (double)turns);
            ok = true;
            break;
        }
        if (esp_timer_get_time() - start_us >= (int64_t)timeout_ms * 1000) {
            snprintf(msg, msg_len, "多轴测试超时，轴%u 尚未达到目标圈数",
                     (unsigned)pending_axis);
            break;
        }
    }

stop:
    xSemaphoreTake(s_target_mutex, portMAX_DELAY);
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
    for (uint8_t axis = 0; axis < count; axis++) {
        s_axes[axis].motor.enabled = false;
        set_target_axis_locked(axis, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    xSemaphoreGive(s_motor_mutex);
    xSemaphoreGive(s_target_mutex);

    uint8_t failed_axis = count;
    int64_t stop_sent_us[DM_LINK_MAX_AXES] = {0};
    for (uint8_t axis = 0; axis < count; axis++) {
        if (!dm_link_disable_axis(axis) && failed_axis == count) {
            failed_axis = axis;
        }
        // 记录本次失能请求发出后的时间；确认必须早于该时间点的旧反馈不算。
        stop_sent_us[axis] = esp_timer_get_time();
    }
    if (failed_axis != count) {
        size_t used = strlen(msg);
        if (used < msg_len) {
            snprintf(msg + used, msg_len - used, "；轴%u 失能帧发送失败",
                     (unsigned)failed_axis);
        }
        ok = false;
    }

    // 发送失能帧成功不等于驱动器已经确认失能；在有限窗口内等待每个轴
    // 回读 fb_err=0，避免把“本机 enabled=false”误报成物理停机。
    bool stop_confirmed = true;
    for (int i = 0; i < 50; i++) {
        stop_confirmed = true;
        for (uint8_t axis = 0; axis < count; axis++) {
            dm_motor_t m;
            dm_link_get_status_axis(axis, &m);
            if (!m.online || m.enabled || m.fb_err != 0 ||
                m.last_fb_time_us < stop_sent_us[axis]) {
                stop_confirmed = false;
                break;
            }
        }
        if (stop_confirmed) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (!stop_confirmed) {
        size_t used = strlen(msg);
        if (used < msg_len) {
            snprintf(msg + used, msg_len - used, "；失能未获全部反馈确认");
        }
        ok = false;
    }
    return ok;
}

bool dm_link_run_turns_all_test(float turns, float speed_rad_s, uint32_t timeout_ms,
                                char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) {
        return false;
    }
    float speeds[DM_LINK_MAX_AXES] = {0};
    for (uint8_t axis = 0; axis < s_axis_count; axis++) {
        speeds[axis] = speed_rad_s;
    }
    return dm_link_run_turns_all_test_speeds(
        turns, speeds, timeout_ms, msg, msg_len);
}

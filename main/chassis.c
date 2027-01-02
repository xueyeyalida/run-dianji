/*
 * 底盘控制模块(占位参数版, 安全优先).
 *
 * 控制模式:
 *   - 4 个全向轮: 达妙原生速度模式 (CTRL_MODE=3, 控制帧 0x200+ESC_ID, float v_des rad/s);
 *   - 2 个抬升 + 2 个后置小轮: MIT 模式 (CTRL_MODE=1, kp=0 + kd 速度型; 抬升位置环由
 *     本模块外环 P+I 算 v_des, 小轮直接给 v_des).
 *
 * 机械/电气参数全部集中在下面的宏里; 当前值是讨论阶段的占位默认值, 
 * 上实车前必须按实物测量和台架测试逐项标定, 尤其是: 
 *   - 全向轮运动学系数(轮半径, 轮心位置, 安装角, 方向); 
 *   - 抬升/小轮最大速度, 增益, 力矩/温度限制; 
 *   - 小轮前进速度与自动前进时长.
 */
#include "chassis.h"
#include "dm_link.h"
#include "arm.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#define CH_PI 3.14159265358979323846f
#define TWO_PI (2.0f * CH_PI)

static const char *TAG = "chassis";

/* ======================= 占位参数(上实车前标定) ======================= */
// 全向轮
#define CH_OMNI_RADIUS_M        0.076f   // 轮半径 m
#define CH_OMNI_HALF_L          0.25f    // 轮心到几何中心纵向半距 m
#define CH_OMNI_HALF_W          0.22f    // 轮心到几何中心横向半距 m
#define CH_MAX_VX_MPS           0.60f    // 车体最大前后速度
#define CH_MAX_VY_MPS           0.60f    // 车体最大左右速度
#define CH_MAX_W_RADS           1.20f    // 车体最大自转角速度
#define CH_OMNI_ACCEL_MPS2      0.50f    // 轮速斜坡加速度(m/s^2)
// 速度模式(CTRL_MODE=3)不需要 kd/t_ff; 以下旧宏保留仅作备注
#define CH_OMNI_KD              1.50f    // 已不使用(原 MIT 模式占位)
// 全向轮方向: 按实车装向填 ±1(左前, 右前, 左后, 右后)
static const float s_omni_dir[4] = {1.0f, 1.0f, 1.0f, 1.0f};

// 抬升
#define CH_LIFT_MAX_TURNS       8.0f     // 最大累计圈数(软限位)
#define CH_LIFT_MAX_TURNS_S     0.80f    // 正常回放最大速度(圈/s)
#define CH_LIFT_JOG_TURNS_S     0.40f    // 手动收放最大速度(圈/s, 内部限幅用)
#define CH_LIFT_KP              3.0f     // 位置外环 P(圈/s 每圈误差)
#define CH_LIFT_KI              1.0f     // 位置外环 I(圈/s^2 每圈误差)
#define CH_LIFT_KD              1.50f    // MIT 模式阻尼 kd (kp=0, v_des 由外环给)
#define CH_LIFT_ARRIVE_TOL      0.04f    // 到位容差(圈)
#define CH_LIFT_SETTLE_S        0.50f    // 抬升到位后保持稳定时间(s)
#define CH_LIFT_SYNC_WARN       0.15f    // 前后差告警阈值(圈)

// 小轮
#define CH_SMALL_RADIUS_M       0.030f   // 占位: 小轮半径
#define CH_SMALL_SPEED_MPS      0.15f    // 默认前进速度
#define CH_SMALL_MAX_RADS       12.0f    // 小轮最大角速度(限制)
#define CH_SMALL_KD             1.00f    // MIT 模式阻尼 kd (kp=0, v_des 直接给)
#define CH_STAIR_ADVANCE_TIME   2.0f     // 默认小轮自动前进时长 s
#define CH_STAIR_CREEP_TIME     1.0f     // 默认前杆上台后全向轮前移时长 s
#define CH_STAIR_CREEP_VX       0.35f    // 默认前移 vx (归一化 -1..1)

/* ============================== 内部状态 =============================== */
typedef enum {
    CH_MODE_IDLE = 0,
    CH_MODE_DRIVE,
    CH_MODE_STAIR,
} ch_mode_t;

typedef enum {
    CH_STAIR_IDLE = 0,
    CH_STAIR_FRONT_STEP,   // 阶段1: 前电机单独收线, 前杆上台阶 (车体仍在全向轮上)
    CH_STAIR_CREEP,        // 阶段2: 全向轮缓慢前移一小段
    CH_STAIR_LIFTING,      // 阶段3: 前后电机同时收线抬底盘到 H_UP
    CH_STAIR_ADVANCING,    // 阶段4: 后置小轮前进
    CH_STAIR_LANDING,      // 阶段5: 前后同时收杆落地(回 H0)
    CH_STAIR_DONE,
    CH_STAIR_ESTOP,
} ch_stair_state_t;

static bool s_task_started = false;
static ch_mode_t s_mode = CH_MODE_IDLE;

/* 全向轮 */
static float s_drive_cmd[3] = {0.0f, 0.0f, 0.0f};  // 归一化 vx, vy, w
static float s_wheel_cmd_mps[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // 斜坡后的轮线速度目标 m/s
static bool s_drive_enabled = false;

/* 抬升 */
static float s_lift_raw_turns[2] = {0.0f, 0.0f};   // 上电以来累计的未偏移圈数
static float s_lift_zero_turns[2] = {0.0f, 0.0f};  // 设零时的 raw 基准
static float s_lift_last_pos[2] = {0.0f, 0.0f};
static bool s_lift_has_last[2] = {false, false};
static float s_lift_turns[2] = {0.0f, 0.0f};       // 相对零点的当前圈数
static float s_lift_target[2] = {0.0f, 0.0f};      // 相对零点的目标圈数
static bool s_lift_target_valid[2] = {false, false};
static float s_lift_integral[2] = {0.0f, 0.0f};
static bool s_lift_jog_active = false;
static float s_lift_jog_speed[2] = {0.0f, 0.0f};   // 圈/s
static bool s_lift_servo_active = false;           // 抬升轴使能且由本模块伺服
static bool s_lift_arrived_logged[2] = {false, false};
static float s_hup_turns[2] = {0.0f, 0.0f};
static bool s_hup_valid = false;
static float s_h_fstep = 0.0f;          // 阶段1: 前杆上台阶(只前抬升)圈数
static bool s_h_fstep_valid = false;

/* 小轮 */
static float s_small_trim[2] = {0.0f, 0.0f};       // m/s 微调
static float s_small_speed_mps[2] = {0.0f, 0.0f};
static bool s_small_active = false;

/* 上台阶状态机 */
static ch_stair_state_t s_stair_state = CH_STAIR_IDLE;
static bool s_paused = false;
static float s_advance_time = CH_STAIR_ADVANCE_TIME;
static float s_advance_t = 0.0f;
static float s_settle_t = 0.0f;
static float s_creep_time = CH_STAIR_CREEP_TIME;
static float s_creep_vx = CH_STAIR_CREEP_VX;
static float s_creep_t = 0.0f;
static ch_stair_state_t s_pause_state = CH_STAIR_IDLE;

/* 单轴台架测试（chassis bench <motor 0..7> <rad_s>）：只在该轴输出小速度 */
static bool s_bench_active = false;
static int s_bench_idx = -1;
static float s_bench_rad_s = 0.0f;

/* 最近一次状态快照(避免在命令里重复读) */
static bool s_axes_ok_cache = false;
static bool s_lift_online[2] = {false, false};
static bool s_lift_fault[2] = {false, false};
static float s_lift_vel_turns_s[2] = {0.0f, 0.0f};

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static bool chassis_axes_ready(char *msg, size_t msg_len)
{
    uint8_t n = dm_link_get_axis_count();
    bool ok = (n >= CHASSIS_REQUIRED_AXES);
    s_axes_ok_cache = ok;
    if (!ok && msg && msg_len) {
#if CHASSIS_ONLY
        snprintf(msg, msg_len,
                 "底盘需要 %d 轴(0-3 全向轮, 4-5 抬升, 6-7 小轮), 当前配置 %u 轴; "
                 "请先 axis count/add 配好并重启",
                 CHASSIS_REQUIRED_AXES, (unsigned)n);
#else
        snprintf(msg, msg_len,
                 "底盘需要至少 %d 轴(0-3 机械臂, 4-11 底盘), 当前配置 %u 轴; "
                 "请先 axis count/add 配好并重启",
                 CHASSIS_REQUIRED_AXES, (unsigned)n);
#endif
    }
    return ok;
}

/* ============================ NVS: H_UP ================================ */
static void chassis_load_hup(void)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READONLY, &h) != ESP_OK) return;
    float buf[2] = {0.0f, 0.0f};
    size_t len = sizeof(buf);
    if (nvs_get_blob(h, "hup", buf, &len) == ESP_OK && len == sizeof(buf) &&
        isfinite(buf[0]) && isfinite(buf[1])) {
        s_hup_turns[0] = buf[0];
        s_hup_turns[1] = buf[1];
        s_hup_valid = true;
        ESP_LOGI(TAG, "从 NVS 读取 H_UP: 前 %.2f 圈 / 后 %.2f 圈",
                 (double)buf[0], (double)buf[1]);
    }
    float fv = 0.0f;
    size_t flen = sizeof(fv);
    if (nvs_get_blob(h, "fstep", &fv, &flen) == ESP_OK && flen == sizeof(fv) &&
        isfinite(fv) && fv >= 0.0f) {
        s_h_fstep = fv;
        s_h_fstep_valid = true;
        ESP_LOGI(TAG, "从 NVS 读取 H_FSTEP: 前 %.2f 圈", (double)fv);
    }
    nvs_close(h);
}

static void chassis_save_fstep(void)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "保存 H_FSTEP 失败: 打不开 NVS 命名空间 chassis");
        return;
    }
    float v = s_h_fstep;
    esp_err_t err = nvs_set_blob(h, "fstep", &v, sizeof(v));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "H_FSTEP 已保存 NVS: 前 %.2f 圈", (double)v);
    } else {
        ESP_LOGW(TAG, "保存 H_FSTEP 失败: %s", esp_err_to_name(err));
    }
}

static void chassis_save_hup(void)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "保存 H_UP 失败: 打不开 NVS 命名空间 chassis");
        return;
    }
    float buf[2] = {s_hup_turns[0], s_hup_turns[1]};
    esp_err_t err = nvs_set_blob(h, "hup", buf, sizeof(buf));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "H_UP 已保存 NVS: 前 %.2f / 后 %.2f 圈",
                 (double)buf[0], (double)buf[1]);
    } else {
        ESP_LOGW(TAG, "保存 H_UP 失败: %s", esp_err_to_name(err));
    }
}

/* ========================= 抬升反馈展开计数 ============================ */
static void update_lift_feedback(void)
{
    for (int i = 0; i < 2; i++) {
        uint8_t axis = (uint8_t)(CHASSIS_AXIS_LIFT_F + i);
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        s_lift_online[i] = m.online;
        s_lift_fault[i] = (m.fb_err >= 5);
        if (!m.online || m.fb_err >= 5 || !(m.p_max > 0.0f)) {
            s_lift_has_last[i] = false;
            continue;
        }
        if (!s_lift_has_last[i]) {
            s_lift_last_pos[i] = m.pos;
            s_lift_has_last[i] = true;
        } else {
            float delta = m.pos - s_lift_last_pos[i];
            float span = 2.0f * m.p_max;
            if (delta > m.p_max) delta -= span;
            else if (delta < -m.p_max) delta += span;
            s_lift_raw_turns[i] += delta / TWO_PI;
            s_lift_last_pos[i] = m.pos;
        }
        s_lift_turns[i] = s_lift_raw_turns[i] - s_lift_zero_turns[i];
        s_lift_vel_turns_s[i] = m.vel / TWO_PI;
    }
}

/* ============================== 全向轮 ================================ */
static void omni_inverse(float vx_n, float vy_n, float w_n, float out_mps[4])
{
    float vx = clampf(vx_n, -1.0f, 1.0f) * CH_MAX_VX_MPS;
    float vy = clampf(vy_n, -1.0f, 1.0f) * CH_MAX_VY_MPS;
    float wz = clampf(w_n, -1.0f, 1.0f) * CH_MAX_W_RADS;
    // 占位逆解: 按四角全向轮常规布局(左前/右前/左后/右后).
    // 上实车必须按真实安装角, 滚子方向与正反装向重新标定!
    const float k = (CH_OMNI_HALF_L + CH_OMNI_HALF_W) * 0.70710678f;
    out_mps[0] = vx - vy - k * wz;  // 左前
    out_mps[1] = vx + vy + k * wz;  // 右前
    out_mps[2] = vx + vy - k * wz;  // 左后
    out_mps[3] = vx - vy + k * wz;  // 右后
}

static void update_drive(float dt)
{
    if (!s_drive_enabled) return;
    float target[4];
    omni_inverse(s_drive_cmd[0], s_drive_cmd[1], s_drive_cmd[2], target);
    float max_step = CH_OMNI_ACCEL_MPS2 * dt;
    for (int i = 0; i < 4; i++) {
        float err = target[i] - s_wheel_cmd_mps[i];
        float step = clampf(err, -max_step, max_step);
        s_wheel_cmd_mps[i] += step;
        float rad_s = (s_wheel_cmd_mps[i] / CH_OMNI_RADIUS_M) * s_omni_dir[i];
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + i),
                                      0.0f, rad_s, 0.0f, 0.0f, 0.0f);
    }
}

/* ============================== 抬升伺服 =============================== */
static bool lift_both_enabled(void)
{
    for (int i = 0; i < 2; i++) {
        dm_motor_t m;
        dm_link_get_status_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i), &m);
        if (!m.online || !m.enabled || m.fb_err >= 5) return false;
    }
    return true;
}

static void update_lift_servo(float dt)
{
    if (!s_lift_servo_active) return;
    if (!lift_both_enabled()) {
        // 离线/失能/故障: 停止输出(ctrl_task 对失能轴本来也不发非零目标)
        if (s_stair_state == CH_STAIR_LIFTING || s_stair_state == CH_STAIR_ADVANCING ||
            s_stair_state == CH_STAIR_LANDING) {
            s_stair_state = CH_STAIR_ESTOP;
            s_lift_servo_active = false;
            ESP_LOGE(TAG, "抬升轴离线/失能/故障, 流程中止");
        }
        return;
    }
    for (int i = 0; i < 2; i++) {
        float v_turns_s = 0.0f;
        if (s_lift_jog_active) {
            if (fabsf(s_lift_jog_speed[i]) > 1e-4f) {
                v_turns_s = clampf(s_lift_jog_speed[i],
                                   -CH_LIFT_JOG_TURNS_S, CH_LIFT_JOG_TURNS_S);
                s_lift_target_valid[i] = false;
                s_lift_integral[i] = 0.0f;
            } else if (s_lift_target_valid[i]) {
                // 该轴没有 jog, 走位置伺服
                float err = s_lift_target[i] - s_lift_turns[i];
                s_lift_integral[i] = clampf(s_lift_integral[i] + err * dt, -4.0f, 4.0f);
                v_turns_s = CH_LIFT_KP * err + CH_LIFT_KI * s_lift_integral[i];
                v_turns_s = clampf(v_turns_s, -CH_LIFT_MAX_TURNS_S, CH_LIFT_MAX_TURNS_S);
            }
        } else if (s_lift_target_valid[i]) {
            float err = s_lift_target[i] - s_lift_turns[i];
            if (fabsf(err) < 0.01f) {
                // 接近目标时清积分, 避免过冲
                s_lift_integral[i] *= 0.98f;
            } else {
                s_lift_integral[i] = clampf(s_lift_integral[i] + err * dt, -4.0f, 4.0f);
            }
            v_turns_s = CH_LIFT_KP * err + CH_LIFT_KI * s_lift_integral[i];
            v_turns_s = clampf(v_turns_s, -CH_LIFT_MAX_TURNS_S, CH_LIFT_MAX_TURNS_S);
            // 软限位: 不允许目标或运动方向把累计圈数推出 [0, max]
            if ((s_lift_turns[i] <= 0.0f && v_turns_s < 0.0f) ||
                (s_lift_turns[i] >= CH_LIFT_MAX_TURNS && v_turns_s > 0.0f)) {
                v_turns_s = 0.0f;
            }
        }
        // 抬升轴: MIT 模式, kp=0 + kd, 用外环算出的 v_des 做速度伺服
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i),
                                      0.0f, v_turns_s * TWO_PI, 0.0f, CH_LIFT_KD, 0.0f);
    }
}

static bool lift_at_target(void)
{
    if (!s_lift_target_valid[0] || !s_lift_target_valid[1]) return false;
    return fabsf(s_lift_turns[0] - s_lift_target[0]) <= CH_LIFT_ARRIVE_TOL &&
           fabsf(s_lift_turns[1] - s_lift_target[1]) <= CH_LIFT_ARRIVE_TOL;
}

/* ============================== 小轮 ================================= */
static bool small_set_speed(float left_mps, float right_mps)
{
    float mps[2] = {left_mps, right_mps};
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        float rad_s = clampf(mps[i] / CH_SMALL_RADIUS_M,
                             -CH_SMALL_MAX_RADS, CH_SMALL_MAX_RADS);
        s_small_speed_mps[i] = mps[i];
        // 小轮: MIT 模式, kp=0 + kd, 直接给 v_des
        ok &= dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                      0.0f, rad_s, 0.0f, CH_SMALL_KD, 0.0f);
    }
    s_small_active = true;
    return ok;
}

static bool small_enable_and_stop(void)
{
    // 调用前小轮轴必须已由 dm_link_enable_mask 使能.
    // 目标速度 0, kd=0, tff=0 → 输出力矩为 0, 等效自由随动.
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        dm_motor_t m;
        dm_link_get_status_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i), &m);
        if (!m.online || !m.enabled || m.fb_err >= 5) {
            ESP_LOGE(TAG, "小轮轴%u未就绪: online=%s enabled=%s fb_err=%u",
                     (unsigned)(CHASSIS_AXIS_SMALL_L + i), m.online ? "yes" : "no",
                     m.enabled ? "yes" : "no", (unsigned)m.fb_err);
            ok = false;
            continue;
        }
        ok &= dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    s_small_active = false;
    return ok;
}

bool chassis_is_active(void)
{
    return s_drive_enabled || s_lift_servo_active || s_small_active ||
           s_mode == CH_MODE_STAIR || s_lift_jog_active;
}

static void small_stop_and_disable(void)
{
    s_small_active = false;
    char msg[128];
    if (dm_link_get_axis_count() >= CHASSIS_REQUIRED_AXES) {
        (void)dm_link_disable_mask(CHASSIS_SMALL_MASK, msg, sizeof(msg));
    }
}

/* ============================ 上台阶状态机 ============================ */
static void stair_enter_landing(const char *why)
{
    s_stair_state = CH_STAIR_LANDING;
    s_small_active = false;
    s_advance_t = 0.0f;
    s_lift_target[0] = 0.0f;
    s_lift_target[1] = 0.0f;
    s_lift_target_valid[0] = true;
    s_lift_target_valid[1] = true;
    s_lift_integral[0] = 0.0f;
    s_lift_integral[1] = 0.0f;
    for (int i = 0; i < 2; i++) {
        dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                0.0f, 0.0f, 0.0f, CH_SMALL_KD, 0.0f);
    }
    small_stop_and_disable();
    ESP_LOGW(TAG, "台阶流程进入 LANDING: %s", why ? why : "");
}

static void stair_reset_to_idle(void)
{
    s_stair_state = CH_STAIR_IDLE;
    s_paused = false;
    s_advance_t = 0.0f;
    s_settle_t = 0.0f;
    s_creep_t = 0.0f;
}

/* ============================== 主任务 ================================= */
static void chassis_tick(float dt)
{
    if (!chassis_axes_ready(NULL, 0)) return;

    update_lift_feedback();

    // 急停: 只清本模块状态; dm_link 已经断电/锁存, 需 estop clear.
    if (dm_link_is_estopped()) {
        if (s_stair_state != CH_STAIR_ESTOP) {
            ESP_LOGE(TAG, "检测到全轴急停锁存: 底盘停止输出");
        }
        s_stair_state = CH_STAIR_ESTOP;
        s_lift_servo_active = false;
        s_lift_jog_active = false;
        s_drive_enabled = false;
        s_small_active = false;
        s_bench_active = false;
        s_paused = false;
        s_lift_target_valid[0] = s_lift_target_valid[1] = false;
        for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
        return;
    }

    // 抬升伺服(无论在哪个模式, 只要抬升轴由本模块伺服就运行)
    update_lift_servo(dt);

    // 上台阶流程推进(暂停时不推进)
    if (s_mode == CH_MODE_STAIR && !s_paused) {
        switch (s_stair_state) {
        case CH_STAIR_FRONT_STEP:
            // 阶段1: 只有前杆升到 H_FSTEP(后组目标 0 保持不动), 车体仍在全向轮上
            if (lift_at_target()) {
                s_creep_t = 0.0f;
                s_drive_cmd[0] = s_creep_vx;
                s_drive_cmd[1] = 0.0f;
                s_drive_cmd[2] = 0.0f;
                s_drive_enabled = true;
                s_stair_state = CH_STAIR_CREEP;
                ESP_LOGI(TAG, "前杆上台阶到位(H_FSTEP=%.2f 圈): 全向轮前移 %.2fs (vx=%+.2f)",
                         (double)s_h_fstep, (double)s_creep_time, (double)s_creep_vx);
            }
            break;
        case CH_STAIR_CREEP:
            // 阶段2: 全向轮缓慢前移一小段(update_drive 在下面执行斜坡输出)
            s_creep_t += dt;
            if (s_creep_t >= s_creep_time) {
                s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
                for (int i = 0; i < 4; i++) dm_link_set_target_axis(
                        (uint8_t)(CHASSIS_AXIS_OMNI_LF + i), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                s_drive_enabled = false;
                char dmsg[96];
                (void)dm_link_disable_mask(CHASSIS_OMNI_MASK, dmsg, sizeof(dmsg));
                s_lift_target[0] = s_hup_turns[0];
                s_lift_target[1] = s_hup_turns[1];
                s_lift_target_valid[0] = s_lift_target_valid[1] = true;
                s_lift_integral[0] = s_lift_integral[1] = 0.0f;
                s_settle_t = 0.0f;
                s_stair_state = CH_STAIR_LIFTING;
                ESP_LOGI(TAG, "全向轮前移到位(%.2fs): 前后电机同时收线抬底盘到 H_UP(前%.2f/后%.2f圈), 全向轮失能",
                         (double)s_creep_t, (double)s_hup_turns[0], (double)s_hup_turns[1]);
            }
            break;
        case CH_STAIR_LIFTING:
            if (lift_at_target()) {
                s_settle_t += dt;
                if (s_settle_t >= CH_LIFT_SETTLE_S) {
                    s_settle_t = 0.0f;
                    s_advance_t = 0.0f;
                    s_stair_state = CH_STAIR_ADVANCING;
                    if (!small_set_speed(CH_SMALL_SPEED_MPS + s_small_trim[0],
                                         CH_SMALL_SPEED_MPS + s_small_trim[1])) {
                        ESP_LOGE(TAG, "小轮速度下发失败, 转 LANDING");
                        stair_enter_landing("小轮目标下发失败");
                    } else {
                        ESP_LOGI(TAG, "抬升到位并稳定 %.1fs: 小轮使能前进(自动 %.1fs 后落地)",
                                 (double)CH_LIFT_SETTLE_S, (double)s_advance_time);
                    }
                }
            }
            break;
        case CH_STAIR_ADVANCING:
            s_advance_t += dt;
            // 保持/更新小轮速度(允许中途改 trim 立即生效)
            (void)small_set_speed(CH_SMALL_SPEED_MPS + s_small_trim[0],
                                  CH_SMALL_SPEED_MPS + s_small_trim[1]);
            if (s_advance_t >= s_advance_time) {
                ESP_LOGI(TAG, "自动前进到位(%.2fs): 停小轮 → 收杆落地",
                         (double)s_advance_t);
                stair_enter_landing("自动前进计时到");
            }
            break;
        case CH_STAIR_LANDING:
            if (lift_at_target()) {
                // 落地完成: 先确认到 0 再把抬升/小轮失能
                char msg[160];
                (void)dm_link_disable_mask((uint16_t)(CHASSIS_LIFT_MASK | CHASSIS_SMALL_MASK),
                                           msg, sizeof(msg));
                s_lift_servo_active = false;
                s_small_active = false;
                s_lift_target_valid[0] = s_lift_target_valid[1] = false;
                s_stair_state = CH_STAIR_DONE;
                s_mode = CH_MODE_IDLE;
                ESP_LOGI(TAG, "落地完成(回 H0), 抬升/小轮已失能, 流程结束");
            }
            break;
        default:
            break;
        }
    }

    // 全向轮速度斜坡输出
    update_drive(dt);

    // 单轴台架测试：只给选中的那个电机目标（全向轮速度模式 / 抬升小轮 MIT）
    if (s_bench_active && s_bench_idx >= 0 && s_bench_idx < 8 && !s_paused) {
        int idx = s_bench_idx;
        if (idx < 4) {
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + idx),
                                          0.0f, s_bench_rad_s, 0.0f, 0.0f, 0.0f);
        } else if (idx < 6) {
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + (idx - 4)),
                                          0.0f, s_bench_rad_s, 0.0f, CH_LIFT_KD, 0.0f);
        } else {
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + (idx - 6)),
                                          0.0f, s_bench_rad_s, 0.0f, CH_SMALL_KD, 0.0f);
        }
    }

    // 抬升到位日志
    for (int i = 0; i < 2; i++) {
        if (s_lift_target_valid[i]) {
            bool at = fabsf(s_lift_turns[i] - s_lift_target[i]) <= CH_LIFT_ARRIVE_TOL;
            if (at && !s_lift_arrived_logged[i]) {
                s_lift_arrived_logged[i] = true;
                ESP_LOGI(TAG, "%s抬升到位: %.2f 圈(目标 %.2f)",
                         i == 0 ? "前" : "后",
                         (double)s_lift_turns[i], (double)s_lift_target[i]);
            } else if (!at) {
                s_lift_arrived_logged[i] = false;
            }
        } else {
            s_lift_arrived_logged[i] = false;
        }
    }
}

static void chassis_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    int64_t last_us = esp_timer_get_time();
    const TickType_t period = pdMS_TO_TICKS(10);
    for (;;) {
        vTaskDelayUntil(&last_wake, period);
        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_us) / 1e6f;
        last_us = now_us;
        if (dt <= 0.0f || dt > 0.25f) dt = 0.01f;
        chassis_tick(dt);
    }
}

void chassis_init(void)
{
    s_mode = CH_MODE_IDLE;
    s_stair_state = CH_STAIR_IDLE;
    chassis_load_hup();
    if (!s_task_started) {
        BaseType_t ok = xTaskCreate(chassis_task, "chassis", 4096, NULL, 8, NULL);
        if (ok == pdPASS) {
            s_task_started = true;
            ESP_LOGI(TAG, "底盘任务已启动(100Hz); 当前配置 %u 轴(需要 >= %d 轴)",
                     (unsigned)dm_link_get_axis_count(), CHASSIS_REQUIRED_AXES);
        } else {
            ESP_LOGE(TAG, "底盘任务创建失败");
        }
    } else {
        ESP_LOGI(TAG, "底盘已初始化: H_UP=%s",
                 s_hup_valid ? "有效" : "未示教");
    }
}

/* ============================ 命令辅助函数 ============================= */
static bool parse_float(const char *s, float *out)
{
    if (!s || !*s) return false;
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) return false;
    *out = v;
    return true;
}

static bool ensure_mask_enabled(uint16_t mask, char *msg, size_t msg_len)
{
    // 已经全部使能则直接返回 true
    bool all_enabled = true;
    for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
        if (!(mask & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.enabled || m.fb_err >= 5) {
            all_enabled = false;
            break;
        }
    }
    if (all_enabled) return true;
    // 有轴已使能但另有轴未使能时, dm_link_enable_mask 会拒绝"已使能"; 先不自动失能, 
    // 直接报错让用户处理更安全.
    uint16_t enable_needed = 0;
    for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
        if (!(mask & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.enabled) enable_needed |= (uint16_t)(1u << axis);
    }
    return dm_link_enable_mask(enable_needed ? enable_needed : mask, msg, msg_len);
}

static void print_lift_status(void)
{
    printf("抬升: 前 %+.2f 圈(目标 %s%.2f) 后 %+.2f 圈(目标 %s%.2f) H_UP=%s\n",
           (double)s_lift_turns[0], s_lift_target_valid[0] ? "" : "-",
           s_lift_target_valid[0] ? (double)s_lift_target[0] : (double)0.0,
           (double)s_lift_turns[1], s_lift_target_valid[1] ? "" : "-",
           s_lift_target_valid[1] ? (double)s_lift_target[1] : (double)0.0,
           s_hup_valid ? "有效" : "未示教");
    if (s_hup_valid) {
        printf("      H_UP: 前 %.2f 圈 / 后 %.2f 圈\n",
               (double)s_hup_turns[0], (double)s_hup_turns[1]);
    }
    printf("      H_FSTEP: %s%.2f 圈\n", s_h_fstep_valid ? "前 " : "未示教 ",
           (double)s_h_fstep);
    printf("      伺服=%s jog=%s 小轮=%s\n",
           s_lift_servo_active ? "ON" : "OFF",
           s_lift_jog_active ? "ON" : "OFF",
           s_small_active ? "ON" : "OFF");
}

static const char *stair_state_name(ch_stair_state_t s)
{
    switch (s) {
    case CH_STAIR_IDLE: return "IDLE";
    case CH_STAIR_FRONT_STEP: return "FRONT_STEP";
    case CH_STAIR_CREEP: return "CREEP";
    case CH_STAIR_LIFTING: return "LIFTING";
    case CH_STAIR_ADVANCING: return "ADVANCING";
    case CH_STAIR_LANDING: return "LANDING";
    case CH_STAIR_DONE: return "DONE";
    case CH_STAIR_ESTOP: return "ESTOP";
    default: return "?";
    }
}

static int chassis_stair_start(float creep_time, float creep_vx, float advance_time)
{
    char msg[192];
    if (!chassis_axes_ready(msg, sizeof(msg))) {
        printf("%s\n", msg);
        return 1;
    }
    if (dm_link_is_estopped()) {
        printf("拒绝: 急停锁存中, 先 estop clear\n");
        return 1;
    }
    if (!s_hup_valid) {
        printf("拒绝: 尚未示教 H_UP(先 chassis lift teach <前圈> <后圈>)\n");
        return 1;
    }
    if (!s_h_fstep_valid) {
        printf("拒绝: 尚未示教 H_FSTEP(先 chassis lift teachfront <前圈>)\n");
        return 1;
    }
    if (creep_time < 0.0f || creep_time > 10.0f) {
        printf("拒绝: 全向轮前移时长必须在 0~10 秒\n");
        return 1;
    }
    if (creep_vx < -1.0f || creep_vx > 1.0f) {
        printf("拒绝: 前移 vx 必须在 -1~1\n");
        return 1;
    }
    if (advance_time < 0.1f || advance_time > 30.0f) {
        printf("拒绝: 小轮自动前进时长必须在 0.1~30 秒\n");
        return 1;
    }
    if (s_stair_state == CH_STAIR_FRONT_STEP || s_stair_state == CH_STAIR_CREEP ||
        s_stair_state == CH_STAIR_LIFTING || s_stair_state == CH_STAIR_ADVANCING ||
        s_stair_state == CH_STAIR_LANDING) {
        printf("拒绝: 一个上台阶流程正在进行(%s)\n", stair_state_name(s_stair_state));
        return 1;
    }
    s_bench_active = false;
    // 阶段1/2 需要全向轮, 因此这里使能全部底盘轴: 全向轮先在 FRONT_STEP 停住,
    // CREEP 才给速度; 小轮目标 0 无力矩自由随动, 到 ADVANCING 才给速度。
    if (!ensure_mask_enabled(CHASSIS_ALL_MASK, msg, sizeof(msg))) {
        // 允许逐组使能(例如之前只使能了部分轴)
        if (!ensure_mask_enabled(CHASSIS_OMNI_MASK, msg, sizeof(msg)) ||
            !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg)) ||
            !ensure_mask_enabled(CHASSIS_SMALL_MASK, msg, sizeof(msg))) {
            printf("底盘轴使能失败: %s\n", msg);
            return 1;
        }
    }
    if (!small_enable_and_stop()) {
        printf("小轮初始化(零力矩随动)失败\n");
        return 1;
    }
    // 全向轮先停止(阶段1车体静止)
    s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
    for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
    for (int i = 0; i < 4; i++) {
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + i),
                                      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    s_drive_enabled = false;
    s_lift_servo_active = true;
    s_lift_jog_active = false;
    // 阶段1: 前组到 H_FSTEP, 后组保持 0
    s_lift_target[0] = s_h_fstep;
    s_lift_target[1] = 0.0f;
    s_lift_target_valid[0] = s_lift_target_valid[1] = true;
    s_lift_integral[0] = s_lift_integral[1] = 0.0f;
    s_lift_arrived_logged[0] = s_lift_arrived_logged[1] = false;
    s_mode = CH_MODE_STAIR;
    s_stair_state = CH_STAIR_FRONT_STEP;
    s_paused = false;
    s_advance_time = advance_time;
    s_creep_time = creep_time;
    s_creep_vx = creep_vx;
    s_advance_t = 0.0f;
    s_creep_t = 0.0f;
    s_settle_t = 0.0f;
    ESP_LOGW(TAG, "一键上台阶开始(新流程全自动): 前杆到 H_FSTEP(%.2f) -> 全向轮前移 %.2fs(vx=%+.2f)"
             " -> 前后同时抬到 H_UP(前%.2f/后%.2f) -> 小轮前进 %.2fs -> 前后同时收杆落地",
             (double)s_h_fstep, (double)creep_time, (double)creep_vx,
             (double)s_hup_turns[0], (double)s_hup_turns[1], (double)advance_time);
    printf("已开始全自动上台阶(新流程); 可 chassis stair pause/resume/stop/confirm\n");
    return 0;
}

static int chassis_stair_pause(bool pause)
{
    if (s_mode != CH_MODE_STAIR) {
        printf("当前不在上台阶流程中\n");
        return 1;
    }
    if (pause) {
        if (s_paused) {
            printf("已经处于暂停\n");
            return 0;
        }
        if (s_stair_state != CH_STAIR_FRONT_STEP && s_stair_state != CH_STAIR_CREEP &&
            s_stair_state != CH_STAIR_LIFTING && s_stair_state != CH_STAIR_ADVANCING &&
            s_stair_state != CH_STAIR_LANDING) {
            printf("当前状态 %s 无需暂停\n", stair_state_name(s_stair_state));
            return 0;
        }
        s_paused = true;
        s_pause_state = s_stair_state;
        if (s_stair_state == CH_STAIR_ADVANCING) {
            // 停小轮, 保持抬升(目标=当前)
            for (int i = 0; i < 2; i++) {
                dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                        0.0f, 0.0f, 0.0f, CH_SMALL_KD, 0.0f);
            }
            s_small_active = false;
        } else if (s_stair_state == CH_STAIR_CREEP) {
            // 全向轮停车(斜坡到 0), 抬升保持当前(前杆还搭在台阶上)
            s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
        }
        // 抬升: 目标改为当前位置, 保持伺服
        s_lift_target[0] = s_lift_turns[0];
        s_lift_target[1] = s_lift_turns[1];
        s_lift_target_valid[0] = s_lift_target_valid[1] = true;
        ESP_LOGW(TAG, "台阶流程已暂停(原状态 %s)", stair_state_name(s_pause_state));
        printf("已暂停: 小轮停, 抬升保持当前圈数\n");
        return 0;
    }
    if (!s_paused) {
        printf("当前未暂停\n");
        return 0;
    }
    s_paused = false;
    // 按暂停前的状态恢复目标
    if (s_pause_state == CH_STAIR_FRONT_STEP) {
        s_lift_target[0] = s_h_fstep;
        s_lift_target[1] = 0.0f;
    } else if (s_pause_state == CH_STAIR_CREEP) {
        // CREEP 状态会在下一 tick 重新写 drive_cmd
    } else if (s_pause_state == CH_STAIR_LIFTING) {
        s_lift_target[0] = s_hup_turns[0];
        s_lift_target[1] = s_hup_turns[1];
        s_settle_t = 0.0f;
    } else if (s_pause_state == CH_STAIR_ADVANCING) {
        if (!small_set_speed(CH_SMALL_SPEED_MPS + s_small_trim[0],
                             CH_SMALL_SPEED_MPS + s_small_trim[1])) {
            printf("恢复小轮速度失败\n");
        }
    } else if (s_pause_state == CH_STAIR_LANDING) {
        s_lift_target[0] = 0.0f;
        s_lift_target[1] = 0.0f;
    }
    ESP_LOGW(TAG, "台阶流程继续(%s)", stair_state_name(s_pause_state));
    printf("已继续\n");
    return 0;
}

static int chassis_stair_stop(void)
{
    if (s_mode != CH_MODE_STAIR) {
        printf("当前不在上台阶流程中\n");
        return 0;
    }
    s_paused = false;
    // 停全向轮/小轮, 抬升保持当前位置
    s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
    for (int i = 0; i < 4; i++) dm_link_set_target_axis(
            (uint8_t)(CHASSIS_AXIS_OMNI_LF + i), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    s_drive_enabled = false;
    small_stop_and_disable();
    update_lift_feedback();
    s_lift_target[0] = s_lift_turns[0];
    s_lift_target[1] = s_lift_turns[1];
    s_lift_target_valid[0] = s_lift_target_valid[1] = true;
    s_lift_jog_active = false;
    stair_reset_to_idle();
    s_mode = CH_MODE_IDLE;
    ESP_LOGW(TAG, "上台阶流程已停止: 小轮停/失能, 抬升保持当前高度");
    printf("已停止: 抬升保持当前高度(回 H0: chassis lift goto 0 0)\n");
    return 0;
}

static void print_help(void)
{
    printf("用法: chassis <子命令>\n"
           "  status                         查看底盘状态\n"
#if CHASSIS_ONLY
           "  enable | disable               使能/失能底盘 8 轴 (0~7)\n"
#else
           "  enable | disable               使能/失能底盘 8 轴 (4~11)\n"
#endif
           "  drive <vx> <vy> <w>            全向轮车体矢量(归一化 -1..1; 0 0 0 停车)\n"
           "  stop                           停止底盘输出(全向轮零速, 抬升保持)\n"
           "  lift jog <f> <r>               手动收放(圈/秒, 正=收绳抬升; 0 0 松开)\n"
           "  lift goto <f> <r>              抬升到目标圈数(相对零点)\n"
           "  lift trim <front|rear> <d>     抬升单侧微调(圈)\n"
           "  lift teach <f> <r>             示教 H_UP(前后抬底盘圈数, 存 NVS)\n"
           "  lift teachfront <f>            示教 H_FSTEP(阶段1前杆上台阶圈数, 存 NVS)\n"
           "  lift zero                      设当前为抬升零点\n"
           "  lift status                    查看抬升状态\n"
           "  trim <left> <right>            小轮微调(m/s)\n"
           "  bench <motor 0..7> <rad_s>    单轴台架点动(-1 0 停止; 台架空载)\n"
           "  stair start <creep_s> <creep_vx> <advance_s>  全自动上台阶新流程\n"
           "  stair pause|resume|stop|confirm 暂停/继续/停止保持/立即落地\n"
           "  help                           本帮助\n");
}

/* ================================ 命令入口 ============================= */
void chassis_console(int argc, char **argv)
{
    if (argc < 2) {
        print_help();
        return;
    }
    const char *sub = argv[1];
    char msg[192];

    // 机械臂组目标活动时拒绝底盘运动命令, 避免互相打架(只认正在活动的组目标)
    bool arm_busy = dm_link_get_group_mask() != 0 ||
                    dm_link_get_group_state() == DM_GROUP_RUNNING;
    bool is_status = (strcmp(sub, "status") == 0 || strcmp(sub, "help") == 0 ||
                      strcmp(sub, "lift") == 0);

    if (strcmp(sub, "status") == 0) {
        if (!chassis_axes_ready(msg, sizeof(msg))) {
            printf("%s\n", msg);
            return;
        }
        const char *mode = s_mode == CH_MODE_IDLE ? "IDLE" :
                           (s_mode == CH_MODE_DRIVE ? "DRIVE" : "STAIR");
        printf("底盘: 模式=%s 台阶=%s%s 全向轮=%s 小轮=%s 急停=%s\n",
               mode, stair_state_name(s_stair_state),
               s_paused ? "(暂停)" : "", s_drive_enabled ? "ON" : "OFF",
               s_small_active ? "ON" : "OFF",
               dm_link_is_estopped() ? "锁存" : "正常");
        printf("  drive cmd: vx=%+.2f vy=%+.2f w=%+.2f | 轮速(rad/s): %.2f %.2f %.2f %.2f\n",
               (double)s_drive_cmd[0], (double)s_drive_cmd[1], (double)s_drive_cmd[2],
               (double)(s_wheel_cmd_mps[0] / CH_OMNI_RADIUS_M * s_omni_dir[0]),
               (double)(s_wheel_cmd_mps[1] / CH_OMNI_RADIUS_M * s_omni_dir[1]),
               (double)(s_wheel_cmd_mps[2] / CH_OMNI_RADIUS_M * s_omni_dir[2]),
               (double)(s_wheel_cmd_mps[3] / CH_OMNI_RADIUS_M * s_omni_dir[3]));
        printf("  小轮: trim L%+.3f R%+.3f m/s | 自动前进 %.2fs (已 %.2fs)\n",
               (double)s_small_trim[0], (double)s_small_trim[1],
               (double)s_advance_time, (double)s_advance_t);
        print_lift_status();
        return;
    }
    if (strcmp(sub, "help") == 0) {
        print_help();
        return;
    }
    if (!chassis_axes_ready(msg, sizeof(msg))) {
        printf("%s\n", msg);
        return;
    }
    if (arm_busy && !is_status) {
        printf("拒绝: 机械臂运动/组目标活动中; 先 all stop 或 arm 失能\n");
        return;
    }

    if (strcmp(sub, "enable") == 0) {
        if (dm_link_enable_mask(CHASSIS_ALL_MASK, msg, sizeof(msg))) {
            printf("%s\n", msg);
        } else {
            printf("%s\n", msg);
        }
        return;
    }
    if (strcmp(sub, "disable") == 0) {
        s_drive_enabled = false;
        s_lift_servo_active = false;
        s_lift_jog_active = false;
        s_bench_active = false;
        s_lift_target_valid[0] = s_lift_target_valid[1] = false;
        s_small_active = false;
        if (s_mode == CH_MODE_STAIR) {
            s_mode = CH_MODE_IDLE;
            s_stair_state = CH_STAIR_IDLE;
            s_paused = false;
        }
        for (int i = 0; i < 3; i++) s_drive_cmd[i] = 0.0f;
        for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
        bool ok = dm_link_disable_mask(CHASSIS_ALL_MASK, msg, sizeof(msg));
        printf("%s\n", msg);
        (void)ok;
        return;
    }
    if (strcmp(sub, "stop") == 0) {
        for (int i = 0; i < 3; i++) s_drive_cmd[i] = 0.0f;
        for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
        if (s_drive_enabled) {
            for (int i = 0; i < 4; i++) {
                dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + i),
                                        0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
            s_mode = CH_MODE_IDLE;
        }
        if (s_mode == CH_MODE_STAIR) {
            (void)chassis_stair_stop();
            return;
        }
        // 抬升保持当前
        if (s_lift_servo_active) {
            s_lift_jog_active = false;
            s_lift_target[0] = s_lift_turns[0];
            s_lift_target[1] = s_lift_turns[1];
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
        }
        printf("底盘已停止: 全向轮零速, 抬升保持当前\n");
        return;
    }
    if (strcmp(sub, "bench") == 0) {
        long idx = -1;
        float rad = 0.0f;
        char *endp = NULL;
        if (argc != 4) {
            printf("用法: chassis bench <motor 0..7> <rad_s>（-1 0 停止；单轴小速度台架空载）\n");
            return;
        }
        idx = strtol(argv[2], &endp, 10);
        if (endp == argv[2] || *endp != '\0' || idx < -1 || idx > 7 ||
            !parse_float(argv[3], &rad) || !isfinite(rad)) {
            printf("参数非法: motor 0..7 或 -1, rad_s 必须有限\n");
            return;
        }
        if (s_mode == CH_MODE_STAIR) {
            printf("拒绝: 上台阶流程进行中，先 chassis stair stop\n");
            return;
        }
        if (idx < 0 || fabsf(rad) < 1e-4f) {
            s_bench_active = false;
            s_bench_idx = -1;
            s_bench_rad_s = 0.0f;
            printf("单轴台架点动已停止\n");
            return;
        }
        if (fabsf(rad) > 12.0f) {
            printf("拒绝: 单轴点动 |rad_s| 不能超过 12.0\n");
            return;
        }
        // 停止其他输出，只保留这台电机小速度
        s_drive_enabled = false;
        for (int k = 0; k < 3; k++) s_drive_cmd[k] = 0.0f;
        for (int k = 0; k < 4; k++) s_wheel_cmd_mps[k] = 0.0f;
        s_lift_servo_active = false;
        s_lift_jog_active = false;
        s_lift_target_valid[0] = s_lift_target_valid[1] = false;
        s_small_active = false;
        uint8_t axis;
        uint16_t mask;
        if (idx < 4) {
            axis = (uint8_t)(CHASSIS_AXIS_OMNI_LF + idx);
        } else if (idx < 6) {
            axis = (uint8_t)(CHASSIS_AXIS_LIFT_F + (idx - 4));
        } else {
            axis = (uint8_t)(CHASSIS_AXIS_SMALL_L + (idx - 6));
        }
        mask = (uint16_t)(1u << axis);
        if (!ensure_mask_enabled(mask, msg, sizeof(msg))) {
            printf("单轴使能失败: %s\n", msg);
            return;
        }
        s_bench_idx = (int)idx;
        s_bench_rad_s = rad;
        s_bench_active = true;
        s_mode = CH_MODE_IDLE;
        printf("单轴台架点动: 电机%ld (轴%u) v_des=%+.2f rad/s；停止用 chassis bench -1 0\n",
               idx, (unsigned)axis, (double)rad);
        return;
    }
    if (strcmp(sub, "drive") == 0) {
        if (argc != 5 ||
            !parse_float(argv[2], &s_drive_cmd[0]) ||
            !parse_float(argv[3], &s_drive_cmd[1]) ||
            !parse_float(argv[4], &s_drive_cmd[2])) {
            printf("用法: chassis drive <vx> <vy> <w>(归一化 -1..1)\n");
            return;
        }
        s_drive_cmd[0] = clampf(s_drive_cmd[0], -1.0f, 1.0f);
        s_drive_cmd[1] = clampf(s_drive_cmd[1], -1.0f, 1.0f);
        s_drive_cmd[2] = clampf(s_drive_cmd[2], -1.0f, 1.0f);
        if (s_mode == CH_MODE_STAIR) {
            printf("拒绝: 上台阶流程进行中(全向轮悬空互锁)\n");
            s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
            return;
        }
        if (!s_drive_enabled) {
            if (!ensure_mask_enabled(CHASSIS_OMNI_MASK, msg, sizeof(msg))) {
                printf("全向轮使能失败: %s\n", msg);
                s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
                return;
            }
            s_drive_enabled = true;
        }
        s_mode = CH_MODE_DRIVE;
        printf("全向轮矢量已设置: vx=%+.2f vy=%+.2f w=%+.2f\n",
               (double)s_drive_cmd[0], (double)s_drive_cmd[1], (double)s_drive_cmd[2]);
        return;
    }
    if (strcmp(sub, "trim") == 0) {
        if (argc != 4 || !parse_float(argv[2], &s_small_trim[0]) ||
            !parse_float(argv[3], &s_small_trim[1])) {
            printf("用法: chassis trim <left_mps> <right_mps>\n");
            return;
        }
        s_small_trim[0] = clampf(s_small_trim[0], -0.5f, 0.5f);
        s_small_trim[1] = clampf(s_small_trim[1], -0.5f, 0.5f);
        printf("小轮微调: 左 %+.3f 右 %+.3f m/s\n",
               (double)s_small_trim[0], (double)s_small_trim[1]);
        return;
    }
    if (strcmp(sub, "lift") == 0) {
        if (argc < 3) {
            print_lift_status();
            return;
        }
        const char *op = argv[2];
        if (strcmp(op, "status") == 0) {
            print_lift_status();
            return;
        }
        if (strcmp(op, "zero") == 0) {
            update_lift_feedback();
            s_lift_zero_turns[0] = s_lift_raw_turns[0];
            s_lift_zero_turns[1] = s_lift_raw_turns[1];
            s_lift_turns[0] = s_lift_turns[1] = 0.0f;
            s_lift_target[0] = s_lift_target[1] = 0.0f;
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
            s_lift_integral[0] = s_lift_integral[1] = 0.0f;
            printf("已设当前抬升位置为零点(前/后圈数归零)\n");
            return;
        }
        if (strcmp(op, "teach") == 0) {
            if (argc != 5 || !parse_float(argv[3], &s_hup_turns[0]) ||
                !parse_float(argv[4], &s_hup_turns[1])) {
                printf("用法: chassis lift teach <front_turns> <rear_turns>\n");
                return;
            }
            if (s_hup_turns[0] < 0.0f || s_hup_turns[1] < 0.0f ||
                s_hup_turns[0] > CH_LIFT_MAX_TURNS || s_hup_turns[1] > CH_LIFT_MAX_TURNS) {
                printf("拒绝: H_UP 圈数必须在 0~%.1f\n", (double)CH_LIFT_MAX_TURNS);
                return;
            }
            s_hup_valid = true;
            chassis_save_hup();
            printf("H_UP 已记录: 前 %.2f 圈 / 后 %.2f 圈\n",
                   (double)s_hup_turns[0], (double)s_hup_turns[1]);
            return;
        }
        if (strcmp(op, "teachfront") == 0) {
            float fv;
            if (argc != 4 || !parse_float(argv[3], &fv)) {
                printf("用法: chassis lift teachfront <front_turns>\n");
                return;
            }
            if (fv < 0.0f || fv > CH_LIFT_MAX_TURNS) {
                printf("拒绝: H_FSTEP 必须在 0~%.1f 圈\n", (double)CH_LIFT_MAX_TURNS);
                return;
            }
            s_h_fstep = fv;
            s_h_fstep_valid = true;
            chassis_save_fstep();
            printf("H_FSTEP 已记录: 前 %.2f 圈(阶段1前杆上台阶)\n", (double)fv);
            return;
        }
        if (strcmp(op, "jog") == 0) {
            float f, r;
            if (argc != 5 || !parse_float(argv[3], &f) || !parse_float(argv[4], &r)) {
                printf("用法: chassis lift jog <front_turns_s> <rear_turns_s>(0 0 停止)\n");
                return;
            }
            if (s_mode == CH_MODE_STAIR) {
                printf("拒绝: 上台阶流程进行中\n");
                return;
            }
            if (fabsf(f) < 1e-4f && fabsf(r) < 1e-4f) {
                if (s_lift_jog_active) {
                    s_lift_jog_active = false;
                    update_lift_feedback();
                    s_lift_target[0] = s_lift_turns[0];
                    s_lift_target[1] = s_lift_turns[1];
                    s_lift_target_valid[0] = s_lift_target_valid[1] = true;
                    s_lift_integral[0] = s_lift_integral[1] = 0.0f;
                    printf("抬升 jog 停止, 保持当前圈数\n");
                }
                return;
            }
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            s_lift_servo_active = true;
            s_mode = CH_MODE_IDLE;
            update_lift_feedback();
            s_lift_jog_active = true;
            s_lift_jog_speed[0] = clampf(f, -CH_LIFT_JOG_TURNS_S, CH_LIFT_JOG_TURNS_S);
            s_lift_jog_speed[1] = clampf(r, -CH_LIFT_JOG_TURNS_S, CH_LIFT_JOG_TURNS_S);
            // 某轴速度 0 时用当前位置做伺服保持
            s_lift_target[0] = s_lift_turns[0];
            s_lift_target[1] = s_lift_turns[1];
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
            printf("抬升 jog: 前 %+.2f 圈/s 后 %+.2f 圈/s(0 0 停止)\n",
                   (double)s_lift_jog_speed[0], (double)s_lift_jog_speed[1]);
            return;
        }
        if (strcmp(op, "goto") == 0) {
            float f, r;
            if (argc != 5 || !parse_float(argv[3], &f) || !parse_float(argv[4], &r)) {
                printf("用法: chassis lift goto <front_turns> <rear_turns>\n");
                return;
            }
            if (s_mode == CH_MODE_STAIR) {
                printf("拒绝: 上台阶流程进行中\n");
                return;
            }
            if (f < 0.0f || r < 0.0f || f > CH_LIFT_MAX_TURNS || r > CH_LIFT_MAX_TURNS) {
                printf("拒绝: 目标圈数必须在 0~%.1f\n", (double)CH_LIFT_MAX_TURNS);
                return;
            }
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            s_lift_servo_active = true;
            s_mode = CH_MODE_IDLE;
            s_lift_jog_active = false;
            s_lift_target[0] = f;
            s_lift_target[1] = r;
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
            s_lift_integral[0] = s_lift_integral[1] = 0.0f;
            s_lift_arrived_logged[0] = s_lift_arrived_logged[1] = false;
            printf("抬升目标: 前 %.2f 圈 / 后 %.2f 圈\n", (double)f, (double)r);
            return;
        }
        if (strcmp(op, "trim") == 0) {
            if (argc != 5) {
                printf("用法: chassis lift trim <front|rear> <delta_turns>\n");
                return;
            }
            float delta;
            if (!parse_float(argv[4], &delta)) {
                printf("参数非法: delta\n");
                return;
            }
            int idx = -1;
            if (strcmp(argv[3], "front") == 0) idx = 0;
            else if (strcmp(argv[3], "rear") == 0) idx = 1;
            if (idx < 0) {
                printf("参数非法: 只支持 front 或 rear\n");
                return;
            }
            if (s_mode == CH_MODE_STAIR) {
                printf("拒绝: 上台阶流程进行中\n");
                return;
            }
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            s_lift_servo_active = true;
            update_lift_feedback();
            for (int i = 0; i < 2; i++) {
                if (!s_lift_target_valid[i]) s_lift_target[i] = s_lift_turns[i];
            }
            s_lift_target[idx] = clampf(s_lift_target[idx] + delta, 0.0f, CH_LIFT_MAX_TURNS);
            s_lift_target_valid[idx] = true;
            printf("%s抬升微调 %+.2f 圈 → 目标 %.2f 圈\n",
                   idx == 0 ? "前" : "后", (double)delta, (double)s_lift_target[idx]);
            return;
        }
        printf("未知 lift 子命令: %s(用 chassis help)\n", op);
        return;
    }
    if (strcmp(sub, "stair") == 0) {
        if (argc < 3) {
            printf("用法: chassis stair start <advance_time>|pause|resume|stop|confirm\n");
            return;
        }
        const char *op = argv[2];
        if (strcmp(op, "start") == 0) {
            float ctime = CH_STAIR_CREEP_TIME;
            float cvx = CH_STAIR_CREEP_VX;
            float adv = CH_STAIR_ADVANCE_TIME;
            if (argc == 4 && parse_float(argv[3], &adv)) {
                // 旧式: stair start <advance_time>, creep 用默认
            } else if (argc == 6 &&
                       parse_float(argv[3], &ctime) &&
                       parse_float(argv[4], &cvx) &&
                       parse_float(argv[5], &adv)) {
                // 新式: stair start <creep_s> <creep_vx> <advance_s>
            } else {
                printf("用法: chassis stair start [<creep_s> <creep_vx>] <advance_s>\n");
                return;
            }
            (void)chassis_stair_start(ctime, cvx, adv);
            return;
        }
        if (strcmp(op, "pause") == 0) {
            (void)chassis_stair_pause(true);
            return;
        }
        if (strcmp(op, "resume") == 0) {
            (void)chassis_stair_pause(false);
            return;
        }
        if (strcmp(op, "stop") == 0) {
            (void)chassis_stair_stop();
            return;
        }
        if (strcmp(op, "confirm") == 0) {
            if (s_mode != CH_MODE_STAIR || s_stair_state != CH_STAIR_ADVANCING) {
                printf("当前不在 ADVANCING 阶段, 无需 confirm\n");
                return;
            }
            if (s_paused) {
                printf("已暂停, 先 resume\n");
                return;
            }
            ESP_LOGW(TAG, "人工提前落地确认");
            stair_enter_landing("人工提前落地");
            printf("已触发提前落地\n");
            return;
        }
        printf("未知 stair 子命令: %s\n", op);
        return;
    }
    printf("未知 chassis 子命令: %s(用 chassis help)\n", sub);
}

/* 消除未使用告警: 保留给后续调试输出 */
static void __attribute__((unused)) chassis_dump_vars(void)
{
    (void)s_axes_ok_cache;
    (void)s_lift_online;
    (void)s_lift_fault;
    (void)s_lift_vel_turns_s;
    (void)s_lift_jog_speed;
    (void)s_lift_zero_turns;
    (void)CH_LIFT_SYNC_WARN;
}

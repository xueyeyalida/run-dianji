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
// 全向轮方向默认值: 按实车装向填 ±1(左前, 右前, 左后, 右后); 运行时可 chassis cfg 修改
static const float s_omni_dir_default[4] = {1.0f, 1.0f, 1.0f, 1.0f};

// 行驶失联保护: 超过该时间没有新的 chassis drive 指令则自动减速停车 (APP 实测每 0.15s 重发)
#define CH_DRIVE_TIMEOUT_S       0.50f
#define CH_OMNI_MAX_WHEEL_MPS    1.00f   // 单轮最大线速度
// 抬升安全保护默认值
#define CH_LIFT_PROGRESS_DIFF    0.25f   // 同时抬升/落地时前后进度差阈值(0~1)
#define CH_LIFT_LOAD_DIFF        3.0f    // 前后抬升力矩差告警/保护阈值 N·m
#define CH_LIFT_LOAD_FRAC        0.85f   // 单轴 |力矩| > frac * t_max 判为饱和
#define CH_LIFT_TEMP_LIMIT       80.0f   // 抬升 MOS/线圈温度保护阈值 °C
#define CH_LIFT_HOLD_TIMEOUT     120.0f  // 手动悬空保持超时提醒 s
#define CH_LIFT_STALL_TIMEOUT    2.0f    // 抬升未到位且 2s 无进展判卡住
#define CH_LIFT_PHASE_TIMEOUT    15.0f   // LIFTING/LANDING 阶段最长允许时间 s
#define CH_SMALL_DIFF_WARN       0.05f   // 小轮左右速度差告警 m/s
#define CH_SMALL_CUR_WARN        8.0f    // 小轮电流(等效)告警 A
// 抬升力矩换算等效电流系数(仅用于告警显示/CHS; 实车标定)
#define CH_LIFT_TORQUE_PER_A     0.35f
#define CH_SMALL_TORQUE_PER_A    0.08f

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

/* ====================== 运行时可配参数(NVS 保存) ====================== */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    // 全向轮
    float omni_radius, omni_half_l, omni_half_w;
    float omni_max_vx, omni_max_vy, omni_max_w, omni_max_wheel, omni_accel;
    float omni_dir[4];
    // 抬升
    float lift_max_turns, lift_speed, lift_jog_speed, lift_kp, lift_ki, lift_kd;
    float lift_arrive_tol, lift_settle_s, lift_sync_warn;
    float lift_progress_diff, lift_load_diff, lift_load_frac, lift_temp_limit;
    float lift_hold_timeout, lift_stall_timeout, lift_phase_timeout;
    // 小轮
    float small_radius, small_speed, small_max_rads, small_kd;
    float small_diff_warn, small_cur_warn;
    // 上台阶默认时长(可被 stair start 参数覆盖)
    float creep_time, creep_vx, advance_time;
    // 行驶失联超时
    float drive_timeout;
} ch_cfg_t;

#define CH_CFG_MAGIC   0x43484731u   /* "CHG1" */
#define CH_CFG_VERSION 1u

static ch_cfg_t s_cfg = {
    .magic = CH_CFG_MAGIC, .version = CH_CFG_VERSION, .size = (uint16_t)sizeof(ch_cfg_t),
    .omni_radius = CH_OMNI_RADIUS_M, .omni_half_l = CH_OMNI_HALF_L,
    .omni_half_w = CH_OMNI_HALF_W, .omni_max_vx = CH_MAX_VX_MPS,
    .omni_max_vy = CH_MAX_VY_MPS, .omni_max_w = CH_MAX_W_RADS,
    .omni_max_wheel = CH_OMNI_MAX_WHEEL_MPS, .omni_accel = CH_OMNI_ACCEL_MPS2,
    .omni_dir = {1.0f, 1.0f, 1.0f, 1.0f},
    .lift_max_turns = CH_LIFT_MAX_TURNS, .lift_speed = CH_LIFT_MAX_TURNS_S,
    .lift_jog_speed = CH_LIFT_JOG_TURNS_S, .lift_kp = CH_LIFT_KP,
    .lift_ki = CH_LIFT_KI, .lift_kd = CH_LIFT_KD,
    .lift_arrive_tol = CH_LIFT_ARRIVE_TOL, .lift_settle_s = CH_LIFT_SETTLE_S,
    .lift_sync_warn = CH_LIFT_SYNC_WARN, .lift_progress_diff = CH_LIFT_PROGRESS_DIFF,
    .lift_load_diff = CH_LIFT_LOAD_DIFF, .lift_load_frac = CH_LIFT_LOAD_FRAC,
    .lift_temp_limit = CH_LIFT_TEMP_LIMIT, .lift_hold_timeout = CH_LIFT_HOLD_TIMEOUT,
    .lift_stall_timeout = CH_LIFT_STALL_TIMEOUT,
    .lift_phase_timeout = CH_LIFT_PHASE_TIMEOUT,
    .small_radius = CH_SMALL_RADIUS_M, .small_speed = CH_SMALL_SPEED_MPS,
    .small_max_rads = CH_SMALL_MAX_RADS, .small_kd = CH_SMALL_KD,
    .small_diff_warn = CH_SMALL_DIFF_WARN, .small_cur_warn = CH_SMALL_CUR_WARN,
    .creep_time = CH_STAIR_CREEP_TIME, .creep_vx = CH_STAIR_CREEP_VX,
    .advance_time = CH_STAIR_ADVANCE_TIME, .drive_timeout = CH_DRIVE_TIMEOUT_S,
};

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
static float s_lift_torque[2] = {0.0f, 0.0f};
static float s_lift_temp[2] = {0.0f, 0.0f};
static uint8_t s_lift_fb_err[2] = {0, 0};

/* 安全保护/监测状态 */
#define CH_ALARM_TEMP      (1u << 0)
#define CH_ALARM_HOLD      (1u << 1)
#define CH_ALARM_LOAD_DIFF (1u << 2)
#define CH_ALARM_PROGRESS  (1u << 3)
#define CH_ALARM_STALL     (1u << 4)
#define CH_ALARM_PHASE_TO  (1u << 5)
#define CH_ALARM_SMALL     (1u << 6)
#define CH_ALARM_SAT       (1u << 7)
static uint32_t s_alarm_mask = 0;
static int64_t s_drive_last_us = 0;      // 最近一次收到 chassis drive 的时间
static bool s_drive_timeout_warned = false;
static float s_lift_hold_t = 0.0f;       // 手动/保持状态悬空累计时间
static float s_stair_phase_t = 0.0f;     // 当前抬升/落地阶段已耗时
static float s_lift_seg_start[2] = {0.0f, 0.0f}; // 进入 LIFTING/LANDING 时的起始圈数
static float s_lift_stall_t[2] = {0.0f, 0.0f};
static float s_lift_err_ref[2] = {0.0f, 0.0f};
static float s_load_diff_t = 0.0f;
static float s_sat_t[2] = {0.0f, 0.0f};
static char s_pause_reason[48] = "";
static bool s_prev_paused = false;
static uint32_t s_last_printed_alarm = 0;
static float s_prog_diff_t = 0.0f;

static const char *stair_state_name(ch_stair_state_t s);
static void bench_clear(void);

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

/* ========================= 运行时可配参数管理 ========================== */
static void chassis_reset_defaults(void)
{
    ch_cfg_t d = {
        .magic = CH_CFG_MAGIC, .version = CH_CFG_VERSION, .size = (uint16_t)sizeof(ch_cfg_t),
        .omni_radius = CH_OMNI_RADIUS_M, .omni_half_l = CH_OMNI_HALF_L,
        .omni_half_w = CH_OMNI_HALF_W, .omni_max_vx = CH_MAX_VX_MPS,
        .omni_max_vy = CH_MAX_VY_MPS, .omni_max_w = CH_MAX_W_RADS,
        .omni_max_wheel = CH_OMNI_MAX_WHEEL_MPS, .omni_accel = CH_OMNI_ACCEL_MPS2,
        .omni_dir = {s_omni_dir_default[0], s_omni_dir_default[1],
                     s_omni_dir_default[2], s_omni_dir_default[3]},
        .lift_max_turns = CH_LIFT_MAX_TURNS, .lift_speed = CH_LIFT_MAX_TURNS_S,
        .lift_jog_speed = CH_LIFT_JOG_TURNS_S, .lift_kp = CH_LIFT_KP,
        .lift_ki = CH_LIFT_KI, .lift_kd = CH_LIFT_KD,
        .lift_arrive_tol = CH_LIFT_ARRIVE_TOL, .lift_settle_s = CH_LIFT_SETTLE_S,
        .lift_sync_warn = CH_LIFT_SYNC_WARN, .lift_progress_diff = CH_LIFT_PROGRESS_DIFF,
        .lift_load_diff = CH_LIFT_LOAD_DIFF, .lift_load_frac = CH_LIFT_LOAD_FRAC,
        .lift_temp_limit = CH_LIFT_TEMP_LIMIT, .lift_hold_timeout = CH_LIFT_HOLD_TIMEOUT,
        .lift_stall_timeout = CH_LIFT_STALL_TIMEOUT,
        .lift_phase_timeout = CH_LIFT_PHASE_TIMEOUT,
        .small_radius = CH_SMALL_RADIUS_M, .small_speed = CH_SMALL_SPEED_MPS,
        .small_max_rads = CH_SMALL_MAX_RADS, .small_kd = CH_SMALL_KD,
        .small_diff_warn = CH_SMALL_DIFF_WARN, .small_cur_warn = CH_SMALL_CUR_WARN,
        .creep_time = CH_STAIR_CREEP_TIME, .creep_vx = CH_STAIR_CREEP_VX,
        .advance_time = CH_STAIR_ADVANCE_TIME, .drive_timeout = CH_DRIVE_TIMEOUT_S,
    };
    s_cfg = d;
}

static void chassis_cfg_sanitize(void)
{
    s_cfg.magic = CH_CFG_MAGIC;
    s_cfg.version = CH_CFG_VERSION;
    s_cfg.size = (uint16_t)sizeof(ch_cfg_t);
    s_cfg.omni_radius = clampf(s_cfg.omni_radius, 0.005f, 0.30f);
    s_cfg.omni_half_l = clampf(s_cfg.omni_half_l, 0.01f, 1.0f);
    s_cfg.omni_half_w = clampf(s_cfg.omni_half_w, 0.01f, 1.0f);
    s_cfg.omni_max_vx = clampf(s_cfg.omni_max_vx, 0.05f, 3.0f);
    s_cfg.omni_max_vy = clampf(s_cfg.omni_max_vy, 0.05f, 3.0f);
    s_cfg.omni_max_w = clampf(s_cfg.omni_max_w, 0.10f, 6.0f);
    s_cfg.omni_max_wheel = clampf(s_cfg.omni_max_wheel, 0.05f, 5.0f);
    s_cfg.omni_accel = clampf(s_cfg.omni_accel, 0.05f, 10.0f);
    for (int i = 0; i < 4; i++) {
        s_cfg.omni_dir[i] = (s_cfg.omni_dir[i] < 0.0f) ? -1.0f : 1.0f;
    }
    s_cfg.lift_max_turns = clampf(s_cfg.lift_max_turns, 0.5f, 50.0f);
    s_cfg.lift_speed = clampf(s_cfg.lift_speed, 0.05f, 5.0f);
    s_cfg.lift_jog_speed = clampf(s_cfg.lift_jog_speed, 0.02f, 2.0f);
    s_cfg.lift_kp = clampf(s_cfg.lift_kp, 0.1f, 50.0f);
    s_cfg.lift_ki = clampf(s_cfg.lift_ki, 0.0f, 20.0f);
    s_cfg.lift_kd = clampf(s_cfg.lift_kd, 0.10f, 5.0f);
    s_cfg.lift_arrive_tol = clampf(s_cfg.lift_arrive_tol, 0.005f, 0.50f);
    s_cfg.lift_settle_s = clampf(s_cfg.lift_settle_s, 0.0f, 5.0f);
    s_cfg.lift_sync_warn = clampf(s_cfg.lift_sync_warn, 0.02f, 2.0f);
    s_cfg.lift_progress_diff = clampf(s_cfg.lift_progress_diff, 0.02f, 1.0f);
    s_cfg.lift_load_diff = clampf(s_cfg.lift_load_diff, 0.10f, 50.0f);
    s_cfg.lift_load_frac = clampf(s_cfg.lift_load_frac, 0.10f, 1.0f);
    s_cfg.lift_temp_limit = clampf(s_cfg.lift_temp_limit, 40.0f, 150.0f);
    s_cfg.lift_hold_timeout = clampf(s_cfg.lift_hold_timeout, 5.0f, 3600.0f);
    s_cfg.lift_stall_timeout = clampf(s_cfg.lift_stall_timeout, 0.3f, 30.0f);
    s_cfg.lift_phase_timeout = clampf(s_cfg.lift_phase_timeout, 1.0f, 120.0f);
    s_cfg.small_radius = clampf(s_cfg.small_radius, 0.005f, 0.20f);
    s_cfg.small_speed = clampf(s_cfg.small_speed, 0.01f, 2.0f);
    s_cfg.small_max_rads = clampf(s_cfg.small_max_rads, 0.5f, 100.0f);
    s_cfg.small_kd = clampf(s_cfg.small_kd, 0.05f, 5.0f);
    s_cfg.small_diff_warn = clampf(s_cfg.small_diff_warn, 0.005f, 1.0f);
    s_cfg.small_cur_warn = clampf(s_cfg.small_cur_warn, 0.1f, 50.0f);
    s_cfg.creep_time = clampf(s_cfg.creep_time, 0.0f, 10.0f);
    s_cfg.creep_vx = clampf(s_cfg.creep_vx, -1.0f, 1.0f);
    s_cfg.advance_time = clampf(s_cfg.advance_time, 0.1f, 30.0f);
    s_cfg.drive_timeout = clampf(s_cfg.drive_timeout, 0.05f, 10.0f);
}

static void chassis_apply_cfg_defaults(void)
{
    s_creep_time = s_cfg.creep_time;
    s_creep_vx = s_cfg.creep_vx;
    s_advance_time = s_cfg.advance_time;
}

static void chassis_load_cfg(void)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READONLY, &h) != ESP_OK) return;
    ch_cfg_t buf;
    size_t len = sizeof(buf);
    esp_err_t err = nvs_get_blob(h, "cfg", &buf, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(buf) || buf.magic != CH_CFG_MAGIC ||
        buf.version != CH_CFG_VERSION || buf.size != (uint16_t)sizeof(buf)) {
        return;
    }
    s_cfg = buf;
    chassis_cfg_sanitize();
    chassis_apply_cfg_defaults();
    ESP_LOGI(TAG, "从 NVS 读取底盘参数: 轮半径 %.3f 抬升增益 %.2f/%.2f/%.2f 最大圈数 %.1f",
             (double)s_cfg.omni_radius, (double)s_cfg.lift_kp, (double)s_cfg.lift_ki,
             (double)s_cfg.lift_kd, (double)s_cfg.lift_max_turns);
}

static void chassis_save_cfg(bool verbose)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READWRITE, &h) != ESP_OK) {
        if (verbose) printf("保存参数失败: 打不开 NVS 命名空间 chassis\n");
        return;
    }
    s_cfg.magic = CH_CFG_MAGIC;
    s_cfg.version = CH_CFG_VERSION;
    s_cfg.size = (uint16_t)sizeof(ch_cfg_t);
    esp_err_t err = nvs_set_blob(h, "cfg", &s_cfg, sizeof(s_cfg));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "底盘参数已保存 NVS");
        if (verbose) printf("底盘参数已保存 NVS(%u 字节)\n", (unsigned)sizeof(s_cfg));
    } else {
        ESP_LOGW(TAG, "保存底盘参数失败: %s", esp_err_to_name(err));
        if (verbose) printf("保存参数失败: %s\n", esp_err_to_name(err));
    }
}

/* 参数名 -> 值指针/范围; 用于 chassis cfg set/list/help */
static bool cfg_get_float(const char *key, float *out)
{
    struct { const char *k; float *p; } tab[] = {
        {"omni.radius", &s_cfg.omni_radius}, {"omni.half_l", &s_cfg.omni_half_l},
        {"omni.half_w", &s_cfg.omni_half_w}, {"omni.max_vx", &s_cfg.omni_max_vx},
        {"omni.max_vy", &s_cfg.omni_max_vy}, {"omni.max_w", &s_cfg.omni_max_w},
        {"omni.max_wheel", &s_cfg.omni_max_wheel}, {"omni.accel", &s_cfg.omni_accel},
        {"lift.max_turns", &s_cfg.lift_max_turns}, {"lift.speed", &s_cfg.lift_speed},
        {"lift.jog_speed", &s_cfg.lift_jog_speed}, {"lift.kp", &s_cfg.lift_kp},
        {"lift.ki", &s_cfg.lift_ki}, {"lift.kd", &s_cfg.lift_kd},
        {"lift.arrive_tol", &s_cfg.lift_arrive_tol}, {"lift.settle_s", &s_cfg.lift_settle_s},
        {"lift.sync_warn", &s_cfg.lift_sync_warn},
        {"alarms.progress_diff", &s_cfg.lift_progress_diff},
        {"alarms.lift_load_diff", &s_cfg.lift_load_diff},
        {"lift.load_frac", &s_cfg.lift_load_frac},
        {"alarms.lift_temp", &s_cfg.lift_temp_limit},
        {"alarms.hold_timeout", &s_cfg.lift_hold_timeout},
        {"lift.stall_timeout", &s_cfg.lift_stall_timeout},
        {"lift.phase_timeout", &s_cfg.lift_phase_timeout},
        {"small.radius", &s_cfg.small_radius}, {"stair.speed", &s_cfg.small_speed},
        {"small.max_rads", &s_cfg.small_max_rads}, {"small.kd", &s_cfg.small_kd},
        {"alarms.small_diff", &s_cfg.small_diff_warn},
        {"alarms.small_current", &s_cfg.small_cur_warn},
        {"stair.creep_time", &s_cfg.creep_time}, {"stair.creep_vx", &s_cfg.creep_vx},
        {"stair.advance_time", &s_cfg.advance_time},
        {"drive.timeout", &s_cfg.drive_timeout},
    };
    for (size_t i = 0; i < sizeof(tab) / sizeof(tab[0]); i++) {
        if (strcmp(tab[i].k, key) == 0) {
            *out = *tab[i].p;
            return true;
        }
    }
    return false;
}

static bool cfg_set_float(const char *key, float v)
{
    struct { const char *k; float *p; } tab[] = {
        {"omni.radius", &s_cfg.omni_radius}, {"omni.half_l", &s_cfg.omni_half_l},
        {"omni.half_w", &s_cfg.omni_half_w}, {"omni.max_vx", &s_cfg.omni_max_vx},
        {"omni.max_vy", &s_cfg.omni_max_vy}, {"omni.max_w", &s_cfg.omni_max_w},
        {"omni.max_wheel", &s_cfg.omni_max_wheel}, {"omni.accel", &s_cfg.omni_accel},
        {"lift.max_turns", &s_cfg.lift_max_turns}, {"lift.speed", &s_cfg.lift_speed},
        {"lift.jog_speed", &s_cfg.lift_jog_speed}, {"lift.kp", &s_cfg.lift_kp},
        {"lift.ki", &s_cfg.lift_ki}, {"lift.kd", &s_cfg.lift_kd},
        {"lift.arrive_tol", &s_cfg.lift_arrive_tol}, {"lift.settle_s", &s_cfg.lift_settle_s},
        {"lift.sync_warn", &s_cfg.lift_sync_warn},
        {"alarms.progress_diff", &s_cfg.lift_progress_diff},
        {"alarms.lift_load_diff", &s_cfg.lift_load_diff},
        {"lift.load_frac", &s_cfg.lift_load_frac},
        {"alarms.lift_temp", &s_cfg.lift_temp_limit},
        {"alarms.hold_timeout", &s_cfg.lift_hold_timeout},
        {"lift.stall_timeout", &s_cfg.lift_stall_timeout},
        {"lift.phase_timeout", &s_cfg.lift_phase_timeout},
        {"small.radius", &s_cfg.small_radius}, {"stair.speed", &s_cfg.small_speed},
        {"small.max_rads", &s_cfg.small_max_rads}, {"small.kd", &s_cfg.small_kd},
        {"alarms.small_diff", &s_cfg.small_diff_warn},
        {"alarms.small_current", &s_cfg.small_cur_warn},
        {"stair.creep_time", &s_cfg.creep_time}, {"stair.creep_vx", &s_cfg.creep_vx},
        {"stair.advance_time", &s_cfg.advance_time},
        {"drive.timeout", &s_cfg.drive_timeout},
    };
    for (size_t i = 0; i < sizeof(tab) / sizeof(tab[0]); i++) {
        if (strcmp(tab[i].k, key) == 0) {
            *tab[i].p = v;
            return true;
        }
    }
    return false;
}

static void chassis_print_cfg(void)
{
    printf("CFG,omni.radius,%.4f\n", (double)s_cfg.omni_radius);
    printf("CFG,omni.half_l,%.4f\n", (double)s_cfg.omni_half_l);
    printf("CFG,omni.half_w,%.4f\n", (double)s_cfg.omni_half_w);
    printf("CFG,omni.max_vx,%.3f\n", (double)s_cfg.omni_max_vx);
    printf("CFG,omni.max_vy,%.3f\n", (double)s_cfg.omni_max_vy);
    printf("CFG,omni.max_w,%.3f\n", (double)s_cfg.omni_max_w);
    printf("CFG,omni.max_wheel,%.3f\n", (double)s_cfg.omni_max_wheel);
    printf("CFG,omni.accel,%.3f\n", (double)s_cfg.omni_accel);
    printf("CFG,omni.dir,%.0f,%.0f,%.0f,%.0f\n",
           (double)s_cfg.omni_dir[0], (double)s_cfg.omni_dir[1],
           (double)s_cfg.omni_dir[2], (double)s_cfg.omni_dir[3]);
    printf("CFG,lift.max_turns,%.3f\n", (double)s_cfg.lift_max_turns);
    printf("CFG,lift.speed,%.3f\n", (double)s_cfg.lift_speed);
    printf("CFG,lift.jog_speed,%.3f\n", (double)s_cfg.lift_jog_speed);
    printf("CFG,lift.kp,%.3f\n", (double)s_cfg.lift_kp);
    printf("CFG,lift.ki,%.3f\n", (double)s_cfg.lift_ki);
    printf("CFG,lift.kd,%.3f\n", (double)s_cfg.lift_kd);
    printf("CFG,lift.arrive_tol,%.3f\n", (double)s_cfg.lift_arrive_tol);
    printf("CFG,lift.settle_s,%.3f\n", (double)s_cfg.lift_settle_s);
    printf("CFG,lift.sync_warn,%.3f\n", (double)s_cfg.lift_sync_warn);
    printf("CFG,alarms.progress_diff,%.3f\n", (double)s_cfg.lift_progress_diff);
    printf("CFG,alarms.lift_load_diff,%.3f\n", (double)s_cfg.lift_load_diff);
    printf("CFG,lift.load_frac,%.3f\n", (double)s_cfg.lift_load_frac);
    printf("CFG,alarms.lift_temp,%.1f\n", (double)s_cfg.lift_temp_limit);
    printf("CFG,alarms.hold_timeout,%.1f\n", (double)s_cfg.lift_hold_timeout);
    printf("CFG,lift.stall_timeout,%.2f\n", (double)s_cfg.lift_stall_timeout);
    printf("CFG,lift.phase_timeout,%.2f\n", (double)s_cfg.lift_phase_timeout);
    printf("CFG,small.radius,%.4f\n", (double)s_cfg.small_radius);
    printf("CFG,stair.speed,%.3f\n", (double)s_cfg.small_speed);
    printf("CFG,small.max_rads,%.3f\n", (double)s_cfg.small_max_rads);
    printf("CFG,small.kd,%.3f\n", (double)s_cfg.small_kd);
    printf("CFG,alarms.small_diff,%.3f\n", (double)s_cfg.small_diff_warn);
    printf("CFG,alarms.small_current,%.3f\n", (double)s_cfg.small_cur_warn);
    printf("CFG,stair.creep_time,%.3f\n", (double)s_cfg.creep_time);
    printf("CFG,stair.creep_vx,%.3f\n", (double)s_cfg.creep_vx);
    printf("CFG,stair.advance_time,%.3f\n", (double)s_cfg.advance_time);
    printf("CFG,drive.timeout,%.3f\n", (double)s_cfg.drive_timeout);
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
        s_lift_torque[i] = m.torque;
        s_lift_fb_err[i] = m.fb_err;
        s_lift_temp[i] = (float)(m.t_mos > m.t_rotor ? m.t_mos : m.t_rotor);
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
    float vx = clampf(vx_n, -1.0f, 1.0f) * s_cfg.omni_max_vx;
    float vy = clampf(vy_n, -1.0f, 1.0f) * s_cfg.omni_max_vy;
    float wz = clampf(w_n, -1.0f, 1.0f) * s_cfg.omni_max_w;
    // 占位逆解: 按四角全向轮常规布局(左前/右前/左后/右后).
    // 上实车必须按真实安装角, 滚子方向与正反装向重新标定!
    const float k = (s_cfg.omni_half_l + s_cfg.omni_half_w) * 0.70710678f;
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
    float max_step = s_cfg.omni_accel * dt;
    for (int i = 0; i < 4; i++) {
        // 单轮最大线速度限幅(独立于逆解结果, 防止转弯/横移叠加超速)
        target[i] = clampf(target[i], -s_cfg.omni_max_wheel, s_cfg.omni_max_wheel);
        float err = target[i] - s_wheel_cmd_mps[i];
        float step = clampf(err, -max_step, max_step);
        s_wheel_cmd_mps[i] += step;
        float rad_s = (s_wheel_cmd_mps[i] / s_cfg.omni_radius) * s_cfg.omni_dir[i];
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
                                   -s_cfg.lift_jog_speed, s_cfg.lift_jog_speed);
                // 手动 jog 软限位: 到 0 或最大圈数后禁止继续向外收/放
                if ((s_lift_turns[i] <= 0.0f && v_turns_s < 0.0f) ||
                    (s_lift_turns[i] >= s_cfg.lift_max_turns && v_turns_s > 0.0f)) {
                    v_turns_s = 0.0f;
                }
                s_lift_target_valid[i] = false;
                s_lift_integral[i] = 0.0f;
            } else if (s_lift_target_valid[i]) {
                // 该轴没有 jog, 走位置伺服
                float err = s_lift_target[i] - s_lift_turns[i];
                s_lift_integral[i] = clampf(s_lift_integral[i] + err * dt, -4.0f, 4.0f);
                v_turns_s = s_cfg.lift_kp * err + s_cfg.lift_ki * s_lift_integral[i];
                v_turns_s = clampf(v_turns_s, -s_cfg.lift_speed, s_cfg.lift_speed);
            }
        } else if (s_lift_target_valid[i]) {
            float err = s_lift_target[i] - s_lift_turns[i];
            if (fabsf(err) < 0.01f) {
                // 接近目标时清积分, 避免过冲
                s_lift_integral[i] *= 0.98f;
            } else {
                s_lift_integral[i] = clampf(s_lift_integral[i] + err * dt, -4.0f, 4.0f);
            }
            v_turns_s = s_cfg.lift_kp * err + s_cfg.lift_ki * s_lift_integral[i];
            v_turns_s = clampf(v_turns_s, -s_cfg.lift_speed, s_cfg.lift_speed);
            // 软限位: 不允许目标或运动方向把累计圈数推出 [0, max]
            if ((s_lift_turns[i] <= 0.0f && v_turns_s < 0.0f) ||
                (s_lift_turns[i] >= s_cfg.lift_max_turns && v_turns_s > 0.0f)) {
                v_turns_s = 0.0f;
            }
        }
        // 抬升轴: MIT 模式, kp=0 + kd, 用外环算出的 v_des 做速度伺服
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i),
                                      0.0f, v_turns_s * TWO_PI, 0.0f, s_cfg.lift_kd, 0.0f);
    }
}

static bool lift_at_target(void)
{
    if (!s_lift_target_valid[0] || !s_lift_target_valid[1]) return false;
    return fabsf(s_lift_turns[0] - s_lift_target[0]) <= s_cfg.lift_arrive_tol &&
           fabsf(s_lift_turns[1] - s_lift_target[1]) <= s_cfg.lift_arrive_tol;
}

/* ============================== 小轮 ================================= */
static bool small_set_speed(float left_mps, float right_mps)
{
    float mps[2] = {left_mps, right_mps};
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        float rad_s = clampf(mps[i] / s_cfg.small_radius,
                             -s_cfg.small_max_rads, s_cfg.small_max_rads);
        s_small_speed_mps[i] = mps[i];
        // 小轮: MIT 模式, kp=0 + kd, 直接给 v_des
        ok &= dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                      0.0f, rad_s, 0.0f, s_cfg.small_kd, 0.0f);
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
           s_mode == CH_MODE_STAIR || s_lift_jog_active || s_bench_active ||
           s_paused;
}

static void small_stop_and_disable(void)
{
    s_small_active = false;
    char msg[128];
    if (dm_link_get_axis_count() >= CHASSIS_REQUIRED_AXES) {
        (void)dm_link_disable_mask(CHASSIS_SMALL_MASK, msg, sizeof(msg));
    }
}

/* ---- 台架单轴点动收尾: 目标清零 + 清状态(停止/其它运动命令入口都要调用) ---- */
static uint8_t bench_axis_of(int idx)
{
    if (idx < 4) return (uint8_t)(CHASSIS_AXIS_OMNI_LF + idx);
    if (idx < 6) return (uint8_t)(CHASSIS_AXIS_LIFT_F + (idx - 4));
    return (uint8_t)(CHASSIS_AXIS_SMALL_L + (idx - 6));
}

static void bench_clear(void)
{
    if (s_bench_idx >= 0 && s_bench_idx < 8) {
        uint8_t axis = bench_axis_of(s_bench_idx);
        // 速度模式给 v_des=0; MIT 给 kp=0 kd=0 tff=0 → 输出力矩 0, 不再保持上次速度
        (void)dm_link_set_target_axis(axis, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    s_bench_active = false;
    s_bench_idx = -1;
    s_bench_rad_s = 0.0f;
}

/* ---- 阶段起点快照(进度差/卡住/超时检测用) ---- */
static void lift_mark_phase_start(void)
{
    for (int i = 0; i < 2; i++) {
        s_lift_seg_start[i] = s_lift_turns[i];
        s_lift_err_ref[i] = fabsf(s_lift_target[i] - s_lift_turns[i]);
        s_lift_stall_t[i] = 0.0f;
        s_sat_t[i] = 0.0f;
    }
    s_stair_phase_t = 0.0f;
    s_load_diff_t = 0.0f;
}

static void stair_hold_current(void)
{
    // 抬升目标改为当前位置, 继续伺服保持
    for (int i = 0; i < 2; i++) {
        s_lift_target[i] = s_lift_turns[i];
        s_lift_target_valid[i] = true;
    }
    s_lift_jog_active = false;
    s_lift_integral[0] = 0.0f;
    s_lift_integral[1] = 0.0f;
}

static bool stair_do_pause(const char *reason)
{
    if (s_mode != CH_MODE_STAIR) return false;
    if (s_paused) return true;
    if (s_stair_state != CH_STAIR_FRONT_STEP && s_stair_state != CH_STAIR_CREEP &&
        s_stair_state != CH_STAIR_LIFTING && s_stair_state != CH_STAIR_ADVANCING &&
        s_stair_state != CH_STAIR_LANDING) {
        return false;
    }
    s_paused = true;
    s_pause_state = s_stair_state;
    snprintf(s_pause_reason, sizeof(s_pause_reason), "%s",
             (reason && *reason) ? reason : "手动");
    if (s_stair_state == CH_STAIR_ADVANCING) {
        // 停小轮, 保持抬升(目标=当前)
        for (int i = 0; i < 2; i++) {
            dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                    0.0f, 0.0f, 0.0f, s_cfg.small_kd, 0.0f);
        }
        s_small_active = false;
    } else if (s_stair_state == CH_STAIR_CREEP) {
        // 全向轮停车(斜坡到 0), 抬升保持当前(前杆还搭在台阶上)
        s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
    }
    stair_hold_current();
    ESP_LOGW(TAG, "台阶流程已暂停(原状态 %s, 原因: %s)",
             stair_state_name(s_pause_state), s_pause_reason);
    return true;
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
    lift_mark_phase_start();
    for (int i = 0; i < 2; i++) {
        dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                0.0f, 0.0f, 0.0f, s_cfg.small_kd, 0.0f);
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

/* ============================ 安全监测 ================================= */
static void chassis_fault_pause(const char *reason)
{
    if (stair_do_pause(reason)) {
        ESP_LOGE(TAG, "安全保护触发: %s; 已暂停并保持当前高度(检查后 chassis stair resume/stop)", reason);
    }
}

static void chassis_safety_monitor(float dt)
{
    uint32_t alarms = 0;
    bool active_stair = (s_mode == CH_MODE_STAIR) && !s_paused;
    bool in_lift_phase = active_stair &&
        (s_stair_state == CH_STAIR_LIFTING || s_stair_state == CH_STAIR_LANDING);

    // 1) 抬升温度: 超阈值直接告警; 流程中触发暂停保持
    if (s_lift_temp[0] >= s_cfg.lift_temp_limit ||
        s_lift_temp[1] >= s_cfg.lift_temp_limit) {
        alarms |= CH_ALARM_TEMP;
        if (active_stair) {
            chassis_fault_pause("抬升过温");
            active_stair = false;
            in_lift_phase = false;
        }
    }

    // 2) 单轴力矩饱和 / 3) 前后负载差
    float load_diff = fabsf(s_lift_torque[0] - s_lift_torque[1]);
    if (load_diff > s_cfg.lift_load_diff) alarms |= CH_ALARM_LOAD_DIFF;
    for (int i = 0; i < 2; i++) {
        dm_motor_t m;
        dm_link_get_status_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i), &m);
        bool sat = (m.t_max > 0.0f) &&
                   (fabsf(s_lift_torque[i]) > s_cfg.lift_load_frac * m.t_max);
        if (sat) {
            s_sat_t[i] += dt;
            if (s_sat_t[i] >= 0.25f) alarms |= CH_ALARM_SAT;
        } else {
            s_sat_t[i] = 0.0f;
        }
    }
    if (in_lift_phase) {
        if (alarms & CH_ALARM_SAT) {
            chassis_fault_pause("单轴力矩饱和");
            in_lift_phase = false;
        } else if (load_diff > s_cfg.lift_load_diff) {
            s_load_diff_t += dt;
            if (s_load_diff_t >= 0.4f) {
                chassis_fault_pause("前后负载差过大");
                in_lift_phase = false;
            }
        } else {
            s_load_diff_t = 0.0f;
        }
    }

    // 4) 前后进度差 + 5) 抬升卡住 + 6) 阶段超时
    if (active_stair &&
        (s_stair_state == CH_STAIR_FRONT_STEP || s_stair_state == CH_STAIR_LIFTING ||
         s_stair_state == CH_STAIR_LANDING)) {
        s_stair_phase_t += dt;
        if (s_stair_state == CH_STAIR_LIFTING || s_stair_state == CH_STAIR_LANDING) {
            float prog[2];
            for (int i = 0; i < 2; i++) {
                float den = s_lift_target[i] - s_lift_seg_start[i];
                if (fabsf(den) < 0.05f) {
                    prog[i] = 1.0f;
                } else {
                    prog[i] = clampf((s_lift_turns[i] - s_lift_seg_start[i]) / den,
                                     0.0f, 1.0f);
                }
            }
            float pdiff = fabsf(prog[0] - prog[1]);
            if (pdiff > s_cfg.lift_progress_diff) {
                alarms |= CH_ALARM_PROGRESS;
                if (s_stair_phase_t > 0.3f) {
                    s_prog_diff_t += dt;
                    if (s_prog_diff_t >= 0.2f) {
                        chassis_fault_pause("前后抬升进度差过大");
                        active_stair = false;
                    }
                }
            } else {
                s_prog_diff_t = 0.0f;
            }
        }
        // 卡住检测: 未到位且误差长时间不减小
        int i0 = 0, i1 = 1;
        if (s_stair_state == CH_STAIR_FRONT_STEP) i1 = 0;
        for (int i = i0; i <= i1; i++) {
            if (!s_lift_target_valid[i]) continue;
            float err = fabsf(s_lift_target[i] - s_lift_turns[i]);
            if (err <= s_cfg.lift_arrive_tol) {
                s_lift_err_ref[i] = 0.0f;
                s_lift_stall_t[i] = 0.0f;
                continue;
            }
            if (err < s_lift_err_ref[i] - 0.01f || s_lift_err_ref[i] <= 0.0f) {
                s_lift_err_ref[i] = err;
                s_lift_stall_t[i] = 0.0f;
            } else {
                s_lift_stall_t[i] += dt;
                if (s_lift_stall_t[i] >= s_cfg.lift_stall_timeout) {
                    alarms |= CH_ALARM_STALL;
                    chassis_fault_pause("抬升卡住无进展");
                    active_stair = false;
                    break;
                }
            }
        }
        if (active_stair && s_stair_phase_t >= s_cfg.lift_phase_timeout) {
            alarms |= CH_ALARM_PHASE_TO;
            chassis_fault_pause("阶段超时");
            active_stair = false;
        }
    }

    // 7) 手动/暂停悬空保持超时(仅告警, 不自动落地)
    if (s_lift_servo_active && !s_lift_jog_active &&
        (s_lift_turns[0] > 0.2f || s_lift_turns[1] > 0.2f)) {
        s_lift_hold_t += dt;
        if (s_lift_hold_t >= s_cfg.lift_hold_timeout) alarms |= CH_ALARM_HOLD;
    } else {
        s_lift_hold_t = 0.0f;
    }

    uint32_t newly = alarms & ~s_alarm_mask;
    s_alarm_mask = alarms;
    if (newly) {
        ESP_LOGW(TAG, "底盘告警: mask=0x%02lx (温度=%s 保持超时=%s 负载差=%s 进度差=%s "
                 "卡住=%s 阶段超时=%s 力矩饱和=%s)",
                 (unsigned long)alarms,
                 (alarms & CH_ALARM_TEMP) ? "YES" : "-",
                 (alarms & CH_ALARM_HOLD) ? "YES" : "-",
                 (alarms & CH_ALARM_LOAD_DIFF) ? "YES" : "-",
                 (alarms & CH_ALARM_PROGRESS) ? "YES" : "-",
                 (alarms & CH_ALARM_STALL) ? "YES" : "-",
                 (alarms & CH_ALARM_PHASE_TO) ? "YES" : "-",
                 (alarms & CH_ALARM_SAT) ? "YES" : "-");
    }
    s_last_printed_alarm = alarms;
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
        s_bench_idx = -1;
        s_paused = false;
        s_lift_target_valid[0] = s_lift_target_valid[1] = false;
        s_alarm_mask = 0;
        s_lift_hold_t = 0.0f;
        for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
        return;
    }

    // 行驶失联保护: 超过 drive.timeout 没有新的 chassis drive 指令 → 自动减速停车
    if (s_drive_enabled && s_mode == CH_MODE_DRIVE && s_cfg.drive_timeout > 0.0f) {
        bool nonzero = fabsf(s_drive_cmd[0]) > 1e-3f || fabsf(s_drive_cmd[1]) > 1e-3f ||
                       fabsf(s_drive_cmd[2]) > 1e-3f;
        int64_t age_us = esp_timer_get_time() - s_drive_last_us;
        if (nonzero && age_us > (int64_t)(s_cfg.drive_timeout * 1e6f)) {
            s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
            if (!s_drive_timeout_warned) {
                ESP_LOGW(TAG, "行驶指令超时(%.2fs 未刷新): 自动减速停车",
                         (double)s_cfg.drive_timeout);
                s_drive_timeout_warned = true;
            }
        }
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
                lift_mark_phase_start();
                ESP_LOGI(TAG, "全向轮前移到位(%.2fs): 前后电机同时收线抬底盘到 H_UP(前%.2f/后%.2f圈), 全向轮失能",
                         (double)s_creep_t, (double)s_hup_turns[0], (double)s_hup_turns[1]);
            }
            break;
        case CH_STAIR_LIFTING:
            if (lift_at_target()) {
                s_settle_t += dt;
                if (s_settle_t >= s_cfg.lift_settle_s) {
                    s_settle_t = 0.0f;
                    s_advance_t = 0.0f;
                    s_stair_state = CH_STAIR_ADVANCING;
                    if (!small_set_speed(s_cfg.small_speed + s_small_trim[0],
                                         s_cfg.small_speed + s_small_trim[1])) {
                        ESP_LOGE(TAG, "小轮速度下发失败, 转 LANDING");
                        stair_enter_landing("小轮目标下发失败");
                    } else {
                        ESP_LOGI(TAG, "抬升到位并稳定 %.1fs: 小轮使能前进(自动 %.1fs 后落地)",
                                 (double)s_cfg.lift_settle_s, (double)s_advance_time);
                    }
                }
            }
            break;
        case CH_STAIR_ADVANCING:
            s_advance_t += dt;
            // 保持/更新小轮速度(允许中途改 trim 立即生效)
            (void)small_set_speed(s_cfg.small_speed + s_small_trim[0],
                                  s_cfg.small_speed + s_small_trim[1]);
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
            int i = idx - 4;
            float v_rad = s_bench_rad_s;
            // 台架点动抬升轴也遵守 [0, max_turns] 软限位
            if ((s_lift_turns[i] <= 0.0f && v_rad < 0.0f) ||
                (s_lift_turns[i] >= s_cfg.lift_max_turns && v_rad > 0.0f)) {
                v_rad = 0.0f;
            }
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i),
                                          0.0f, v_rad, 0.0f, s_cfg.lift_kd, 0.0f);
        } else {
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + (idx - 6)),
                                          0.0f, s_bench_rad_s, 0.0f, s_cfg.small_kd, 0.0f);
        }
    }

    // 安全监测(温度/饱和/负载差/进度差/卡住/超时/悬空保持)
    chassis_safety_monitor(dt);

    // 抬升到位日志
    for (int i = 0; i < 2; i++) {
        if (s_lift_target_valid[i]) {
            bool at = fabsf(s_lift_turns[i] - s_lift_target[i]) <= s_cfg.lift_arrive_tol;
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
    chassis_load_cfg();
    chassis_apply_cfg_defaults();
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
    if (s_h_fstep_valid) {
        printf("      H_FSTEP: 前 %.2f 圈\n", (double)s_h_fstep);
    } else {
        printf("      H_FSTEP: 未示教\n");
    }
    printf("      伺服=%s jog=%s 小轮=%s\n",
           s_lift_servo_active ? "ON" : "OFF",
           s_lift_jog_active ? "ON" : "OFF",
           s_small_active ? "ON" : "OFF");
}

/* 机器可读状态行(APP 解析用; 逗号分隔 key=value, 新字段只追加) */
static void print_chs_line(void)
{
    const char *mode = s_mode == CH_MODE_IDLE ? "IDLE" :
                       (s_mode == CH_MODE_DRIVE ? "DRIVE" : "STAIR");
    printf("CHS,mode=%s,stair=%s,paused=%d,reason=%s,drive=%d,small=%d,estop=%d,"
           "bench=%d,bench_v=%.3f,servo=%d,jog=%d,alarm=%lu,"
           "front=%.3f,rear=%.3f,tf=%d,tr=%d,target_f=%.3f,target_r=%.3f,"
           "hup=%d,hup_f=%.3f,hup_r=%.3f,fstep=%d,fstep_v=%.3f,"
           "hold_t=%.1f,t0=%.1f,t1=%.1f,tq0=%.3f,tq1=%.3f\n",
           mode, stair_state_name(s_stair_state), s_paused ? 1 : 0,
           (s_paused && s_pause_reason[0]) ? s_pause_reason : "-",
           s_drive_enabled ? 1 : 0, s_small_active ? 1 : 0,
           dm_link_is_estopped() ? 1 : 0,
           s_bench_active ? s_bench_idx : -1, (double)s_bench_rad_s,
           s_lift_servo_active ? 1 : 0, s_lift_jog_active ? 1 : 0,
           (unsigned long)s_alarm_mask,
           (double)s_lift_turns[0], (double)s_lift_turns[1],
           s_lift_target_valid[0] ? 1 : 0, s_lift_target_valid[1] ? 1 : 0,
           s_lift_target_valid[0] ? (double)s_lift_target[0] : 0.0,
           s_lift_target_valid[1] ? (double)s_lift_target[1] : 0.0,
           s_hup_valid ? 1 : 0, (double)s_hup_turns[0], (double)s_hup_turns[1],
           s_h_fstep_valid ? 1 : 0, (double)s_h_fstep,
           (double)s_lift_hold_t, (double)s_lift_temp[0], (double)s_lift_temp[1],
           (double)s_lift_torque[0], (double)s_lift_torque[1]);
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

/* 固件侧上台阶前置检查(不能只靠 APP): 在 H0 / 8 轴在线+量程+无故障+发送健康 / 温度正常 */
static bool chassis_stair_preflight(char *msg, size_t msg_len)
{
    update_lift_feedback();
    if (fabsf(s_lift_turns[0]) > 0.15f || fabsf(s_lift_turns[1]) > 0.15f) {
        snprintf(msg, msg_len,
                 "拒绝: 抬升不在 H0(当前 前%+.2f/后%+.2f 圈), 先 chassis lift goto 0 0",
                 (double)s_lift_turns[0], (double)s_lift_turns[1]);
        return false;
    }
    for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
        if (!(CHASSIS_ALL_MASK & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online) {
            snprintf(msg, msg_len, "拒绝: 轴%u 离线(TIMEOUT/未上电), 检查 CAN/供电/ID",
                     (unsigned)axis);
            return false;
        }
        if (!m.ranges_ok) {
            snprintf(msg, msg_len, "拒绝: 轴%u 量程/控制模式未确认", (unsigned)axis);
            return false;
        }
        if (m.fb_err >= 5) {
            snprintf(msg, msg_len, "拒绝: 轴%u 故障码 %u, 先排查/清故障",
                     (unsigned)axis, (unsigned)m.fb_err);
            return false;
        }
        if (!dm_link_tx_healthy(axis)) {
            snprintf(msg, msg_len, "拒绝: 轴%u 控制帧连续发送失败", (unsigned)axis);
            return false;
        }
    }
    if (s_lift_temp[0] >= s_cfg.lift_temp_limit ||
        s_lift_temp[1] >= s_cfg.lift_temp_limit) {
        snprintf(msg, msg_len, "拒绝: 抬升温过高(前%.0f/后%.0f°C >= %.0f°C)",
                 (double)s_lift_temp[0], (double)s_lift_temp[1],
                 (double)s_cfg.lift_temp_limit);
        return false;
    }
    return true;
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
    if (!chassis_stair_preflight(msg, sizeof(msg))) {
        printf("%s\n", msg);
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
    bench_clear();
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
    s_pause_reason[0] = '\0';
    s_advance_time = advance_time;
    s_creep_time = creep_time;
    s_creep_vx = creep_vx;
    s_advance_t = 0.0f;
    s_creep_t = 0.0f;
    s_settle_t = 0.0f;
    lift_mark_phase_start();
    s_prog_diff_t = 0.0f;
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
            printf("已经处于暂停(%s)\n", s_pause_reason[0] ? s_pause_reason : "手动");
            return 0;
        }
        if (!stair_do_pause("手动")) {
            printf("当前状态 %s 无需暂停\n", stair_state_name(s_stair_state));
            return 0;
        }
        printf("已暂停: 小轮停, 抬升保持当前圈数(原因: %s)\n", s_pause_reason);
        return 0;
    }
    if (!s_paused) {
        printf("当前未暂停\n");
        return 0;
    }
    s_paused = false;
    s_pause_reason[0] = '\0';
    s_prog_diff_t = 0.0f;
    // 按暂停前的状态恢复目标
    if (s_pause_state == CH_STAIR_FRONT_STEP) {
        s_lift_target[0] = s_h_fstep;
        s_lift_target[1] = 0.0f;
        lift_mark_phase_start();
    } else if (s_pause_state == CH_STAIR_CREEP) {
        // CREEP 状态会在下一 tick 重新写 drive_cmd
    } else if (s_pause_state == CH_STAIR_LIFTING) {
        s_lift_target[0] = s_hup_turns[0];
        s_lift_target[1] = s_hup_turns[1];
        s_settle_t = 0.0f;
        lift_mark_phase_start();
    } else if (s_pause_state == CH_STAIR_ADVANCING) {
        if (!small_set_speed(s_cfg.small_speed + s_small_trim[0],
                             s_cfg.small_speed + s_small_trim[1])) {
            printf("恢复小轮速度失败\n");
        }
    } else if (s_pause_state == CH_STAIR_LANDING) {
        s_lift_target[0] = 0.0f;
        s_lift_target[1] = 0.0f;
        lift_mark_phase_start();
    }
    s_lift_integral[0] = s_lift_integral[1] = 0.0f;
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
    s_pause_reason[0] = '\0';
    s_prog_diff_t = 0.0f;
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
           "  cfg [list]                     查看运行时可配参数(CFG,key,value)\n"
           "  cfg set <key> <value>          改参数(如 omni.max_vx 0.5 / omni.dir 1,1,-1,1)\n"
           "  cfg save | reset [save]        保存 NVS / 恢复默认(可选保存)\n"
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
                      strcmp(sub, "lift") == 0 || strcmp(sub, "cfg") == 0);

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
               (double)(s_wheel_cmd_mps[0] / s_cfg.omni_radius * s_cfg.omni_dir[0]),
               (double)(s_wheel_cmd_mps[1] / s_cfg.omni_radius * s_cfg.omni_dir[1]),
               (double)(s_wheel_cmd_mps[2] / s_cfg.omni_radius * s_cfg.omni_dir[2]),
               (double)(s_wheel_cmd_mps[3] / s_cfg.omni_radius * s_cfg.omni_dir[3]));
        printf("  小轮: trim L%+.3f R%+.3f m/s | 自动前进 %.2fs (已 %.2fs)\n",
               (double)s_small_trim[0], (double)s_small_trim[1],
               (double)s_advance_time, (double)s_advance_t);
        if (s_paused) {
            printf("  暂停原因: %s\n", s_pause_reason[0] ? s_pause_reason : "-");
        }
        print_lift_status();
        print_chs_line();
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

    if (strcmp(sub, "cfg") == 0) {
        if (argc < 3 || strcmp(argv[2], "list") == 0) {
            chassis_print_cfg();
            return;
        }
        const char *op = argv[2];
        bool busy = (s_mode == CH_MODE_STAIR) || s_drive_enabled || s_lift_servo_active ||
                    s_bench_active;
        if (strcmp(op, "set") == 0) {
            if (argc != 5) {
                printf("用法: chassis cfg set <key> <value>（omni.dir 用 1,1,-1,1；list 查看 key）\n");
                return;
            }
            if (busy) {
                printf("拒绝: 底盘输出进行中, 先 chassis stop / stair stop\n");
                return;
            }
            if (strcmp(argv[3], "omni.dir") == 0) {
                const char *p = argv[4];
                float d[4];
                bool ok = true;
                for (int i = 0; i < 4; i++) {
                    char *end = NULL;
                    d[i] = strtof(p, &end);
                    if (end == p || !isfinite(d[i])) { ok = false; break; }
                    if (i < 3) {
                        if (*end != ',') { ok = false; break; }
                        p = end + 1;
                    } else if (*end != '\0') {
                        ok = false;
                    }
                }
                if (!ok) {
                    printf("参数非法: omni.dir 需要 4 个逗号分隔的 ±1, 例如 1,1,-1,1\n");
                    return;
                }
                for (int i = 0; i < 4; i++) s_cfg.omni_dir[i] = d[i];
                chassis_cfg_sanitize();
                printf("CFG,omni.dir,%.0f,%.0f,%.0f,%.0f\n",
                       (double)s_cfg.omni_dir[0], (double)s_cfg.omni_dir[1],
                       (double)s_cfg.omni_dir[2], (double)s_cfg.omni_dir[3]);
                return;
            }
            float v;
            if (!parse_float(argv[4], &v)) {
                printf("参数非法: value 必须为有限数字\n");
                return;
            }
            if (!cfg_set_float(argv[3], v)) {
                printf("未知参数: %s（用 chassis cfg list 查看可配 key）\n", argv[3]);
                return;
            }
            chassis_cfg_sanitize();
            chassis_apply_cfg_defaults();
            float got = 0.0f;
            (void)cfg_get_float(argv[3], &got);
            printf("CFG,%s,%.4f（已生效；chassis cfg save 保存 NVS）\n", argv[3], (double)got);
            return;
        }
        if (strcmp(op, "save") == 0) {
            if (busy) {
                printf("拒绝: 底盘输出进行中, 先 chassis stop / stair stop\n");
                return;
            }
            chassis_save_cfg(true);
            return;
        }
        if (strcmp(op, "reset") == 0) {
            if (busy) {
                printf("拒绝: 底盘输出进行中, 先 chassis stop / stair stop\n");
                return;
            }
            chassis_reset_defaults();
            chassis_apply_cfg_defaults();
            printf("底盘参数已恢复默认\n");
            if (argc >= 4 && strcmp(argv[3], "save") == 0) chassis_save_cfg(true);
            return;
        }
        printf("未知 cfg 子命令: %s（list / set / save / reset）\n", op);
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
        bench_clear();
        s_drive_enabled = false;
        s_lift_servo_active = false;
        s_lift_jog_active = false;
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
        bench_clear();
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
            bench_clear();
            printf("单轴台架点动已停止(目标已清零)\n");
            return;
        }
        if (fabsf(rad) > 12.0f) {
            printf("拒绝: 单轴点动 |rad_s| 不能超过 12.0\n");
            return;
        }
        // 切到别的轴之前先把上一台的目标清零
        bench_clear();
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
        float dv[3];
        if (argc != 5 ||
            !parse_float(argv[2], &dv[0]) ||
            !parse_float(argv[3], &dv[1]) ||
            !parse_float(argv[4], &dv[2])) {
            printf("用法: chassis drive <vx> <vy> <w>(归一化 -1..1)\n");
            return;
        }
        if (s_mode == CH_MODE_STAIR) {
            printf("拒绝: 上台阶流程进行中(全向轮悬空互锁)\n");
            return;
        }
        bench_clear();
        s_drive_cmd[0] = clampf(dv[0], -1.0f, 1.0f);
        s_drive_cmd[1] = clampf(dv[1], -1.0f, 1.0f);
        s_drive_cmd[2] = clampf(dv[2], -1.0f, 1.0f);
        s_drive_last_us = esp_timer_get_time();
        s_drive_timeout_warned = false;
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
                s_hup_turns[0] > s_cfg.lift_max_turns ||
                s_hup_turns[1] > s_cfg.lift_max_turns) {
                printf("拒绝: H_UP 圈数必须在 0~%.1f\n", (double)s_cfg.lift_max_turns);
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
            if (fv < 0.0f || fv > s_cfg.lift_max_turns) {
                printf("拒绝: H_FSTEP 必须在 0~%.1f 圈\n", (double)s_cfg.lift_max_turns);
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
            update_lift_feedback();
            float jf = clampf(f, -s_cfg.lift_jog_speed, s_cfg.lift_jog_speed);
            float jr = clampf(r, -s_cfg.lift_jog_speed, s_cfg.lift_jog_speed);
            // 软限位: 已到 0 或最大圈数时禁止继续向外放/收
            if ((s_lift_turns[0] <= 0.0f && jf < 0.0f) ||
                (s_lift_turns[0] >= s_cfg.lift_max_turns && jf > 0.0f)) {
                printf("前抬升已在软限位(%.2f 圈), 忽略该方向\n", (double)s_lift_turns[0]);
                jf = 0.0f;
            }
            if ((s_lift_turns[1] <= 0.0f && jr < 0.0f) ||
                (s_lift_turns[1] >= s_cfg.lift_max_turns && jr > 0.0f)) {
                printf("后抬升已在软限位(%.2f 圈), 忽略该方向\n", (double)s_lift_turns[1]);
                jr = 0.0f;
            }
            if (fabsf(jf) < 1e-4f && fabsf(jr) < 1e-4f && !s_lift_jog_active) {
                return;
            }
            bench_clear();
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            s_lift_servo_active = true;
            s_mode = CH_MODE_IDLE;
            s_lift_jog_active = true;
            s_lift_jog_speed[0] = jf;
            s_lift_jog_speed[1] = jr;
            // 某轴速度 0 时用当前位置做伺服保持
            s_lift_target[0] = s_lift_turns[0];
            s_lift_target[1] = s_lift_turns[1];
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
            printf("抬升 jog: 前 %+.2f 圈/s 后 %+.2f 圈/s(0 0 停止; 软限位 0~%.1f 圈)\n",
                   (double)s_lift_jog_speed[0], (double)s_lift_jog_speed[1],
                   (double)s_cfg.lift_max_turns);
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
            if (f < 0.0f || r < 0.0f || f > s_cfg.lift_max_turns || r > s_cfg.lift_max_turns) {
                printf("拒绝: 目标圈数必须在 0~%.1f\n", (double)s_cfg.lift_max_turns);
                return;
            }
            bench_clear();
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
            bench_clear();
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            s_lift_servo_active = true;
            update_lift_feedback();
            for (int i = 0; i < 2; i++) {
                if (!s_lift_target_valid[i]) s_lift_target[i] = s_lift_turns[i];
            }
            s_lift_target[idx] = clampf(s_lift_target[idx] + delta, 0.0f,
                                        s_cfg.lift_max_turns);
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
    (void)s_lift_fb_err;
    (void)s_last_printed_alarm;
    (void)s_prev_paused;
}

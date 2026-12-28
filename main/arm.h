#pragma once
/*
 * 四轴 MIT 机械臂控制层（默认值占位版本）。
 *
 * 该模块不改变驱动器的模式：所有轴仍使用 MIT 模式1。
 * 关节参数、软限位、初值、kp/kd/t_ff 等实际数据尚未标定，先使用安全占位默认值；
 * 上机前必须按机构修改/标定，并用 mitpos 对每个轴完成写侧零位自检。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "dm_link.h"

#define ARM_JOINT_COUNT 4

typedef struct {
    float soft_min;   // 关节软限位下限 rad
    float soft_max;   // 关节软限位上限 rad
    float home;       // 回零位置 rad（默认 0，未标定前 home_valid=false）
    float kp;         // MIT 位置刚度
    float kd;         // MIT 阻尼
    float t_ff;       // 静态重力/摩擦前馈 N*m（默认 0）
    float max_vel;    // 轨迹最大关节速度 rad/s
    float max_acc;    // 轨迹最大关节加速度 rad/s^2
} arm_joint_cfg_t;

// 默认四轴配置；只使用占位数据，不包含真实机械臂参数。
void arm_load_defaults(void);
// 启动时从 NVS 加载 armcfg；没有配置时使用默认占位值。运动准入始终从关闭开始。
bool arm_init(void);
bool arm_save_config(char *msg, size_t msg_len);
// 修改关节参数（min/max/kp/kd/tff/vmax/amax），要求四轴失能、无组目标。
bool arm_set_joint_param(uint8_t joint, const char *field, float value,
                         char *msg, size_t msg_len);
// 显式运动准入：四轴失能、在线、零位自检通过、当前p_m在默认软限位内，
// 记录当前轴ID并打开运动准入。默认关闭；旧ID/坐标变化会拒绝运行。
bool arm_calibrate(char *msg, size_t msg_len);
bool arm_motion_enabled(void);
// 姿态预设（NVS，最多8个）；保存当前四轴p_m，供 arm pose show/move 使用。
#define ARM_POSE_MAX 8
bool arm_pose_save(uint8_t id, char *msg, size_t msg_len);
bool arm_pose_get(uint8_t id, float out[ARM_JOINT_COUNT],
                  char *msg, size_t msg_len);
void arm_get_joint_cfg(uint8_t joint, arm_joint_cfg_t *out);
bool arm_get_home(float out[ARM_JOINT_COUNT]);
bool arm_set_home_current(char *msg, size_t msg_len);

// 四轴组位置连续保持；目标为绝对 p_m，要求四轴已使能且完成零位自检。
// 不自动失能，调用 all stop / all disable / estop 才清除组目标。
bool arm_hold(const float target[ARM_JOINT_COUNT], char *msg, size_t msg_len);

// 四轴组位置轨迹：quintic 插值，0 时长表示自动按最大速度/加速度计算；
// 结束后保持最终位置，不自动失能。由异步 motion worker 调用。
bool arm_move(const float target[ARM_JOINT_COUNT], uint32_t duration_ms,
              char *msg, size_t msg_len);

// 当前四轴是否具备位置控制前置条件（4轴、在线、已使能、通过零位自检）。
bool arm_ready(char *msg, size_t msg_len);

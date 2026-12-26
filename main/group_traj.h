#pragma once
/*
 * 机械臂两轴（轴0/轴1）组轨迹：
 * - 20ms 采样，最多 6000 点，共享时间戳，float 相对位置；
 * - RAM 约 72KB；
 * - Flash 使用 traj 分区中的 A/B 双槽，带 CRC 和 generation；
 * - 只用于升降/翻转两轴组，不用于行走四轴或 6 轴联合轨迹。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define GROUP_TRAJ_MAX_POINTS 6000u
#define GROUP_TRAJ_SAMPLE_MS 20u
#define GROUP_TRAJ_MAX_PLAY_MS (60u * 60u * 1000u)

bool group_traj_record_start(char *msg, size_t msg_len);
bool group_traj_record_stop(char *msg, size_t msg_len);
bool group_traj_is_recording(void);
bool group_traj_has_data(void);
size_t group_traj_point_count(void);
void group_traj_clear(void);
void group_traj_status(char *msg, size_t msg_len);

bool group_traj_save(char *msg, size_t msg_len);
bool group_traj_load(char *msg, size_t msg_len);
bool group_traj_erase(char *msg, size_t msg_len);

bool group_traj_play(float kp, float kd, char *msg, size_t msg_len);

#pragma once
/*
 * 单轴示教/轨迹回放（第一版，RAM）。
 *
 * - teach：电机必须失能，后台以 50Hz 记录反馈位置；
 * - play：按时间线性插值，以 200Hz 下发位置和速度前馈；
 * - 只在当前轴记录/回放；回放要求当前轴接近示教起点（0.2 rad 内），
 *   并以当前位置为原点复现相对轨迹；
 * - 记录、播放都通过现有异步运动/急停框架，可被 estop 中止。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// 记录当前轴位置；要求 online/ranges_ok 且电机当前失能。
bool trajectory_record_start(uint8_t axis, char *msg, size_t msg_len);

// 停止记录。等待采集任务退出后返回点数和时长。
bool trajectory_record_stop(char *msg, size_t msg_len);

bool trajectory_is_recording(void);
bool trajectory_has_data(void);
size_t trajectory_point_count(void);
void trajectory_clear(void);

// 当前轨迹的摘要（轴、点数、时长、错误等）。
void trajectory_status(char *msg, size_t msg_len);

// Flash 分区 traj 的保存/加载/擦除。
bool trajectory_save(char *msg, size_t msg_len);
bool trajectory_load(char *msg, size_t msg_len);
bool trajectory_erase(char *msg, size_t msg_len);

// 上电时自动加载 Flash 中保存的轨迹（没有数据时保持空轨迹）。
void trajectory_init(void);

// 阻塞式轨迹回放，由异步 motion worker 调用。
// 当前轴必须等于记录的轴；回放前需把轴手动带回示教起点附近。
bool trajectory_play(uint8_t axis, float kp, float kd,
                     char *msg, size_t msg_len);

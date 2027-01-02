#pragma once
/*
 * 200Hz 反馈遥测任务。
 *
 * 默认禁用，不自动开始记录；通过 telemetry_set_enabled(true) 开启后，
 * 独立的低优先级任务会按 200Hz 周期遍历所有已配置轴，打印每个轴的
 * 状态快照(位置/速度/力矩/温度/错误码/在线/使能)和控制目标
 * (p_des/v_des/kp/kd/t_ff)到 USB Serial/JTAG 控制台。每行以固定前缀
 * "TEL2," 开头，格式为 TEL2,axis,t_us,...；开启时先打印一行
 * "TELHDR2,axis,..." 作为列名。
 *
 * 本任务只读取 dm_link 已有的线程安全状态快照，不碰 CAN、不参与控制
 * 热路径，不会影响 200Hz 控制任务、safespin、enable/disable、TWAI。
 */
#include <stdbool.h>
#include <stdint.h>

// 创建遥测任务（默认禁用状态）。只应调用一次，建议在 dm_link_start() 之后调用。
void telemetry_init(void);

// 开启/关闭 200Hz 遥测输出。对应控制台命令 "log on" / "log off"。
void telemetry_set_enabled(bool on);

// 查询当前是否已开启。
bool telemetry_is_enabled(void);

// 设置遥测输出频率(Hz, 1~200). 机械臂默认 200Hz; 底盘默认用 main.c 降到 30Hz:
// 8 轴 × 200Hz = 1600 行/s, 会超过 USB Serial/JTAG/串口缓冲和主机处理能力, 造成积压.
// 本函数线程安全, 可从初始化阶段或命令中调用.
void telemetry_set_rate_hz(uint32_t hz);
uint32_t telemetry_get_rate_hz(void);

#pragma once
/*
 * 200Hz 反馈遥测任务。
 *
 * 默认禁用，不自动开始记录；通过 telemetry_set_enabled(true) 开启后，
 * 独立的低优先级任务会按 200Hz 周期把当前电机状态快照(位置/速度/力矩/
 * 温度/错误码/在线/使能)以及当前控制目标(p_des/v_des/kp/kd/t_ff)打印
 * 到 USB Serial/JTAG 控制台，每行以固定前缀 "TEL," 开头，便于 PC 端从
 * 混有普通日志/命令回显的串口流中筛出数据行。开启时还会先打印一行
 * "TELHDR,..." 作为列名，方便 PC 端自解释。
 *
 * 本任务只读取 dm_link 已有的线程安全状态快照，不碰 CAN、不参与控制
 * 热路径，不会影响 200Hz 控制任务、safespin、enable/disable、TWAI。
 */
#include <stdbool.h>

// 创建遥测任务（默认禁用状态）。只应调用一次，建议在 dm_link_start() 之后调用。
void telemetry_init(void);

// 开启/关闭 200Hz 遥测输出。对应控制台命令 "log on" / "log off"。
void telemetry_set_enabled(bool on);

// 查询当前是否已开启。
bool telemetry_is_enabled(void);

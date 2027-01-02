#pragma once
/*
 * 底盘控制模块(4 全向轮 + 2 抬升 + 2 后置台阶小轮).
 *
 * 轴号约定见下面的 CHASSIS_ONLY 开关(默认只做底盘, 8 轴 0~7).
 * 控制模式: 4 个全向轮用达妙原生速度模式(CTRL_MODE=3, 控制帧 0x200+ESC_ID, float v_des);
 * 2 个抬升 + 2 个后置小轮用 MIT 模式(CTRL_MODE=1, kp=0 + kd 速度型);
 * DM_LINK 初始化时按轴写 CTRL_MODE 并读回确认.
 *   全向轮: 车体矢量 vx/vy/ω(归一化 -1..1)→ 逆解 → 每轮速度目标 v_des;
 *   抬升:    反馈回绕展开为累计圈数 → 外环位置 P+I 算 v_des 给 MIT 速度伺服;
 *   小轮:    平时失能自由随动, 上台阶 ADVANCING 阶段给速度目标;
 *   上台阶:  全自动状态机 FRONT_STEP → CREEP → LIFTING → ADVANCING → LANDING → DONE,
 *            支持 pause/resume/stop/confirm/急停.
 *
 * 重要: 默认几何/速度参数均为占位值(见 chassis.c 顶部), 上实车前必须按机构标定!
 */
#include <stdint.h>
#include <stdbool.h>

/*
 * CHASSIS_ONLY = 1(当前默认): 固件只考虑底盘, 总线只配底盘 8 台电机(轴 0~7): 
 *   0-3 全向轮(左前, 右前, 左后, 右后) / 4-5 抬升(前, 后) / 6-7 后置小轮(左, 右)
 *   不调用 arm_init(), 机械臂相关命令禁用, 不要求机械臂硬件.
 * CHASSIS_ONLY = 0: 机械臂 4 轴 + 底盘 8 轴(轴 0-3 机械臂, 4-11 底盘).
 */
#ifndef CHASSIS_ONLY
#define CHASSIS_ONLY 1
#endif

#if CHASSIS_ONLY
#define CHASSIS_AXIS_OMNI_LF 0
#define CHASSIS_AXIS_OMNI_RF 1
#define CHASSIS_AXIS_OMNI_LR 2
#define CHASSIS_AXIS_OMNI_RR 3
#define CHASSIS_AXIS_LIFT_F  4
#define CHASSIS_AXIS_LIFT_R  5
#define CHASSIS_AXIS_SMALL_L 6
#define CHASSIS_AXIS_SMALL_R 7
#define CHASSIS_REQUIRED_AXES 8

#define CHASSIS_OMNI_MASK  ((uint16_t)0x000Fu)
#define CHASSIS_LIFT_MASK  ((uint16_t)0x0030u)
#define CHASSIS_SMALL_MASK ((uint16_t)0x00C0u)
#define CHASSIS_ALL_MASK   ((uint16_t)0x00FFu)
#else
#define CHASSIS_AXIS_OMNI_LF 4
#define CHASSIS_AXIS_OMNI_RF 5
#define CHASSIS_AXIS_OMNI_LR 6
#define CHASSIS_AXIS_OMNI_RR 7
#define CHASSIS_AXIS_LIFT_F  8
#define CHASSIS_AXIS_LIFT_R  9
#define CHASSIS_AXIS_SMALL_L 10
#define CHASSIS_AXIS_SMALL_R 11
#define CHASSIS_REQUIRED_AXES 12

#define CHASSIS_OMNI_MASK  ((uint16_t)0x00F0u)
#define CHASSIS_LIFT_MASK  ((uint16_t)0x0300u)
#define CHASSIS_SMALL_MASK ((uint16_t)0x0C00u)
#define CHASSIS_ALL_MASK   ((uint16_t)0x0FF0u)
#endif

// 初始化状态与加载 NVS 中示教的 H_UP; 创建 100Hz 底盘任务.
void chassis_init(void);

// 控制台命令入口: 在 console_cmds.c 里注册为 "chassis <子命令> ...".
void chassis_console(int argc, char **argv);

// 底盘是否有输出在进行(全向轮使能/抬升伺服/小轮主动/上台阶流程).
// 机械臂层用它做互斥: 底盘活动时拒绝机械臂运动命令, 避免同时抢 dm_link 目标.
bool chassis_is_active(void);

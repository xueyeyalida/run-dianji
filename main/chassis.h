#pragma once
/*
 * 底盘控制模块(4 全向轮 + 2 抬升 + 2 后置台阶小轮).
 *
 * 编写/修改日期: 2027-01-02(首版 b0d32ee; 后续 cd9bfc8 / decc498 / 0b17db0 等)
 *
 * 轴号约定见下面的 CHASSIS_ONLY 开关(默认只做底盘, 8 轴 0~7):
 *   CHASSIS_ONLY=1: 0-3 全向轮(左前/右前/左后/右后), 4 前抬升, 5 后抬升, 6/7 左/右后小轮.
 *   CHASSIS_ONLY=0: 0-3 机械臂, 上面 8 轴整体平移到 4-11.
 * 本模块只通过 CHASSIS_*_MASK 操作自己的 8 个轴, 不碰机械臂轴.
 *
 * 控制模式(由 main.c 配置 dm_link 时按轴设置 ctrl_mode):
 *   - 4 个全向轮: 达妙原生速度模式 CTRL_MODE=3(控制帧 0x200+ESC_ID, float v_des rad/s);
 *   - 2 个抬升 + 2 个后置小轮: MIT 模式 CTRL_MODE=1(kp=0 + kd 速度型, kd 分别取 lift.kd/small.kd);
 *     DM_LINK 初始化时按轴写 CTRL_MODE 并读回确认.
 * 各轴职责:
 *   全向轮: 车体矢量 vx/vy/ω(归一化 -1..1) → 占位逆解 → 单轮限幅 + 加速度斜坡 → 速度模式 v_des;
 *           抬底盘(LIFTING/ADVANCING/LANDING)前先失能, 悬空互锁.
 *   抬升:   反馈按 p_max 回绕展开为累计圈数(相对零点) → 外环位置 P+I 算 v_des(圈/s) →
 *           MIT kp=0 + kd 速度伺服; 目标/手动 jog 均受 [0, max_turns] 软限位.
 *   小轮:   平时失能自由随动; 只在 ADVANCING 阶段给速度目标(左右 trim 可叠加), 停轮后立即失能.
 *   上台阶: 全自动状态机 FRONT_STEP → CREEP → LIFTING → ADVANCING → LANDING → DONE,
 *           支持 pause(保持当前高度)/resume/stop(停止保持)/confirm(立即落地)/急停;
 *           流程中由 100Hz 安全监测主动处理过温/负载差/进度差/力矩饱和/卡住/阶段超时 →
 *           自动暂停保持并上报原因; stair start 前固件自己检查 H0/在线/无故障/量程/发送健康/温度.
 *   行驶:   chassis drive 超过 drive.timeout 未刷新 → 目标清 0 自动减速停车(APP 每 0.15s 保活).
 *
 * 参数与接口:
 *   - 顶部宏只是默认值; 运行时参数集中在 chassis.c 的 s_cfg, 可用控制台
 *     `chassis cfg set <key> <value>` 修改, `chassis cfg save` 存 NVS("chassis"/"cfg");
 *     H_UP/H_FSTEP 分别存 NVS "hup"/"fstep";
 *   - `chassis status` 末尾输出机器可读行 CHS,key=value,... 供 APP 解析;
 *   - 控制台命令列表见 chassis.c 的 print_help(); 典型入口 chassis_console().
 *
 * 重要: 默认几何/速度/增益/保护阈值都是占位值(见 chassis.c 顶部宏), 上实车前必须按机构
 * 和台架测试逐项标定(可在线 cfg 调参验证后再 save).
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
/* 纯底盘 8 轴布局: 全向轮 0-3 / 抬升 4-5 / 小轮 6-7 */
#define CHASSIS_AXIS_OMNI_LF 0
#define CHASSIS_AXIS_OMNI_RF 1
#define CHASSIS_AXIS_OMNI_LR 2
#define CHASSIS_AXIS_OMNI_RR 3
#define CHASSIS_AXIS_LIFT_F  4
#define CHASSIS_AXIS_LIFT_R  5
#define CHASSIS_AXIS_SMALL_L 6
#define CHASSIS_AXIS_SMALL_R 7
#define CHASSIS_REQUIRED_AXES 8

/* 组掩码: dm_link_enable_mask/disable_mask 和全向轮/小轮分组操作都用它 */
#define CHASSIS_OMNI_MASK  ((uint16_t)0x000Fu)
#define CHASSIS_LIFT_MASK  ((uint16_t)0x0030u)
#define CHASSIS_SMALL_MASK ((uint16_t)0x00C0u)
#define CHASSIS_ALL_MASK   ((uint16_t)0x00FFu)
#else
/* 12 轴混合布局: 机械臂 0-3 / 底盘 4-11(全向轮 4-7, 抬升 8-9, 小轮 10-11) */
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

// 初始化状态: 从 NVS 加载运行时参数("cfg")和示教值 H_UP("hup")/H_FSTEP("fstep"),
// 应用默认 creep/advance 时长, 并创建 100Hz 底盘任务(pdMS_TO_TICKS(10), 优先级 8).
// 必须在 dm_link_start() 之后、机械臂/底盘运动命令之前调用; 不使能任何电机.
void chassis_init(void);

// 控制台命令入口: 在 console_cmds.c 里注册为 "chassis <子命令> ...".
// 由 console 任务调用, 本函数只改状态/发目标/打印回显, 实际电机输出在 chassis_tick 里执行.
// 主要子命令: status / enable / disable / drive / stop / trim / bench /
//             lift status|zero|teach|teachfront|jog|goto|trim /
//             stair start|pause|resume|stop|confirm / cfg list|set|save|reset / help.
// 参数非法、轴未就绪、急停锁存、机械臂占用、流程冲突等都会打印中文原因并拒绝.
void chassis_console(int argc, char **argv);

// 底盘是否有输出/占用在进行:
//   全向轮使能(drive) / 抬升伺服或 jog / 小轮主动 / 上台阶模式(含暂停) / bench 单轴点动.
// 机械臂层用它做互斥: 底盘活动时拒绝机械臂运动命令, 避免两边同时抢 dm_link 目标;
// 反过来 chassis_console 也会在机械臂组目标活动时拒绝底盘运动命令(arm_busy).
bool chassis_is_active(void);

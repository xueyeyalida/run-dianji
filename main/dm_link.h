#pragma once
/*
 * dm_link：把 twai_bus（裸总线）+ dm_motor（纯编解码）粘合成可用的
 * MIT 控制链路：多轴配置、收发任务、线程安全的状态、同步的寄存器读写。
 *
 * 多轴框架：
 *  - 目前所有命令 API 作用于“当前轴”（dm_link_select_axis 选择），
 *    这样旧的单轴命令可以原样使用；
 *  - ctrl_task 每个控制周期遍历所有已配置轴，rx_task 按 MST_ID 分发反馈；
 *  - 当前工程默认只配置 1 个轴；多轴是后续装车时扩展的入口。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "dm_motor.h"

#define DM_LINK_MAX_AXES 12   /* 0-3 机械臂；4-7 全向轮；8-9 抬升；10-11 后置小轮 */

typedef struct {
    uint32_t esc_id;   // 驱动器 ESC_ID（1..0x7FE）
    uint32_t mst_id;   // 反馈/控制帧使用的 MST_ID（0..0x7FE）
    // 期望控制模式：1=MIT（默认，0 也按 MIT）；3=速度模式（控制帧 0x200+ID，float v_des）。
    // 每次初始化写入 CTRL_MODE 寄存器并读回确认（模式掉电不保存，上电由主控重写）。
    uint8_t ctrl_mode;
} dm_axis_cfg_t;

// 初始化 CAN1 和多个轴；探测每个轴的量程并切 MIT 模式，全部保持失能。
// 配置必须非空、数量 1..DM_LINK_MAX_AXES，ESC_ID 与 MST_ID 均不得与其他轴重复。
// 初始化失败时内部会清理已创建的锁/信号量并反初始化 TWAI，轴数保持 0，可重试。
esp_err_t dm_link_init_axes(int tx_gpio, int rx_gpio,
                            const dm_axis_cfg_t *axes, size_t count);

// 兼容旧接口：初始化一个轴。
esp_err_t dm_link_init(int tx_gpio, int rx_gpio, uint32_t esc_id, uint32_t mst_id);

// 当前已配置的轴数；0 表示尚未初始化。
uint8_t dm_link_get_axis_count(void);
uint8_t dm_link_get_active_axis(void);
// 选择后续命令操作的轴；轴号越界返回 false，不改变当前轴。
bool dm_link_select_axis(uint8_t axis);

// 获取指定轴状态/当前轴状态（线程安全）。
void dm_link_get_status_axis(uint8_t axis, dm_motor_t *out);

// 启动周期控制任务（发送 MIT 帧），单独调用，方便先 init 再决定控制频率。
// 仅允许启动一次；ctrl_rate_hz 必须在 1..1000 Hz 之间，非法或重复启动会被拒绝。
void dm_link_start(uint32_t ctrl_rate_hz);

// 特殊命令帧
// enable 会校验 ranges_ok（量程/模式已确认），不满足则拒绝并打印原因，不会发送使能帧；
// 发送后会等待反馈 fb_err==1（最多约 500ms），未确认则保持失能。
void dm_link_enable(void);
void dm_link_disable(void);     // 同时把控制目标清零

// 全轴急停：锁存急停状态，把所有已配置轴清零并发送失能帧。
// 锁存期间 enable 一律拒绝；必须显式 dm_link_clear_estop()。
void dm_link_estop_all(void);
bool dm_link_clear_estop(void); // 仅当所有轴都已失能时允许清除锁存
bool dm_link_is_estopped(void);
void dm_link_zero_position(void);
void dm_link_clear_error(void);

// 设置周期任务要发送的 MIT 目标量（内部会对 v_des 做限幅）。
// 失能时该目标不会被真正发送给电机：ctrl_task 在 enabled==false 时强制发送零增益帧。
void dm_link_set_target(float p_des, float v_des, float kp, float kd, float t_ff);

// 线程安全地拷贝一份当前电机状态
void dm_link_get_status(dm_motor_t *out);

// 当前 ctrl_task 正在使用的控制目标快照（只读，供遥测/调试使用，不在热路径里调用）。
typedef struct {
    float p_des, v_des, kp, kd, t_ff;
} dm_target_t;
void dm_link_get_target(dm_target_t *out);
// 指定轴的控制目标快照，供多轴遥测使用。
void dm_link_get_target_axis(uint8_t axis, dm_target_t *out);

// 0x7FF 寄存器同步读写（阻塞，仅用于初始化/调试，不在 200Hz 热路径里调用）
bool dm_link_reg_read_raw(uint8_t rid, uint8_t raw_out[4]);
// 显式按轴读取寄存器；不改变 active axis，供 pm/mitpos 等避免并发选轴。
bool dm_link_reg_read_raw_axis(uint8_t axis, uint8_t rid, uint8_t raw_out[4]);
bool dm_link_reg_write_f32(uint8_t rid, float value);
bool dm_link_reg_write_u32(uint8_t rid, uint32_t value);
bool dm_link_reg_save(void); // 仅在失能状态下调用才有意义，见手册
// 保存结果的精确状态：发送失败 / 已发送但未收到AA01 / 收到AA01。
typedef enum {
    DM_SAVE_FAILED = 0,
    DM_SAVE_SENT_UNVERIFIED = 1,
    DM_SAVE_ACKED = 2,
} dm_save_result_t;
dm_save_result_t dm_link_reg_save_result(void);
// 诊断/配置用：当前轴失能时写 PMAX (0x15)，读回并同步本机缓存。
// save_flash=true 时在成功后调用驱动器“存储参数”(0xAA) 持久化。
bool dm_link_test_set_pmax(float new_pmax, bool save_flash,
                           char *msg, size_t msg_len);
// 电机晚于主控上电/重新上电后，重新读取当前轴的 PMAX/VMAX/TMAX/CTRL_MODE，
// 更新缓存并等待新量程下的反馈；仅当前轴失能、在线时可用。
bool dm_link_reprobe_ranges(char *msg, size_t msg_len);

// 修改 ESC_ID/MST_ID 并保存。要求电机当前“失能且在线”，否则直接拒绝。
// 新 ID 与其它已配置轴的 ESC_ID/MST_ID 冲突时直接拒绝，不写入任何寄存器。
// 写完 ESC_ID 后会立即同步内部缓存，再用新 ID 寻址写 MST_ID/保存。
// msg 用于返回成功/失败的详细原因，便于 CLI 打印；返回 true 表示三步全部确认完成。
bool dm_link_setid(uint32_t new_esc_id, uint32_t new_mst_id, char *msg, size_t msg_len);
// 电机端 ID 已改但固件 NVS 保存失败时，尝试把电机端 ID 恢复到旧值。
bool dm_link_setid_restore_ids(uint32_t old_esc_id, uint32_t old_mst_id,
                               char *msg, size_t msg_len);

// 速度安全限幅
void dm_link_set_spin_limit(float max_abs_rad_s);
float dm_link_get_spin_limit(void);
// 按轴实际速度上限(rad/s): 0=沿用全局 spin_limit; 底盘轴在 chassis_init() 设成各自 VMAX,
// 避免正常底盘轮速被调试用全局 0.5 rad/s 上限误判超速而失能. axis 越界/非有限返回 false.
bool dm_link_set_axis_spin_limit(uint8_t axis, float max_abs_rad_s);

// ---------------------------------------------------------------------
// 安全低速转动测试（"safespin"）。
//
// 行为（供 console_cmds.c 的 `safespin` 命令及可选的 AUTO_SPIN_TEST 调用）：
//  1. 前置检查：ranges_ok==true 且电机 online==true，否则直接拒绝；
//  2. 若调用时电机已处于使能状态，先自动 disable（清零目标、复位），
//     再重新 enable，保证测试总是从"已知的零目标+刚确认过的使能"状态开始；
//  3. enable 后校验本机 enabled 标志，若未成功使能则直接中止；
//  4. 以 speed_rad_s（内部会先截断到 SAFE_SPIN_MAX_RAD_S 以内）、
//     kp=0 kd=SAFE_SPIN_KD 恒速转动，运行最多 duration_ms 毫秒；
//  5. 期间每 50ms 轮询一次：电机离线 / 被看门狗强制失能(反馈超时或故障触发
//     的安全停止) / 反馈故障码>=5 / ctrl_task 连续发送失败过多，
//     任一条件满足立即中止循环；
//  6. 无论正常跑满还是中途中止，结束时都先清零目标、再发送失能帧；
//  7. 结果（成功或中止原因）写入 msg，返回 true 表示"全程 duration_ms 内无任何
//     异常触发中止"，返回 false 表示被拒绝执行或中途中止。
//
// 本函数内部用 vTaskDelay 轮询，会阻塞调用它的任务（console 命令任务，
// 或 app_main 在 AUTO_SPIN_TEST 下的初始化流程），但不会阻塞 rx_task/ctrl_task。
// ---------------------------------------------------------------------
#define SAFE_SPIN_MAX_RAD_S   0.2f
#define SAFE_SPIN_DURATION_MS 3000u
// safespin 的速度环增益。0.5 时实测只能产生约 0.07 Nm、无法克服静摩擦；
// 提高到 2.0 时目标 0.2 rad/s 下的理论力矩约为原来的 4 倍，仍远低于
// S2325 的 1.35 Nm 额定扭矩，但足以开始低速测试。
#define SAFE_SPIN_KD         2.0f

bool dm_link_run_safe_spin_test(float speed_rad_s, uint32_t duration_ms,
                                 char *msg, size_t msg_len);

// ---------------------------------------------------------------------
// 安全位置正弦测试（"sine"）。
//
// 以当前电机位置为中心做 p_des = center + amp*sin(2*pi*f*t)，
// 同时给 v_des = amp*2*pi*f*cos(2*pi*f*t) 作为速度前馈。
// 仅在 online && ranges_ok 时允许；自动 enable，到时自动清零并失能。
// 限制：amp<=SAFE_SINE_MAX_AMP_RAD，0.05<=f<=2Hz，
//       峰值速度 amp*2*pi*f <= spin 限幅，center±amp 不超出 PMAX，
//       500ms<=duration<=10000ms；运行期间离线/失能/故障/发送失败立即中止。
// ---------------------------------------------------------------------
#define SAFE_SINE_MAX_AMP_RAD    0.5f
#define SAFE_SINE_MIN_FREQ_HZ    0.05f
#define SAFE_SINE_MAX_FREQ_HZ    2.0f
#define SAFE_SINE_MIN_DURATION_MS 500u
#define SAFE_SINE_MAX_DURATION_MS 10000u

bool dm_link_run_sine_test(float amplitude_rad, float frequency_hz,
                           uint32_t duration_ms, float kp, float kd,
                           float t_ff, char *msg, size_t msg_len);

// ---------------------------------------------------------------------
// 安全多圈速度测试（"turns"）。
//
// 以 kp=0、kd=SAFE_SPIN_KD、v_des=speed_rad_s 连续转动，自动累计反馈位置，
// 达到 turns 圈（2*pi*turns rad，支持位置反馈跨 PMAX 回绕）后自动清零并失能。
// 只允许 online && ranges_ok；turns 0.1~5，speed 0.05~spin 限幅。
// 运行期间离线/失能/故障/发送失败/超时都会立即停止；结束时统一清零并失能。
// 本函数会阻塞调用它的控制台任务，但不阻塞 200Hz 控制/接收任务。
// ---------------------------------------------------------------------
#define SAFE_TURN_MIN_TURNS       0.1f
#define SAFE_TURN_MAX_TURNS       5.0f
#define SAFE_TURN_DEFAULT_SPEED   0.3f
#define SAFE_TURN_MAX_DURATION_MS 180000u

bool dm_link_run_turn_test(float turns, float speed_rad_s, uint32_t timeout_ms,
                           char *msg, size_t msg_len);
// 多轴同时转动测试：要求至少两个轴；预检所有轴在线、量程确认、未使能。
// 全部使能成功后在同一轮控制周期发布逐轴速度目标；任一轴异常则停止全部。
// 每个轴达到目标圈数后立即撤销自己的速度，避免快轴继续超程。
bool dm_link_turns_all_ready(char *msg, size_t msg_len);
bool dm_link_run_turns_all_test(float turns, float speed_rad_s, uint32_t timeout_ms,
                                char *msg, size_t msg_len);
// 多轴总控：全轴使能/失能/速度目标归零/状态摘要。
// enable_all 任一步失败会尝试把全部轴失能，避免只使能一部分。
bool dm_link_enable_all(char *msg, size_t msg_len);
bool dm_link_disable_all(char *msg, size_t msg_len);
bool dm_link_stop_all(char *msg, size_t msg_len);
void dm_link_group_status(char *msg, size_t msg_len);

// MIT 组目标：mask 中置位的轴按各自 p/v/kp/kd/t_ff 在同一目标锁内提交。
// 当前位置模式封禁，因此 kp 必须为 0；这是后续多轴轨迹/总控的统一入口。
typedef struct {
    uint16_t mask;
    float p[DM_LINK_MAX_AXES];
    float v[DM_LINK_MAX_AXES];
    float kp[DM_LINK_MAX_AXES];
    float kd[DM_LINK_MAX_AXES];
    float t_ff[DM_LINK_MAX_AXES];
} dm_link_group_target_t;

bool dm_link_set_group_target(const dm_link_group_target_t *target,
                              char *msg, size_t msg_len);

// 组 MIT 位置目标：允许 kp>0，但要求每个选中轴都已通过写侧零位自检
// (dm_link_get_position_verified)、当前 p_m 与反馈同坐标、使能且反馈新鲜。
// 目标是绝对 p_m 坐标，不自动在结束时失能；用于机械臂连续位置保持。
bool dm_link_set_group_position(const dm_link_group_target_t *target,
                                uint32_t *session_out,
                                char *msg, size_t msg_len);
// 组位置轨迹的 200Hz 快速更新：不做寄存器读取，要求组位置目标已经建立、
// mask/session 一致、无组故障、无急停；用于 arm move 的插值目标。
bool dm_link_update_group_position(const dm_link_group_target_t *target,
                                   uint32_t session,
                                   char *msg, size_t msg_len);
bool dm_link_get_position_verified(uint8_t axis);

// 安全位置保持：不使用 MIT 位置环 kp>0，而是固定 p_des=0、kp=0，
// 由固件外环计算 v_des = kp_outer × wrapped_position_error，并限制在 spin 内。
// 仅对已使能的当前轴生效；disable/stop/estop 会清除。
bool dm_link_set_position_servo(float target_rad, float kp_outer, float kd,
                                char *msg, size_t msg_len);

// 受控单轴 MIT 位置实验：必须已使能，PMAX 映射与 p_m/反馈一致，目标靠近
// 当前 p_m（±0.2rad）。发送真正的 MIT kp>0 目标，持续 duration_ms，期间
// 监控速度/p_m-pos 差，异常立即撤销并失能。仅用于台架验证，不是通用位置模式。
bool dm_link_run_position_mit_test(uint8_t axis, float target_pm, float kp, float kd,
                                   uint32_t duration_ms,
                                   char *msg, size_t msg_len);

// 组作业状态：IDLE=没有活动组目标；RUNNING=组目标已提交；FAULT=组内轴
// 离线/失能/故障；ESTOP=急停锁存或请求中。用于总控状态展示和后续组作业机。
typedef enum {
    DM_GROUP_IDLE = 0,
    DM_GROUP_RUNNING,
    DM_GROUP_FAULT,
    DM_GROUP_ESTOP,
} dm_link_group_state_t;

dm_link_group_state_t dm_link_get_group_state(void);
const char *dm_link_group_state_name(dm_link_group_state_t state);
uint16_t dm_link_get_group_mask(void);

// 按掩码使能/失能指定轴（底盘模块用：只操作 4~11 轴，不动机械臂轴）。
// enable：先预检所有选中轴(在线/量程/未使能/失能确认/TIMEOUT)，再逐轴使能并等待反馈确认；
// 任一轴确认失败则把此前已使能的选中轴失能。disable：逐轴发送失能帧并清零目标。
bool dm_link_enable_mask(uint16_t mask, char *msg, size_t msg_len);
bool dm_link_disable_mask(uint16_t mask, char *msg, size_t msg_len);

// 指定轴的 MIT 速度/力矩目标（kp 必须为 0；不切换当前轴，不影响组目标之外的轴）。
// 供底盘模块 100Hz 逐轴更新用；组目标活动/急停锁存期间拒绝。
bool dm_link_set_target_axis(uint8_t axis, float p_des, float v_des,
                             float kp, float kd, float t_ff);

// 逐轴速度版本：speeds 必须包含 s_axis_count 项，负值表示反向；
// 每轴目标圈数为 turns，方向由各自 speeds 的符号决定。
bool dm_link_run_turns_all_test_speeds(float turns, const float *speeds,
                                       uint32_t timeout_ms,
                                       char *msg, size_t msg_len);
// 请求取消正在进行的 turnsall（disable 命令在启动/使能阶段也会调用）。
void dm_link_turns_all_cancel(void);
// 在新 turnsall 作业发布前清除旧的取消请求。
void dm_link_turns_all_reset_cancel(void);

// 指定轴的 ctrl_task MIT 控制帧连续发送失败计数是否仍在可接受范围内。
// safespin/sine/turns 测试期间用它判断"发送持续失败"并提前中止；正常使用
// （spin/pos 等）不依赖该函数。轴号越界返回 false。接口变更原因：不再隐式
// 依赖 s_active_axis，调用方必须显式传入要检查的轴。
bool dm_link_tx_healthy(uint8_t axis);

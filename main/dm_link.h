#pragma once
/*
 * dm_link：把 twai_bus（裸总线）+ dm_motor（纯编解码）粘合成一个可用的
 * "单电机 MIT 控制链路"：收发任务、线程安全的状态、同步的寄存器读写。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "dm_motor.h"

// 初始化 CAN1 + 探测电机量程 + 尝试切 MIT 模式。上电后电机保持失能状态。
// 若互斥锁/信号量/任务创建失败，返回非 ESP_OK；调用方不应继续启动控制任务。
esp_err_t dm_link_init(int tx_gpio, int rx_gpio, uint32_t esc_id, uint32_t mst_id);

// 启动周期控制任务（发送 MIT 帧），单独调用，方便先 init 再决定控制频率。
void dm_link_start(uint32_t ctrl_rate_hz);

// 特殊命令帧
// enable 会校验 ranges_ok（量程/模式已确认），不满足则拒绝并打印原因，不会发送使能帧。
void dm_link_enable(void);
void dm_link_disable(void);     // 同时把控制目标清零
void dm_link_zero_position(void);
void dm_link_clear_error(void);

// 设置周期任务要发送的 MIT 目标量（内部会对 v_des 做限幅）。
// 失能时该目标不会被真正发送给电机：ctrl_task 在 enabled==false 时强制发送零增益帧。
void dm_link_set_target(float p_des, float v_des, float kp, float kd, float t_ff);

// 线程安全地拷贝一份当前电机状态
void dm_link_get_status(dm_motor_t *out);

// 0x7FF 寄存器同步读写（阻塞，仅用于初始化/调试，不在 200Hz 热路径里调用）
bool dm_link_reg_read_raw(uint8_t rid, uint8_t raw_out[4]);
bool dm_link_reg_write_f32(uint8_t rid, float value);
bool dm_link_reg_write_u32(uint8_t rid, uint32_t value);
bool dm_link_reg_save(void); // 仅在失能状态下调用才有意义，见手册

// 修改 ESC_ID/MST_ID 并保存。要求电机当前“失能且在线”，否则直接拒绝。
// 写完 ESC_ID 后会立即同步内部缓存，再用新 ID 寻址写 MST_ID/保存。
// msg 用于返回成功/失败的详细原因，便于 CLI 打印；返回 true 表示三步全部确认完成。
bool dm_link_setid(uint32_t new_esc_id, uint32_t new_mst_id, char *msg, size_t msg_len);

// 速度安全限幅
void dm_link_set_spin_limit(float max_abs_rad_s);
float dm_link_get_spin_limit(void);

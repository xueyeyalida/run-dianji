#pragma once
/*
 * 达妙 DM 新协议（MIT 模式）纯编解码函数。
 * 本文件不持有任何状态、不碰 CAN，只做比特搬运，方便单独测试。
 *
 * 参考（本轮未逐条核对手册原文，按社区广泛使用的达妙官方示例代码核对过字节序）：
 *  - https://wiki.openelab.io/robotics/damiao/damiao-dm-s3519-1ec-v1.1-motor-instruction-manual
 *  - https://wiki.openelab.io/robotics/damiao/damiao-dm-s2325-1ec-v1.0-motor-instruction-manual
 *  - https://wiki.openelab.io/robotics/damiao/damiao-dm-j4340p-2ec-v1.1-motor-instruction-manual
 *  - https://wiki.openelab.io/robotics/damiao/damiao-dm-j6248p-2ec-motor-instruction-manual
 */

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t esc_id;   // 下发 MIT/特殊命令帧时使用的 StdId（电机侧命令 ID）
    uint32_t mst_id;   // 电机反馈帧使用的 StdId

    // 以下量程来自电机寄存器 0x15/0x16/0x17 (PMAX/VMAX/TMAX)，读取失败则用默认值。
    // 协议规定 Kp∈[0,500]、Kd∈[0,5] 是固定量程，不随电机型号变化。
    float p_max;
    float v_max;
    float t_max;
    float kp_max;
    float kd_max;

    // 量程/模式是否已被真实读回并校验通过（isfinite 且 >0，CTRL_MODE 读回==1）。
    // 为 false 时禁止 enable，见 dm_link_enable()。
    bool ranges_ok;

    bool enabled;           // 本机侧使能标志（enable 经反馈 fb_err==1 确认后才置位；disable/安全停止清零）
    bool online;            // 最近 500ms 内是否收到过反馈帧
    int64_t last_fb_time_us;

    // 最近一次反馈解析结果
    uint8_t fb_id;
    uint8_t fb_err;         // 0=失能 1=使能 5/6/8/9/A/B/C/D/E=故障（具体含义见手册）
    float pos;               // rad（减速后，输出轴）
    float vel;               // rad/s
    float torque;            // N*m
    uint8_t t_mos;           // 摄氏度
    uint8_t t_rotor;         // 摄氏度
} dm_motor_t;

void dm_motor_init_defaults(dm_motor_t *m, uint32_t esc_id, uint32_t mst_id);

// 按当前 m->p_max/v_max/t_max/kp_max/kd_max 把 5 个物理量打包成 8 字节 MIT 帧
void dm_motor_pack_mit(const dm_motor_t *m, float p_des, float v_des,
                        float kp, float kd, float t_ff, uint8_t out[8]);

// 解析 8 字节反馈帧，写回 m 的 fb_* / pos / vel / torque / t_mos / t_rotor
void dm_motor_unpack_fb(dm_motor_t *m, const uint8_t data[8]);

// 特殊命令帧（StdId = esc_id），J 系列手册明确列出；S 系列网页版说明书未展开此节，
// 按同协议族处理，务必上电实测确认。
void dm_motor_build_enable(uint8_t out[8]);
void dm_motor_build_disable(uint8_t out[8]);
void dm_motor_build_zero(uint8_t out[8]);
void dm_motor_build_clear_err(uint8_t out[8]);

// 0x7FF 寄存器访问帧（新协议）
#define DM_REG_ADDR 0x7FF

// CAN 失联保护允许的范围内统一使用这组常量。
// 0 表示关闭保护；位置/使能路径拒绝 0。
#define DM_TIMEOUT_OFF_MS    0u
#define DM_TIMEOUT_MIN_MS  100u
#define DM_TIMEOUT_MAX_MS 5000u

enum {
    DM_RID_MST_ID    = 0x07,
    DM_RID_ESC_ID    = 0x08,
    DM_RID_TIMEOUT   = 0x09,
    DM_RID_CTRL_MODE = 0x0A,
    DM_RID_Gr        = 0x14,
    DM_RID_PMAX      = 0x15,
    DM_RID_VMAX      = 0x16,
    DM_RID_TMAX      = 0x17,
    DM_RID_SW_VER    = 0x0E,
    DM_RID_CAN_BR    = 0x23,
    DM_RID_PM        = 0x50,
};

void dm_reg_build_read(uint32_t target_canid, uint8_t rid, uint8_t out[8]);
void dm_reg_build_write_f32(uint32_t target_canid, uint8_t rid, float value, uint8_t out[8]);
void dm_reg_build_write_u32(uint32_t target_canid, uint8_t rid, uint32_t value, uint8_t out[8]);
void dm_reg_build_save(uint32_t target_canid, uint8_t out[8]);

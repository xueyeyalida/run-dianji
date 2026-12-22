#include "dm_motor.h"
#include <string.h>

static uint16_t float_to_uint(float x, float x_min, float x_max, int bits)
{
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    float span = x_max - x_min;
    float scale = (float)((1u << bits) - 1);
    return (uint16_t)((x - x_min) * scale / span);
}

static float uint_to_float(uint32_t x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float scale = (float)((1u << bits) - 1);
    return ((float)x_int) * span / scale + x_min;
}

void dm_motor_init_defaults(dm_motor_t *m, uint32_t esc_id, uint32_t mst_id)
{
    memset(m, 0, sizeof(*m));
    m->esc_id = esc_id;
    m->mst_id = mst_id;

    // 0x7FF 读取失败时的兜底量程，仅用于打包计算，务必在真机上用寄存器读数替换！
    // ranges_ok 默认 false：在量程/模式被真实读回校验通过之前，dm_link_enable() 会拒绝使能。
    m->p_max = 12.5f;
    m->v_max = 30.0f;
    m->t_max = 10.0f;
    m->kp_max = 500.0f;
    m->kd_max = 5.0f;
    m->ranges_ok = false;

    m->enabled = false;
    m->online = false;
}

void dm_motor_pack_mit(const dm_motor_t *m, float p_des, float v_des,
                        float kp, float kd, float t_ff, uint8_t out[8])
{
    uint16_t pos_u = float_to_uint(p_des, -m->p_max, m->p_max, 16);
    uint16_t vel_u = float_to_uint(v_des, -m->v_max, m->v_max, 12);
    uint16_t kp_u  = float_to_uint(kp,     0.0f,      m->kp_max, 12);
    uint16_t kd_u  = float_to_uint(kd,     0.0f,      m->kd_max, 12);
    uint16_t tff_u = float_to_uint(t_ff,  -m->t_max,  m->t_max,  12);

    // 字节布局与达妙官方示例代码一致：
    // D0 = pos[15:8]              D1 = pos[7:0]
    // D2 = vel[11:4]              D3 = vel[3:0]<<4 | kp[11:8]
    // D4 = kp[7:0]                D5 = kd[11:4]
    // D6 = kd[3:0]<<4 | tff[11:8] D7 = tff[7:0]
    out[0] = (uint8_t)(pos_u >> 8);
    out[1] = (uint8_t)(pos_u & 0xFF);
    out[2] = (uint8_t)(vel_u >> 4);
    out[3] = (uint8_t)(((vel_u & 0x0F) << 4) | (kp_u >> 8));
    out[4] = (uint8_t)(kp_u & 0xFF);
    out[5] = (uint8_t)(kd_u >> 4);
    out[6] = (uint8_t)(((kd_u & 0x0F) << 4) | (tff_u >> 8));
    out[7] = (uint8_t)(tff_u & 0xFF);
}

void dm_motor_unpack_fb(dm_motor_t *m, const uint8_t data[8])
{
    m->fb_id  = data[0] & 0x0F;
    m->fb_err = (data[0] >> 4) & 0x0F;

    uint16_t pos_u = ((uint16_t)data[1] << 8) | data[2];
    uint16_t vel_u = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    uint16_t tor_u = (((uint16_t)data[4] & 0x0F) << 8) | data[5];

    m->pos    = uint_to_float(pos_u, -m->p_max, m->p_max, 16);
    m->vel    = uint_to_float(vel_u, -m->v_max, m->v_max, 12);
    m->torque = uint_to_float(tor_u, -m->t_max, m->t_max, 12);
    m->t_mos   = data[6];
    m->t_rotor = data[7];
}

static void build_special(uint8_t last_byte, uint8_t out[8])
{
    memset(out, 0xFF, 7);
    out[7] = last_byte;
}

void dm_motor_build_enable(uint8_t out[8])    { build_special(0xFC, out); }
void dm_motor_build_disable(uint8_t out[8])   { build_special(0xFD, out); }
void dm_motor_build_zero(uint8_t out[8])      { build_special(0xFE, out); }
void dm_motor_build_clear_err(uint8_t out[8]) { build_special(0xFB, out); }

void dm_reg_build_read(uint32_t target_canid, uint8_t rid, uint8_t out[8])
{
    out[0] = (uint8_t)(target_canid & 0xFF);
    out[1] = (uint8_t)((target_canid >> 8) & 0xFF);
    out[2] = 0x33;
    out[3] = rid;
    out[4] = out[5] = out[6] = out[7] = 0;
}

void dm_reg_build_write_f32(uint32_t target_canid, uint8_t rid, float value, uint8_t out[8])
{
    out[0] = (uint8_t)(target_canid & 0xFF);
    out[1] = (uint8_t)((target_canid >> 8) & 0xFF);
    out[2] = 0x55;
    out[3] = rid;
    memcpy(&out[4], &value, 4);
}

void dm_reg_build_write_u32(uint32_t target_canid, uint8_t rid, uint32_t value, uint8_t out[8])
{
    out[0] = (uint8_t)(target_canid & 0xFF);
    out[1] = (uint8_t)((target_canid >> 8) & 0xFF);
    out[2] = 0x55;
    out[3] = rid;
    memcpy(&out[4], &value, 4);
}

void dm_reg_build_save(uint32_t target_canid, uint8_t out[8])
{
    out[0] = (uint8_t)(target_canid & 0xFF);
    out[1] = (uint8_t)((target_canid >> 8) & 0xFF);
    out[2] = 0xAA;
    out[3] = 0x01;
    out[4] = out[5] = out[6] = out[7] = 0;
}

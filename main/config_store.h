#pragma once
/*
 * 小型 NVS 配置存储：
 * - 每轴保存 ESC_ID / MST_ID 和默认 Kp/Kd；
 * - 轴数量单独保存；默认 1 轴，最多 DM_LINK_MAX_AXES；
 * - setid 成功后写回，下次上电在 dm_link_init_axes 之前使用；
 * - 旧版只保存了 axis0..axis7 ID 的配置会自动迁移。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "dm_link.h"

#define AXIS_DEFAULT_KP 5.0f
#define AXIS_DEFAULT_KD 0.5f

typedef struct {
    uint32_t esc_id;
    uint32_t mst_id;
    float kp;
    float kd;
} axis_config_t;

void config_store_init(void);

// 轴数量：默认 1；读不到时返回 1。
uint8_t config_store_get_axis_count(void);
bool config_store_set_axis_count(uint8_t count, char *msg, size_t msg_len);

// 每轴完整配置；没有保存过或值非法时返回 false，不修改 cfg。
bool config_store_load_axis_config(uint8_t axis, axis_config_t *cfg);
bool config_store_save_axis_config(uint8_t axis, const axis_config_t *cfg,
                                   char *msg, size_t msg_len);

// 新 ESC/MST ID 是否与 NVS 中其它会启用的轴（含轴0默认 ID）冲突。
bool config_store_id_conflicts(uint8_t self_axis, uint32_t esc_id, uint32_t mst_id);

// 默认第 0 轴 ID=0x01/0；其它轴 ID=0 表示尚未配置。
void config_store_default_axis_config(uint8_t axis, axis_config_t *cfg);

// 兼容旧调用：只读写 ID，保留已有的 kp/kd。
bool config_store_load_axis(uint8_t axis, dm_axis_cfg_t *cfg);
bool config_store_save_axis(uint8_t axis, uint32_t esc_id, uint32_t mst_id,
                            char *msg, size_t msg_len);

// 多轴 MIT 组目标预设（NVS grp0..grp7）。
#define GROUP_PRESET_MAX 8
typedef struct {
    uint8_t mask;
    float p[DM_LINK_MAX_AXES];
    float v[DM_LINK_MAX_AXES];
    float kp[DM_LINK_MAX_AXES];
    float kd[DM_LINK_MAX_AXES];
    float t_ff[DM_LINK_MAX_AXES];
} group_preset_t;

bool config_store_save_group_preset(uint8_t id, const group_preset_t *preset,
                                    char *msg, size_t msg_len);
bool config_store_load_group_preset(uint8_t id, group_preset_t *preset,
                                    char *msg, size_t msg_len);
bool config_store_erase_group_preset(uint8_t id, char *msg, size_t msg_len);

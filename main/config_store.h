#pragma once
/*
 * 小型 NVS 配置存储：
 * - 每个轴保存 ESC_ID / MST_ID（按轴索引 key: axis0..axis7）；
 * - setid 成功后写回，下次上电在 dm_link_init_axes 之前覆盖 main.c 默认配置；
 * - 没有保存过配置时继续使用 main.c 里的默认 ID。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "dm_link.h"

void config_store_init(void);

// 读取轴 ID 覆盖；没有保存或值非法时返回 false，不修改 cfg。
bool config_store_load_axis(uint8_t axis, dm_axis_cfg_t *cfg);

// 保存轴 ID；ids 必须已经通过 dm_link_setid 验证。
bool config_store_save_axis(uint8_t axis, uint32_t esc_id, uint32_t mst_id,
                            char *msg, size_t msg_len);

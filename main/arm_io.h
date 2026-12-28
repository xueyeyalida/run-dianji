#pragma once
/*
 * 机械臂硬件 I/O 占位层。
 *
 * 实际接线/GPIO 尚未提供，下面所有引脚默认 -1（未配置，功能禁用）。
 * 在填入真实引脚并验证之前，本模块不能提供硬件急停/抱闸/限位保护。
 */
#include <stdint.h>
#include <stdbool.h>
#include "arm.h"

#define ARM_IO_UNCONFIGURED (-1)

void arm_io_init(void);
bool arm_io_estop_active(void);
bool arm_io_limit_min(uint8_t joint);
bool arm_io_limit_max(uint8_t joint);
void arm_io_brake_release(uint8_t joint);
void arm_io_brake_apply(uint8_t joint);

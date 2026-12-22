#pragma once

/*
 * CAN1：ESP32-C5，使用 ESP-IDF 6.1.1 新版 TWAI 驱动。
 * TX = GPIO9，RX = GPIO10，1Mbps，CAN 2.0 标准数据帧。
 */

#include <stdint.h>
#include "esp_err.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * esp_twai.h -> hal/twai_types.h 已提供 twai_message_t 兼容类型，
 * 这里不再重复定义，避免与 IDF 头文件冲突。
 */

esp_err_t twai_bus_init(int tx_gpio, int rx_gpio);

esp_err_t twai_bus_send(uint32_t id,
                        const uint8_t *data,
                        uint8_t len,
                        uint32_t timeout_ms);

esp_err_t twai_bus_receive(twai_message_t *msg,
                           uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

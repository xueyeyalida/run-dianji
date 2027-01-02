/*
 * telemetry.c — TEL2 遥测任务(默认关闭, log on/off 控制)
 * 编写/修改日期:
 *   2026-12-23 首版 200Hz 单轴/多轴遥测; 2026-12-26 多轴 TEL2(f59ec36)
 *   2027-01-02 频率可配 telemetry_set_rate_hz + 临界区保护 + 底盘默认 30Hz(0b17db0)
 */
#include "telemetry.h"
#include "dm_link.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "telemetry";

#define TEL_RATE_HZ_DEFAULT 200
#define TEL_RATE_HZ_MAX     200
#define TEL_TASK_STACK      4096
#define TEL_TASK_PRIORITY   3      // 明显低于 ctrl_task/rx_task(=10)，不抢占控制

// 开关/表头/频率用同一把短临界区保护, 避免 log on/off 快速切换时任务读到不一致的
// “已关闭但表头请求还没处理”或覆盖新表头请求.
static portMUX_TYPE s_tel_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_tel_enabled = false;
static volatile bool s_header_pending = false;
static volatile uint32_t s_tel_rate_hz = TEL_RATE_HZ_DEFAULT;

void telemetry_set_enabled(bool on)
{
    taskENTER_CRITICAL(&s_tel_mux);
    if (on && !s_tel_enabled) {
        s_header_pending = true; // 下次输出前先打印一行表头
    }
    s_tel_enabled = on;
    if (!on) s_header_pending = false;
    taskEXIT_CRITICAL(&s_tel_mux);
}

bool telemetry_is_enabled(void)
{
    return s_tel_enabled;
}

void telemetry_set_rate_hz(uint32_t hz)
{
    if (hz < 1) hz = 1;
    if (hz > TEL_RATE_HZ_MAX) hz = TEL_RATE_HZ_MAX;
    taskENTER_CRITICAL(&s_tel_mux);
    s_tel_rate_hz = hz;
    taskEXIT_CRITICAL(&s_tel_mux);
}

uint32_t telemetry_get_rate_hz(void)
{
    return s_tel_rate_hz;
}

static void telemetry_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        bool enabled;
        bool header;
        uint32_t rate;
        taskENTER_CRITICAL(&s_tel_mux);
        enabled = s_tel_enabled;
        header = s_header_pending;
        if (header && enabled) s_header_pending = false;
        rate = s_tel_rate_hz;
        taskEXIT_CRITICAL(&s_tel_mux);

        if (!enabled) {
            // 关闭状态下低频轮询即可，不占用 CPU，也不产生任何串口输出。
            vTaskDelay(pdMS_TO_TICKS(50));
            last_wake = xTaskGetTickCount();
            continue;
        }
        // 用 tick 频率换算周期, 低 tick 频率(如 100Hz)下也不会得到 0 tick 空转
        uint32_t ticks = (uint32_t)configTICK_RATE_HZ / (rate ? rate : 1);
        if (ticks < 1) ticks = 1;
        TickType_t period = (TickType_t)ticks;

        if (header) {
            printf("TELHDR2,axis,t_us,pos,vel,torque,t_mos,t_rotor,fb_err,online,enabled,"
                   "p_des,v_des,kp,kd,t_ff\n");
        }

        int64_t t_us = esp_timer_get_time();
        const uint8_t axes = dm_link_get_axis_count();

        // 每个遥测周期为所有已配置轴各输出一行; 输出中途 log off 则立即停止本批.
        // 固定前缀 "TEL2,"，与普通 ESP_LOG 输出和命令回显区分开。
        for (uint8_t axis = 0; axis < axes; axis++) {
            if (!s_tel_enabled) break;
            dm_motor_t m;
            dm_target_t tgt;
            dm_link_get_status_axis(axis, &m);
            dm_link_get_target_axis(axis, &tgt);
            printf("TEL2,%u,%lld,%.5f,%.5f,%.5f,%u,%u,%u,%d,%d,%.5f,%.5f,%.3f,%.3f,%.3f\n",
                   (unsigned)axis, (long long)t_us,
                   (double)m.pos, (double)m.vel, (double)m.torque,
                   (unsigned)m.t_mos, (unsigned)m.t_rotor, (unsigned)m.fb_err,
                   m.online ? 1 : 0, m.enabled ? 1 : 0,
                   (double)tgt.p_des, (double)tgt.v_des,
                   (double)tgt.kp, (double)tgt.kd, (double)tgt.t_ff);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

void telemetry_init(void)
{
    if (xTaskCreate(telemetry_task, "dm_tel", TEL_TASK_STACK, NULL,
                     TEL_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "创建遥测任务失败，log on/off 命令将不会产生任何输出");
    }
}

#include "telemetry.h"
#include "dm_link.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "telemetry";

#define TEL_RATE_HZ        200
#define TEL_TASK_STACK     4096
#define TEL_TASK_PRIORITY  3      // 明显低于 ctrl_task/rx_task(=10)，不抢占控制

static volatile bool s_tel_enabled = false;
static volatile bool s_header_pending = false;

void telemetry_set_enabled(bool on)
{
    if (on && !s_tel_enabled) {
        s_header_pending = true; // 下次输出前先打印一行表头
    }
    s_tel_enabled = on;
}

bool telemetry_is_enabled(void)
{
    return s_tel_enabled;
}

static void telemetry_task(void *arg)
{
    (void)arg;
    const TickType_t period = pdMS_TO_TICKS(1000 / TEL_RATE_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        if (!s_tel_enabled) {
            // 关闭状态下低频轮询即可，不占用 CPU，也不产生任何串口输出。
            vTaskDelay(pdMS_TO_TICKS(50));
            last_wake = xTaskGetTickCount();
            continue;
        }

        if (s_header_pending) {
            printf("TELHDR2,axis,t_us,pos,vel,torque,t_mos,t_rotor,fb_err,online,enabled,"
                   "p_des,v_des,kp,kd,t_ff\n");
            s_header_pending = false;
        }

        int64_t t_us = esp_timer_get_time();
        const uint8_t axes = dm_link_get_axis_count();

        // 每个控制周期为所有已配置轴各输出一行。
        // 固定前缀 "TEL2,"，与普通 ESP_LOG 输出和命令回显区分开。
        for (uint8_t axis = 0; axis < axes; axis++) {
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

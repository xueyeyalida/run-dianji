/*
 * main.c — T-0008 主程序入口
 * 编写/修改日期: 2026-12-22 首版; 2027-01-02 CHASSIS_ONLY 纯底盘初始化与底盘遥测 30Hz(0b17db0)
 */
#include <stdio.h>
#include "esp_log.h"
#include "esp_console.h"
#include "dm_link.h"
#include "arm.h"
#include "chassis.h"
#include "config_store.h"
#include "console_cmds.h"
#include "trajectory.h"
#include "telemetry.h"

// ---- 硬件/协议默认配置 ----
#define CAN1_TX_GPIO   9
#define CAN1_RX_GPIO  10
#define DEFAULT_ESC_ID 0x01
#define DEFAULT_MST_ID 0x00
#define CTRL_RATE_HZ   200
#define DEFAULT_SPIN_LIMIT_RAD_S 0.5f

// 默认轴表：第 0 轴保持原来的默认 ID；其它轴由 NVS 的 axis add 配置。
// 实际轴数量由 config_store 的 axis_count 决定，默认 1，最多 DM_LINK_MAX_AXES。
static dm_axis_cfg_t s_axis_cfgs[DM_LINK_MAX_AXES] = {
    [0] = { .esc_id = DEFAULT_ESC_ID, .mst_id = DEFAULT_MST_ID },
};

// ---- 可选: 上电自动安全转动测试 ----
// 默认必须为 0，保持"上电默认失能、需手动 enable"的行为不变。
// 设为 1 时，在控制任务启动、量程/模式探测完成后，若 online && ranges_ok，
// 会自动跑一次与串口 "safespin" 命令完全相同的 0.2 rad/s / 3 秒安全测试，
// 结束后自动清零目标并失能，再进入正常待机（之后仍需手动 enable 才能再转）。
#ifndef AUTO_SPIN_TEST
#define AUTO_SPIN_TEST 0
#endif

static const char *TAG = "app_main";

static void start_console(void)
{
    // ---- USB Serial/JTAG 控制台 ----
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "dm>";
    repl_config.max_cmdline_length = 256;

    esp_console_dev_usb_serial_jtag_config_t hw_config =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw_config, &repl_config, &repl));

    console_cmds_register();

    ESP_ERROR_CHECK(esp_console_start_repl(repl));

    ESP_LOGW(TAG, "控制台已启动。输入 help 查看命令；enable 之后再 spin/pos，"
                  "或输入 safespin 做一次 0.2rad/s/3秒的安全低速转动测试。"
                  "输入 log on 可开启200Hz反馈遥测(默认关闭，不影响电机)。");
}

void app_main(void)
{
    ESP_LOGI(TAG, "T-0008 底盘固件 (CAN1=GPIO9/10, 1Mbps, CHASSIS_ONLY=%d, 全向轮=速度模式3, 抬升/小轮=MIT)",
             CHASSIS_ONLY);

    // 先初始化 NVS；轴数量和每个轴的 ID 都从这里加载。
    config_store_init();
#if !CHASSIS_ONLY
    (void)arm_init();
#endif
    uint8_t axis_count = config_store_get_axis_count();
    if (axis_count < 1 || axis_count > DM_LINK_MAX_AXES) axis_count = 1;
    for (uint8_t i = 0; i < axis_count; i++) {
        // 模式分配: 4 个全向轮用原生速度模式(CTRL_MODE=3);
        // 抬升 2 轴 + 后置小轮 2 轴用 MIT(CTRL_MODE=1)
#if CHASSIS_ONLY
        // 0-3 全向轮 -> 3; 4-5 抬升, 6-7 小轮 -> 1
        s_axis_cfgs[i].ctrl_mode = (i < 4) ? 3 : 1;
#else
        // 0-3 机械臂 -> 1; 4-7 全向轮 -> 3; 8-9 抬升, 10-11 小轮 -> 1
        s_axis_cfgs[i].ctrl_mode = (i >= 4 && i <= 7) ? 3 : 1;
#endif
        axis_config_t cfg;
        if (config_store_load_axis_config(i, &cfg)) {
            s_axis_cfgs[i].esc_id = cfg.esc_id;
            s_axis_cfgs[i].mst_id = cfg.mst_id;
            ESP_LOGI(TAG, "轴%u 使用 NVS 配置: ESC=0x%02X MST=0x%02X kp=%.2f kd=%.2f",
                     (unsigned)i, (unsigned)cfg.esc_id, (unsigned)cfg.mst_id,
                     (double)cfg.kp, (double)cfg.kd);
        } else if (i > 0) {
            ESP_LOGW(TAG, "轴%u 还没有 NVS 配置，本次只初始化前 %u 轴",
                     (unsigned)i, (unsigned)i);
            axis_count = i;
            break;
        } else {
            // i==0 且没有 NVS 配置时继续用 s_axis_cfgs[0] 的编译期默认 ID。
            ESP_LOGW(TAG, "轴0 没有 NVS 配置，使用默认 ID ESC=0x%02X MST=0x%02X",
                     (unsigned)s_axis_cfgs[0].esc_id, (unsigned)s_axis_cfgs[0].mst_id);
        }
    }

    esp_err_t err = dm_link_init_axes(CAN1_TX_GPIO, CAN1_RX_GPIO,
                                      s_axis_cfgs, axis_count);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "dm_link_init_axes 失败: %s，系统停止；"
                      "请检查 NVS 轴配置(axis_count/axisN ID 冲突或非法)与电机接线。"
                      "控制台仍会启动：可用 axis cfg/count/add 修正 NVS 后重启"
                      "(例如先 axis count 1 降到 1 轴，再 axis add <esc> <mst> 重写冲突轴；"
                      "冲突检查不会放宽)", esp_err_to_name(err));
        start_console();
        return;
    }

    dm_link_set_spin_limit(DEFAULT_SPIN_LIMIT_RAD_S);
    // 从 Flash 的 traj 分区加载上次保存的轨迹；没有数据时保持空。
    // 在启动 200Hz 控制任务之前完成 Flash 读取，避免 Flash 操作干扰控制周期；
    // 此时上电默认失能，也不会在电机运动期间访问 Flash。
    trajectory_init();

    dm_link_start(CTRL_RATE_HZ);
    // 底盘模块（4 全向轮 + 2 抬升 + 2 后置小轮）：100Hz 任务。
    // CHASSIS_ONLY=1（默认）时只考虑底盘 8 轴（0~7），不初始化机械臂；
    // 轴数不足时任务仍在但不输出，chassis 命令会提示需要配满 8 轴。
    chassis_init();

    // 反馈遥测任务：默认禁用，不自动开始记录，不影响控制/安全逻辑；
    // 通过串口 "log on" / "log off" 控制。
    // 底盘 8 轴用 30Hz(8×30=240 行/秒)避免 USB/串口遥测积压; 机械臂保持 200Hz。
#if CHASSIS_ONLY
    telemetry_set_rate_hz(30);
#endif
    telemetry_init();

#if AUTO_SPIN_TEST
    {
        dm_motor_t m;
        dm_link_get_status(&m);
        if (m.online && m.ranges_ok) {
            ESP_LOGW(TAG, "AUTO_SPIN_TEST=1: 满足 online&&ranges_ok，"
                          "自动执行一次安全低速转动测试(%.2f rad/s, %u ms)",
                     (double)SAFE_SPIN_MAX_RAD_S, (unsigned)SAFE_SPIN_DURATION_MS);
            char msg[160];
            bool ok = dm_link_run_safe_spin_test(SAFE_SPIN_MAX_RAD_S,
                                                  SAFE_SPIN_DURATION_MS,
                                                  msg, sizeof(msg));
            ESP_LOGW(TAG, "AUTO_SPIN_TEST 结果(%s): %s", ok ? "成功" : "中止", msg);
        } else {
            ESP_LOGW(TAG, "AUTO_SPIN_TEST=1 但条件不满足(online=%s ranges_ok=%s)，跳过自动测试",
                     m.online ? "yes" : "no", m.ranges_ok ? "yes" : "no");
        }
    }
#endif

    start_console();
}

#include <stdio.h>
#include "esp_log.h"
#include "esp_console.h"
#include "dm_link.h"
#include "console_cmds.h"

// ---- 硬件/协议默认配置 ----
#define CAN1_TX_GPIO   9
#define CAN1_RX_GPIO  10
#define DEFAULT_ESC_ID 0x01
#define DEFAULT_MST_ID 0x00
#define CTRL_RATE_HZ   200
#define DEFAULT_SPIN_LIMIT_RAD_S 0.5f

static const char *TAG = "app_main";

void app_main(void)
{
    ESP_LOGI(TAG, "T-0008 达妙 MIT 最小驱动 (CAN1=GPIO9/10, 1Mbps)");

    esp_err_t err = dm_link_init(CAN1_TX_GPIO, CAN1_RX_GPIO,
                                  DEFAULT_ESC_ID, DEFAULT_MST_ID);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "dm_link_init 失败: %s，系统停止", esp_err_to_name(err));
        return;
    }

    dm_link_set_spin_limit(DEFAULT_SPIN_LIMIT_RAD_S);
    dm_link_start(CTRL_RATE_HZ);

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

    ESP_LOGW(TAG, "上电默认失能电机。输入 help 查看命令；enable 之后再 spin/pos。");
}

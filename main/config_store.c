#include "config_store.h"

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char *TAG = "cfg";
static const char *NVS_NAMESPACE = "t0008";
static bool s_ready = false;

typedef struct {
    uint32_t esc_id;
    uint32_t mst_id;
} axis_id_blob_t;

void config_store_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS 需要擦除重建: %s", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS 初始化失败: %s；将只使用 main.c 默认 ID",
                 esp_err_to_name(err));
        s_ready = false;
        return;
    }
    s_ready = true;
}

static void make_key(uint8_t axis, char *key, size_t key_len)
{
    snprintf(key, key_len, "axis%u", (unsigned)axis);
}

bool config_store_load_axis(uint8_t axis, dm_axis_cfg_t *cfg)
{
    if (!s_ready || !cfg) return false;

    char key[12];
    make_key(axis, key, sizeof(key));
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        // NVS 命名空间还不存在，属于新板首次启动；保持默认。
        return false;
    }

    axis_id_blob_t blob;
    size_t len = sizeof(blob);
    err = nvs_get_blob(h, key, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(blob)) return false;
    if (blob.esc_id == 0 || blob.esc_id > 0x7FE || blob.mst_id > 0x7FE) {
        ESP_LOGW(TAG, "轴%u 的 NVS ID 非法，继续使用默认值", (unsigned)axis);
        return false;
    }

    cfg->esc_id = blob.esc_id;
    cfg->mst_id = blob.mst_id;
    return true;
}

bool config_store_save_axis(uint8_t axis, uint32_t esc_id, uint32_t mst_id,
                            char *msg, size_t msg_len)
{
    if (!s_ready) {
        snprintf(msg, msg_len, "NVS 未初始化，ID 只写入了电机，未保存到固件配置");
        return false;
    }
    if (axis >= DM_LINK_MAX_AXES ||
        esc_id == 0 || esc_id > 0x7FE || mst_id > 0x7FE) {
        snprintf(msg, msg_len, "轴号或 ID 非法，未保存");
        return false;
    }

    char key[12];
    make_key(axis, key, sizeof(key));
    axis_id_blob_t blob = { .esc_id = esc_id, .mst_id = mst_id };
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "打开配置命名空间失败: %s", esp_err_to_name(err));
        return false;
    }
    err = nvs_set_blob(h, key, &blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "保存轴%u ID 配置失败: %s",
                 (unsigned)axis, esp_err_to_name(err));
        return false;
    }
    snprintf(msg, msg_len, "轴%u ID 配置已保存到 NVS: ESC=0x%02X MST=0x%02X",
             (unsigned)axis, (unsigned)esc_id, (unsigned)mst_id);
    return true;
}

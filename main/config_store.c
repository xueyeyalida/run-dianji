#include "config_store.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char *TAG = "cfg";
static const char *NVS_NAMESPACE = "t0008";
static const char *AXIS_COUNT_KEY = "axis_count";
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
        ESP_LOGE(TAG, "NVS 初始化失败: %s；将只使用 main.c 默认配置",
                 esp_err_to_name(err));
        s_ready = false;
        return;
    }
    s_ready = true;
}

static void make_key(uint8_t axis, char *key, size_t key_len)
{
    snprintf(key, key_len, "cfg%u", (unsigned)axis);
}

static void make_legacy_key(uint8_t axis, char *key, size_t key_len)
{
    snprintf(key, key_len, "axis%u", (unsigned)axis);
}

void config_store_default_axis_config(uint8_t axis, axis_config_t *cfg)
{
    if (!cfg) return;
    cfg->esc_id = (axis == 0) ? 0x01u : 0u;
    cfg->mst_id = 0u;
    cfg->kp = AXIS_DEFAULT_KP;
    cfg->kd = AXIS_DEFAULT_KD;
}

static bool config_valid(const axis_config_t *cfg)
{
    return cfg &&
           cfg->esc_id > 0 && cfg->esc_id <= 0x7FE &&
           cfg->mst_id <= 0x7FE &&
           isfinite(cfg->kp) && cfg->kp >= 0.0f && cfg->kp <= 500.0f &&
           isfinite(cfg->kd) && cfg->kd >= 0.0f && cfg->kd <= 5.0f;
}

static bool read_axis_config(nvs_handle_t h, uint8_t axis, axis_config_t *cfg)
{
    char key[12];
    make_key(axis, key, sizeof(key));
    size_t len = sizeof(*cfg);
    esp_err_t err = nvs_get_blob(h, key, cfg, &len);
    if (err == ESP_OK && len == sizeof(*cfg) && config_valid(cfg)) {
        return true;
    }

    // 旧版本只有 axisN 中的 ESC/MST 两个 uint32；迁移时给默认 kp/kd。
    char legacy_key[12];
    make_legacy_key(axis, legacy_key, sizeof(legacy_key));
    axis_id_blob_t old;
    len = sizeof(old);
    err = nvs_get_blob(h, legacy_key, &old, &len);
    if (err == ESP_OK && len == sizeof(old) &&
        old.esc_id > 0 && old.esc_id <= 0x7FE && old.mst_id <= 0x7FE) {
        config_store_default_axis_config(axis, cfg);
        cfg->esc_id = old.esc_id;
        cfg->mst_id = old.mst_id;
        return true;
    }
    return false;
}

uint8_t config_store_get_axis_count(void)
{
    if (!s_ready) return 1;
    nvs_handle_t h;
    uint32_t count = 1;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) return 1;
    err = nvs_get_u32(h, AXIS_COUNT_KEY, &count);
    nvs_close(h);
    if (err != ESP_OK) return 1;
    if (count < 1 || count > DM_LINK_MAX_AXES) {
        ESP_LOGW(TAG, "NVS 轴数量非法(%u)，使用默认 1", (unsigned)count);
        return 1;
    }
    return (uint8_t)count;
}

bool config_store_set_axis_count(uint8_t count, char *msg, size_t msg_len)
{
    if (!s_ready) {
        snprintf(msg, msg_len, "NVS 未初始化，无法保存轴数量");
        return false;
    }
    if (count < 1 || count > DM_LINK_MAX_AXES) {
        snprintf(msg, msg_len, "轴数量必须为 1..%u", (unsigned)DM_LINK_MAX_AXES);
        return false;
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "打开配置命名空间失败: %s", esp_err_to_name(err));
        return false;
    }
    err = nvs_set_u32(h, AXIS_COUNT_KEY, count);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "保存轴数量失败: %s", esp_err_to_name(err));
        return false;
    }
    snprintf(msg, msg_len, "轴数量已保存为 %u；需要重启后生效", (unsigned)count);
    return true;
}

bool config_store_load_axis_config(uint8_t axis, axis_config_t *cfg)
{
    if (!s_ready || !cfg || axis >= DM_LINK_MAX_AXES) return false;
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) return false;
    bool ok = read_axis_config(h, axis, cfg);
    nvs_close(h);
    return ok;
}

bool config_store_save_axis_config(uint8_t axis, const axis_config_t *cfg,
                                   char *msg, size_t msg_len)
{
    if (!s_ready) {
        snprintf(msg, msg_len, "NVS 未初始化，配置未保存");
        return false;
    }
    if (axis >= DM_LINK_MAX_AXES || !config_valid(cfg)) {
        snprintf(msg, msg_len, "轴号/ID/kp/kd 非法，配置未保存");
        return false;
    }
    char key[12];
    make_key(axis, key, sizeof(key));
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "打开配置命名空间失败: %s", esp_err_to_name(err));
        return false;
    }
    err = nvs_set_blob(h, key, cfg, sizeof(*cfg));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "保存轴%u 配置失败: %s",
                 (unsigned)axis, esp_err_to_name(err));
        return false;
    }
    snprintf(msg, msg_len, "轴%u 配置已保存: ESC=0x%02X MST=0x%02X kp=%.2f kd=%.2f",
             (unsigned)axis, (unsigned)cfg->esc_id, (unsigned)cfg->mst_id,
             (double)cfg->kp, (double)cfg->kd);
    return true;
}

bool config_store_load_axis(uint8_t axis, dm_axis_cfg_t *cfg)
{
    if (!cfg) return false;
    axis_config_t full;
    if (!config_store_load_axis_config(axis, &full)) return false;
    cfg->esc_id = full.esc_id;
    cfg->mst_id = full.mst_id;
    return true;
}

bool config_store_save_axis(uint8_t axis, uint32_t esc_id, uint32_t mst_id,
                            char *msg, size_t msg_len)
{
    axis_config_t cfg;
    if (!config_store_load_axis_config(axis, &cfg)) {
        config_store_default_axis_config(axis, &cfg);
    }
    cfg.esc_id = esc_id;
    cfg.mst_id = mst_id;
    return config_store_save_axis_config(axis, &cfg, msg, msg_len);
}

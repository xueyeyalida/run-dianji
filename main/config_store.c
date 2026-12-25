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
    if (err == ESP_ERR_NVS_NO_FREE_PAGES) {
        // 无空闲页只能擦除重建，否则 NVS 无法继续写入。
        ESP_LOGW(TAG, "NVS 无空闲页，擦除重建: %s", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    } else if (err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // 版本不兼容通常是更新固件写过 NVS；整片擦除会丢失轴 ID/kp/kd/轴数量。
        // 这里保守处理：不自动擦除，按默认 1 轴启动，保留 NVS 数据待人工处理。
        ESP_LOGE(TAG, "NVS 版本不兼容(%s)，为避免擦除轴配置本次不自动整片擦除；"
                      "将以默认 1 轴配置启动，NVS 配置暂不可用。"
                      "如确认要清空 NVS，请手动执行 idf.py erase-flash 后重新烧录",
                 esp_err_to_name(err));
        s_ready = false;
        return;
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

// 两个轴的 ESC_ID/MST_ID 集合有任意重叠都算冲突：控制帧按 ESC_ID 发送，
// 反馈帧按 MST_ID 分发，交叉相同同样会导致帧被错误归属。
static bool id_pair_conflicts(uint32_t esc_a, uint32_t mst_a,
                              uint32_t esc_b, uint32_t mst_b)
{
    return esc_a == esc_b || esc_a == mst_b ||
           mst_a == esc_b || mst_a == mst_b;
}

static bool read_axis_config(nvs_handle_t h, uint8_t axis, axis_config_t *cfg)
{
    char key[12];
    make_key(axis, key, sizeof(key));
    size_t len = sizeof(*cfg);
    esp_err_t err = nvs_get_blob(h, key, cfg, &len);
    if (err == ESP_OK) {
        return len == sizeof(*cfg) && config_valid(cfg);
    }
    if (err != ESP_ERR_NVS_NOT_FOUND) {
        // 新格式 key 存在但读取异常/长度不符：不静默回退到旧 key，避免用回旧 ID
        return false;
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
    // 校验将要启用的每个轴都有合法配置，且 ESC/MST 互不冲突
    axis_config_t cfgs[DM_LINK_MAX_AXES];
    for (uint8_t i = 0; i < count; i++) {
        if (!config_store_load_axis_config(i, &cfgs[i])) {
            if (i != 0) {
                snprintf(msg, msg_len, "轴%u 还没有配置，请先用 axis add 添加", (unsigned)i);
                return false;
            }
            config_store_default_axis_config(0, &cfgs[0]);
        }
    }
    for (uint8_t i = 0; i < count; i++) {
        for (uint8_t j = 0; j < i; j++) {
            if (id_pair_conflicts(cfgs[i].esc_id, cfgs[i].mst_id,
                                  cfgs[j].esc_id, cfgs[j].mst_id)) {
                snprintf(msg, msg_len, "轴%u 与轴%u 的 ESC/MST ID 冲突，轴数量未保存",
                         (unsigned)i, (unsigned)j);
                return false;
            }
        }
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
    snprintf(msg, msg_len, "轴数量已保存为 %u；与当前运行轴数量不同时需重启后生效", (unsigned)count);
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

bool config_store_id_conflicts(uint8_t self_axis, uint32_t esc_id, uint32_t mst_id)
{
    if (!s_ready || self_axis >= DM_LINK_MAX_AXES) return false;
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return false;
    uint32_t limit = 1;
    if (nvs_get_u32(h, AXIS_COUNT_KEY, &limit) != ESP_OK ||
        limit < 1 || limit > DM_LINK_MAX_AXES) {
        limit = 1;
    }
    bool conflict = false;
    for (uint8_t i = 0; i < (uint8_t)limit && !conflict; i++) {
        if (i == self_axis) continue;
        axis_config_t other;
        if (!read_axis_config(h, i, &other)) {
            if (i != 0) continue;
            // 轴0 没有 NVS 配置时上电会使用编译期默认 ID(0x01/0)，也要参与冲突检查
            config_store_default_axis_config(0, &other);
        }
        conflict = id_pair_conflicts(esc_id, mst_id, other.esc_id, other.mst_id);
    }
    nvs_close(h);
    return conflict;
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
    if (config_store_id_conflicts(axis, cfg->esc_id, cfg->mst_id)) {
        snprintf(msg, msg_len, "轴%u 的 ESC/MST ID 与其他轴冲突，配置未保存",
                 (unsigned)axis);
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

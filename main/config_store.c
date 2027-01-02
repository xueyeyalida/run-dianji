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
static const char *ALL_CONFIG_KEY = "cfg_all";
static const uint32_t CONFIG_BLOB_MAGIC = 0x54303038u; // "T008"
static const uint16_t CONFIG_BLOB_VERSION = 1u;
static bool s_ready = false;
static bool s_config_invalid = false;

typedef struct {
    uint32_t esc_id;
    uint32_t mst_id;
} axis_id_blob_t;

// 统一配置：一次 NVS blob 保存全部轴的 ESC/MST/kp/kd 和运行轴数。
// 旧版 cfg0..cfg7 + axis_count 仍可读取并自动迁移；迁移后以 cfg_all 为准。
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    axis_config_t axes[DM_LINK_MAX_AXES];
} config_blob_t;

#define GROUP_PRESET_MAGIC 0x47525038u // "GRP8"
#define GROUP_PRESET_VERSION 1u
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t id;
    uint8_t mask;
    float p[DM_LINK_MAX_AXES];
    float v[DM_LINK_MAX_AXES];
    float kp[DM_LINK_MAX_AXES];
    float kd[DM_LINK_MAX_AXES];
    float t_ff[DM_LINK_MAX_AXES];
} group_preset_blob_t;

static void migrate_legacy_if_needed(void);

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
    migrate_legacy_if_needed();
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

static bool config_blob_valid(const config_blob_t *blob)
{
    if (!blob || blob->magic != CONFIG_BLOB_MAGIC ||
        blob->version != CONFIG_BLOB_VERSION ||
        blob->count < 1 || blob->count > DM_LINK_MAX_AXES) {
        return false;
    }
    for (uint8_t i = 0; i < blob->count; i++) {
        if (!config_valid(&blob->axes[i])) return false;
        for (uint8_t j = 0; j < i; j++) {
            if (id_pair_conflicts(blob->axes[i].esc_id, blob->axes[i].mst_id,
                                  blob->axes[j].esc_id, blob->axes[j].mst_id)) {
                return false;
            }
        }
    }
    return true;
}

typedef enum {
    CFG_BLOB_MISSING = 0,
    CFG_BLOB_OK = 1,
    CFG_BLOB_INVALID = 2,
} cfg_blob_state_t;

// 旧版统一配置（DM_LINK_MAX_AXES=8 时写入的 cfg_all）：升级到 12 轴后
// 尺寸变了，这里按旧结构读出并把前 count 轴迁移到新结构，避免丢已有轴配置。
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    axis_config_t axes[8];
} config_blob_v1_8_t;

static cfg_blob_state_t read_config_blob_state(nvs_handle_t h, config_blob_t *blob)
{
    size_t len = sizeof(*blob);
    memset(blob, 0, sizeof(*blob));
    esp_err_t err = nvs_get_blob(h, ALL_CONFIG_KEY, blob, &len);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return CFG_BLOB_MISSING;
    }
    if (err == ESP_OK && len == sizeof(config_blob_v1_8_t) && len != sizeof(*blob)) {
        config_blob_v1_8_t old;
        size_t old_len = sizeof(old);
        memset(&old, 0, sizeof(old));
        esp_err_t err2 = nvs_get_blob(h, ALL_CONFIG_KEY, &old, &old_len);
        if (err2 == ESP_OK && old_len == sizeof(old) &&
            old.magic == CONFIG_BLOB_MAGIC && old.version == CONFIG_BLOB_VERSION &&
            old.count >= 1 && old.count <= 8) {
            blob->magic = old.magic;
            blob->version = old.version;
            blob->count = old.count;
            for (uint8_t i = 0; i < old.count; i++) blob->axes[i] = old.axes[i];
            if (config_blob_valid(blob)) {
                ESP_LOGW(TAG, "检测到旧版8轴配置，已迁移到12轴布局（%u 轴）",
                         (unsigned)blob->count);
                return CFG_BLOB_OK;
            }
        }
        return CFG_BLOB_INVALID;
    }
    if (err != ESP_OK || len != sizeof(*blob) || !config_blob_valid(blob)) {
        return CFG_BLOB_INVALID;
    }
    return CFG_BLOB_OK;
}



static bool write_config_blob(nvs_handle_t h, const config_blob_t *blob)
{
    esp_err_t err = nvs_set_blob(h, ALL_CONFIG_KEY, blob, sizeof(*blob));
    if (err == ESP_OK) err = nvs_commit(h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "保存统一配置失败: %s", esp_err_to_name(err));
    }
    return err == ESP_OK;
}

static bool read_legacy_axis_config(nvs_handle_t h, uint8_t axis,
                                    axis_config_t *cfg)
{
    char key[12];
    make_key(axis, key, sizeof(key));
    size_t len = sizeof(*cfg);
    esp_err_t err = nvs_get_blob(h, key, cfg, &len);
    if (err == ESP_OK) {
        return len == sizeof(*cfg) && config_valid(cfg);
    }
    if (err != ESP_ERR_NVS_NOT_FOUND) {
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

static bool read_legacy_axis_count(nvs_handle_t h, uint8_t *count)
{
    uint32_t c = 1;
    esp_err_t err = nvs_get_u32(h, AXIS_COUNT_KEY, &c);
    if (err != ESP_OK) {
        *count = 1;
        return false;
    }
    if (c < 1 || c > DM_LINK_MAX_AXES) {
        ESP_LOGW(TAG, "NVS 轴数量非法(%u)，使用默认 1", (unsigned)c);
        c = 1;
    }
    *count = (uint8_t)c;
    return true;
}

// 读取当前生效配置；优先 cfg_all，否则用旧格式构造并返回内存中的统一结构。
static void load_effective_blob(nvs_handle_t h, config_blob_t *blob)
{
    cfg_blob_state_t state = read_config_blob_state(h, blob);
    if (state == CFG_BLOB_OK) {
        s_config_invalid = false;
        return;
    }
    memset(blob, 0, sizeof(*blob));
    blob->magic = CONFIG_BLOB_MAGIC;
    blob->version = CONFIG_BLOB_VERSION;
    if (state == CFG_BLOB_INVALID) {
        // 统一配置存在但损坏/版本不兼容：绝不回退旧 key 去猜测 ID，
        // 否则可能导致电机寻址到别的设备。
        s_config_invalid = true;
        ESP_LOGE(TAG, "cfg_all 损坏或版本不兼容，拒绝回退旧配置；本次按默认单轴启动");
        blob->count = 1;
        config_store_default_axis_config(0, &blob->axes[0]);
        return;
    }
    uint8_t count = 1;
    read_legacy_axis_count(h, &count);
    blob->count = count;
    for (uint8_t i = 0; i < DM_LINK_MAX_AXES; i++) {
        if (!read_legacy_axis_config(h, i, &blob->axes[i])) {
            config_store_default_axis_config(i, &blob->axes[i]);
        }
    }
}

static bool read_axis_config(nvs_handle_t h, uint8_t axis, axis_config_t *cfg)
{
    config_blob_t blob;
    cfg_blob_state_t state = read_config_blob_state(h, &blob);
    if (state == CFG_BLOB_OK) {
        if (axis < DM_LINK_MAX_AXES && config_valid(&blob.axes[axis])) {
            *cfg = blob.axes[axis];
            return true;
        }
        return false;
    }
    if (state == CFG_BLOB_INVALID) {
        s_config_invalid = true;
        return false;
    }
    return read_legacy_axis_config(h, axis, cfg);
}

static void migrate_legacy_if_needed(void)
{
    if (!s_ready) return;
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;

    config_blob_t blob;
    cfg_blob_state_t state = read_config_blob_state(h, &blob);
    if (state == CFG_BLOB_OK) {
        nvs_close(h);
        return;
    }
    if (state == CFG_BLOB_INVALID) {
        // 有统一配置但读坏/版本不符：保留数据，不拿旧 key 覆盖。
        s_config_invalid = true;
        ESP_LOGE(TAG, "cfg_all 损坏，跳过旧配置迁移；保留原始 NVS 数据");
        nvs_close(h);
        return;
    }

    bool has_legacy = false;
    uint32_t c = 0;
    if (nvs_get_u32(h, AXIS_COUNT_KEY, &c) == ESP_OK) {
        has_legacy = true;
    } else {
        for (uint8_t i = 0; i < DM_LINK_MAX_AXES && !has_legacy; i++) {
            char key[12];
            uint8_t probe[32];
            size_t len = sizeof(probe);
            make_key(i, key, sizeof(key));
            if (nvs_get_blob(h, key, probe, &len) == ESP_OK) {
                has_legacy = true;
                break;
            }
            make_legacy_key(i, key, sizeof(key));
            len = sizeof(probe);
            if (nvs_get_blob(h, key, probe, &len) == ESP_OK) {
                has_legacy = true;
            }
        }
    }
    if (has_legacy) {
        load_effective_blob(h, &blob);
        if (s_config_invalid) {
            ESP_LOGE(TAG, "旧配置迁移构造出无效统一配置，放弃写入");
        } else if (write_config_blob(h, &blob)) {
            ESP_LOGI(TAG, "已将旧 NVS 轴配置迁移为 cfg_all（%u 轴）",
                     (unsigned)blob.count);
        }
    }
    nvs_close(h);
}

uint8_t config_store_get_axis_count(void)
{
    if (!s_ready) return 1;
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return 1;
    config_blob_t blob;
    cfg_blob_state_t state = read_config_blob_state(h, &blob);
    if (state == CFG_BLOB_OK) {
        uint8_t count = blob.count;
        nvs_close(h);
        return count;
    }
    if (state == CFG_BLOB_INVALID) {
        s_config_invalid = true;
        ESP_LOGE(TAG, "cfg_all 损坏，轴数量按 1 轴安全启动");
        nvs_close(h);
        return 1;
    }
    uint8_t count = 1;
    read_legacy_axis_count(h, &count);
    nvs_close(h);
    return count;
}

bool config_store_set_axis_count(uint8_t count, char *msg, size_t msg_len)
{
    if (!s_ready) {
        snprintf(msg, msg_len, "NVS 未初始化，无法保存轴数量");
        return false;
    }
    if (s_config_invalid) {
        snprintf(msg, msg_len, "统一配置 cfg_all 损坏/版本不兼容，拒绝写入；请先备份并处理 NVS");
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
    config_blob_t blob;
    load_effective_blob(h, &blob);
    if (s_config_invalid) {
        nvs_close(h);
        snprintf(msg, msg_len, "统一配置 cfg_all 损坏，拒绝覆盖写入");
        return false;
    }
    blob.count = count;
    bool ok = write_config_blob(h, &blob);
    nvs_close(h);
    if (!ok) {
        snprintf(msg, msg_len, "保存统一配置失败");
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
    config_blob_t blob;
    load_effective_blob(h, &blob);
    bool conflict = false;
    for (uint8_t i = 0; i < blob.count && !conflict; i++) {
        if (i == self_axis) continue;
        axis_config_t other = blob.axes[i];
        if (!config_valid(&other)) {
            if (i != 0) continue;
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
    if (s_config_invalid) {
        snprintf(msg, msg_len, "统一配置 cfg_all 损坏/版本不兼容，拒绝写入；请先备份并处理 NVS");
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
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "打开配置命名空间失败: %s", esp_err_to_name(err));
        return false;
    }
    config_blob_t blob;
    load_effective_blob(h, &blob);
    if (s_config_invalid) {
        nvs_close(h);
        snprintf(msg, msg_len, "统一配置 cfg_all 损坏/版本不兼容，拒绝覆盖写入");
        return false;
    }
    blob.axes[axis] = *cfg;
    bool ok = write_config_blob(h, &blob);
    nvs_close(h);
    if (!ok) {
        snprintf(msg, msg_len, "保存轴%u配置失败", (unsigned)axis);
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

static void make_group_preset_key(uint8_t id, char *key, size_t key_len)
{
    snprintf(key, key_len, "grp%u", (unsigned)id);
}

static bool group_preset_valid(const group_preset_t *p)
{
    if (!p || p->mask == 0) {
        return false;
    }
    for (uint8_t i = 0; i < DM_LINK_MAX_AXES; i++) {
        if (!isfinite(p->p[i]) || !isfinite(p->v[i]) ||
            !isfinite(p->kp[i]) || !isfinite(p->kd[i]) ||
            !isfinite(p->t_ff[i])) {
            return false;
        }
        if (p->kp[i] > 0.0f || p->kp[i] < 0.0f ||
            p->kd[i] < 0.0f || p->kd[i] > 5.0f) {
            return false;
        }
    }
    return true;
}

bool config_store_save_group_preset(uint8_t id, const group_preset_t *preset,
                                    char *msg, size_t msg_len)
{
    if (!s_ready) {
        snprintf(msg, msg_len, "NVS 未初始化，组预设未保存");
        return false;
    }
    if (id >= GROUP_PRESET_MAX || !group_preset_valid(preset)) {
        snprintf(msg, msg_len, "组预设 id 或 mask/参数非法，未保存");
        return false;
    }
    group_preset_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = GROUP_PRESET_MAGIC;
    blob.version = GROUP_PRESET_VERSION;
    blob.id = id;
    blob.mask = preset->mask;
    memcpy(blob.p, preset->p, sizeof(blob.p));
    memcpy(blob.v, preset->v, sizeof(blob.v));
    memcpy(blob.kp, preset->kp, sizeof(blob.kp));
    memcpy(blob.kd, preset->kd, sizeof(blob.kd));
    memcpy(blob.t_ff, preset->t_ff, sizeof(blob.t_ff));
    char key[12];
    make_group_preset_key(id, key, sizeof(key));
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "打开 NVS 失败: %s", esp_err_to_name(err));
        return false;
    }
    err = nvs_set_blob(h, key, &blob, sizeof(blob));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "保存组预设%u失败: %s", (unsigned)id, esp_err_to_name(err));
        return false;
    }
    snprintf(msg, msg_len, "组预设%u 已保存: mask=0x%02X", (unsigned)id,
             (unsigned)preset->mask);
    return true;
}

bool config_store_load_group_preset(uint8_t id, group_preset_t *preset,
                                    char *msg, size_t msg_len)
{
    if (!s_ready || !preset || id >= GROUP_PRESET_MAX) {
        if (msg && msg_len) snprintf(msg, msg_len, "组预设参数非法");
        return false;
    }
    char key[12];
    make_group_preset_key(id, key, sizeof(key));
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        if (msg && msg_len) snprintf(msg, msg_len, "打开 NVS 失败");
        return false;
    }
    group_preset_blob_t blob;
    size_t len = sizeof(blob);
    esp_err_t err = nvs_get_blob(h, key, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(blob) ||
        blob.magic != GROUP_PRESET_MAGIC || blob.version != GROUP_PRESET_VERSION ||
        blob.id != id) {
        if (msg && msg_len) snprintf(msg, msg_len, "组预设%u 不存在或格式不匹配", (unsigned)id);
        return false;
    }
    memset(preset, 0, sizeof(*preset));
    preset->mask = blob.mask;
    memcpy(preset->p, blob.p, sizeof(preset->p));
    memcpy(preset->v, blob.v, sizeof(preset->v));
    memcpy(preset->kp, blob.kp, sizeof(preset->kp));
    memcpy(preset->kd, blob.kd, sizeof(preset->kd));
    memcpy(preset->t_ff, blob.t_ff, sizeof(preset->t_ff));
    if (!group_preset_valid(preset)) {
        if (msg && msg_len) snprintf(msg, msg_len, "组预设%u 内容非法", (unsigned)id);
        return false;
    }
    if (msg && msg_len) snprintf(msg, msg_len, "组预设%u 已加载: mask=0x%02X",
                                 (unsigned)id, (unsigned)preset->mask);
    return true;
}

bool config_store_erase_group_preset(uint8_t id, char *msg, size_t msg_len)
{
    if (!s_ready || id >= GROUP_PRESET_MAX) {
        if (msg && msg_len) snprintf(msg, msg_len, "组预设参数非法");
        return false;
    }
    char key[12];
    make_group_preset_key(id, key, sizeof(key));
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        if (msg && msg_len) snprintf(msg, msg_len, "打开 NVS 失败");
        return false;
    }
    esp_err_t err = nvs_erase_key(h, key);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) {
        if (msg && msg_len) snprintf(msg, msg_len, "清除组预设%u失败: %s",
                                     (unsigned)id, esp_err_to_name(err));
        return false;
    }
    if (msg && msg_len) snprintf(msg, msg_len, "组预设%u 已清除", (unsigned)id);
    return true;
}

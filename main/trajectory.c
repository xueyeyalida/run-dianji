#include "trajectory.h"
#include "dm_link.h"

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_crc.h"

static const char *TAG = "traj";

#define TRAJ_MAX_POINTS 6000
#define TRAJ_SAMPLE_MS  20
#define TRAJ_MAX_PLAY_MS (60u * 60u * 1000u) // 慢放后最长 1 小时，防止时长溢出/无休止回放
#define TRAJ_FLASH_PARTITION "traj"
#define TRAJ_FLASH_MAGIC 0x544A5241u
#define TRAJ_FLASH_VERSION 1u
#define TRAJ_FLASH_HEADER_SIZE 256u

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t header_size;
    uint32_t point_count;
    uint32_t sample_ms;
    uint32_t axis;
    float pmax;
    float first_raw;
    uint32_t data_crc32;
    uint32_t reserved[8];
} traj_flash_header_t;

typedef struct {
    uint32_t t_ms;
    float pos_rel;
} traj_point_t;

static traj_point_t s_points[TRAJ_MAX_POINTS];
static volatile size_t s_count = 0;
static volatile bool s_recording = false;
static volatile bool s_record_stop = false;
static volatile bool s_buffer_full = false;
static uint8_t s_axis = 0;
static float s_first_raw = 0.0f;
static float s_pmax = 0.0f;
static char s_error[80] = {0};

static float wrap_to_range(float v, float pmax)
{
    if (!isfinite(v) || !isfinite(pmax) || pmax <= 0.0f) return v;
    if (v >= -pmax && v <= pmax) return v;
    float span = 2.0f * pmax;
    if (!isfinite(span) || span <= 0.0f) return v;
    float r = fmodf(v + pmax, span);
    if (r < 0.0f) r += span;
    return r - pmax;
}

static float wrap_delta(float delta, float pmax)
{
    return wrap_to_range(delta, pmax);
}

// 中段静止段诊断：只统计、提示，不自动删除（停顿可能是机构需要）。
#define TRAJ_STALL_EPS_RAD 0.002f
#define TRAJ_STALL_MIN_MS  200u

typedef struct {
    uint32_t count;
    uint32_t total_points;
    uint32_t total_ms;
    uint32_t max_ms;
    float max_pos_rel;
} traj_stall_t;

static void scan_mid_stalls(traj_stall_t *out)
{
    memset(out, 0, sizeof(*out));
    const size_t n = s_count;
    if (n < 3) {
        return;
    }
    size_t i = 1;
    while (i + 1 < n) {
        const float run_pos = s_points[i].pos_rel;
        size_t j = i;
        while (j + 1 < n &&
               fabsf(s_points[j + 1].pos_rel - run_pos) < TRAJ_STALL_EPS_RAD) {
            j++;
        }
        // 不把首点/末点附近当成中段，且要求确实是连续平台。
        if (j > i && j + 1 < n) {
            uint32_t dur = s_points[j].t_ms - s_points[i].t_ms;
            if (dur >= TRAJ_STALL_MIN_MS) {
                out->count++;
                out->total_points += (uint32_t)(j - i + 1);
                out->total_ms += dur;
                if (dur > out->max_ms) {
                    out->max_ms = dur;
                    out->max_pos_rel = run_pos;
                }
            }
        }
        i = j + 1;
    }
}

static void format_stall_hint(char *buf, size_t len, const traj_stall_t *st)
{
    if (!st || st->count == 0) {
        snprintf(buf, len, "；中段静止:无");
        return;
    }
    snprintf(buf, len,
             "；中段静止%u段,共%.1fs,最长%.1fs@%.3frad,未删除",
             (unsigned)st->count,
             (double)st->total_ms / 1000.0,
             (double)st->max_ms / 1000.0,
             (double)st->max_pos_rel);
}

static void record_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t t0_us = (uint32_t)esp_timer_get_time();
    float prev_raw = s_first_raw;
    float cumulative = 0.0f;
    size_t count = 1;

    s_points[0].t_ms = 0;
    s_points[0].pos_rel = 0.0f;
    s_count = 1;

    while (!s_record_stop) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TRAJ_SAMPLE_MS));

        if (dm_link_is_estopped()) {
            snprintf(s_error, sizeof(s_error), "示教中触发急停");
            break;
        }

        dm_motor_t m;
        dm_link_get_status_axis(s_axis, &m);
        if (!m.online) {
            snprintf(s_error, sizeof(s_error), "示教中电机离线");
            break;
        }
        if (m.fb_err >= 5) {
            snprintf(s_error, sizeof(s_error), "示教中反馈故障码=0x%X", m.fb_err);
            break;
        }
        if (m.enabled || m.fb_err == 1) {
            snprintf(s_error, sizeof(s_error), "示教中电机被使能，已停止记录");
            break;
        }
        if (!isfinite(m.pos)) {
            snprintf(s_error, sizeof(s_error), "示教中反馈位置非法");
            break;
        }
        if (s_count >= TRAJ_MAX_POINTS) {
            s_buffer_full = true;
            break;
        }

        uint32_t t_ms = (uint32_t)((uint32_t)esp_timer_get_time() - t0_us) / 1000u;
        if (t_ms <= s_points[count - 1].t_ms) {
            continue; // 同一毫秒内的追赶采样，跳过以保持时间戳严格递增
        }
        cumulative += wrap_delta(m.pos - prev_raw, s_pmax);
        if (!isfinite(cumulative)) {
            snprintf(s_error, sizeof(s_error), "示教中位置累计溢出");
            break;
        }
        prev_raw = m.pos;
        s_points[count].t_ms = t_ms;
        s_points[count].pos_rel = cumulative;
        count++;
        s_count = count;
    }

    s_recording = false;
    vTaskDelete(NULL);
}

bool trajectory_record_start(uint8_t axis, char *msg, size_t msg_len)
{
    if (s_recording) {
        snprintf(msg, msg_len, "示教记录已经在运行");
        return false;
    }
    if (axis >= dm_link_get_axis_count()) {
        snprintf(msg, msg_len, "轴号非法");
        return false;
    }
    if (dm_link_is_estopped()) {
        snprintf(msg, msg_len, "急停锁存中，先执行 estop clear");
        return false;
    }

    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);
    if (!m.online) {
        snprintf(msg, msg_len, "拒绝示教: 电机当前离线");
        return false;
    }
    if (!m.ranges_ok) {
        snprintf(msg, msg_len, "拒绝示教: 量程/模式尚未确认");
        return false;
    }
    if (m.fb_err >= 5) {
        snprintf(msg, msg_len, "拒绝示教: 反馈故障码=0x%X", m.fb_err);
        return false;
    }
    if (m.enabled || m.fb_err == 1) {
        snprintf(msg, msg_len, "拒绝示教: 请先 disable，示教记录期间电机必须失能");
        return false;
    }
    if (!isfinite(m.p_max) || m.p_max <= 0.0f) {
        snprintf(msg, msg_len, "拒绝示教: PMAX 无效");
        return false;
    }
    if (!isfinite(m.pos)) {
        snprintf(msg, msg_len, "拒绝示教: 反馈位置非法");
        return false;
    }

    s_axis = axis;
    s_first_raw = m.pos;
    s_pmax = m.p_max;
    s_count = 0;
    s_record_stop = false;
    s_buffer_full = false;
    s_error[0] = '\0';
    s_recording = true;

    if (xTaskCreate(record_task, "traj_rec", 4096, NULL, 4, NULL) != pdPASS) {
        s_recording = false;
        snprintf(msg, msg_len, "创建示教记录任务失败");
        return false;
    }
    snprintf(msg, msg_len, "示教记录已开始（轴%u，50Hz）；手动移动后执行 teach stop",
             (unsigned)axis);
    return true;
}

bool trajectory_record_stop(char *msg, size_t msg_len)
{
    if (!s_recording) {
        if (s_error[0] != '\0') {
            uint32_t duration = (s_count > 0) ? s_points[s_count - 1].t_ms : 0;
            snprintf(msg, msg_len, "示教记录已中止: %s（%u 点，%.1f 秒）",
                     s_error, (unsigned)s_count, (double)duration / 1000.0);
            return false;
        }
        if (s_buffer_full) {
            uint32_t duration = (s_count > 0) ? s_points[s_count - 1].t_ms : 0;
            snprintf(msg, msg_len,
                     "示教记录完成（缓冲区已满）: %u 点，%.1f 秒；请先把轴回到示教起点附近再 play",
                     (unsigned)s_count, (double)duration / 1000.0);
            return true;
        }
        snprintf(msg, msg_len, "当前没有示教记录");
        return false;
    }
    s_record_stop = true;
    for (int i = 0; i < 100 && s_recording; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (s_recording) {
        snprintf(msg, msg_len, "停止示教超时");
        return false;
    }

    uint32_t duration = (s_count > 0) ? s_points[s_count - 1].t_ms : 0;
    if (s_error[0] != '\0') {
        snprintf(msg, msg_len, "示教记录中止: %s（%u 点，%.1f 秒）",
                 s_error, (unsigned)s_count, (double)duration / 1000.0);
        return false;
    }

    float min_rel = 0.0f, max_rel = 0.0f;
    for (size_t i = 0; i < s_count; i++) {
        if (i == 0 || s_points[i].pos_rel < min_rel) min_rel = s_points[i].pos_rel;
        if (i == 0 || s_points[i].pos_rel > max_rel) max_rel = s_points[i].pos_rel;
    }
    const char *warning = "";
    bool trimmed = false;
    if (max_rel - min_rel < 0.005f) {
        warning = "；警告:几乎未动";
    } else if (s_count >= 2) {
        // 操作员常常先停一会儿再手动转；play 会原样复现这段开头静止，
        // 看起来像“使能后一直嗡响不动”。裁掉首尾静止段，只保留实际运动。
        const float trim_eps = 0.002f;
        size_t first = 0;
        size_t last = s_count - 1;
        const float p0 = s_points[0].pos_rel;
        const float pn = s_points[last].pos_rel;
        while (first + 1 < s_count &&
               fabsf(s_points[first].pos_rel - p0) < trim_eps) {
            first++;
        }
        while (last > first &&
               fabsf(s_points[last].pos_rel - pn) < trim_eps) {
            last--;
        }
        size_t new_count = last - first + 1;
        if (new_count >= 2 && (first > 0 || last + 1 < s_count)) {
            float new_first_rel = s_points[first].pos_rel;
            s_first_raw = wrap_to_range(s_first_raw + new_first_rel, s_pmax);
            if (first > 0) {
                memmove(s_points, &s_points[first],
                        new_count * sizeof(s_points[0]));
            }
            uint32_t t_first = s_points[0].t_ms;
            for (size_t i = 0; i < new_count; i++) {
                s_points[i].t_ms -= t_first;
                s_points[i].pos_rel -= new_first_rel;
            }
            s_count = new_count;
            duration = s_points[s_count - 1].t_ms;
            trimmed = true;
        }
    }
    traj_stall_t stall;
    scan_mid_stalls(&stall);
    char stall_hint[96];
    format_stall_hint(stall_hint, sizeof(stall_hint), &stall);
    snprintf(msg, msg_len, "示教完成%s: %u点, %.1fs, 范围%.3frad%s%s%s；回起点后play",
             s_buffer_full ? "(满)" : "",
             (unsigned)s_count, (double)duration / 1000.0,
             (double)(max_rel - min_rel), warning,
             trimmed ? ",已裁首尾静止" : "", stall_hint);
    return true;
}

bool trajectory_is_recording(void)
{
    return s_recording;
}

bool trajectory_has_data(void)
{
    return s_count >= 2;
}

size_t trajectory_point_count(void)
{
    return s_count;
}

void trajectory_clear(void)
{
    if (s_recording) return;
    s_count = 0;
    s_error[0] = '\0';
    s_buffer_full = false;
}

static const esp_partition_t *find_traj_partition(void)
{
    return esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                    (esp_partition_subtype_t)0x40,
                                    TRAJ_FLASH_PARTITION);
}

static bool any_motor_enabled(void)
{
    for (uint8_t a = 0; a < dm_link_get_axis_count(); a++) {
        dm_motor_t m;
        dm_link_get_status_axis(a, &m);
        if (m.enabled) return true;
    }
    return false;
}

static bool flash_motor_safe(char *msg, size_t msg_len)
{
    if (any_motor_enabled()) {
        snprintf(msg, msg_len, "拒绝操作 Flash: 请先 disable 所有电机");
        return false;
    }
    return true;
}

bool trajectory_save(char *msg, size_t msg_len)
{
    if (s_recording) {
        snprintf(msg, msg_len, "示教记录进行中，不能保存");
        return false;
    }
    if (!flash_motor_safe(msg, msg_len)) return false;
    if (!trajectory_has_data()) {
        snprintf(msg, msg_len, "没有可保存的轨迹");
        return false;
    }
    if (s_error[0] != '\0') {
        snprintf(msg, msg_len, "轨迹有错误，拒绝保存: %s", s_error);
        return false;
    }
    const esp_partition_t *part = find_traj_partition();
    if (!part) {
        snprintf(msg, msg_len, "未找到 Flash 分区 '%s'（需要重新烧录分区表）",
                 TRAJ_FLASH_PARTITION);
        return false;
    }
    size_t data_len = (size_t)s_count * sizeof(traj_point_t);
    if (TRAJ_FLASH_HEADER_SIZE + data_len > part->size) {
        snprintf(msg, msg_len, "Flash 分区空间不足");
        return false;
    }

    traj_flash_header_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = TRAJ_FLASH_MAGIC;
    hdr.version = TRAJ_FLASH_VERSION;
    hdr.header_size = TRAJ_FLASH_HEADER_SIZE;
    hdr.point_count = (uint32_t)s_count;
    hdr.sample_ms = TRAJ_SAMPLE_MS;
    hdr.axis = s_axis;
    hdr.pmax = s_pmax;
    hdr.first_raw = s_first_raw;
    hdr.data_crc32 = esp_crc32_le(0, (const uint8_t *)s_points, (uint32_t)data_len);

    // 只擦除本次要写入的范围（按 4KB 扇区向上取整），避免整分区擦除长时间
    // 关闭 Flash cache 拖慢控制/接收任务。
    size_t erase_len = TRAJ_FLASH_HEADER_SIZE + data_len;
    erase_len = (erase_len + 4095u) & ~(size_t)4095u;
    if (erase_len > part->size) erase_len = part->size;
    esp_err_t err = esp_partition_erase_range(part, 0, erase_len);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "擦除轨迹分区失败: %s", esp_err_to_name(err));
        return false;
    }
    // 先写数据、最后写头(含 magic)：头是提交记录，写到一半掉电时
    // 擦除后的 magic 仍是 0xFF，load 会判定为"没有数据"，不会读到半成品。
    err = esp_partition_write(part, TRAJ_FLASH_HEADER_SIZE, s_points, data_len);
    if (err == ESP_OK) {
        err = esp_partition_write(part, 0, &hdr, sizeof(hdr));
    }
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "写入轨迹失败: %s", esp_err_to_name(err));
        return false;
    }
    snprintf(msg, msg_len, "轨迹已保存到 Flash: %u 点，%.1f 秒，轴%u",
             (unsigned)s_count,
             (double)(s_points[s_count - 1].t_ms) / 1000.0,
             (unsigned)s_axis);
    return true;
}

bool trajectory_load(char *msg, size_t msg_len)
{
    if (s_recording) {
        snprintf(msg, msg_len, "示教记录进行中，不能加载");
        return false;
    }
    if (!flash_motor_safe(msg, msg_len)) return false;
    const esp_partition_t *part = find_traj_partition();
    if (!part) {
        snprintf(msg, msg_len, "未找到 Flash 分区 '%s'（需要重新烧录分区表）",
                 TRAJ_FLASH_PARTITION);
        return false;
    }

    traj_flash_header_t hdr;
    esp_err_t err = esp_partition_read(part, 0, &hdr, sizeof(hdr));
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "读取轨迹头失败: %s", esp_err_to_name(err));
        return false;
    }
    if (hdr.magic != TRAJ_FLASH_MAGIC) {
        snprintf(msg, msg_len, "Flash 中没有轨迹数据");
        return false;
    }
    if (hdr.version != TRAJ_FLASH_VERSION ||
        hdr.header_size != TRAJ_FLASH_HEADER_SIZE ||
        hdr.point_count < 2 || hdr.point_count > TRAJ_MAX_POINTS ||
        hdr.axis >= dm_link_get_axis_count() ||
        !isfinite(hdr.pmax) || hdr.pmax <= 0.0f ||
        !isfinite(hdr.first_raw) ||
        hdr.sample_ms != TRAJ_SAMPLE_MS) {
        snprintf(msg, msg_len, "Flash 轨迹头无效或版本不匹配");
        return false;
    }
    size_t data_len = (size_t)hdr.point_count * sizeof(traj_point_t);
    if (TRAJ_FLASH_HEADER_SIZE + data_len > part->size) {
        snprintf(msg, msg_len, "Flash 轨迹长度越界");
        return false;
    }

    // 先流式校验 CRC，校验通过后再覆盖 RAM 里的当前轨迹。
    uint8_t chunk[256];
    uint32_t crc = 0;
    for (size_t off = 0; off < data_len; off += sizeof(chunk)) {
        size_t n = data_len - off;
        if (n > sizeof(chunk)) n = sizeof(chunk);
        err = esp_partition_read(part, TRAJ_FLASH_HEADER_SIZE + off,
                                 chunk, n);
        if (err != ESP_OK) {
            snprintf(msg, msg_len, "读取轨迹数据失败: %s", esp_err_to_name(err));
            return false;
        }
        crc = esp_crc32_le(crc, chunk, (uint32_t)n);
    }
    if (crc != hdr.data_crc32) {
        snprintf(msg, msg_len, "Flash 轨迹 CRC 校验失败");
        return false;
    }
    err = esp_partition_read(part, TRAJ_FLASH_HEADER_SIZE, s_points, data_len);
    if (err != ESP_OK) {
        // s_points 可能已被部分覆盖，清空 RAM 轨迹避免留下半新半旧的数据
        s_count = 0;
        snprintf(s_error, sizeof(s_error), "Flash 轨迹读取失败");
        snprintf(msg, msg_len, "读取轨迹数据失败: %s，已清空 RAM 轨迹",
                 esp_err_to_name(err));
        return false;
    }
    // 校验数据点：首点 t=0、时间戳严格递增、位置有限，避免坏数据进入回放
    bool points_ok = (s_points[0].t_ms == 0) && isfinite(s_points[0].pos_rel);
    for (size_t i = 1; points_ok && i < (size_t)hdr.point_count; i++) {
        if (s_points[i].t_ms <= s_points[i - 1].t_ms ||
            !isfinite(s_points[i].pos_rel)) {
            points_ok = false;
        }
    }
    if (!points_ok) {
        s_count = 0;
        snprintf(s_error, sizeof(s_error), "Flash 轨迹数据非法");
        snprintf(msg, msg_len, "Flash 轨迹数据非法，已丢弃（RAM 轨迹已清空）");
        return false;
    }

    s_axis = (uint8_t)hdr.axis;
    s_first_raw = hdr.first_raw;
    s_pmax = hdr.pmax;
    s_count = hdr.point_count;
    s_buffer_full = (s_count >= TRAJ_MAX_POINTS);
    s_error[0] = '\0';
    snprintf(msg, msg_len,
             "轨迹已从 Flash 加载: %u 点，%.1f 秒，轴%u；需回到示教起点附近才能 play",
             (unsigned)s_count,
             (double)(s_points[s_count - 1].t_ms) / 1000.0,
             (unsigned)s_axis);
    return true;
}

bool trajectory_erase(char *msg, size_t msg_len)
{
    if (s_recording) {
        snprintf(msg, msg_len, "示教记录进行中，不能擦除 Flash");
        return false;
    }
    if (!flash_motor_safe(msg, msg_len)) return false;
    const esp_partition_t *part = find_traj_partition();
    if (!part) {
        snprintf(msg, msg_len, "未找到 Flash 分区 '%s'（需要重新烧录分区表）",
                 TRAJ_FLASH_PARTITION);
        return false;
    }
    // 只擦除头部扇区使 magic 失效即可（load 会判定为没有数据），避免整分区擦除
    // 长时间占用 Flash。
    size_t erase_len = (part->size < 4096) ? part->size : 4096;
    esp_err_t err = esp_partition_erase_range(part, 0, erase_len);
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "擦除轨迹分区失败: %s", esp_err_to_name(err));
        return false;
    }
    snprintf(msg, msg_len, "Flash 轨迹已擦除；RAM 当前轨迹保留，可用 teach clear 清除");
    return true;
}

void trajectory_init(void)
{
    const esp_partition_t *part = find_traj_partition();
    if (!part) {
        ESP_LOGW(TAG, "未找到 Flash 分区 '%s'；轨迹持久化不可用", TRAJ_FLASH_PARTITION);
        return;
    }
    char msg[192];
    if (trajectory_load(msg, sizeof(msg))) {
        ESP_LOGI(TAG, "上电自动加载轨迹: %s", msg);
    } else {
        ESP_LOGI(TAG, "上电未加载轨迹: %s", msg);
    }
}

void trajectory_status(char *msg, size_t msg_len)
{
    uint32_t duration = (s_count > 0) ? s_points[s_count - 1].t_ms : 0;
    traj_stall_t stall;
    scan_mid_stalls(&stall);
    char stall_hint[96];
    format_stall_hint(stall_hint, sizeof(stall_hint), &stall);
    snprintf(msg, msg_len,
             "示教记录: %s，%u 点，%.1f 秒，记录轴=%u%s%s%s%s",
             s_recording ? "运行中" : "空闲",
             (unsigned)s_count, (double)duration / 1000.0, (unsigned)s_axis,
             s_error[0] ? "，错误=" : "", s_error,
             (s_buffer_full && !s_recording) ? "，缓冲区已满" : "",
             stall_hint);
}

bool trajectory_play(uint8_t axis, float kp, float kd,
                     char *msg, size_t msg_len)
{
    if (s_recording) {
        snprintf(msg, msg_len, "示教记录进行中，不能回放");
        return false;
    }
    if (!trajectory_has_data()) {
        snprintf(msg, msg_len, "没有可用轨迹（至少需要 2 个点）");
        return false;
    }
    if (s_error[0] != '\0') {
        snprintf(msg, msg_len, "示教记录有错误，拒绝回放: %s；请重新示教或 teach clear", s_error);
        return false;
    }
    if (axis != s_axis) {
        snprintf(msg, msg_len, "轨迹由轴%u记录，当前轴是轴%u", (unsigned)s_axis, (unsigned)axis);
        return false;
    }
    if (axis != dm_link_get_active_axis()) {
        snprintf(msg, msg_len, "当前轴已切换，请选择记录时的轴");
        return false;
    }
    if (dm_link_is_estopped()) {
        snprintf(msg, msg_len, "急停锁存中，先执行 estop clear");
        return false;
    }
    if (!isfinite(kp) || !isfinite(kd) ||
        kp < 0.0f || kp > 500.0f || kd < 0.001f || kd > 5.0f) {
        snprintf(msg, msg_len, "kp 必须在 0..500，kd 必须在 0.001..5（且为有限数）");
        return false;
    }

    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);
    if (!m.online) {
        snprintf(msg, msg_len, "回放拒绝: 电机离线");
        return false;
    }
    if (!m.ranges_ok) {
        snprintf(msg, msg_len, "回放拒绝: 量程/模式尚未确认");
        return false;
    }
    if (m.fb_err >= 5) {
        snprintf(msg, msg_len, "回放拒绝: 反馈故障码=0x%X", m.fb_err);
        return false;
    }
    if (!isfinite(s_pmax) || s_pmax <= 0.0f) {
        snprintf(msg, msg_len, "回放拒绝: 记录时 PMAX 无效");
        return false;
    }
    if (!isfinite(m.p_max) || m.p_max <= 0.0f ||
        fabsf(m.p_max - s_pmax) > 1e-3f) {
        snprintf(msg, msg_len, "回放拒绝: PMAX 与记录时不一致");
        return false;
    }
    if (!isfinite(m.pos)) {
        snprintf(msg, msg_len, "回放拒绝: 反馈位置非法");
        return false;
    }

    if (m.enabled || m.fb_err == 1) {
        dm_link_disable();
        vTaskDelay(pdMS_TO_TICKS(50));
        dm_link_get_status_axis(axis, &m);
        if (!m.online) {
            snprintf(msg, msg_len, "回放拒绝: 电机离线");
            return false;
        }
    }

    float rel_now = wrap_delta(m.pos - s_first_raw, s_pmax);
    if (fabsf(rel_now) > 0.2f) {
        snprintf(msg, msg_len,
                 "回放拒绝: 当前轴偏离示教起点 %.2f rad；请先把轴手动回到起点附近",
                 (double)rel_now);
        return false;
    }

    // 轨迹里的速度可能来自手动示教；如果超过 spin 限幅，则整体慢放。
    float max_v = 0.0f;
    for (size_t i = 0; i + 1 < s_count; i++) {
        uint32_t dt_ms = (s_points[i + 1].t_ms > s_points[i].t_ms) ?
                         (s_points[i + 1].t_ms - s_points[i].t_ms) : 1;
        float v = fabsf(s_points[i + 1].pos_rel - s_points[i].pos_rel) /
                  ((float)dt_ms / 1000.0f);
        if (!isfinite(v)) {
            snprintf(msg, msg_len, "回放拒绝: 轨迹数据非法");
            return false;
        }
        if (v > max_v) max_v = v;
    }
    float spin_limit = dm_link_get_spin_limit();
    if (!isfinite(spin_limit) || spin_limit <= 0.0f) {
        snprintf(msg, msg_len, "回放拒绝: spin 限幅无效(%.3f)", (double)spin_limit);
        return false;
    }
    float time_scale = 1.0f;
    if (max_v > spin_limit) {
        time_scale = max_v / spin_limit;
    }
    if (!isfinite(time_scale) || time_scale <= 0.0f) {
        snprintf(msg, msg_len, "回放拒绝: 速度缩放系数非法");
        return false;
    }
    uint32_t last_t_ms = s_points[s_count - 1].t_ms;
    if (last_t_ms == 0) {
        snprintf(msg, msg_len, "回放拒绝: 轨迹时长无效");
        return false;
    }
    double scaled_duration_ms = (double)last_t_ms * (double)time_scale;
    if (!isfinite(scaled_duration_ms) ||
        scaled_duration_ms > (double)TRAJ_MAX_PLAY_MS) {
        snprintf(msg, msg_len, "回放拒绝: 慢放后时长 %.1f 秒超过上限 %u 秒",
                 scaled_duration_ms / 1000.0,
                 (unsigned)(TRAJ_MAX_PLAY_MS / 1000u));
        return false;
    }
    uint64_t play_duration_ms = (uint64_t)(scaled_duration_ms + 0.5);
    if (play_duration_ms == 0) play_duration_ms = 1;

    dm_link_enable();
    vTaskDelay(pdMS_TO_TICKS(20));
    dm_link_get_status_axis(axis, &m);
    if (!m.enabled) {
        dm_link_disable();
        snprintf(msg, msg_len, "回放中止: enable 未获反馈确认；已失能");
        return false;
    }
    if (!isfinite(m.pos)) {
        dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
        vTaskDelay(pdMS_TO_TICKS(20));
        dm_link_disable();
        snprintf(msg, msg_len, "回放中止: 反馈位置非法；已清零并失能");
        return false;
    }
    float rel_after = wrap_delta(m.pos - s_first_raw, s_pmax);
    if (fabsf(rel_after) > 0.2f) {
        dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
        vTaskDelay(pdMS_TO_TICKS(20));
        dm_link_disable();
        snprintf(msg, msg_len,
                 "回放中止: 使能后偏离示教起点 %.2f rad（超过 0.2 rad）；已清零并失能",
                 (double)rel_after);
        return false;
    }
    // 回放使用速度伺服：电机 MIT 位置目标固定为 0（kp=0，不参与），
    // v_des = 轨迹前馈 + 外环位置修正。这样不受 ±PMAX 位置目标分支影响，
    // 可以同方向连续多圈；位置反馈用相邻帧差分展开为相对位置。
    float prev_fb = m.pos;
    float pos_actual = 0.0f;

    ESP_LOGI(TAG, "trajectory play(servo): %u points, duration=%.2fs, max_v=%.2f, scale=%.2f, kp_outer=%.2f kd=%.2f",
             (unsigned)s_count,
             (double)last_t_ms / 1000.0,
             (double)max_v, (double)time_scale, (double)kp, (double)kd);

    int64_t start_us = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();
    size_t idx = 0;
    bool aborted = false;
    char reason[80] = {0};
    float last_v_cmd = 0.0f;

    while (true) {
        uint64_t elapsed_ms = (uint64_t)((esp_timer_get_time() - start_us) / 1000);
        if (elapsed_ms >= play_duration_ms) break;
        double src_ms = (double)elapsed_ms / (double)time_scale;
        while (idx + 1 < s_count && (double)s_points[idx + 1].t_ms <= src_ms) {
            idx++;
        }
        dm_link_get_status_axis(axis, &m);
        if (!m.online) {
            snprintf(reason, sizeof(reason), "电机离线/反馈超时");
            aborted = true;
        } else if (m.fb_err >= 5) {
            snprintf(reason, sizeof(reason), "反馈故障码=0x%X", m.fb_err);
            aborted = true;
        } else if (dm_link_is_estopped()) {
            snprintf(reason, sizeof(reason), "急停锁存");
            aborted = true;
        } else if (!m.enabled) {
            snprintf(reason, sizeof(reason), "使能丢失/反馈超时");
            aborted = true;
        } else if (!dm_link_tx_healthy(axis)) {
            snprintf(reason, sizeof(reason), "控制帧连续发送失败");
            aborted = true;
        }
        if (aborted) break;

        float dp = wrap_delta(m.pos - prev_fb, s_pmax);
        if (!isfinite(dp)) {
            snprintf(reason, sizeof(reason), "反馈位置非法");
            aborted = true;
            break;
        }
        prev_fb = m.pos;
        pos_actual += dp;

        float p_rel;
        float v_ff;
        if (idx + 1 >= s_count) {
            p_rel = s_points[s_count - 1].pos_rel;
            v_ff = 0.0f;
        } else {
            uint32_t t0 = s_points[idx].t_ms;
            uint32_t t1 = s_points[idx + 1].t_ms;
            uint32_t dt = (t1 > t0) ? (t1 - t0) : 1;
            float frac = (float)((src_ms - (double)t0) / (double)dt);
            if (frac < 0.0f) frac = 0.0f;
            if (frac > 1.0f) frac = 1.0f;
            p_rel = s_points[idx].pos_rel +
                    (s_points[idx + 1].pos_rel - s_points[idx].pos_rel) * frac;
            v_ff = (float)((double)(s_points[idx + 1].pos_rel - s_points[idx].pos_rel) /
                           ((double)dt / 1000.0) / (double)time_scale);
        }

        // 外环位置修正只产生 v_des，不把位置目标直接交给 MIT 位置环。
        float pos_err = p_rel - pos_actual;
        float v_cmd = v_ff + kp * pos_err;
        if (!isfinite(v_cmd)) {
            snprintf(reason, sizeof(reason), "速度指令非法");
            aborted = true;
            break;
        }
        if (v_cmd > spin_limit) v_cmd = spin_limit;
        if (v_cmd < -spin_limit) v_cmd = -spin_limit;
        last_v_cmd = v_cmd;
        dm_link_set_target(0.0f, v_cmd, 0.0f, kd, 0.0f);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
    }

    if (!aborted) {
        // 正常到达轨迹末尾：用 200ms 线性降到 0，避免直接从最后一帧
        // 速度拽停产生“滴”声/冲击。急停/离线/故障路径已经 aborted，不进入。
        const int64_t ramp_start_us = esp_timer_get_time();
        const uint32_t ramp_ms = 200u;
        TickType_t ramp_wake = xTaskGetTickCount();
        for (;;) {
            int64_t elapsed_ramp_ms = (esp_timer_get_time() - ramp_start_us) / 1000;
            if (elapsed_ramp_ms >= (int64_t)ramp_ms) break;
            dm_link_get_status_axis(axis, &m);
            if (!m.online || !m.enabled || m.fb_err >= 5 ||
                dm_link_is_estopped() || !dm_link_tx_healthy(axis)) {
                snprintf(reason, sizeof(reason), "停止斜坡中异常/急停");
                aborted = true;
                break;
            }
            float frac = 1.0f - (float)elapsed_ramp_ms / (float)ramp_ms;
            float v_ramp = last_v_cmd * frac;
            if (v_ramp > spin_limit) v_ramp = spin_limit;
            if (v_ramp < -spin_limit) v_ramp = -spin_limit;
            dm_link_set_target(0.0f, v_ramp, 0.0f, kd, 0.0f);
            vTaskDelayUntil(&ramp_wake, pdMS_TO_TICKS(5));
        }
    }

    dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(20));
    dm_link_disable();

    if (aborted) {
        snprintf(msg, msg_len, "轨迹回放中止: %s；已清零并失能", reason);
        return false;
    }
    snprintf(msg, msg_len,
             "轨迹回放完成: %u 点，%.1f 秒，速度缩放 %.2fx，外环kp=%.2f kd=%.2f；已清零并失能",
             (unsigned)s_count,
             (double)play_duration_ms / 1000.0,
             (double)time_scale, (double)kp, (double)kd);
    return true;
}

#include "group_traj.h"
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

#define GT_AXIS_COUNT 2u
#define GT_MASK 0x03u
#define GT_HEADER_SIZE 256u
#define GT_MAGIC 0x47545241u // "GTRA"
#define GT_VERSION 1u
#define GT_PARTITION "traj"
// 单轴 trajectory 仍使用分区开头；组轨迹放到其后，避免覆盖。
#define GT_SLOT_A 0x10000u
#define GT_SLOT_B 0x24000u
#define GT_SLOT_SIZE 0x14000u

typedef struct {
    uint32_t t_ms;
    float pos[GT_AXIS_COUNT];
} group_point_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t header_size;
    uint32_t generation;
    uint32_t point_count;
    uint32_t sample_ms;
    uint32_t data_len;
    uint32_t data_crc32;
    uint8_t mask;
    uint8_t axis_count;
    uint16_t reserved0;
    float pmax[GT_AXIS_COUNT];
    float first_raw[GT_AXIS_COUNT];
    uint8_t reserved[GT_HEADER_SIZE - 48u];
} group_header_t;

static group_point_t s_points[GROUP_TRAJ_MAX_POINTS];
static volatile size_t s_count = 0;
static volatile bool s_recording = false;
static volatile bool s_record_stop = false;
static volatile bool s_buffer_full = false;
static float s_first_raw[GT_AXIS_COUNT] = {0};
static float s_pmax[GT_AXIS_COUNT] = {0};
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

static bool axes_ready(char *msg, size_t msg_len, bool require_disabled)
{
    if (dm_link_get_axis_count() < GT_AXIS_COUNT) {
        snprintf(msg, msg_len, "组轨迹需要轴0和轴1，当前轴数=%u",
                 (unsigned)dm_link_get_axis_count());
        return false;
    }
    for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok || m.fb_err >= 5) {
            snprintf(msg, msg_len,
                     "组轨迹拒绝: 轴%u 未就绪(online=%s ranges=%s fb_err=%u)",
                     (unsigned)axis, m.online ? "yes" : "no",
                     m.ranges_ok ? "yes" : "no", (unsigned)m.fb_err);
            return false;
        }
        if (require_disabled && (m.enabled || m.fb_err == 1)) {
            snprintf(msg, msg_len, "组示教要求轴%u 已失能", (unsigned)axis);
            return false;
        }
    }
    return true;
}

static void record_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    int64_t start_us = esp_timer_get_time();
    float prev_raw[GT_AXIS_COUNT];
    float total[GT_AXIS_COUNT] = {0};
    for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
        prev_raw[axis] = s_first_raw[axis];
    }

    while (!s_record_stop) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(GROUP_TRAJ_SAMPLE_MS));
        if (s_record_stop) break;
        if (dm_link_is_estopped()) {
            snprintf(s_error, sizeof(s_error), "组示教中触发急停");
            break;
        }
        if (s_count >= GROUP_TRAJ_MAX_POINTS) {
            s_buffer_full = true;
            break;
        }
        group_point_t p;
        p.t_ms = (uint32_t)((esp_timer_get_time() - start_us) / 1000);
        for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
            dm_motor_t m;
            dm_link_get_status_axis(axis, &m);
            if (!m.online) {
                snprintf(s_error, sizeof(s_error), "组示教中轴%u 离线", (unsigned)axis);
                s_record_stop = true;
                break;
            }
            if (m.fb_err >= 5) {
                snprintf(s_error, sizeof(s_error), "组示教中轴%u 故障码=0x%X",
                         (unsigned)axis, (unsigned)m.fb_err);
                s_record_stop = true;
                break;
            }
            if (m.enabled || m.fb_err == 1) {
                snprintf(s_error, sizeof(s_error), "组示教中轴%u 被使能", (unsigned)axis);
                s_record_stop = true;
                break;
            }
            float dp = wrap_delta(m.pos - prev_raw[axis], s_pmax[axis]);
            if (!isfinite(dp)) {
                snprintf(s_error, sizeof(s_error), "组示教中轴%u 位置非法", (unsigned)axis);
                s_record_stop = true;
                break;
            }
            total[axis] += dp;
            prev_raw[axis] = m.pos;
            p.pos[axis] = total[axis];
        }
        if (s_record_stop) break;
        s_points[s_count++] = p;
    }
    s_recording = false;
}

static void trim_group_points(void)
{
    if (s_count < 3) return;
    const float eps = 0.002f;
    size_t first = 0;
    while (first + 1 < s_count &&
           fabsf(s_points[first + 1].pos[0] - s_points[0].pos[0]) < eps &&
           fabsf(s_points[first + 1].pos[1] - s_points[0].pos[1]) < eps) {
        first++;
    }
    if (first > 0 && first + 1 < s_count) {
        for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
            s_first_raw[axis] = wrap_to_range(
                s_first_raw[axis] + s_points[first].pos[axis], s_pmax[axis]);
        }
        size_t new_count = s_count - first;
        uint32_t t0 = s_points[first].t_ms;
        memmove(s_points, &s_points[first], new_count * sizeof(s_points[0]));
        float base[GT_AXIS_COUNT];
        for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
            base[axis] = s_points[0].pos[axis];
        }
        for (size_t i = 0; i < new_count; i++) {
            s_points[i].t_ms -= t0;
            for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
                s_points[i].pos[axis] -= base[axis];
            }
        }
        s_count = new_count;
    }

    // 删除末尾两轴都不动的点，但至少保留一个运动后的点。
    size_t last = s_count - 1;
    while (last > 1 &&
           fabsf(s_points[last - 1].pos[0] - s_points[last].pos[0]) < eps &&
           fabsf(s_points[last - 1].pos[1] - s_points[last].pos[1]) < eps) {
        last--;
    }
    if (last + 1 < s_count) {
        s_count = last + 1;
    }
    s_points[0].t_ms = 0;
    s_points[0].pos[0] = 0.0f;
    s_points[0].pos[1] = 0.0f;
}

bool group_traj_record_start(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (s_recording) {
        snprintf(msg, msg_len, "组示教记录已在进行");
        return false;
    }
    if (!axes_ready(msg, msg_len, true)) return false;

    s_error[0] = '\0';
    s_buffer_full = false;
    s_record_stop = false;
    s_count = 0;
    for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        s_first_raw[axis] = m.pos;
        s_pmax[axis] = m.p_max;
    }
    group_point_t p;
    p.t_ms = 0;
    p.pos[0] = 0.0f;
    p.pos[1] = 0.0f;
    s_points[0] = p;
    s_count = 1;
    s_recording = true;
    if (xTaskCreate(record_task, "gtraj_rec", 4096, NULL, 5, NULL) != pdPASS) {
        s_recording = false;
        snprintf(msg, msg_len, "创建组示教任务失败");
        return false;
    }
    snprintf(msg, msg_len, "组示教已开始（轴0/1，50Hz，最多6000点/120秒）");
    return true;
}

bool group_traj_record_stop(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (!s_recording) {
        snprintf(msg, msg_len, "当前没有组示教记录");
        return false;
    }
    s_record_stop = true;
    for (int i = 0; i < 100 && s_recording; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (s_recording) {
        snprintf(msg, msg_len, "停止组示教超时");
        return false;
    }
    if (s_error[0]) {
        snprintf(msg, msg_len, "组示教中止: %s（%u点）", s_error,
                 (unsigned)s_count);
        return false;
    }
    trim_group_points();
    uint32_t duration = (s_count > 0) ? s_points[s_count - 1].t_ms : 0;
    snprintf(msg, msg_len, "组示教完成: %u点, %.1fs%s；轴0/1 已记录",
             (unsigned)s_count, (double)duration / 1000.0,
             s_buffer_full ? "(满)" : "");
    return true;
}

bool group_traj_is_recording(void)
{
    return s_recording;
}

bool group_traj_has_data(void)
{
    return s_count >= 2 && s_error[0] == '\0';
}

size_t group_traj_point_count(void)
{
    return s_count;
}

void group_traj_clear(void)
{
    if (s_recording) return;
    s_count = 0;
    s_error[0] = '\0';
    s_buffer_full = false;
}

void group_traj_status(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return;
    uint32_t duration = (s_count > 0) ? s_points[s_count - 1].t_ms : 0;
    snprintf(msg, msg_len,
             "组轨迹: %s，%u点，%.1fs，轴0/1，%s%s",
             s_recording ? "记录中" : "空闲",
             (unsigned)s_count, (double)duration / 1000.0,
             s_error[0] ? "错误=" : "", s_error);
}

static const esp_partition_t *find_gt_partition(void)
{
    return esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                    (esp_partition_subtype_t)0x40, GT_PARTITION);
}

static bool header_valid(const group_header_t *h)
{
    return h->magic == GT_MAGIC && h->version == GT_VERSION &&
           h->header_size == GT_HEADER_SIZE && h->mask == GT_MASK &&
           h->axis_count == GT_AXIS_COUNT &&
           h->point_count >= 2 && h->point_count <= GROUP_TRAJ_MAX_POINTS &&
           h->sample_ms == GROUP_TRAJ_SAMPLE_MS &&
           h->data_len == h->point_count * sizeof(group_point_t) &&
           isfinite(h->pmax[0]) && h->pmax[0] > 0.0f &&
           isfinite(h->pmax[1]) && h->pmax[1] > 0.0f &&
           isfinite(h->first_raw[0]) && isfinite(h->first_raw[1]);
}

static bool read_header(const esp_partition_t *part, size_t offset,
                        group_header_t *hdr)
{
    memset(hdr, 0, sizeof(*hdr));
    if (esp_partition_read(part, offset, hdr, sizeof(*hdr)) != ESP_OK) return false;
    return header_valid(hdr);
}

static int choose_older_slot(const esp_partition_t *part, uint32_t *gen)
{
    group_header_t a, b;
    bool va = read_header(part, GT_SLOT_A, &a);
    bool vb = read_header(part, GT_SLOT_B, &b);
    *gen = 1;
    if (va) *gen = a.generation + 1;
    if (vb && b.generation + 1 > *gen) *gen = b.generation + 1;
    if (va && vb) return (a.generation >= b.generation) ? 1 : 0;
    if (va) return 1;
    if (vb) return 0;
    return 0;
}

bool group_traj_save(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (s_recording) {
        snprintf(msg, msg_len, "组示教进行中，不能保存");
        return false;
    }
    if (!group_traj_has_data()) {
        snprintf(msg, msg_len, "没有可保存的组轨迹");
        return false;
    }
    const esp_partition_t *part = find_gt_partition();
    if (!part) {
        snprintf(msg, msg_len, "找不到 traj 分区");
        return false;
    }
    uint32_t generation = 1;
    int slot = choose_older_slot(part, &generation);
    size_t offset = (slot == 0) ? GT_SLOT_A : GT_SLOT_B;
    size_t data_len = (size_t)s_count * sizeof(group_point_t);
    if (GT_HEADER_SIZE + data_len > GT_SLOT_SIZE) {
        snprintf(msg, msg_len, "组轨迹超出 Flash 槽容量");
        return false;
    }
    group_header_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = GT_MAGIC;
    hdr.version = GT_VERSION;
    hdr.header_size = GT_HEADER_SIZE;
    hdr.generation = generation;
    hdr.point_count = (uint32_t)s_count;
    hdr.sample_ms = GROUP_TRAJ_SAMPLE_MS;
    hdr.data_len = (uint32_t)data_len;
    hdr.data_crc32 = esp_crc32_le(0, (const uint8_t *)s_points, (uint32_t)data_len);
    hdr.mask = GT_MASK;
    hdr.axis_count = GT_AXIS_COUNT;
    hdr.pmax[0] = s_pmax[0];
    hdr.pmax[1] = s_pmax[1];
    hdr.first_raw[0] = s_first_raw[0];
    hdr.first_raw[1] = s_first_raw[1];

    size_t erase_len = (GT_HEADER_SIZE + data_len + 4095u) & ~(size_t)4095u;
    if (esp_partition_erase_range(part, offset, erase_len) != ESP_OK) {
        snprintf(msg, msg_len, "擦除组轨迹槽失败");
        return false;
    }
    if (esp_partition_write(part, offset + GT_HEADER_SIZE, s_points, data_len) != ESP_OK) {
        snprintf(msg, msg_len, "写入组轨迹数据失败");
        return false;
    }
    if (esp_partition_write(part, offset, &hdr, sizeof(hdr)) != ESP_OK) {
        snprintf(msg, msg_len, "写入组轨迹头失败");
        return false;
    }
    snprintf(msg, msg_len, "组轨迹已保存: 槽%c，%u点，%.1fs，generation=%u",
             slot ? 'B' : 'A', (unsigned)s_count,
             (double)(s_points[s_count - 1].t_ms) / 1000.0, (unsigned)generation);
    return true;
}

bool group_traj_load(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (s_recording) {
        snprintf(msg, msg_len, "组示教进行中，不能加载");
        return false;
    }
    const esp_partition_t *part = find_gt_partition();
    if (!part) {
        snprintf(msg, msg_len, "找不到 traj 分区");
        return false;
    }
    group_header_t a, b;
    bool va = read_header(part, GT_SLOT_A, &a);
    bool vb = read_header(part, GT_SLOT_B, &b);
    const group_header_t *h = NULL;
    size_t offset = 0;
    if (va && (!vb || a.generation >= b.generation)) {
        h = &a; offset = GT_SLOT_A;
    } else if (vb) {
        h = &b; offset = GT_SLOT_B;
    }
    if (!h) {
        snprintf(msg, msg_len, "Flash 中没有组轨迹");
        return false;
    }
    if (GT_HEADER_SIZE + h->data_len > GT_SLOT_SIZE) {
        snprintf(msg, msg_len, "组轨迹头长度非法");
        return false;
    }
    if (esp_partition_read(part, offset + GT_HEADER_SIZE, s_points, h->data_len) != ESP_OK) {
        snprintf(msg, msg_len, "读取组轨迹数据失败");
        return false;
    }
    uint32_t crc = esp_crc32_le(0, (const uint8_t *)s_points, h->data_len);
    if (crc != h->data_crc32) {
        snprintf(msg, msg_len, "组轨迹 CRC 校验失败");
        return false;
    }
    s_count = h->point_count;
    s_buffer_full = false;
    s_error[0] = '\0';
    for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
        s_first_raw[axis] = h->first_raw[axis];
        s_pmax[axis] = h->pmax[axis];
    }
    snprintf(msg, msg_len, "组轨迹已加载: 槽%c，%u点，%.1fs",
             offset == GT_SLOT_A ? 'A' : 'B', (unsigned)s_count,
             (double)s_points[s_count - 1].t_ms / 1000.0);
    return true;
}

bool group_traj_erase(char *msg, size_t msg_len)
{
    const esp_partition_t *part = find_gt_partition();
    if (!part) {
        snprintf(msg, msg_len, "找不到 traj 分区");
        return false;
    }
    if (s_recording) {
        snprintf(msg, msg_len, "组示教进行中，不能清除");
        return false;
    }
    if (esp_partition_erase_range(part, GT_SLOT_A, GT_SLOT_SIZE * 2) != ESP_OK) {
        snprintf(msg, msg_len, "清除组轨迹槽失败");
        return false;
    }
    s_count = 0;
    s_error[0] = '\0';
    snprintf(msg, msg_len, "组轨迹 Flash 槽已清除");
    return true;
}

bool group_traj_play(float kp, float kd, char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (s_recording) {
        snprintf(msg, msg_len, "组示教进行中，不能回放");
        return false;
    }
    if (!group_traj_has_data()) {
        snprintf(msg, msg_len, "没有可回放的组轨迹");
        return false;
    }
    if (!isfinite(kp) || !isfinite(kd) || kp < 0.0f || kp > 500.0f ||
        kd < 0.001f || kd > 5.0f) {
        snprintf(msg, msg_len, "组回放 kp/kd 非法");
        return false;
    }
    if (!axes_ready(msg, msg_len, false)) return false;

    dm_motor_t m0, m1;
    dm_link_get_status_axis(0, &m0);
    dm_link_get_status_axis(1, &m1);
    if (m0.enabled || m1.enabled) {
        if (!dm_link_disable_all(NULL, 0)) {
            snprintf(msg, msg_len, "组回放前失能全部轴失败");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        float rel = wrap_delta(m.pos - s_first_raw[axis], s_pmax[axis]);
        if (fabsf(rel) > 0.2f) {
            snprintf(msg, msg_len, "组回放拒绝: 轴%u 偏离起点 %.2f rad",
                     (unsigned)axis, (double)rel);
            return false;
        }
    }

    float max_v = 0.0f;
    for (size_t i = 0; i + 1 < s_count; i++) {
        uint32_t dt = (s_points[i + 1].t_ms > s_points[i].t_ms) ?
                      (s_points[i + 1].t_ms - s_points[i].t_ms) : 1u;
        for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
            float v = fabsf(s_points[i + 1].pos[axis] - s_points[i].pos[axis]) /
                      ((float)dt / 1000.0f);
            if (!isfinite(v)) {
                snprintf(msg, msg_len, "组轨迹速度非法");
                return false;
            }
            if (v > max_v) max_v = v;
        }
    }
    float spin_limit = dm_link_get_spin_limit();
    if (!isfinite(spin_limit) || spin_limit <= 0.0f) {
        snprintf(msg, msg_len, "组回放: spin 限幅无效");
        return false;
    }
    float time_scale = (max_v > spin_limit) ? (max_v / spin_limit) : 1.0f;
    double duration = (double)s_points[s_count - 1].t_ms * time_scale;
    if (!isfinite(duration) || duration > GROUP_TRAJ_MAX_PLAY_MS) {
        snprintf(msg, msg_len, "组回放时长超过上限");
        return false;
    }

    if (!dm_link_enable_all(msg, msg_len)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.enabled) {
            (void)dm_link_disable_all(NULL, 0);
            snprintf(msg, msg_len, "组回放使能未确认");
            return false;
        }
    }

    float prev_fb[GT_AXIS_COUNT];
    float pos_actual[GT_AXIS_COUNT] = {0};
    for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        prev_fb[axis] = m.pos;
    }
    float last_v[GT_AXIS_COUNT] = {0};
    int64_t start_us = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();
    size_t idx = 0;
    bool aborted = false;
    char reason[80] = {0};

    while ((double)(esp_timer_get_time() - start_us) / 1000.0 < duration) {
        uint64_t elapsed_ms = (uint64_t)((esp_timer_get_time() - start_us) / 1000);
        double src_ms = (double)elapsed_ms / (double)time_scale;
        while (idx + 1 < s_count && (double)s_points[idx + 1].t_ms <= src_ms) {
            idx++;
        }
        for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
            dm_motor_t m;
            dm_link_get_status_axis(axis, &m);
            if (!m.online || !m.enabled || m.fb_err >= 5 ||
                dm_link_is_estopped() || !dm_link_tx_healthy(axis)) {
                snprintf(reason, sizeof(reason), "轴%u 异常/急停", (unsigned)axis);
                aborted = true;
                break;
            }
            float dp = wrap_delta(m.pos - prev_fb[axis], s_pmax[axis]);
            if (!isfinite(dp)) {
                snprintf(reason, sizeof(reason), "轴%u 位置非法", (unsigned)axis);
                aborted = true;
                break;
            }
            prev_fb[axis] = m.pos;
            pos_actual[axis] += dp;
        }
        if (aborted) break;

        dm_link_group_target_t target;
        memset(&target, 0, sizeof(target));
        target.mask = GT_MASK;
        for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
            float p_rel, v_ff;
            if (idx + 1 >= s_count) {
                p_rel = s_points[s_count - 1].pos[axis];
                v_ff = 0.0f;
            } else {
                uint32_t t0 = s_points[idx].t_ms;
                uint32_t t1 = s_points[idx + 1].t_ms;
                uint32_t dt = (t1 > t0) ? (t1 - t0) : 1u;
                float frac = (float)((src_ms - (double)t0) / (double)dt);
                if (frac < 0.0f) frac = 0.0f;
                if (frac > 1.0f) frac = 1.0f;
                p_rel = s_points[idx].pos[axis] +
                        (s_points[idx + 1].pos[axis] - s_points[idx].pos[axis]) * frac;
                v_ff = (float)((double)(s_points[idx + 1].pos[axis] - s_points[idx].pos[axis]) /
                               ((double)dt / 1000.0) / (double)time_scale);
            }
            float v = v_ff + kp * (p_rel - pos_actual[axis]);
            if (!isfinite(v)) { aborted = true; snprintf(reason, sizeof(reason), "速度非法"); break; }
            if (v > spin_limit) v = spin_limit;
            if (v < -spin_limit) v = -spin_limit;
            target.v[axis] = v;
            target.kp[axis] = 0.0f;
            target.kd[axis] = kd;
            target.t_ff[axis] = 0.0f;
            last_v[axis] = v;
        }
        if (aborted) break;
        char set_msg[96];
        if (!dm_link_set_group_target(&target, set_msg, sizeof(set_msg))) {
            snprintf(reason, sizeof(reason), "组目标拒绝: %.60s", set_msg);
            aborted = true;
            break;
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
    }

    if (!aborted) {
        const int64_t ramp_start = esp_timer_get_time();
        TickType_t ramp_wake = xTaskGetTickCount();
        while ((esp_timer_get_time() - ramp_start) / 1000 < 200) {
            int64_t e = (esp_timer_get_time() - ramp_start) / 1000;
            dm_link_group_target_t target;
            memset(&target, 0, sizeof(target));
            target.mask = GT_MASK;
            for (uint8_t axis = 0; axis < GT_AXIS_COUNT; axis++) {
                target.v[axis] = last_v[axis] * (1.0f - (float)e / 200.0f);
                target.kd[axis] = kd;
            }
            char set_msg[96];
            if (!dm_link_set_group_target(&target, set_msg, sizeof(set_msg))) {
                snprintf(reason, sizeof(reason), "停止斜坡失败");
                aborted = true;
                break;
            }
            vTaskDelayUntil(&ramp_wake, pdMS_TO_TICKS(5));
        }
    }

    (void)dm_link_disable_all(NULL, 0);
    if (aborted) {
        snprintf(msg, msg_len, "组回放中止: %s；已失能", reason);
        return false;
    }
    snprintf(msg, msg_len, "组回放完成: %u点，%.1fs，speed=%.2fx，kp=%.2f kd=%.2f；已失能",
             (unsigned)s_count, duration / 1000.0, (double)time_scale,
             (double)kp, (double)kd);
    return true;
}

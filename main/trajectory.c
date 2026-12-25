#include "trajectory.h"
#include "dm_link.h"

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "traj";

#define TRAJ_MAX_POINTS 6000
#define TRAJ_SAMPLE_MS  20
#define TRAJ_MAX_PLAY_MS (60u * 60u * 1000u) // 慢放后最长 1 小时，防止时长溢出/无休止回放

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

static float wrap_target(float pos, float pmax)
{
    return wrap_to_range(pos, pmax);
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
    snprintf(msg, msg_len, "示教记录完成%s: %u 点，%.1f 秒；请先把轴回到示教起点附近再 play",
             s_buffer_full ? "（缓冲区已满）" : "",
             (unsigned)s_count, (double)duration / 1000.0);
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

void trajectory_status(char *msg, size_t msg_len)
{
    uint32_t duration = (s_count > 0) ? s_points[s_count - 1].t_ms : 0;
    snprintf(msg, msg_len,
             "示教记录: %s，%u 点，%.1f 秒，记录轴=%u%s%s%s",
             s_recording ? "运行中" : "空闲",
             (unsigned)s_count, (double)duration / 1000.0, (unsigned)s_axis,
             s_error[0] ? "，错误=" : "", s_error,
             (s_buffer_full && !s_recording) ? "，缓冲区已满" : "");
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
        kp < 0.0f || kp > 500.0f || kd < 0.0f || kd > 5.0f) {
        snprintf(msg, msg_len, "kp 必须在 0..500，kd 必须在 0..5（且为有限数）");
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
    // 以当前位置为原点复现相对轨迹，避免首帧目标直接跳到示教起点造成阶跃。
    float play_origin = m.pos;

    ESP_LOGI(TAG, "trajectory play: %u points, duration=%.2fs, max_v=%.2f, scale=%.2f, kp=%.2f kd=%.2f",
             (unsigned)s_count,
             (double)last_t_ms / 1000.0,
             (double)max_v, (double)time_scale, (double)kp, (double)kd);

    int64_t start_us = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();
    size_t idx = 0;
    bool aborted = false;
    char reason[80] = {0};

    while (true) {
        uint64_t elapsed_ms = (uint64_t)((esp_timer_get_time() - start_us) / 1000);
        if (elapsed_ms >= play_duration_ms) break;
        double src_ms = (double)elapsed_ms / (double)time_scale;
        while (idx + 1 < s_count && (double)s_points[idx + 1].t_ms <= src_ms) {
            idx++;
        }
        float p_rel;
        float v_des;
        if (idx + 1 >= s_count) {
            p_rel = s_points[s_count - 1].pos_rel;
            v_des = 0.0f;
        } else {
            uint32_t t0 = s_points[idx].t_ms;
            uint32_t t1 = s_points[idx + 1].t_ms;
            uint32_t dt = (t1 > t0) ? (t1 - t0) : 1;
            float frac = (float)((src_ms - (double)t0) / (double)dt);
            if (frac < 0.0f) frac = 0.0f;
            if (frac > 1.0f) frac = 1.0f;
            p_rel = s_points[idx].pos_rel +
                    (s_points[idx + 1].pos_rel - s_points[idx].pos_rel) * frac;
            v_des = (float)((double)(s_points[idx + 1].pos_rel - s_points[idx].pos_rel) /
                            ((double)dt / 1000.0) / (double)time_scale);
        }

        float target = wrap_target(play_origin + p_rel, s_pmax);
        dm_link_set_target(target, v_des, kp, kd, 0.0f);

        dm_link_get_status_axis(axis, &m);
        if (!m.online) {
            snprintf(reason, sizeof(reason), "电机离线");
            aborted = true;
        } else if (m.fb_err >= 5) {
            snprintf(reason, sizeof(reason), "反馈故障码=0x%X", m.fb_err);
            aborted = true;
        } else if (!m.enabled || dm_link_is_estopped()) {
            snprintf(reason, sizeof(reason), "急停/失能");
            aborted = true;
        } else if (!dm_link_tx_healthy(axis)) {
            snprintf(reason, sizeof(reason), "控制帧连续发送失败");
            aborted = true;
        }
        if (aborted) break;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
    }

    dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(20));
    dm_link_disable();

    if (aborted) {
        snprintf(msg, msg_len, "轨迹回放中止: %s；已清零并失能", reason);
        return false;
    }
    snprintf(msg, msg_len,
             "轨迹回放完成: %u 点，%.1f 秒，速度缩放 %.2fx，kp=%.2f kd=%.2f；已清零并失能",
             (unsigned)s_count,
             (double)play_duration_ms / 1000.0,
             (double)time_scale, (double)kp, (double)kd);
    return true;
}

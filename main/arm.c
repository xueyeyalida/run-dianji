#include "arm.h"
#include "arm_io.h"
#include "chassis.h"
#include "dm_motor.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static arm_joint_cfg_t s_joint[ARM_JOINT_COUNT] = {
    [0] = { .soft_min = -2.0f, .soft_max = 2.0f, .home = 0.0f, .kp = 5.0f, .kd = 1.0f,
            .t_ff = 0.0f, .max_vel = 0.2f, .max_acc = 0.4f },
    [1] = { .soft_min = -2.0f, .soft_max = 2.0f, .home = 0.0f, .kp = 5.0f, .kd = 1.0f,
            .t_ff = 0.0f, .max_vel = 0.2f, .max_acc = 0.4f },
    [2] = { .soft_min = -2.0f, .soft_max = 2.0f, .home = 0.0f, .kp = 5.0f, .kd = 1.0f,
            .t_ff = 0.0f, .max_vel = 0.2f, .max_acc = 0.4f },
    [3] = { .soft_min = -2.0f, .soft_max = 2.0f, .home = 0.0f, .kp = 5.0f, .kd = 1.0f,
            .t_ff = 0.0f, .max_vel = 0.2f, .max_acc = 0.4f },
};
static bool s_home_valid = false;
static bool s_arm_motion_enabled = false;
static uint32_t s_arm_esc_id[ARM_JOINT_COUNT];
static uint32_t s_arm_mst_id[ARM_JOINT_COUNT];

#define ARM_CFG_NAMESPACE "t0008"
#define ARM_CFG_KEY       "armcfg"
#define ARM_CFG_MAGIC     0x41524D31u  // "ARM1"
#define ARM_CFG_VERSION   1u

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t home_valid;
    uint8_t reserved;
    arm_joint_cfg_t joint[ARM_JOINT_COUNT];
} arm_cfg_blob_t;

static bool arm_joint_valid(const arm_joint_cfg_t *c)
{
    if (!c) return false;
    return isfinite(c->soft_min) && isfinite(c->soft_max) &&
           isfinite(c->home) && isfinite(c->kp) && isfinite(c->kd) &&
           isfinite(c->t_ff) && isfinite(c->max_vel) && isfinite(c->max_acc) &&
           c->soft_min < c->soft_max &&
           c->home >= c->soft_min && c->home <= c->soft_max &&
           c->kp >= 0.1f && c->kp <= 10.0f &&
           c->kd >= 0.05f && c->kd <= 5.0f &&
           fabsf(c->t_ff) <= 10.0f &&
           c->max_vel > 0.01f && c->max_vel <= 1.0f &&
           c->max_acc > 0.01f && c->max_acc <= 2.0f;
}

void arm_load_defaults(void)
{
    // 默认值只用于占位；真实机构必须重新设置软限位、kp/kd/t_ff 和 home。
    s_home_valid = false;
    s_arm_motion_enabled = false;
}

bool arm_init(void)
{
    arm_load_defaults();
    arm_io_init();
    nvs_handle_t h;
    if (nvs_open(ARM_CFG_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    arm_cfg_blob_t blob;
    size_t len = sizeof(blob);
    esp_err_t err = nvs_get_blob(h, ARM_CFG_KEY, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(blob) ||
        blob.magic != ARM_CFG_MAGIC || blob.version != ARM_CFG_VERSION) {
        return false;
    }
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        if (!arm_joint_valid(&blob.joint[i])) return false;
    }
    memcpy(s_joint, blob.joint, sizeof(s_joint));
    s_home_valid = blob.home_valid != 0;
    return true;
}

bool arm_save_config(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        if (!arm_joint_valid(&s_joint[i])) {
            snprintf(msg, msg_len, "关节%u配置非法，未保存NVS", (unsigned)i);
            return false;
        }
    }
    arm_cfg_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = ARM_CFG_MAGIC;
    blob.version = ARM_CFG_VERSION;
    blob.home_valid = s_home_valid ? 1 : 0;
    memcpy(blob.joint, s_joint, sizeof(blob.joint));
    nvs_handle_t h;
    esp_err_t err = nvs_open(ARM_CFG_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, ARM_CFG_KEY, &blob, sizeof(blob));
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "arm配置保存NVS失败: %s", esp_err_to_name(err));
        return false;
    }
    snprintf(msg, msg_len, "arm配置已保存NVS（占位/标定参数均写入）");
    return true;
}

#define ARM_POSE_MAGIC   0x41504F53u  // "APOS"
#define ARM_POSE_VERSION 1u
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t id;
    uint8_t reserved;
    float target[ARM_JOINT_COUNT];
} arm_pose_blob_t;

bool arm_pose_save(uint8_t id, char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0 || id >= ARM_POSE_MAX) return false;
    if (dm_link_get_axis_count() < ARM_JOINT_COUNT) {
        snprintf(msg, msg_len, "姿态保存需要4轴，当前%u轴", (unsigned)dm_link_get_axis_count());
        return false;
    }
    arm_pose_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.magic = ARM_POSE_MAGIC;
    blob.version = ARM_POSE_VERSION;
    blob.id = id;
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        uint8_t raw[4];
        if (!dm_link_reg_read_raw_axis(i, DM_RID_PM, raw)) {
            snprintf(msg, msg_len, "轴%u读取 p_m 失败", (unsigned)i);
            return false;
        }
        memcpy(&blob.target[i], raw, sizeof(blob.target[i]));
        if (!isfinite(blob.target[i]) || blob.target[i] < s_joint[i].soft_min ||
            blob.target[i] > s_joint[i].soft_max) {
            snprintf(msg, msg_len, "轴%u当前姿态超出默认软限位", (unsigned)i);
            return false;
        }
    }
    char key[10];
    snprintf(key, sizeof(key), "pose%u", (unsigned)id);
    nvs_handle_t h;
    esp_err_t err = nvs_open(ARM_CFG_NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, key, &blob, sizeof(blob));
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    if (err != ESP_OK) {
        snprintf(msg, msg_len, "姿态%u保存NVS失败: %s", (unsigned)id, esp_err_to_name(err));
        return false;
    }
    snprintf(msg, msg_len, "姿态%u已保存到NVS", (unsigned)id);
    return true;
}

bool arm_pose_get(uint8_t id, float out[ARM_JOINT_COUNT],
                  char *msg, size_t msg_len)
{
    if (!out || id >= ARM_POSE_MAX) return false;
    char key[10];
    snprintf(key, sizeof(key), "pose%u", (unsigned)id);
    nvs_handle_t h;
    if (nvs_open(ARM_CFG_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        if (msg && msg_len) snprintf(msg, msg_len, "打开NVS失败");
        return false;
    }
    arm_pose_blob_t blob;
    size_t len = sizeof(blob);
    esp_err_t err = nvs_get_blob(h, key, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(blob) ||
        blob.magic != ARM_POSE_MAGIC || blob.version != ARM_POSE_VERSION ||
        blob.id != id) {
        if (msg && msg_len) snprintf(msg, msg_len, "姿态%u不存在或格式不匹配", (unsigned)id);
        return false;
    }
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        if (!isfinite(blob.target[i])) {
            if (msg && msg_len) snprintf(msg, msg_len, "姿态%u内容非法", (unsigned)id);
            return false;
        }
        out[i] = blob.target[i];
    }
    if (msg && msg_len) snprintf(msg, msg_len, "姿态%u已加载", (unsigned)id);
    return true;
}

bool arm_set_joint_param(uint8_t joint, const char *field, float value,
                         char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0 || !field || joint >= ARM_JOINT_COUNT ||
        !isfinite(value)) {
        snprintf(msg, msg_len, "arm参数非法");
        return false;
    }
    if (dm_link_get_group_mask() != 0 || dm_link_get_group_state() != DM_GROUP_IDLE) {
        snprintf(msg, msg_len, "先 all stop/disable 关闭组目标再改关节配置");
        return false;
    }
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        dm_motor_t m;
        dm_link_get_status_axis(i, &m);
        if (m.enabled) {
            snprintf(msg, msg_len, "先 all disable 再改关节配置");
            return false;
        }
    }
    arm_joint_cfg_t old = s_joint[joint];
    if (strcmp(field, "min") == 0) {
        s_joint[joint].soft_min = value;
    } else if (strcmp(field, "max") == 0) {
        s_joint[joint].soft_max = value;
    } else if (strcmp(field, "kp") == 0) {
        s_joint[joint].kp = value;
    } else if (strcmp(field, "kd") == 0) {
        s_joint[joint].kd = value;
    } else if (strcmp(field, "tff") == 0) {
        s_joint[joint].t_ff = value;
    } else if (strcmp(field, "vmax") == 0) {
        s_joint[joint].max_vel = value;
    } else if (strcmp(field, "amax") == 0) {
        s_joint[joint].max_acc = value;
    } else {
        snprintf(msg, msg_len, "字段必须是 min/max/kp/kd/tff/vmax/amax");
        return false;
    }
    if (!arm_joint_valid(&s_joint[joint]) ||
        s_joint[joint].home < s_joint[joint].soft_min ||
        s_joint[joint].home > s_joint[joint].soft_max) {
        s_joint[joint] = old;
        snprintf(msg, msg_len, "关节%u参数非法或/home不在软限位内", (unsigned)joint);
        return false;
    }
    if (strcmp(field, "min") == 0 || strcmp(field, "max") == 0) {
        s_home_valid = false;
    }
    s_arm_motion_enabled = false;
    snprintf(msg, msg_len, "关节%u %s=%.4f 已修改；需重新 arm calibrate 并 arm save",
             (unsigned)joint, field, (double)value);
    return true;
}

void arm_get_joint_cfg(uint8_t joint, arm_joint_cfg_t *out)
{
    if (!out) return;
    if (joint >= ARM_JOINT_COUNT) {
        memset(out, 0, sizeof(*out));
        return;
    }
    *out = s_joint[joint];
}

bool arm_motion_enabled(void)
{
    return s_arm_motion_enabled;
}

bool arm_get_home(float out[ARM_JOINT_COUNT])
{
    if (!out || !s_home_valid) return false;
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) out[i] = s_joint[i].home;
    return true;
}

bool arm_ready(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (dm_link_get_axis_count() < ARM_JOINT_COUNT) {
        snprintf(msg, msg_len, "机械臂需要4轴，当前配置%u轴；先 axis count/add 并重启",
                 (unsigned)dm_link_get_axis_count());
        return false;
    }
    if (arm_io_estop_active()) {
        snprintf(msg, msg_len, "硬件急停输入有效，拒绝机械臂运动");
        return false;
    }
    if (chassis_is_active()) {
        snprintf(msg, msg_len, "底盘正在输出/上台阶流程中；先 chassis stop 或 chassis disable 再操作机械臂");
        return false;
    }
    if (!s_arm_motion_enabled) {
        snprintf(msg, msg_len, "机械臂运动准入未打开；四轴完成零位自检/失能后执行 arm calibrate");
        return false;
    }
    for (uint8_t axis = 0; axis < ARM_JOINT_COUNT; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err != 1) {
            snprintf(msg, msg_len,
                     "机械臂轴%u未就绪: online=%s ranges=%s enabled=%s fb_err=%u",
                     (unsigned)axis, m.online ? "yes" : "no",
                     m.ranges_ok ? "yes" : "no", m.enabled ? "yes" : "no",
                     (unsigned)m.fb_err);
            return false;
        }
        if (m.esc_id != s_arm_esc_id[axis] || m.mst_id != s_arm_mst_id[axis]) {
            snprintf(msg, msg_len, "机械臂轴%u ID与准入时不一致，请重新 arm calibrate",
                     (unsigned)axis);
            return false;
        }
        if (!dm_link_get_position_verified(axis)) {
            snprintf(msg, msg_len,
                     "机械臂轴%u未完成写侧零位自检: 先逐个 mitpos target=current", 
                     (unsigned)axis);
            return false;
        }
    }
    return true;
}

bool arm_calibrate(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (dm_link_get_axis_count() < ARM_JOINT_COUNT) {
        snprintf(msg, msg_len, "机械臂需要4轴，当前%u轴", (unsigned)dm_link_get_axis_count());
        return false;
    }
    if (chassis_is_active()) {
        snprintf(msg, msg_len, "底盘正在输出/上台阶流程中；先 chassis stop 或 chassis disable 再标定机械臂");
        return false;
    }
    for (uint8_t axis = 0; axis < ARM_JOINT_COUNT; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok || m.enabled) {
            snprintf(msg, msg_len, "轴%u必须在线、量程确认且失能后才能准入", (unsigned)axis);
            return false;
        }
        float need_pmax = fmaxf(fabsf(s_joint[axis].soft_min),
                                fabsf(s_joint[axis].soft_max)) + 0.05f;
        if (!isfinite(m.p_max) || m.p_max < need_pmax) {
            snprintf(msg, msg_len,
                     "轴%u PMAX=%.3f 小于软限位所需 %.3f；先确认PMAX",
                     (unsigned)axis, (double)m.p_max, (double)need_pmax);
            return false;
        }
        if (!dm_link_get_position_verified(axis)) {
            snprintf(msg, msg_len, "轴%u未通过写侧零位自检", (unsigned)axis);
            return false;
        }
        uint8_t timeout_raw[4];
        if (!dm_link_reg_read_raw_axis(axis, DM_RID_TIMEOUT, timeout_raw)) {
            snprintf(msg, msg_len, "轴%u读取TIMEOUT失败", (unsigned)axis);
            return false;
        }
        uint32_t timeout_ms = 0;
        memcpy(&timeout_ms, timeout_raw, sizeof(timeout_ms));
        if (timeout_ms < 100u || timeout_ms > 5000u) {
            snprintf(msg, msg_len,
                     "轴%u驱动器TIMEOUT=%u ms不安全；先 timeout 400 save 再 arm calibrate",
                     (unsigned)axis, (unsigned)timeout_ms);
            return false;
        }
        uint8_t raw[4];
        if (!dm_link_reg_read_raw_axis(axis, DM_RID_PM, raw)) {
            snprintf(msg, msg_len, "轴%u读取 p_m 失败", (unsigned)axis);
            return false;
        }
        float pm;
        memcpy(&pm, raw, sizeof(pm));
        if (!isfinite(pm) || pm < s_joint[axis].soft_min || pm > s_joint[axis].soft_max) {
            snprintf(msg, msg_len, "轴%u当前位置不在默认软限位内", (unsigned)axis);
            return false;
        }
        s_arm_esc_id[axis] = m.esc_id;
        s_arm_mst_id[axis] = m.mst_id;
    }
    s_arm_motion_enabled = true;
    s_home_valid = false;
    char save_msg[128] = {0};
    if (!arm_save_config(save_msg, sizeof(save_msg))) {
        s_arm_motion_enabled = false;
        snprintf(msg, msg_len, "四轴准入失败: home失效状态保存NVS失败: %s", save_msg);
        return false;
    }
    snprintf(msg, msg_len,
             "四轴运动准入已打开；home需重新记录并保存；参数仍是默认占位值，未做真实机构/重力/抱闸验证");
    return true;
}

bool arm_set_home_current(char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    if (dm_link_get_axis_count() < ARM_JOINT_COUNT) {
        snprintf(msg, msg_len, "机械臂需要4轴，当前%u轴", (unsigned)dm_link_get_axis_count());
        return false;
    }
    float pm[ARM_JOINT_COUNT] = {0};
    for (uint8_t axis = 0; axis < ARM_JOINT_COUNT; axis++) {
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online || !m.ranges_ok) {
            snprintf(msg, msg_len, "轴%u必须在线且量程确认", (unsigned)axis);
            return false;
        }
        if (m.enabled) {
            snprintf(msg, msg_len, "先 all disable 再设置home（当前轴%u使能）", (unsigned)axis);
            return false;
        }
        uint8_t raw[4];
        if (!dm_link_reg_read_raw_axis(axis, DM_RID_PM, raw)) {
            snprintf(msg, msg_len, "轴%u读取 p_m 失败", (unsigned)axis);
            return false;
        }
        memcpy(&pm[axis], raw, sizeof(pm[axis]));
        if (!isfinite(pm[axis]) || pm[axis] < s_joint[axis].soft_min ||
            pm[axis] > s_joint[axis].soft_max) {
            snprintf(msg, msg_len, "轴%u当前位置 %.3f 超出软限位", (unsigned)axis,
                     (double)pm[axis]);
            return false;
        }
    }
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) s_joint[i].home = pm[i];
    s_home_valid = true;
    char save_msg[128] = {0};
    if (!arm_save_config(save_msg, sizeof(save_msg))) {
        snprintf(msg, msg_len, "home已记录当前p_m，但保存NVS失败: %s", save_msg);
        return false;
    }
    snprintf(msg, msg_len, "home 已记录为当前p_m并保存NVS");
    return true;
}

static void arm_fill_target(dm_link_group_target_t *t, const float p[ARM_JOINT_COUNT])
{
    memset(t, 0, sizeof(*t));
    t->mask = 0x0F;
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        t->p[i] = p[i];
        t->v[i] = 0.0f;
        t->kp[i] = s_joint[i].kp;
        t->kd[i] = s_joint[i].kd;
        t->t_ff[i] = s_joint[i].t_ff;
    }
}

static bool arm_validate_target(const float target[ARM_JOINT_COUNT],
                                char *msg, size_t msg_len)
{
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        if (!isfinite(target[i]) || target[i] < s_joint[i].soft_min ||
            target[i] > s_joint[i].soft_max) {
            snprintf(msg, msg_len, "轴%u目标 %.3f 超出默认软限位 [%.2f, %.2f]",
                     (unsigned)i, (double)target[i], (double)s_joint[i].soft_min,
                     (double)s_joint[i].soft_max);
            return false;
        }
        if (s_joint[i].max_vel <= 0.0f || s_joint[i].max_acc <= 0.0f ||
            s_joint[i].kp < 0.1f || s_joint[i].kp > 10.0f ||
            s_joint[i].kd < 0.05f || s_joint[i].kd > 5.0f) {
            snprintf(msg, msg_len, "轴%u默认轨迹/增益参数非法", (unsigned)i);
            return false;
        }
    }
    return true;
}

static float arm_wrap_delta(float dp, float pmax)
{
    if (pmax <= 0.0f) return dp;
    float span = 2.0f * pmax;
    while (dp > pmax) dp -= span;
    while (dp < -pmax) dp += span;
    return dp;
}

bool arm_hold(const float target[ARM_JOINT_COUNT], char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    char why[96] = {0};
    if (!arm_ready(why, sizeof(why))) {
        snprintf(msg, msg_len, "%s", why);
        return false;
    }
    if (!arm_validate_target(target, msg, msg_len)) return false;
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) arm_io_brake_release(i);
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        uint8_t raw[4];
        if (!dm_link_reg_read_raw_axis(i, DM_RID_PM, raw)) {
            snprintf(msg, msg_len, "轴%u读取 p_m 失败", (unsigned)i);
            return false;
        }
        float pm;
        memcpy(&pm, raw, sizeof(pm));
        if (!isfinite(pm) || fabsf(target[i] - pm) > 0.10f) {
            snprintf(msg, msg_len,
                     "轴%u hold 目标离当前 p_m %.3f 太远；请用 arm move", (unsigned)i,
                     (double)(target[i] - pm));
            return false;
        }
    }
    dm_link_group_target_t t;
    arm_fill_target(&t, target);
    return dm_link_set_group_position(&t, NULL, msg, msg_len);
}

bool arm_move(const float target[ARM_JOINT_COUNT], uint32_t duration_ms,
              char *msg, size_t msg_len)
{
    if (!msg || msg_len == 0) return false;
    char why[96] = {0};
    if (!arm_ready(why, sizeof(why))) {
        snprintf(msg, msg_len, "%s", why);
        return false;
    }
    if (!arm_validate_target(target, msg, msg_len)) return false;
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) arm_io_brake_release(i);

    float start[ARM_JOINT_COUNT] = {0};
    for (uint8_t axis = 0; axis < ARM_JOINT_COUNT; axis++) {
        uint8_t raw[4];
        if (!dm_link_reg_read_raw_axis(axis, DM_RID_PM, raw)) {
            snprintf(msg, msg_len, "轴%u读取 p_m 失败", (unsigned)axis);
            return false;
        }
        memcpy(&start[axis], raw, sizeof(start[axis]));
        if (!isfinite(start[axis]) || start[axis] < s_joint[axis].soft_min ||
            start[axis] > s_joint[axis].soft_max) {
            snprintf(msg, msg_len, "轴%u当前位置 %.3f 超出默认软限位",
                     (unsigned)axis, (double)start[axis]);
            return false;
        }
    }

    // quintic s(t): max |ds/du|=1.875, max |d2s/du2|≈5.7735.
    float required_s = 0.0f;
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        float d = fabsf(target[i] - start[i]);
        float tv = (d * 1.875f) / s_joint[i].max_vel;
        float ta = sqrtf((d * 5.7735f) / s_joint[i].max_acc);
        if (tv > required_s) required_s = tv;
        if (ta > required_s) required_s = ta;
    }
    uint32_t required_ms = (uint32_t)(required_s * 1100.0f + 0.999f);
    if (duration_ms == 0) {
        duration_ms = required_ms > 3000u ? required_ms : 3000u;
    } else if (duration_ms < required_ms) {
        snprintf(msg, msg_len, "轨迹时长不足: 至少需要 %u ms", (unsigned)required_ms);
        return false;
    }
    if (duration_ms < 200u || duration_ms > 60000u) {
        snprintf(msg, msg_len, "轨迹时长必须在 200~60000ms");
        return false;
    }

    uint32_t session = 0;
    dm_link_group_target_t t;
    arm_fill_target(&t, start);
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) t.kp[i] = 0.1f;
    if (!dm_link_set_group_position(&t, &session, msg, msg_len)) return false;

    int64_t start_us = esp_timer_get_time();
    int64_t duration_us = (int64_t)duration_ms * 1000;
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        int64_t now_us = esp_timer_get_time();
        if (dm_link_is_estopped() || dm_link_get_group_state() != DM_GROUP_RUNNING) {
            snprintf(msg, msg_len, "机械臂轨迹中止: 急停/组故障/组目标被清除");
            return false;
        }
        int64_t elapsed = now_us - start_us;
        float u = (float)elapsed / (float)duration_us;
        if (u > 1.0f) u = 1.0f;
        float s = u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
        float gain_s = (float)elapsed / 300000.0f;
        if (u >= 1.0f || gain_s > 1.0f) gain_s = 1.0f;
        for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
            t.p[i] = start[i] + (target[i] - start[i]) * s;
            t.kp[i] = 0.1f + (s_joint[i].kp - 0.1f) * gain_s;
        }
        char upd_msg[96] = {0};
        if (!dm_link_update_group_position(&t, session, upd_msg, sizeof(upd_msg))) {
            snprintf(msg, msg_len, "机械臂轨迹中止: %s", upd_msg);
            return false;
        }
        if (u >= 1.0f && elapsed >= duration_us) break;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
    }

    // 轨迹末点转入保持；报告成功前要求四轴误差/速度在容差内持续 200ms。
    int64_t settle_since = 0;
    int64_t settle_deadline = esp_timer_get_time() + 1500000;
    bool settled = false;
    while (esp_timer_get_time() < settle_deadline) {
        if (dm_link_is_estopped() || dm_link_get_group_state() != DM_GROUP_RUNNING) {
            snprintf(msg, msg_len, "机械臂到位检查中止: 急停/组故障");
            return false;
        }
        bool all_ok = true;
        for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
            dm_motor_t m;
            dm_link_get_status_axis(i, &m);
            float err = arm_wrap_delta(target[i] - m.pos, m.p_max);
            if (!m.online || !m.enabled || m.fb_err != 1 ||
                fabsf(err) > 0.02f || fabsf(m.vel) > 0.05f) {
                all_ok = false;
                break;
            }
        }
        int64_t now_us = esp_timer_get_time();
        if (all_ok) {
            if (settle_since == 0) settle_since = now_us;
            if (now_us - settle_since >= 200000) {
                settled = true;
                break;
            }
        } else {
            settle_since = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (!settled) {
        snprintf(msg, msg_len,
                 "机械臂轨迹完成但未在容差内到位/保持；目标已提交，保持使能（kp/kd/tff默认为占位值）");
        return false;
    }
    snprintf(msg, msg_len,
             "机械臂轨迹到位并保持（kp/kd/tff为默认占位值，尚未标定）");
    return true;
}

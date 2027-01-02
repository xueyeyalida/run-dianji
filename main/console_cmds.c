#include "console_cmds.h"
#include "dm_link.h"
#include "arm.h"
#include "chassis.h"
#include "config_store.h"
#include "trajectory.h"
#include "telemetry.h"
#include "twai_bus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "esp_console.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *HELP_TEXT =
    "可用命令(help 为 console 组件内置命令):\n"
    "  status               打印当前轴最近反馈状态\n"
    "  pm [axis]            只读诊断：读驱动器0x50 p_m并与反馈pos对比\n"
    "  pmax [value] [save]  失能配置：查看/修改PMAX；save写驱动器Flash\n"
    "  timeout [ms] [save]  查看/修改驱动器失联保护TIMEOUT；0=关闭\n"
    "  motorcheck           读取Gr/PMAX/VMAX/TMAX/CTRL_MODE/TIMEOUT\n"
    "  reprobe              电机重新上电后重新探测当前轴量程/模式\n"
    "  arm init4            当前2轴时补第3/4轴占位ID配置（需重启）\n"
    "  arm calibrate         四轴失能/零位自检后打开运动准入（默认关闭）\n"
    "  arm set <j> <field> <v> 修改占位参数(min/max/kp/kd/tff/vmax/amax)\n"
    "  arm save              arm配置.home保存到NVS\n"
    "  arm pose save|show|move <id> [ms] 四轴姿态预设(NVS，最多8个)\n"
    "  arm status|cfg       四轴机械臂默认配置/当前状态（需4轴配置）\n"
    "  arm hold p0 p1 p2 p3 四轴MIT位置持续保持（绝对p_m，不自动失能）\n"
    "  arm move p0 p1 p2 p3 [ms] 四轴quintic位置轨迹（异步，结束时保持）\n"
    "  arm sethome / arm home [ms] 记录当前四轴p_m为home / 回home轨迹\n"
    "  mitpos <target> [kp] [kd] [ms]  异步受控单轴MIT位置实验（需先enable）\n"
    "  axis [n]             查看/选择当前轴；axis add/count/cfg/kp/kd 配置多轴（add/count 写 NVS 后需重启生效；kp/kd 可写 axis kp [n] <v>）\n"
    "  enable               发送使能帧（量程/模式未确认时会被拒绝）\n"
    "  disable              发送失能帧（同时清零控制目标）\n"
    "  all enable|disable|stop|status  多轴总控：全部使能/失能/速度归零/状态摘要\n"
    "  mitall <v> [kd] [tff] 多轴总控 MIT 速度目标（kp=0，需先 all enable）\n"
    "  mitgroup <v0> ... <vN-1> [kd] [tff] 逐轴 MIT 速度目标（kp=0，需先 all enable）\n"
    "  preset save|load|show|clear <id>  多轴 MIT 组目标 NVS 预设(0..7)\n"
    "  spin <rad/s>         恒速转动: kp=0 kd=0.5 v_des=<值>（需先 enable）\n"
    "  stop                 速度目标归零 + kd=0.5 阻尼保持（不发失能帧）\n"
    "  pos <rad> [kp_outer] [kd]  安全速度伺服位置保持（不使用MIT kp>0；需先enable）\n"
    "  zero                 [危险] 当前位置存零 (FF..FE)\n"
    "  clearerr             发送清错帧 (FF..FB)\n"
    "  setid <esc> <mst>    写 ESC_ID/MST_ID，并保存到电机和固件NVS，要求当前失能且在线\n"
    "  safespin              异步安全低速转动测试: 0.2 rad/s 运行3秒后自动停止失能\n"
    "  job                   查看运动测试是否运行及最近一次结果\n"
    "  mit <p> <v> <kp> <kd> <tff>  直接下发MIT目标，用于在线调增益/前馈\n"
    "  gain <kp> <kd> [tff]  只改当前目标的增益/前馈，保留p/v\n"
    "  sine <amp> <freq_hz> <duration_s> [kp] [kd] [tff] 位置正弦（暂时封禁）\n"
    "                       异步安全位置正弦测试；自动使能，结束自动清零失能\n"
    "  turns <n> [speed]    异步速度模式转 n 圈，自动停止失能；speed可负=反向（默认0.3）\n"
    "  turnsall <n> [speed] [speed...] 所有轴同时多圈；缺省0.3同速，逐轴速度可正可负（数量=轴数）\n"
    "  teach start|stop|status|clear|save|load|erase  单轴示教记录/Flash持久化（失能下 50Hz）\n"
    "  play [kp] [kd]       回放示教轨迹（默认用当前轴 NVS kp/kd，未配置为 5.0/0.5；以当前位置为原点，需在示教起点0.2rad内）\n"
    "  estop                 全轴急停锁存（立即失能所有轴；输入 estop clear 解除）\n"
    "  log on|off           开启/关闭200Hz多轴反馈遥测，数据行前缀为 TEL2,\n"
    "                       （阶跃/正弦测试：先 log on，再 enable + mit/sine）\n"
    "说明: 未实现 scan（按 ID 扫描总线上的电机），建议用达妙官方上位机配置 ID。\n";

static int cmd_help2(int argc, char **argv)
{
    // 额外提供更详细的中文帮助；真正的 "help" 命令由
    // esp_console_register_help_command() 注册，这里改名避免重复注册冲突。
    (void)argc; (void)argv;
    printf("%s", HELP_TEXT);
    return 0;
}

static bool parse_float_strict(const char *s, float *out)
{
    if (!s || !*s) {
        return false;
    }
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0') {
        return false; // 空输入或存在尾随非法字符
    }
    if (!isfinite(v)) {
        return false; // 拒绝 NaN / Inf
    }
    *out = v;
    return true;
}

// ---------------------------------------------------------------------
// 运动测试作业：safespin/sine/turns 在 worker task 中执行，console 立即返回，
// 因此测试期间仍可输入 estop；所有轴的失能/急停锁存在 dm_link 中完成。
// ---------------------------------------------------------------------
typedef enum {
    JOB_NONE = 0,
    JOB_SAFESPIN,
    JOB_SINE,
    JOB_TURNS,
    JOB_TURNS_ALL,
    JOB_PLAY,
    JOB_MITPOS,
    JOB_ARM_MOVE,
} motion_job_kind_t;

typedef struct {
    motion_job_kind_t kind;
    uint8_t axis;
    float f1, f2, f3, f4, f5;
    float axis_speeds[DM_LINK_MAX_AXES];
    uint32_t duration_ms;
    char result[192];
} motion_job_t;

static motion_job_t s_job;
static volatile bool s_job_busy = false;

static const char *motion_job_name(motion_job_kind_t kind)
{
    switch (kind) {
    case JOB_SAFESPIN: return "safespin";
    case JOB_SINE: return "sine";
    case JOB_TURNS: return "turns";
    case JOB_TURNS_ALL: return "turnsall";
    case JOB_PLAY: return "play";
    case JOB_MITPOS: return "mitpos";
    case JOB_ARM_MOVE: return "armmove";
    default: return "none";
    }
}

static bool motion_reject_if_busy(void)
{
    if (s_job_busy) {
        printf("拒绝: 上一个运动测试仍在运行；输入 estop 可立即停止，输入 job 查看状态\n");
        return true;
    }
    if (trajectory_is_recording()) {
        printf("拒绝: 示教记录正在进行；请先执行 teach stop\n");
        return true;
    }
    return false;
}

static void motion_task(void *arg)
{
    (void)arg;
    bool ok = false;
    switch (s_job.kind) {
    case JOB_SAFESPIN:
        ok = dm_link_run_safe_spin_test(s_job.f1, s_job.duration_ms,
                                        s_job.result, sizeof(s_job.result));
        break;
    case JOB_SINE:
        ok = dm_link_run_sine_test(s_job.f1, s_job.f2, s_job.duration_ms,
                                   s_job.f3, s_job.f4, s_job.f5,
                                   s_job.result, sizeof(s_job.result));
        break;
    case JOB_TURNS:
        ok = dm_link_run_turn_test(s_job.f1, s_job.f2, s_job.duration_ms,
                                   s_job.result, sizeof(s_job.result));
        break;
    case JOB_TURNS_ALL:
        ok = dm_link_run_turns_all_test_speeds(
            s_job.f1, s_job.axis_speeds, s_job.duration_ms,
            s_job.result, sizeof(s_job.result));
        break;
    case JOB_PLAY:
        ok = trajectory_play(s_job.axis, s_job.f1, s_job.f2,
                             s_job.result, sizeof(s_job.result));
        break;
    case JOB_MITPOS:
        ok = dm_link_run_position_mit_test(s_job.axis, s_job.f1, s_job.f2, s_job.f3,
                                            s_job.duration_ms,
                                            s_job.result, sizeof(s_job.result));
        break;
    case JOB_ARM_MOVE: {
        float target[ARM_JOINT_COUNT] = { s_job.f1, s_job.f2, s_job.f3, s_job.f4 };
        ok = arm_move(target, s_job.duration_ms,
                      s_job.result, sizeof(s_job.result));
        break;
    }
    default:
        snprintf(s_job.result, sizeof(s_job.result), "未知运动任务");
        break;
    }
    printf("%s%s\n", ok ? "[运动测试完成] " : "[运动测试中止] ", s_job.result);
    s_job_busy = false;
    vTaskDelete(NULL);
}

static bool motion_job_start(motion_job_kind_t kind)
{
    if (s_job_busy || trajectory_is_recording()) {
        motion_reject_if_busy();
        return false;
    }
    if (dm_link_is_estopped()) {
        printf("拒绝: 全轴急停处于锁存状态，请先执行 estop clear\n");
        return false;
    }
    s_job.kind = kind;
    s_job.axis = dm_link_get_active_axis();
    s_job.result[0] = '\0';
    s_job_busy = true;
    if (xTaskCreate(motion_task, "motion", 4096, NULL, 5, NULL) != pdPASS) {
        s_job_busy = false;
        s_job.kind = JOB_NONE;
        printf("启动运动任务失败（内存不足）\n");
        return false;
    }
    return true;
}

static int cmd_job(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("运动任务: %s", s_job_busy ? "运行中" : "空闲");
    if (s_job_busy) {
        printf(" (%s)", motion_job_name(s_job.kind));
    }
    printf("\n");
    if (!s_job_busy && s_job.result[0] != '\0') {
        printf("最近结果: %s\n", s_job.result);
    }
    printf("示教记录: %s，轨迹点=%u\n",
           trajectory_is_recording() ? "运行中" : "空闲",
           (unsigned)trajectory_point_count());
    printf("轴急停锁存: %s%s\n", dm_link_is_estopped() ? "ON" : "OFF",
           dm_link_is_estopped() ? "（输入 estop clear 解除）" : "");
    return 0;
}

static bool any_motor_enabled(void)
{
    for (uint8_t i = 0; i < dm_link_get_axis_count(); i++) {
        dm_motor_t m;
        dm_link_get_status_axis(i, &m);
        if (m.enabled) return true;
    }
    return false;
}

static bool axis_config_reject_if_enabled(void)
{
    if (any_motor_enabled()) {
        printf("拒绝: 修改 NVS 配置前请先 disable 所有电机\n");
        return true;
    }
    return false;
}

static bool axis_id_conflicts_runtime(uint8_t limit, uint32_t esc_id, uint32_t mst_id)
{
    uint8_t n = dm_link_get_axis_count();
    if (limit < n) n = limit;
    for (uint8_t i = 0; i < n; i++) {
        dm_motor_t m;
        dm_link_get_status_axis(i, &m);
        if (m.esc_id == esc_id || m.esc_id == mst_id ||
            m.mst_id == esc_id || m.mst_id == mst_id) {
            return true;
        }
    }
    return false;
}

static int cmd_axis(int argc, char **argv)
{
    uint8_t count = dm_link_get_axis_count();
    uint8_t saved_total = config_store_get_axis_count();
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc == 1) {
        printf("运行轴数量=%u 当前轴=%u NVS保存轴数量=%u\n",
               (unsigned)count, (unsigned)dm_link_get_active_axis(),
               (unsigned)saved_total);
        if (count == 0) {
            printf("dm_link 尚未初始化（轴数量=0），请检查初始化日志；"
                   "可用 axis count/add/cfg 修正 NVS 后重启\n");
        } else {
            for (uint8_t i = 0; i < count; i++) {
                dm_motor_t m;
                dm_link_get_status_axis(i, &m);
                printf("  轴%u: ESC_ID=0x%02X MST_ID=0x%02X online=%s enabled=%s\n",
                       (unsigned)i, (unsigned)m.esc_id, (unsigned)m.mst_id,
                       m.online ? "yes" : "no", m.enabled ? "yes" : "no");
            }
            if (saved_total != count) {
                printf("注意: NVS 轴数量(%u)与当前运行(%u)不一致，NVS 改动需重启后生效\n",
                       (unsigned)saved_total, (unsigned)count);
            }
        }
        return 0;
    }

    if (strcmp(argv[1], "count") == 0) {
        if (argc == 2) {
            printf("NVS 保存的轴数量=%u（当前运行=%u）\n",
                   (unsigned)config_store_get_axis_count(), (unsigned)count);
            return 0;
        }
        if (argc != 3) {
            printf("用法: axis count [n]\n");
            return 1;
        }
        char *end = NULL;
        long v = strtol(argv[2], &end, 0);
        if (end == argv[2] || *end != '\0' ||
            v < 1 || v > DM_LINK_MAX_AXES) {
            printf("轴数量必须为 1..%u\n", (unsigned)DM_LINK_MAX_AXES);
            return 1;
        }
        if (axis_config_reject_if_enabled()) return 1;
        // 缺配置/ID 冲突由 config_store 统一校验
        char msg[160];
        bool ok = config_store_set_axis_count((uint8_t)v, msg, sizeof(msg));
        printf("%s\n", msg);
        if (ok && (uint8_t)v != count) {
            printf("当前运行轴数量仍为 %u，重启后变为 %u。\n",
                   (unsigned)count, (unsigned)v);
        }
        return ok ? 0 : 1;
    }

    if (strcmp(argv[1], "add") == 0) {
        if (argc != 4) {
            printf("用法: axis add <esc_id> <mst_id>（保存后重启生效）\n");
            return 1;
        }
        char *e1 = NULL, *e2 = NULL;
        long esc = strtol(argv[2], &e1, 0);
        long mst = strtol(argv[3], &e2, 0);
        if (e1 == argv[2] || *e1 != '\0' || e2 == argv[3] || *e2 != '\0' ||
            esc <= 0 || esc > 0x7FE || mst < 0 || mst > 0x7FE) {
            printf("参数非法: esc_id 须为 1..0x7FE，mst_id 须为 0..0x7FE\n");
            return 1;
        }
        if (axis_config_reject_if_enabled()) return 1;
        uint8_t saved_count = config_store_get_axis_count();
        if (saved_count != count) {
            printf("注意: NVS 轴数量=%u 与当前运行=%u 不一致；本次按 NVS 配置继续，完成后仍需重启生效\n",
                   (unsigned)saved_count, (unsigned)count);
        }
        if (saved_count >= DM_LINK_MAX_AXES) {
            printf("轴数量已达上限 %u\n", (unsigned)DM_LINK_MAX_AXES);
            return 1;
        }
        // 0..saved_count-1 必须都已配置，否则上电初始化会截断或漏掉轴
        for (uint8_t i = 1; i < saved_count; i++) {
            axis_config_t tmp;
            if (!config_store_load_axis_config(i, &tmp)) {
                printf("拒绝: 轴%u 缺少 NVS 配置，当前 NVS 轴数量(%u)与配置不一致；"
                       "请先用 axis count 修正或重新添加\n",
                       (unsigned)i, (unsigned)saved_count);
                return 1;
            }
        }
        if (axis_id_conflicts_runtime(saved_count, (uint32_t)esc, (uint32_t)mst)) {
            printf("拒绝: ESC_ID/MST_ID 与当前轴冲突\n");
            return 1;
        }
        // 目标槽位已有旧配置时保留其 kp/kd，只更新 ID；ID 与 NVS 其它轴的冲突在
        // config_store_save_axis_config 内统一检查。
        axis_config_t cfg;
        if (!config_store_load_axis_config(saved_count, &cfg)) {
            config_store_default_axis_config(saved_count, &cfg);
        }
        cfg.esc_id = (uint32_t)esc;
        cfg.mst_id = (uint32_t)mst;
        char msg[160];
        if (!config_store_save_axis_config(saved_count, &cfg, msg, sizeof(msg))) {
            printf("%s\n", msg);
            return 1;
        }
        printf("%s\n", msg);
        if (!config_store_set_axis_count(saved_count + 1, msg, sizeof(msg))) {
            printf("%s\n", msg);
            printf("轴%u 的 ID 已写入 NVS，但轴数量仍为 %u，重启不会启用该轴；"
                   "请重试 axis add 或 axis count\n",
                   (unsigned)saved_count, (unsigned)saved_count);
            return 1;
        }
        printf("%s\n", msg);
        printf("轴%u 已添加；NVS 轴数量=%u（当前运行=%u），重启后生效。"
               "提示: 先用 setid/驱动器工具把电机 ID 改成这个值。\n",
               (unsigned)saved_count, (unsigned)(saved_count + 1), (unsigned)count);
        return 0;
    }

    if (strcmp(argv[1], "cfg") == 0) {
        if (argc > 3) {
            printf("用法: axis cfg [n]\n");
            return 1;
        }
        uint8_t idx = dm_link_get_active_axis();
        if (argc == 3) {
            char *end = NULL;
            long v = strtol(argv[2], &end, 0);
            if (end == argv[2] || *end != '\0' ||
                v < 0 || v >= DM_LINK_MAX_AXES) {
                printf("轴号必须为 0..%u\n", (unsigned)(DM_LINK_MAX_AXES - 1));
                return 1;
            }
            idx = (uint8_t)v;
        }
        axis_config_t cfg;
        if (config_store_load_axis_config(idx, &cfg)) {
            printf("轴%u NVS 配置: ESC=0x%02X MST=0x%02X kp=%.2f kd=%.2f\n",
                   (unsigned)idx, (unsigned)cfg.esc_id, (unsigned)cfg.mst_id,
                   (double)cfg.kp, (double)cfg.kd);
        } else {
            printf("轴%u 没有保存过 NVS 配置\n", (unsigned)idx);
        }
        return 0;
    }

    if (strcmp(argv[1], "kp") == 0 || strcmp(argv[1], "kd") == 0) {
        if (argc != 3 && argc != 4) {
            printf("用法: axis kp [n] <v> | axis kd [n] <v>（不带 n 时作用于当前轴）\n");
            return 1;
        }
        if (axis_config_reject_if_enabled()) return 1;
        uint8_t idx = dm_link_get_active_axis();
        const char *val_str = argv[2];
        if (argc == 4) {
            char *end = NULL;
            long a = strtol(argv[2], &end, 0);
            if (end == argv[2] || *end != '\0' ||
                a < 0 || a >= DM_LINK_MAX_AXES) {
                printf("轴号必须为 0..%u\n", (unsigned)(DM_LINK_MAX_AXES - 1));
                return 1;
            }
            idx = (uint8_t)a;
            val_str = argv[3];
        }
        float v;
        if (!parse_float_strict(val_str, &v)) {
            printf("参数非法: 必须是有限数字\n");
            return 1;
        }
        bool is_kp = (argv[1][0] == 'k' && argv[1][1] == 'p');
        if ((is_kp && (v < 0.0f || v > 500.0f)) ||
            (!is_kp && (v < 0.0f || v > 5.0f))) {
            printf("范围: kp 0..500，kd 0..5\n");
            return 1;
        }
        axis_config_t cfg;
        if (!config_store_load_axis_config(idx, &cfg)) {
            dm_motor_t m;
            memset(&m, 0, sizeof(m));
            dm_link_get_status_axis(idx, &m);
            if (m.esc_id > 0) {
                config_store_default_axis_config(idx, &cfg);
                cfg.esc_id = m.esc_id;
                cfg.mst_id = m.mst_id;
            } else if (idx == 0) {
                config_store_default_axis_config(0, &cfg);
            } else {
                printf("拒绝: 轴%u 还没有 NVS 配置，请先 axis add 添加该轴后再设置 kp/kd\n",
                       (unsigned)idx);
                return 1;
            }
        }
        if (is_kp) cfg.kp = v; else cfg.kd = v;
        char msg[160];
        bool ok = config_store_save_axis_config(idx, &cfg, msg, sizeof(msg));
        printf("%s\n", msg);
        if (ok) {
            if (idx == dm_link_get_active_axis()) {
                printf("play 不带参数时，下次会用这组 kp/kd。\n");
            } else {
                printf("轴%u 的默认 kp/kd 已保存；该轴成为当前轴时，play 不带参数会使用它。\n",
                       (unsigned)idx);
            }
        }
        return ok ? 0 : 1;
    }

    if (argc != 2) {
        printf("用法: axis [n] | axis count [n] | axis add <esc> <mst> | "
               "axis cfg [n] | axis kp [n] <v> | axis kd [n] <v>\n");
        return 1;
    }
    if (count == 0) {
        printf("dm_link 尚未初始化（轴数量=0），无法选择轴；"
               "请先用 axis count/add/cfg 修正 NVS 配置后重启\n");
        return 1;
    }
    char *end = NULL;
    long v = strtol(argv[1], &end, 0);
    if (end == argv[1] || *end != '\0' || v < 0 || v > 255) {
        printf("轴号非法: %s\n", argv[1]);
        return 1;
    }
    if (!dm_link_select_axis((uint8_t)v)) {
        printf("轴号超出范围: 可选 0..%u\n", (unsigned)(count ? count - 1 : 0));
        return 1;
    }
    printf("当前轴 = %u\n", (unsigned)dm_link_get_active_axis());
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_motor_t m;
    dm_link_get_status(&m);
    int64_t now = esp_timer_get_time();

    printf("当前轴=%u/%u\n", (unsigned)dm_link_get_active_axis(),
           (unsigned)dm_link_get_axis_count());
    printf("ESC_ID=0x%02X MST_ID=0x%02X  online=%s  已使能(反馈确认)=%s  量程/模式已确认=%s\n",
           (unsigned)m.esc_id, (unsigned)m.mst_id,
           m.online ? "yes" : "no", m.enabled ? "yes" : "no",
           m.ranges_ok ? "yes" : "no");
    printf("反馈: fb_id=%u  fb_err=%u (0=失能 1=使能 其余为故障码)\n",
           m.fb_id, m.fb_err);
    printf("pos=%.4f rad   vel=%.4f rad/s   torque=%.4f N*m\n",
           m.pos, m.vel, m.torque);
    printf("T_MOS=%u C   T_Rotor=%u C\n", m.t_mos, m.t_rotor);
    if (m.last_fb_time_us > 0) {
        printf("距最近一次反馈: %.3f s\n", (now - m.last_fb_time_us) / 1e6);
    } else {
        printf("距最近一次反馈: 尚未收到过反馈\n");
    }
    printf("量程: PMAX=%.3f VMAX=%.3f TMAX=%.3f   spin限幅=%.3f rad/s\n",
           m.p_max, m.v_max, m.t_max, dm_link_get_spin_limit());
    printf("遥测(log): %s\n", telemetry_is_enabled() ? "on (200Hz多轴, 前缀 TEL2,)" : "off");
    printf("急停锁存: %s\n", dm_link_is_estopped() ? "ON（estop clear 解除）" : "OFF");
    printf("TWAI RX队列丢帧累计: %u\n", (unsigned)twai_bus_rx_drops());
    printf("运动任务: %s%s\n", s_job_busy ? "RUNNING " : "IDLE",
           s_job_busy ? motion_job_name(s_job.kind) : "");
    printf("示教记录: %s，轨迹点=%u\n",
           trajectory_is_recording() ? "RUNNING" : "IDLE",
           (unsigned)trajectory_point_count());
    return 0;
}

static int cmd_enable(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (motion_reject_if_busy()) {
        return 1;
    }
    dm_link_enable();
    return 0;
}

static int cmd_disable(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (s_job_busy && s_job.kind == JOB_TURNS_ALL) {
        dm_link_turns_all_cancel();
        printf("已请求取消 turnsall；继续关闭当前轴并等待整组停止\n");
    }
    dm_link_disable();
    return 0;
}

static int cmd_all(int argc, char **argv)
{
    if (argc != 2) {
        printf("用法: all enable | disable | stop | status\n");
        return 1;
    }
    char msg[512];
    if (strcmp(argv[1], "status") == 0) {
        dm_link_group_status(msg, sizeof(msg));
        printf("%s", msg);
        return 0;
    }
    if (strcmp(argv[1], "disable") == 0) {
        if (s_job_busy && s_job.kind == JOB_TURNS_ALL) {
            dm_link_turns_all_cancel();
            printf("已请求取消 turnsall；继续失能全部轴并等待整组停止\n");
        } else if (s_job_busy) {
            printf("拒绝: 另一个运动任务正在运行；请等待或用 estop\n");
            return 1;
        }
        bool ok = dm_link_disable_all(msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "enable") == 0) {
        if (motion_reject_if_busy()) return 1;
        bool ok = dm_link_enable_all(msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "stop") == 0) {
        if (motion_reject_if_busy()) return 1;
        bool ok = dm_link_stop_all(msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    printf("用法: all enable | disable | stop | status\n");
    return 1;
}

static int cmd_mitall(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc < 2 || argc > 4) {
        printf("用法: mitall <v_des> [kd] [t_ff]（所有轴同速，kp=0；需先 all enable）\n");
        return 1;
    }
    float v, kd = 2.0f, tff = 0.0f;
    if (!parse_float_strict(argv[1], &v)) {
        printf("参数非法: v_des 必须是有限数字\n");
        return 1;
    }
    if (argc >= 3 && !parse_float_strict(argv[2], &kd)) {
        printf("参数非法: kd 必须是有限数字\n");
        return 1;
    }
    if (argc >= 4 && !parse_float_strict(argv[3], &tff)) {
        printf("参数非法: t_ff 必须是有限数字\n");
        return 1;
    }
    if (dm_link_get_axis_count() < 1) {
        printf("拒绝: 没有运行轴\n");
        return 1;
    }
    dm_link_group_target_t target;
    memset(&target, 0, sizeof(target));
    target.mask = (uint16_t)((1u << dm_link_get_axis_count()) - 1u);
    for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
        target.v[axis] = v;
        target.kd[axis] = kd;
        target.t_ff[axis] = tff;
    }
    char msg[192];
    bool ok = dm_link_set_group_target(&target, msg, sizeof(msg));
    printf("%s\n", msg);
    return ok ? 0 : 1;
}

static int cmd_mitgroup(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    const uint8_t count = dm_link_get_axis_count();
    if (count < 1) {
        printf("拒绝: 没有运行轴\n");
        return 1;
    }
    // mitgroup <v0> ... <vN-1> [kd] [tff]
    const int base = 1 + count;
    if (argc < base || argc > base + 2) {
        printf("用法: mitgroup <v0> ... <v%u> [kd] [tff]"
               "（所有轴先 all enable；kp=0）\n", (unsigned)(count - 1));
        return 1;
    }
    float kd = 2.0f, tff = 0.0f;
    if (argc >= base + 1 && !parse_float_strict(argv[base], &kd)) {
        printf("参数非法: kd 必须是有限数字\n");
        return 1;
    }
    if (argc >= base + 2 && !parse_float_strict(argv[base + 1], &tff)) {
        printf("参数非法: t_ff 必须是有限数字\n");
        return 1;
    }
    dm_link_group_target_t target;
    memset(&target, 0, sizeof(target));
    target.mask = (uint16_t)((1u << count) - 1u);
    for (uint8_t axis = 0; axis < count; axis++) {
        if (!parse_float_strict(argv[1 + axis], &target.v[axis])) {
            printf("参数非法: 轴%u v_des 必须是有限数字\n", (unsigned)axis);
            return 1;
        }
        target.kd[axis] = kd;
        target.t_ff[axis] = tff;
    }
    char msg[192];
    bool ok = dm_link_set_group_target(&target, msg, sizeof(msg));
    printf("%s\n", msg);
    return ok ? 0 : 1;
}

static int cmd_preset(int argc, char **argv)
{
    if (argc != 3) {
        printf("用法: preset save|load|show|clear <id 0..%u>\n",
               (unsigned)(GROUP_PRESET_MAX - 1));
        return 1;
    }
    char *end = NULL;
    long id_long = strtol(argv[2], &end, 0);
    if (end == argv[2] || *end != '\0' || id_long < 0 ||
        id_long >= GROUP_PRESET_MAX) {
        printf("参数非法: 组预设 id 必须在 0..%u\n",
               (unsigned)(GROUP_PRESET_MAX - 1));
        return 1;
    }
    uint8_t id = (uint8_t)id_long;
    char msg[160];
    if (strcmp(argv[1], "save") == 0) {
        uint16_t mask = dm_link_get_group_mask();
        if (mask == 0) {
            printf("拒绝: 当前没有活动组目标（先 mitall/mitgroup）\n");
            return 1;
        }
        group_preset_t p;
        memset(&p, 0, sizeof(p));
        p.mask = (uint8_t)mask;   /* 预设结构保持 8 位兼容；>8 轴预设后续再扩 */
        for (uint8_t axis = 0; axis < DM_LINK_MAX_AXES; axis++) {
            if (!(mask & (1u << axis))) continue;
            dm_target_t t;
            dm_link_get_target_axis(axis, &t);
            p.p[axis] = t.p_des;
            p.v[axis] = t.v_des;
            p.kp[axis] = t.kp;
            p.kd[axis] = t.kd;
            p.t_ff[axis] = t.t_ff;
        }
        bool ok = config_store_save_group_preset(id, &p, msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "load") == 0) {
        if (motion_reject_if_busy()) return 1;
        group_preset_t p;
        if (!config_store_load_group_preset(id, &p, msg, sizeof(msg))) {
            printf("%s\n", msg);
            return 1;
        }
        dm_link_group_target_t target;
        memset(&target, 0, sizeof(target));
        target.mask = (uint16_t)p.mask;
        memcpy(target.p, p.p, sizeof(target.p));
        memcpy(target.v, p.v, sizeof(target.v));
        memcpy(target.kp, p.kp, sizeof(target.kp));
        memcpy(target.kd, p.kd, sizeof(target.kd));
        memcpy(target.t_ff, p.t_ff, sizeof(target.t_ff));
        bool ok = dm_link_set_group_target(&target, msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "show") == 0) {
        group_preset_t p;
        if (!config_store_load_group_preset(id, &p, msg, sizeof(msg))) {
            printf("%s\n", msg);
            return 1;
        }
        printf("组预设%u: mask=0x%02X\n", (unsigned)id, (unsigned)p.mask);
        for (uint8_t axis = 0; axis < DM_LINK_MAX_AXES; axis++) {
            if (!(p.mask & (1u << axis))) continue;
            printf("  轴%u: p=%.3f v=%.3f kp=%.3f kd=%.3f tff=%.3f\n",
                   (unsigned)axis, (double)p.p[axis], (double)p.v[axis],
                   (double)p.kp[axis], (double)p.kd[axis], (double)p.t_ff[axis]);
        }
        return 0;
    }
    if (strcmp(argv[1], "clear") == 0) {
        bool ok = config_store_erase_group_preset(id, msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    printf("用法: preset save|load|show|clear <id>\n");
    return 1;
}

static int cmd_spin(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc != 2) { printf("用法: spin <rad/s>\n"); return 1; }

    float v;
    if (!parse_float_strict(argv[1], &v)) {
        printf("参数非法: 必须是有限数字(不接受空输入/NaN/Inf/多余字符)\n");
        return 1;
    }

    float limit = dm_link_get_spin_limit();
    float clamped = v;
    if (clamped > limit) clamped = limit;
    if (clamped < -limit) clamped = -limit;

    dm_link_set_target(0.0f, clamped, 0.0f, 0.5f, 0.0f);
    printf("目标速度 = %.3f rad/s (请求 %.3f, 限幅 %.3f), kp=0 kd=0.5\n",
           clamped, v, limit);
    printf("提醒: 若电机未使能，该目标不会使其转动，请先执行 enable\n");
    return 0;
}

static int cmd_stop(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (motion_reject_if_busy()) {
        return 1;
    }
    // 设计选择: stop 不发失能帧，只把速度目标归零并保持小阻尼(kd=0.5)，
    // 这样电机以可控方式减速而不是突然失去所有电气阻尼；如需断电级安全，
    // 请显式执行 disable。
    dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    printf("stop: 速度目标已归零，kd=0.5 阻尼保持。如需彻底断开控制请执行 disable\n");
    return 0;
}

static int reject_position_mode(const char *cmd)
{
    printf("拒绝: %s 使用 MIT 位置模式；该模式此前复现过目标内外都可能自行加速，"
           "在驱动器多圈坐标未确认前暂时封禁。"
           "当前可用的安全路径是 MIT 速度模式(kp=0)和转速/多轴测试。\n", cmd);
    return 1;
}

static int cmd_pos(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc < 2 || argc > 4) {
        printf("用法: pos <rad> [kp_outer] [kd]（安全速度伺服位置保持，需先 enable）\n");
        return 1;
    }
    float p;
    if (!parse_float_strict(argv[1], &p)) {
        printf("参数非法: 目标位置必须是有限数字\n");
        return 1;
    }
    float kp_outer = 2.0f;
    float kd = 1.0f;
    if (argc >= 3 && !parse_float_strict(argv[2], &kp_outer)) {
        printf("参数非法: kp_outer 必须是有限数字\n");
        return 1;
    }
    if (argc >= 4 && !parse_float_strict(argv[3], &kd)) {
        printf("参数非法: kd 必须是有限数字\n");
        return 1;
    }

    dm_motor_t m;
    dm_link_get_status(&m);
    float limit = (m.p_max > 0.0f) ? m.p_max : 0.0f;
    if (limit <= 0.0f) {
        printf("拒绝: PMAX 尚未确认\n");
        return 1;
    }
    if (p > limit) p = limit;
    if (p < -limit) p = -limit;

    char msg[192];
    bool ok = dm_link_set_position_servo(p, kp_outer, kd, msg, sizeof(msg));
    printf("%s\n", msg);
    if (ok) {
        printf("[安全模式] 位置保持使用 MIT p_des=0,kp=0，外环 v_des=kp_outer×位置误差，"
               "受 spin 限幅；stop/disable/estop 可清除。\n");
    }
    return ok ? 0 : 1;
}

static int cmd_pm(int argc, char **argv)
{
    uint8_t axis = dm_link_get_active_axis();
    if (argc > 2) {
        printf("用法: pm [axis]（读取驱动器 0x50 p_m，只读诊断）\n");
        return 1;
    }
    if (argc == 2) {
        char *end = NULL;
        long v = strtol(argv[1], &end, 0);
        if (end == argv[1] || *end != '\0' || v < 0 ||
            v >= dm_link_get_axis_count()) {
            printf("参数非法: 轴号 0..%u\n", (unsigned)dm_link_get_axis_count() - 1);
            return 1;
        }
        axis = (uint8_t)v;
    }
    uint8_t raw[4] = {0};
    bool ok = dm_link_reg_read_raw_axis(axis, DM_RID_PM, raw);
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);
    if (!ok) {
        printf("读取 p_m 失败（轴%u）\n", (unsigned)axis);
        return 1;
    }
    float pm;
    memcpy(&pm, raw, sizeof(pm));
    if (!isfinite(pm)) {
        printf("p_m 非有限数: raw=%02X %02X %02X %02X\n",
               raw[0], raw[1], raw[2], raw[3]);
        return 1;
    }
    const float two_pi = 6.28318530718f;
    float pm_mod = fmodf(pm, two_pi);
    if (pm_mod < 0.0f) pm_mod += two_pi;
    float pos_mod = fmodf(m.pos, two_pi);
    if (pos_mod < 0.0f) pos_mod += two_pi;
    printf("轴%u p_m=%.6f rad, fb_pos=%.6f rad, p_m-fb_pos=%.6f rad\n",
           (unsigned)axis, (double)pm, (double)m.pos, (double)(pm - m.pos));
    printf("p_m mod2pi=%.6f, fb_pos mod2pi=%.6f, online=%s enabled=%s fb_err=%u\n",
           (double)pm_mod, (double)pos_mod,
           m.online ? "yes" : "no", m.enabled ? "yes" : "no",
           (unsigned)m.fb_err);
    return 0;
}

static int cmd_pmax(int argc, char **argv)
{
    if (motion_reject_if_busy()) return 1;
    if (argc > 3) {
        printf("用法: pmax | pmax <new_pmax_rad> [save]（失能配置；save才写Flash）\n");
        return 1;
    }
    bool save = false;
    if (argc == 3) {
        if (strcmp(argv[2], "save") != 0) {
            printf("参数非法: 第二个参数只能是 save\n");
            return 1;
        }
        save = true;
    }
    dm_motor_t m;
    dm_link_get_status(&m);
    if (argc == 1) {
        printf("当前轴 PMAX=%.3f rad（缓存；实际寄存器可用 pm 诊断）\n",
               (double)m.p_max);
        return 0;
    }
    float v;
    if (!parse_float_strict(argv[1], &v)) {
        printf("参数非法: PMAX 必须是有限数字\n");
        return 1;
    }
    char msg[192];
    bool ok = dm_link_test_set_pmax(v, save, msg, sizeof(msg));
    printf("%s\n", msg);
    return ok ? 0 : 1;
}

static int cmd_timeout(int argc, char **argv)
{
    if (motion_reject_if_busy()) return 1;
    if (argc < 1 || argc > 3) {
        printf("用法: timeout [ms] [save]（0=关闭失联保护；仅失能下写；save才保存Flash）\n");
        return 1;
    }
    uint8_t axis = dm_link_get_active_axis();
    if (argc == 1) {
        uint8_t raw[4] = {0};
        if (!dm_link_reg_read_raw_axis(axis, DM_RID_TIMEOUT, raw)) {
            printf("读取TIMEOUT失败\n");
            return 1;
        }
        uint32_t v = 0;
        memcpy(&v, raw, sizeof(v));
        printf("轴%u TIMEOUT=%u ms%s\n", (unsigned)axis,
               (unsigned)v, v == 0 ? "（失联保护关闭）" : "");
        return 0;
    }
    char *end = NULL;
    long v = strtol(argv[1], &end, 10);
    if (end == argv[1] || *end != '\0' || v < 0 ||
        (v != DM_TIMEOUT_OFF_MS &&
         ((uint32_t)v < DM_TIMEOUT_MIN_MS || (uint32_t)v > DM_TIMEOUT_MAX_MS))) {
        printf("参数非法: TIMEOUT 只允许 0（关闭保护）或 %u..%u ms\n",
               (unsigned)DM_TIMEOUT_MIN_MS, (unsigned)DM_TIMEOUT_MAX_MS);
        return 1;
    }
    bool save = false;
    if (argc == 3) {
        if (strcmp(argv[2], "save") != 0) {
            printf("第二个参数只能是 save\n");
            return 1;
        }
        save = true;
    }
    dm_motor_t m;
    dm_link_get_status_axis(axis, &m);
    if (m.enabled) {
        printf("拒绝: 先 disable 当前轴再写TIMEOUT\n");
        return 1;
    }
    if (!dm_link_reg_write_u32(DM_RID_TIMEOUT, (uint32_t)v)) {
        printf("写TIMEOUT失败\n");
        return 1;
    }
    uint8_t raw[4] = {0};
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_TIMEOUT, raw)) {
        printf("TIMEOUT写后回读失败\n");
        return 1;
    }
    uint32_t readback = 0;
    memcpy(&readback, raw, sizeof(readback));
    if (readback != (uint32_t)v) {
        printf("TIMEOUT回读不一致: 写入%u 读回%u\n", (unsigned)v, (unsigned)readback);
        return 1;
    }
    if (save) {
        if (!dm_link_reg_save()) {
            printf("TIMEOUT已写RAM，但保存命令发送失败\n");
            return 1;
        }
        dm_save_result_t sr = dm_link_reg_save_result();
        if (sr == DM_SAVE_ACKED) {
            printf("轴%u TIMEOUT=%u ms 已写入并收到AA01保存确认\n",
                   (unsigned)axis, (unsigned)v);
        } else if (sr == DM_SAVE_SENT_UNVERIFIED) {
            printf("轴%u TIMEOUT=%u ms 已写入并发送保存帧，但未收到AA01；"
                   "必须断电重启后再次timeout验证\n",
                   (unsigned)axis, (unsigned)v);
        } else {
            printf("轴%u TIMEOUT=%u ms 保存失败；请重新timeout并save\n",
                   (unsigned)axis, (unsigned)v);
            return 1;
        }
    } else {
        printf("轴%u TIMEOUT=%u ms 仅写RAM%s\n", (unsigned)axis, (unsigned)v,
               v == 0 ? "（失联保护关闭，危险）" : "");
    }
    return 0;
}

static int cmd_motorcheck(int argc, char **argv)
{
    if (motion_reject_if_busy()) return 1;
    uint8_t axis = dm_link_get_active_axis();
    if (argc == 2) {
        char *end = NULL;
        long v = strtol(argv[1], &end, 0);
        if (end == argv[1] || *end != '\0' || v < 0 ||
            v >= dm_link_get_axis_count()) {
            printf("参数非法: 轴号 0..%u\n", (unsigned)dm_link_get_axis_count() - 1);
            return 1;
        }
        axis = (uint8_t)v;
    } else if (argc != 1) {
        printf("用法: motorcheck [axis]\n");
        return 1;
    }
    uint8_t raw[4] = {0};
    float gr, pmax, vmax, tmax;
    uint32_t mode, timeout;
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_Gr, raw)) {
        printf("轴%u读取Gr失败\n", (unsigned)axis);
        return 1;
    }
    memcpy(&gr, raw, sizeof(gr));
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_PMAX, raw)) {
        printf("轴%u读取PMAX失败\n", (unsigned)axis);
        return 1;
    }
    memcpy(&pmax, raw, sizeof(pmax));
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_VMAX, raw)) {
        printf("轴%u读取VMAX失败\n", (unsigned)axis);
        return 1;
    }
    memcpy(&vmax, raw, sizeof(vmax));
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_TMAX, raw)) {
        printf("轴%u读取TMAX失败\n", (unsigned)axis);
        return 1;
    }
    memcpy(&tmax, raw, sizeof(tmax));
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_CTRL_MODE, raw)) {
        printf("轴%u读取CTRL_MODE失败\n", (unsigned)axis);
        return 1;
    }
    memcpy(&mode, raw, sizeof(mode));
    if (!dm_link_reg_read_raw_axis(axis, DM_RID_TIMEOUT, raw)) {
        printf("轴%u读取TIMEOUT失败\n", (unsigned)axis);
        return 1;
    }
    memcpy(&timeout, raw, sizeof(timeout));
    const char *model = "unknown";
    if (fabsf(gr - 7.0f) < 0.5f) model = "DM3507?";
    else if (fabsf(gr - 9.0f) < 0.5f) model = "DM8009?";
    else if (fabsf(gr - 10.0f) < 0.5f) model = "DM4310?";
    else if (fabsf(gr - 40.0f) < 0.5f) model = "DM4340?";
    else if (fabsf(gr - 48.0f) < 0.5f) model = "DM6248?";
    printf("轴%u: Gr=%.2f(%s) PMAX=%.3f VMAX=%.3f TMAX=%.3f "
           "CTRL_MODE=%u TIMEOUT=%u ms\n",
           (unsigned)axis, (double)gr, model, (double)pmax, (double)vmax,
           (double)tmax, (unsigned)mode, (unsigned)timeout);
    return 0;
}

static int cmd_reprobe(int argc, char **argv)
{
    if (motion_reject_if_busy()) return 1;
    if (argc != 1) {
        printf("用法: reprobe（重新读取当前轴量程/模式，失能状态）\n");
        return 1;
    }
    char msg[192];
    bool ok = dm_link_reprobe_ranges(msg, sizeof(msg));
    printf("%s\n", msg);
    return ok ? 0 : 1;
}

static void arm_print_status(void)
{
    float home_check[ARM_JOINT_COUNT];
    printf("机械臂: 需要%u轴，当前%u轴；组状态=%s；motion=%s；home_valid=%s\n",
           (unsigned)ARM_JOINT_COUNT, (unsigned)dm_link_get_axis_count(),
           dm_link_group_state_name(dm_link_get_group_state()),
           arm_motion_enabled() ? "ON" : "OFF",
           arm_get_home(home_check) ? "yes" : "no");
    printf("  电机映射: M0/M1=主臂闭链双输入，M2=腕部，M3=夹爪\n");
    printf("  注意: 当前4轴是电机空间目标；双电机闭链IK尚未实现\n");
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; i++) {
        arm_joint_cfg_t c;
        arm_get_joint_cfg(i, &c);
        printf("  J%u: soft=[%.2f,%.2f] home=%.2f kp=%.2f kd=%.2f tff=%.3f "
               "vmax=%.2f amax=%.2f",
               (unsigned)i, (double)c.soft_min, (double)c.soft_max,
               (double)c.home, (double)c.kp, (double)c.kd, (double)c.t_ff,
               (double)c.max_vel, (double)c.max_acc);
        if (i < dm_link_get_axis_count()) {
            dm_motor_t m;
            dm_link_get_status_axis(i, &m);
            uint8_t raw[4] = {0};
            if (dm_link_reg_read_raw_axis(i, DM_RID_PM, raw)) {
                float pm;
                memcpy(&pm, raw, sizeof(pm));
                printf(" p_m=%.3f pos=%.3f online=%s enabled=%s",
                       (double)pm, (double)m.pos, m.online ? "yes" : "no",
                       m.enabled ? "yes" : "no");
            } else {
                printf(" p_m=读取失败 pos=%.3f", (double)m.pos);
            }
            uint8_t timeout_raw[4] = {0};
            uint32_t timeout_ms = 0;
            if (dm_link_reg_read_raw_axis(i, DM_RID_TIMEOUT, timeout_raw)) {
                memcpy(&timeout_ms, timeout_raw, sizeof(timeout_ms));
            }
            printf(" zero=%s pmax=%.2f timeout=%u ranges=%s fb_err=%u "
                   "esc=0x%02X mst=0x%02X",
                   dm_link_get_position_verified(i) ? "yes" : "no",
                   (double)m.p_max, (unsigned)timeout_ms,
                   m.ranges_ok ? "yes" : "no", (unsigned)m.fb_err,
                   (unsigned)m.esc_id, (unsigned)m.mst_id);
        } else {
            printf(" 未配置");
        }
        printf("\n");
    }
    printf("  注意: 软限位/kp/kd/t_ff/home 目前是占位默认值，未做真实机构标定\n");
}

static bool arm_parse_targets(int argc, char **argv, int first, float target[ARM_JOINT_COUNT])
{
    if (argc < first + ARM_JOINT_COUNT) return false;
    for (int i = 0; i < ARM_JOINT_COUNT; i++) {
        if (!parse_float_strict(argv[first + i], &target[i])) return false;
    }
    return true;
}

static bool arm_parse_duration(const char *s, uint32_t *out)
{
    if (!s || !*s || !out) return false;
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (end == s || *end != '\0' || v < 0 || v > 60000) return false;
    if (v != 0 && v < 200) return false;
    *out = (uint32_t)v;
    return true;
}

static int cmd_arm(int argc, char **argv)
{
#if CHASSIS_ONLY
    (void)argc;
    (void)argv;
    printf("当前固件为底盘模式（CHASSIS_ONLY=1，0~7 轴全部给底盘），机械臂命令已禁用；"
           "需要机械臂请把 chassis.h 的 CHASSIS_ONLY 改为 0 重新编译\n");
    return 1;
#endif
    if (argc < 2) {
        printf("用法: arm status|cfg|calibrate|save | arm set <j> <field> <v> | "
               "arm hold <p0> <p1> <p2> <p3> | arm move <p0> <p1> <p2> <p3> [ms] | "
               "arm sethome | arm home [ms]\n");
        return 1;
    }
    if (strcmp(argv[1], "status") == 0 || strcmp(argv[1], "cfg") == 0) {
        if (argc != 2) {
            printf("用法: arm status\n");
            return 1;
        }
        arm_print_status();
        return 0;
    }
    if (strcmp(argv[1], "pose") == 0) {
        if (argc < 4) {
            printf("用法: arm pose save|show|move <id0..7> [ms]\n");
            return 1;
        }
        char *end = NULL;
        long id = strtol(argv[3], &end, 10);
        if (end == argv[3] || *end != '\0' || id < 0 || id >= ARM_POSE_MAX) {
            printf("参数非法: 姿态id 0..%u\n", (unsigned)ARM_POSE_MAX - 1);
            return 1;
        }
        char msg[192];
        if (strcmp(argv[2], "save") == 0) {
            if (argc != 4) {
                printf("用法: arm pose save <id>\n");
                return 1;
            }
            bool ok = arm_pose_save((uint8_t)id, msg, sizeof(msg));
            printf("%s\n", msg);
            return ok ? 0 : 1;
        }
        float target[ARM_JOINT_COUNT];
        if (!arm_pose_get((uint8_t)id, target, msg, sizeof(msg))) {
            printf("%s\n", msg);
            return 1;
        }
        if (strcmp(argv[2], "show") == 0) {
            if (argc != 4) {
                printf("用法: arm pose show <id>\n");
                return 1;
            }
            printf("姿态%ld: %.3f %.3f %.3f %.3f\n", id,
                   (double)target[0], (double)target[1],
                   (double)target[2], (double)target[3]);
            return 0;
        }
        if (strcmp(argv[2], "move") == 0) {
            uint32_t dur = 0;
            if (argc == 5 && !arm_parse_duration(argv[4], &dur)) {
                printf("参数非法: duration_ms 必须是 0 或 200~60000 的整数\n");
                return 1;
            }
            if (argc > 5) {
                printf("用法: arm pose move <id> [ms]\n");
                return 1;
            }
            if (motion_reject_if_busy()) return 1;
            s_job.f1 = target[0];
            s_job.f2 = target[1];
            s_job.f3 = target[2];
            s_job.f4 = target[3];
            s_job.duration_ms = dur;
            if (!motion_job_start(JOB_ARM_MOVE)) return 1;
            printf("armmove: 已启动姿态%ld轨迹；job 查看结果，estop 可立即停止\n", id);
            return 0;
        }
        printf("未知 arm pose 子命令\n");
        return 1;
    }
    if (strcmp(argv[1], "init4") == 0) {
        if (argc != 2) {
            printf("用法: arm init4（当前2轴时补默认第3/4轴ID，写NVS后重启；占位ID需按实物修改）\n");
            return 1;
        }
        if (config_store_get_axis_count() != 2 || dm_link_get_axis_count() != 2) {
            printf("拒绝: arm init4 只允许当前2轴配置；当前 NVS=%u 运行=%u\n",
                   (unsigned)config_store_get_axis_count(),
                   (unsigned)dm_link_get_axis_count());
            return 1;
        }
        if (config_store_id_conflicts(2, 0x03, 0x05) ||
            config_store_id_conflicts(3, 0x04, 0x06)) {
            printf("拒绝: 默认ID 0x03/0x05 或 0x04/0x06 与现有轴冲突\n");
            return 1;
        }
        axis_config_t a2 = { .esc_id = 0x03, .mst_id = 0x05,
                             .kp = AXIS_DEFAULT_KP, .kd = AXIS_DEFAULT_KD };
        axis_config_t a3 = { .esc_id = 0x04, .mst_id = 0x06,
                             .kp = AXIS_DEFAULT_KP, .kd = AXIS_DEFAULT_KD };
        char msg[160];
        if (!config_store_save_axis_config(2, &a2, msg, sizeof(msg)) ||
            !config_store_save_axis_config(3, &a3, msg, sizeof(msg)) ||
            !config_store_set_axis_count(4, msg, sizeof(msg))) {
            printf("%s\n", msg);
            return 1;
        }
        printf("已写入4轴默认配置（轴2=0x03/0x05，轴3=0x04/0x06）；"
               "默认ID是占位值，需按实物修改；重启后生效\n");
        return 0;
    }
    if (strcmp(argv[1], "save") == 0) {
        if (argc != 2) {
            printf("用法: arm save\n");
            return 1;
        }
        char msg[192];
        bool ok = arm_save_config(msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "set") == 0) {
        if (argc != 5) {
            printf("用法: arm set <joint0..3> <min|max|kp|kd|tff|vmax|amax> <value>\n");
            return 1;
        }
        char *end = NULL;
        long joint = strtol(argv[2], &end, 10);
        if (end == argv[2] || *end != '\0' || joint < 0 || joint >= ARM_JOINT_COUNT) {
            printf("参数非法: joint 0..%u\n", (unsigned)ARM_JOINT_COUNT - 1);
            return 1;
        }
        float value;
        if (!parse_float_strict(argv[4], &value)) {
            printf("参数非法: value 必须是有限数字\n");
            return 1;
        }
        char msg[192];
        bool ok = arm_set_joint_param((uint8_t)joint, argv[3], value,
                                      msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "calibrate") == 0) {
        if (argc != 2) {
            printf("用法: arm calibrate（四轴失能、每个轴零位自检通过后）\n");
            return 1;
        }
        if (motion_reject_if_busy()) return 1;
        char msg[224];
        bool ok = arm_calibrate(msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "sethome") == 0) {
        if (argc != 2) {
            printf("用法: arm sethome（四轴失能，手动放在机械home后执行）\n");
            return 1;
        }
        if (motion_reject_if_busy()) return 1;
        char msg[192];
        bool ok = arm_set_home_current(msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "hold") == 0) {
        if (argc != 2 + ARM_JOINT_COUNT) {
            printf("用法: arm hold <p0> <p1> <p2> <p3>（绝对p_m，持续保持，不自动失能）\n");
            return 1;
        }
        float target[ARM_JOINT_COUNT];
        if (!arm_parse_targets(argc, argv, 2, target)) {
            printf("参数非法: 四个目标都必须是有限数字\n");
            return 1;
        }
        if (motion_reject_if_busy()) return 1;
        char msg[192];
        bool ok = arm_hold(target, msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "move") == 0) {
        if (argc != 2 + ARM_JOINT_COUNT && argc != 3 + ARM_JOINT_COUNT) {
            printf("用法: arm move <p0> <p1> <p2> <p3> [duration_ms]（异步轨迹，结束时保持）\n");
            return 1;
        }
        float target[ARM_JOINT_COUNT];
        if (!arm_parse_targets(argc, argv, 2, target)) {
            printf("参数非法: 四个目标都必须是有限数字\n");
            return 1;
        }
        uint32_t dur = 0;
        if (argc == 3 + ARM_JOINT_COUNT && !arm_parse_duration(argv[6], &dur)) {
            printf("参数非法: duration_ms 必须是 0 或 200~60000 的整数\n");
            return 1;
        }
        if (motion_reject_if_busy()) return 1;
        s_job.f1 = target[0];
        s_job.f2 = target[1];
        s_job.f3 = target[2];
        s_job.f4 = target[3];
        s_job.duration_ms = dur;
        if (!motion_job_start(JOB_ARM_MOVE)) return 1;
        printf("armmove: 已启动四轴轨迹（绝对p_m，默认kp/kd/tff占位）；"
               "job 查看结果，estop 可立即停止\n");
        return 0;
    }
    if (strcmp(argv[1], "home") == 0) {
        if (argc > 3) {
            printf("用法: arm home [duration_ms]\n");
            return 1;
        }
        float home[ARM_JOINT_COUNT];
        if (!arm_get_home(home)) {
            printf("拒绝: home 尚未记录；先在机械home位置失能执行 arm sethome\n");
            return 1;
        }
        uint32_t dur = 0;
        if (argc == 3 && !arm_parse_duration(argv[2], &dur)) {
            printf("参数非法: duration_ms 必须是 0 或 200~60000 的整数\n");
            return 1;
        }
        if (motion_reject_if_busy()) return 1;
        s_job.f1 = home[0];
        s_job.f2 = home[1];
        s_job.f3 = home[2];
        s_job.f4 = home[3];
        s_job.duration_ms = dur;
        if (!motion_job_start(JOB_ARM_MOVE)) return 1;
        printf("armmove: 已启动回home轨迹；job 查看结果，estop 可立即停止\n");
        return 0;
    }
    printf("未知 arm 子命令\n");
    return 1;
}

static int cmd_mitpos(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc < 2 || argc > 5) {
        printf("用法: mitpos <target_pm> [kp] [kd] [duration_ms]（需先enable，单轴实验）\n");
        return 1;
    }
    float target, kp = 1.0f, kd = 1.0f, dur = 2000.0f;
    if (!parse_float_strict(argv[1], &target)) {
        printf("参数非法: target_pm 必须是有限数字\n");
        return 1;
    }
    if (argc >= 3 && !parse_float_strict(argv[2], &kp)) {
        printf("参数非法: kp 必须是有限数字\n");
        return 1;
    }
    if (argc >= 4 && !parse_float_strict(argv[3], &kd)) {
        printf("参数非法: kd 必须是有限数字\n");
        return 1;
    }
    if (argc >= 5 && !parse_float_strict(argv[4], &dur)) {
        printf("参数非法: duration 必须是有限数字\n");
        return 1;
    }
    if (dur < 200.0f || dur > 5000.0f) {
        printf("拒绝: duration_ms 必须在 200~5000\n");
        return 1;
    }
    s_job.f1 = target;
    s_job.f2 = kp;
    s_job.f3 = kd;
    s_job.duration_ms = (uint32_t)(dur + 0.5f);
    if (!motion_job_start(JOB_MITPOS)) {
        return 1;
    }
    printf("mitpos: 已启动异步位置实验（轴%u, 目标 %.3f, kp %.2f, kd %.2f, %.0fms）；"
           "输入 job 查看结果，输入 estop 可立即停止\n",
           (unsigned)s_job.axis, (double)target, (double)kp, (double)kd,
           (double)dur);
    return 0;
}

static int cmd_zero(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (motion_reject_if_busy()) {
        return 1;
    }
    dm_link_zero_position();
    return 0;
}

static int cmd_clearerr(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (motion_reject_if_busy()) {
        return 1;
    }
    dm_link_clear_error();
    return 0;
}

static int cmd_setid(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc != 3) {
        printf("用法: setid <esc_id> <mst_id>  (十进制或 0x 前缀十六进制)\n");
        return 1;
    }

    char *end1 = NULL, *end2 = NULL;
    long esc = strtol(argv[1], &end1, 0);
    long mst = strtol(argv[2], &end2, 0);
    if (end1 == argv[1] || end2 == argv[2] ||
        *end1 != '\0' || *end2 != '\0' ||
        esc <= 0 || esc > 0x7FE || mst < 0 || mst > 0x7FE) {
        printf("参数非法: esc_id 须为 1..0x7FE，mst_id 须为 0..0x7FE，且不能有多余字符\n");
        return 1;
    }

    printf("准备写入 ESC_ID=0x%02lX MST_ID=0x%02lX 并保存，前提是电机当前已失能且在线。\n",
           (unsigned long)esc, (unsigned long)mst);

    uint8_t axis = dm_link_get_active_axis();
    dm_motor_t old_motor;
    dm_link_get_status_axis(axis, &old_motor);

    char msg[160];
    bool ok = dm_link_setid((uint32_t)esc, (uint32_t)mst, msg, sizeof(msg));
    printf("%s\n", msg);
    bool saved = false;
    if (ok) {
        char cfg_msg[160];
        saved = config_store_save_axis(axis, (uint32_t)esc, (uint32_t)mst,
                                       cfg_msg, sizeof(cfg_msg));
        if (saved) {
            printf("%s\n", cfg_msg);
            printf("下次上电会使用新的 ID，不需要重新编译 main.c。\n");
        } else {
            printf("错误: 电机端 ID 已写入，但固件本机配置保存失败: %s\n", cfg_msg);
            char rmsg[160];
            bool restored = dm_link_setid_restore_ids(old_motor.esc_id,
                                                      old_motor.mst_id,
                                                      rmsg, sizeof(rmsg));
            printf("尝试恢复电机端旧ID: %s\n", rmsg);
            if (restored) {
                printf("电机端已恢复到0x%02X/0x%02X；本机NVS仍是旧值，需断电确认\n",
                       (unsigned)old_motor.esc_id, (unsigned)old_motor.mst_id);
            } else {
                printf("回滚失败：电机与本机配置不一致；请断电、单轴接线，用官方上位机修复\n");
            }
        }
    }
    return (ok && saved) ? 0 : 1;
}

static int cmd_safespin(int argc, char **argv)
{
    (void)argc; (void)argv;
    if (motion_reject_if_busy()) {
        return 1;
    }

    dm_motor_t m;
    dm_link_get_status(&m);

    printf("safespin: 检查中... online=%s ranges_ok=%s\n",
           m.online ? "yes" : "no", m.ranges_ok ? "yes" : "no");

    if (!m.ranges_ok || !m.online) {
        printf("safespin 拒绝执行: 需要 online=yes 且 ranges_ok=yes。"
               "请检查接线/供电/CAN总线，必要时重启主控重新探测。\n");
        return 1;
    }

    if (m.enabled) {
        printf("safespin: 电机当前已处于使能状态，将先自动 disable 复位，"
               "再重新 enable 后开始测试。\n");
    }

    printf("safespin: 启动异步安全转动测试（%.2f rad/s, %u ms）；"
           "输入 job 查看结果，输入 estop 可随时急停。\n",
           (double)SAFE_SPIN_MAX_RAD_S, (unsigned)SAFE_SPIN_DURATION_MS);

    s_job.f1 = SAFE_SPIN_MAX_RAD_S;
    s_job.duration_ms = SAFE_SPIN_DURATION_MS;
    return motion_job_start(JOB_SAFESPIN) ? 0 : 1;
}

static int cmd_log(int argc, char **argv)
{
    if (argc != 2 || (strcmp(argv[1], "on") != 0 && strcmp(argv[1], "off") != 0)) {
        printf("用法: log on | log off\n");
        return 1;
    }

    bool on = (strcmp(argv[1], "on") == 0);
    telemetry_set_enabled(on);
    if (on) {
        printf("遥测已开启: 200Hz多轴，数据行前缀 \"TEL2,\"，表头行前缀 \"TELHDR2,\"。\n"
               "注意: 此命令不会使能电机、不会让电机动；需要自行 enable。\n");
    } else {
        printf("遥测已关闭。\n");
    }
    return 0;
}

static int cmd_mit(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc != 6) {
        printf("用法: mit <p_des> <v_des> <kp> <kd> <t_ff>\n");
        return 1;
    }

    float p, v, kp, kd, tff;
    if (!parse_float_strict(argv[1], &p) ||
        !parse_float_strict(argv[2], &v) ||
        !parse_float_strict(argv[3], &kp) ||
        !parse_float_strict(argv[4], &kd) ||
        !parse_float_strict(argv[5], &tff)) {
        printf("参数非法: 5 个参数都必须是有限数字(不接受空输入/NaN/Inf/多余字符)\n");
        return 1;
    }

    dm_motor_t m;
    dm_link_get_status(&m);

    if (m.p_max <= 0.0f) {
        printf("拒绝: PMAX 尚未确认(电机可能离线或未初始化)，不能设置位置目标\n");
        return 1;
    }
    if (fabsf(p) > m.p_max) {
        printf("拒绝: |p_des|=%.3f 超过 PMAX=%.3f\n", (double)fabsf(p), (double)m.p_max);
        return 1;
    }

    float limit = dm_link_get_spin_limit();
    float v_clamped = v;
    if (v_clamped > limit) v_clamped = limit;
    if (v_clamped < -limit) v_clamped = -limit;

    if (kp < 0.0f || kp > 500.0f) {
        printf("拒绝: kp 必须在 0~500 之间\n");
        return 1;
    }
    if (kd < 0.0f || kd > 5.0f) {
        printf("拒绝: kd 必须在 0~5 之间\n");
        return 1;
    }
    if (kp > 0.0f) {
        return reject_position_mode("mit（kp>0）");
    }
    if (fabsf(tff) > m.t_max) {
        printf("拒绝: |t_ff|=%.3f 超过当前 TMAX=%.3f Nm\n",
               (double)fabsf(tff), (double)m.t_max);
        return 1;
    }
    if (kp == 0.0f && kd == 0.0f && fabsf(tff) > 0.5f) {
        printf("拒绝: 纯力矩模式(kp=0,kd=0) 的 |t_ff| 限制为 0.5 Nm；"
               "更大负载请先验证或使用带速度/位置反馈的控制\n");
        return 1;
    }

    dm_link_set_target(p, v_clamped, kp, kd, tff);
    printf("MIT目标: p=%.3f rad, v=%.3f rad/s (请求 %.3f, 限幅 %.3f), "
           "kp=%.3f, kd=%.3f, t_ff=%.3f Nm\n",
           (double)p, (double)v_clamped, (double)v, (double)limit,
           (double)kp, (double)kd, (double)tff);
    if (!m.enabled) {
        printf("提醒: 电机当前未使能，目标不会真正输出；enable 会清零目标，"
               "请在 enable 后重新发送 mit\n");
    }
    return 0;
}

static int cmd_gain(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc != 3 && argc != 4) {
        printf("用法: gain <kp> <kd> [t_ff]\n");
        return 1;
    }

    float kp, kd;
    if (!parse_float_strict(argv[1], &kp) || !parse_float_strict(argv[2], &kd)) {
        printf("参数非法: kp/kd 必须是有限数字\n");
        return 1;
    }

    dm_target_t tgt;
    dm_link_get_target(&tgt);
    float tff = tgt.t_ff;
    if (argc == 4 && !parse_float_strict(argv[3], &tff)) {
        printf("参数非法: t_ff 必须是有限数字\n");
        return 1;
    }

    dm_motor_t m;
    dm_link_get_status(&m);
    if (kp < 0.0f || kp > 500.0f) {
        printf("拒绝: kp 必须在 0~500 之间\n");
        return 1;
    }
    if (kp > 0.0f) {
        printf("拒绝: gain 不能设置正 kp；MIT 位置模式当前已暂时封禁\n");
        return 1;
    }
    if (kd < 0.0f || kd > 5.0f) {
        printf("拒绝: kd 必须在 0~5 之间\n");
        return 1;
    }
    if (fabsf(tff) > m.t_max) {
        printf("拒绝: |t_ff|=%.3f 超过当前 TMAX=%.3f Nm\n",
               (double)fabsf(tff), (double)m.t_max);
        return 1;
    }
    if (kp == 0.0f && kd == 0.0f && fabsf(tff) > 0.5f) {
        printf("拒绝: 纯力矩模式(gain 0 0) 的 |t_ff| 限制为 0.5 Nm\n");
        return 1;
    }

    dm_link_set_target(tgt.p_des, tgt.v_des, kp, kd, tff);
    printf("已更新当前目标的增益: p=%.3f, v=%.3f, kp=%.3f, kd=%.3f, t_ff=%.3f Nm\n",
           (double)tgt.p_des, (double)tgt.v_des, (double)kp, (double)kd, (double)tff);
    if (!m.enabled) {
        printf("提醒: 电机当前未使能，增益不会真正输出\n");
    }
    return 0;
}

static int cmd_sine(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc < 4 || argc > 7) {
        printf("用法: sine <amp_rad> <freq_hz> <duration_s> [kp] [kd] [t_ff]"
               "（当前已暂时封禁）\n");
        return 1;
    }
    return reject_position_mode("sine");

    float amp, freq, duration_s;
    if (!parse_float_strict(argv[1], &amp) ||
        !parse_float_strict(argv[2], &freq) ||
        !parse_float_strict(argv[3], &duration_s)) {
        printf("参数非法: amp/freq/duration 必须是有限数字\n");
        return 1;
    }
    if (duration_s < 0.5f || duration_s > 10.0f) {
        printf("拒绝: duration_s 必须在 0.5~10 秒之间\n");
        return 1;
    }

    float kp = 5.0f, kd = 0.5f, tff = 0.0f;
    if (argc >= 5 && !parse_float_strict(argv[4], &kp)) {
        printf("参数非法: kp 必须是有限数字\n");
        return 1;
    }
    if (argc >= 6 && !parse_float_strict(argv[5], &kd)) {
        printf("参数非法: kd 必须是有限数字\n");
        return 1;
    }
    if (argc >= 7 && !parse_float_strict(argv[6], &tff)) {
        printf("参数非法: t_ff 必须是有限数字\n");
        return 1;
    }

    uint32_t duration_ms = (uint32_t)(duration_s * 1000.0f + 0.5f);
    s_job.f1 = amp;
    s_job.f2 = freq;
    s_job.duration_ms = duration_ms;
    s_job.f3 = kp;
    s_job.f4 = kd;
    s_job.f5 = tff;
    printf("sine: 启动异步正弦测试；输入 job 查看结果，输入 estop 可随时急停。\n");
    return motion_job_start(JOB_SINE) ? 0 : 1;
}

static int cmd_turns(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (argc < 2 || argc > 3) {
        printf("用法: turns <圈数> [速度 rad/s]\n");
        return 1;
    }

    float turns, speed = SAFE_TURN_DEFAULT_SPEED;
    if (!parse_float_strict(argv[1], &turns)) {
        printf("参数非法: 圈数必须是有限数字\n");
        return 1;
    }
    if (argc == 3 && !parse_float_strict(argv[2], &speed)) {
        printf("参数非法: 速度必须是有限数字\n");
        return 1;
    }
    if (turns < SAFE_TURN_MIN_TURNS || turns > SAFE_TURN_MAX_TURNS) {
        printf("拒绝: 圈数必须在 %.1f~%.1f 之间\n",
               (double)SAFE_TURN_MIN_TURNS, (double)SAFE_TURN_MAX_TURNS);
        return 1;
    }
    float speed_abs = fabsf(speed);
    if (speed_abs < 0.05f || speed_abs > dm_link_get_spin_limit()) {
        printf("拒绝: 速度绝对值必须在 0.05~%.3f rad/s 之间\n",
               (double)dm_link_get_spin_limit());
        return 1;
    }

    float est_s = turns * 6.2831853f / speed_abs;
    float timeout_s = est_s * 3.0f + 5.0f;
    if (timeout_s > (float)SAFE_TURN_MAX_DURATION_MS / 1000.0f) {
        timeout_s = (float)SAFE_TURN_MAX_DURATION_MS / 1000.0f;
    }
    uint32_t timeout_ms = (uint32_t)(timeout_s * 1000.0f + 0.5f);
    s_job.f1 = turns;
    s_job.f2 = speed;
    s_job.duration_ms = timeout_ms;
    printf("turns: 启动异步多圈测试（%.2f 圈, %.3f rad/s, 超时 %.0f 秒）；"
           "输入 job 查看结果，输入 estop 可随时急停。\n",
           (double)turns, (double)speed, (double)timeout_s);
    return motion_job_start(JOB_TURNS) ? 0 : 1;
}

static int cmd_turnsall(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    const uint8_t count = dm_link_get_axis_count();
    if (argc < 2) {
        printf("用法: turnsall <圈数> [速度] [速度...]\n"
               "  单个速度：所有轴同速同向；\n"
               "  逐轴速度：数量必须等于轴数，正负号表示方向；\n");
        return 1;
    }
    if (count < 2 || count > DM_LINK_MAX_AXES) {
        printf("拒绝: turnsall 需要 2~%u 个运行轴\n",
               (unsigned)DM_LINK_MAX_AXES);
        return 1;
    }
    const int speed_count = argc - 2;
    if (speed_count > 1 && speed_count != (int)count) {
        printf("拒绝: 逐轴速度数量(%d)必须等于轴数(%u)\n",
               speed_count, (unsigned)count);
        return 1;
    }

    float turns;
    if (!parse_float_strict(argv[1], &turns)) {
        printf("参数非法: 圈数必须是有限数字\n");
        return 1;
    }
    if (turns < SAFE_TURN_MIN_TURNS || turns > SAFE_TURN_MAX_TURNS) {
        printf("拒绝: 圈数必须在 %.1f~%.1f 之间\n",
               (double)SAFE_TURN_MIN_TURNS, (double)SAFE_TURN_MAX_TURNS);
        return 1;
    }

    float speeds[DM_LINK_MAX_AXES] = {0};
    if (argc == 2) {
        for (uint8_t i = 0; i < count; i++) {
            speeds[i] = SAFE_TURN_DEFAULT_SPEED;
        }
    } else {
        for (int i = 0; i < argc - 2; i++) {
            if (!parse_float_strict(argv[2 + i], &speeds[i])) {
                printf("参数非法: 第%u个轴速度必须是有限数字\n",
                       (unsigned)(i + 1));
                return 1;
            }
        }
        if (argc == 3) {
            for (uint8_t i = 1; i < count; i++) {
                speeds[i] = speeds[0];
            }
        }
    }

    const float limit = dm_link_get_spin_limit();
    for (uint8_t i = 0; i < count; i++) {
        if (fabsf(speeds[i]) < 0.05f || fabsf(speeds[i]) > limit) {
            printf("拒绝: 轴%u速度 %.3f 超出 ±(0.05~%.3f) rad/s 范围\n",
                   (unsigned)i, (double)speeds[i], (double)limit);
            return 1;
        }
    }

    char ready_msg[192];
    if (!dm_link_turns_all_ready(ready_msg, sizeof(ready_msg))) {
        printf("%s\n", ready_msg);
        return 1;
    }

    const float max_run_s = (float)SAFE_TURN_MAX_DURATION_MS / 1000.0f;
    float est_s = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        float t = turns * 6.2831853f / fabsf(speeds[i]);
        if (t >= max_run_s) {
            printf("拒绝: 轴%u预计转动 %.1f 秒，需低于 %.0f 秒运行上限\n",
                   (unsigned)i, (double)t, (double)max_run_s);
            return 1;
        }
        if (t > est_s) est_s = t;
    }
    float timeout_s = est_s * 3.0f + 5.0f;
    if (timeout_s > max_run_s) {
        timeout_s = max_run_s;
    }
    uint32_t timeout_ms = (uint32_t)(timeout_s * 1000.0f + 0.5f);

    s_job.f1 = turns;
    s_job.f2 = speeds[0];
    for (uint8_t i = 0; i < count; i++) {
        s_job.axis_speeds[i] = speeds[i];
    }
    s_job.duration_ms = timeout_ms;
    printf("turnsall: 启动全轴异步多圈测试（%.2f 圈, 超时 %.0f 秒）",
           (double)turns, (double)timeout_s);
    for (uint8_t i = 0; i < count; i++) {
        printf(" 轴%u=%+.3f", (unsigned)i, (double)speeds[i]);
    }
    printf(" rad/s；输入 job 查看结果，输入 estop 可随时急停。\n");
    dm_link_turns_all_reset_cancel();
    return motion_job_start(JOB_TURNS_ALL) ? 0 : 1;
}

static int cmd_estop(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "clear") == 0) {
        if (motion_reject_if_busy()) {
            return 1;
        }
        if (!dm_link_clear_estop()) {
            printf("无法清除急停: 仍有轴处于使能状态；请先 disable，等待运动任务结束\n");
            return 1;
        }
        printf("急停锁存已清除，可以重新 enable\n");
        return 0;
    }
    if (argc != 1) {
        printf("用法: estop | estop clear\n");
        return 1;
    }
    dm_link_estop_all();
    printf("estop: 全轴急停已锁存，所有轴目标清零并保持失能；输入 estop clear 才能解除\n");
    return 0;
}

static int cmd_teach(int argc, char **argv)
{
    char msg[192];
    if (argc != 2) {
        printf("用法: teach start | stop | status | clear | save | load | erase\n");
        return 1;
    }
    if (strcmp(argv[1], "start") == 0) {
        if (s_job_busy) {
            printf("拒绝: 运动测试运行中，不能开始示教\n");
            return 1;
        }
        bool ok = trajectory_record_start(dm_link_get_active_axis(), msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "stop") == 0) {
        if (s_job_busy) {
            printf("拒绝: 运动测试运行中\n");
            return 1;
        }
        bool ok = trajectory_record_stop(msg, sizeof(msg));
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    if (strcmp(argv[1], "status") == 0) {
        trajectory_status(msg, sizeof(msg));
        printf("%s\n", msg);
        return 0;
    }
    if (strcmp(argv[1], "clear") == 0) {
        if (s_job_busy || trajectory_is_recording()) {
            printf("拒绝: 运动测试或示教记录运行中\n");
            return 1;
        }
        trajectory_clear();
        printf("轨迹数据已清除（Flash 中的副本不受影响）\n");
        return 0;
    }
    if (strcmp(argv[1], "save") == 0 ||
        strcmp(argv[1], "load") == 0 ||
        strcmp(argv[1], "erase") == 0) {
        if (s_job_busy || trajectory_is_recording()) {
            printf("拒绝: 运动测试或示教记录运行中\n");
            return 1;
        }
        bool ok;
        if (strcmp(argv[1], "save") == 0) {
            ok = trajectory_save(msg, sizeof(msg));
        } else if (strcmp(argv[1], "load") == 0) {
            ok = trajectory_load(msg, sizeof(msg));
        } else {
            ok = trajectory_erase(msg, sizeof(msg));
        }
        printf("%s\n", msg);
        return ok ? 0 : 1;
    }
    printf("用法: teach start | stop | status | clear | save | load | erase\n");
    return 1;
}

static int cmd_play(int argc, char **argv)
{
    if (motion_reject_if_busy()) {
        return 1;
    }
    if (!trajectory_has_data()) {
        printf("没有可用轨迹，请先 teach start / 手动移动 / teach stop\n");
        return 1;
    }
    if (argc > 3) {
        printf("用法: play [kp] [kd]（默认使用当前轴 NVS kp/kd）\n");
        return 1;
    }
    float kp = AXIS_DEFAULT_KP;
    float kd = AXIS_DEFAULT_KD;
    axis_config_t cfg;
    if (config_store_load_axis_config(dm_link_get_active_axis(), &cfg)) {
        kp = cfg.kp;
        kd = cfg.kd;
    }
    if (argc >= 2 && !parse_float_strict(argv[1], &kp)) {
        printf("参数非法: kp 必须是有限数字\n");
        return 1;
    }
    if (argc == 3 && !parse_float_strict(argv[2], &kd)) {
        printf("参数非法: kd 必须是有限数字\n");
        return 1;
    }
    if (kp < 0.0f || kp > 500.0f || kd < 0.0f || kd > 5.0f) {
        printf("拒绝: kp 必须在 0..500，kd 必须在 0..5\n");
        return 1;
    }
    if (argc == 3 && kd < 0.001f) {
        printf("拒绝: 显式回放 kd 不能为 0；请给出 >=0.001 的阻尼\n");
        return 1;
    }
    // 未显式指定 kd 时使用至少 1.0 的阻尼，避免旧 NVS 中偏低 kd 导致
    // 回放末尾粘滞/拖尾。显式参数保持不变。
    const bool kd_explicit = (argc == 3);
    if (!kd_explicit && kd < 1.0f) {
        kd = 1.0f;
    }
    s_job.f1 = kp;
    s_job.f2 = kd;
    printf("play: 启动轨迹回放（kp=%.2f kd=%.2f，以当前位置为原点复现相对轨迹，"
           "需在示教起点0.2rad内）；输入 job 查看结果，输入 estop 可急停。\n",
           (double)kp, (double)kd);
    return motion_job_start(JOB_PLAY) ? 0 : 1;
}

static int cmd_chassis(int argc, char **argv)
{
    chassis_console(argc, argv);
    return 0;
}

static void register_cmd(const char *name, const char *help, esp_console_cmd_func_t func)
{
    const esp_console_cmd_t cmd = {
        .command = name,
        .help = help,
        .hint = NULL,
        .func = func,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
}

void console_cmds_register(void)
{
    // console 组件自带 "help" 命令（列出所有已注册命令及其 help 字段），
    // 不再手动注册同名命令，避免重复注册；详细中文说明放在 "cmdlist" 里。
    ESP_ERROR_CHECK(esp_console_register_help_command());

    register_cmd("cmdlist", "打印中文命令清单", &cmd_help2);
    register_cmd("status", "打印当前轴状态", &cmd_status);
    register_cmd("pm", "pm [axis] 读取驱动器0x50 p_m并与反馈pos对比", &cmd_pm);
    register_cmd("pmax", "pmax [value] [save] 失能修改PMAX，save写Flash", &cmd_pmax);
    register_cmd("timeout", "timeout [ms] [save] 查看/修改驱动器失联保护TIMEOUT", &cmd_timeout);
    register_cmd("motorcheck", "motorcheck [axis] 读取Gr/PMAX/VMAX/TMAX/CTRL_MODE/TIMEOUT", &cmd_motorcheck);
    register_cmd("reprobe", "reprobe 重新读取当前轴量程/模式", &cmd_reprobe);
    register_cmd("arm", "arm status|hold|move|sethome|home 四轴机械臂MIT位置", &cmd_arm);
    register_cmd("chassis", "chassis status|drive|lift|stair|trim 底盘(全向轮/抬升/小轮)控制", &cmd_chassis);
    register_cmd("mitpos", "mitpos <target_pm> [kp] [kd] [ms] 异步受控单轴MIT位置实验", &cmd_mitpos);
    register_cmd("axis", "axis [n]|count|add|cfg|kp [n]|kd [n] 多轴配置/选择", &cmd_axis);
    register_cmd("enable", "发送使能帧", &cmd_enable);
    register_cmd("disable", "发送失能帧", &cmd_disable);
    register_cmd("spin", "spin <rad/s> 恒速转动", &cmd_spin);
    register_cmd("stop", "速度目标归零+阻尼保持", &cmd_stop);
    register_cmd("pos", "pos <rad> [kp_outer] [kd] 安全速度伺服位置保持", &cmd_pos);
    register_cmd("zero", "[危险] 当前位置存零", &cmd_zero);
    register_cmd("clearerr", "发送清错帧", &cmd_clearerr);
    register_cmd("setid", "setid <esc> <mst> 改写ID并保存", &cmd_setid);
    register_cmd("job", "查看异步运动测试状态/最近结果", &cmd_job);
    register_cmd("safespin", "异步安全低速转动测试(0.2rad/s, 3秒, 自动停)", &cmd_safespin);
    register_cmd("mit", "mit <p> <v> <kp> <kd> <tff> 直接MIT目标", &cmd_mit);
    register_cmd("gain", "gain <kp> <kd> [tff] 更新当前目标增益", &cmd_gain);
    register_cmd("sine", "sine <amp> <freq> <s> [kp] [kd] [tff] 位置正弦（暂时封禁）", &cmd_sine);
    register_cmd("turns", "turns <n> [speed] 异步安全多圈速度测试", &cmd_turns);
    register_cmd("all", "all enable|disable|stop|status 多轴总控", &cmd_all);
    register_cmd("mitall", "mitall <v> [kd] [tff] 多轴 MIT 速度目标(需 all enable)", &cmd_mitall);
    register_cmd("mitgroup", "mitgroup <v0> ... <vN-1> [kd] [tff] 逐轴 MIT 速度目标", &cmd_mitgroup);
    register_cmd("preset", "preset save|load|show|clear <id> 多轴 MIT 组目标预设", &cmd_preset);
    register_cmd("turnsall", "turnsall <n> [speed] [speed...] 至少两轴同时执行异步多圈测试", &cmd_turnsall);
    register_cmd("teach", "teach start|stop|status|clear|save|load|erase 单轴示教与Flash", &cmd_teach);
    register_cmd("play", "play [kp] [kd] 回放示教轨迹", &cmd_play);
    register_cmd("estop", "estop [clear] 全轴急停锁存/清除", &cmd_estop);
    register_cmd("log", "log on|off 开启/关闭200Hz多轴遥测(前缀 TEL2,)", &cmd_log);
}

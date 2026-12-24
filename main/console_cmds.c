#include "console_cmds.h"
#include "dm_link.h"
#include "telemetry.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "esp_console.h"
#include "esp_timer.h"

static const char *HELP_TEXT =
    "可用命令(help 为 console 组件内置命令):\n"
    "  status               打印当前轴最近反馈状态\n"
    "  axis [n]             查看/选择当前轴（多轴框架；目前默认1轴）\n"
    "  enable               发送使能帧（量程/模式未确认时会被拒绝）\n"
    "  disable              发送失能帧（同时清零控制目标）\n"
    "  spin <rad/s>         恒速转动: kp=0 kd=0.5 v_des=<值>（需先 enable）\n"
    "  stop                 速度目标归零 + kd=0.5 阻尼保持（不发失能帧）\n"
    "  pos <rad>            MIT 位置控制: kp=5.0 kd=0.5 p_des=<值>，按PMAX限幅\n"
    "  zero                 [危险] 当前位置存零 (FF..FE)\n"
    "  clearerr             发送清错帧 (FF..FB)\n"
    "  setid <esc> <mst>    写 ESC_ID/MST_ID 并保存，要求电机当前失能且在线\n"
    "  safespin              安全低速转动测试: 0.2 rad/s 运行3秒后自动停止失能\n"
    "  mit <p> <v> <kp> <kd> <tff>  直接下发MIT目标，用于在线调增益/前馈\n"
    "  gain <kp> <kd> [tff]  只改当前目标的增益/前馈，保留p/v\n"
    "  sine <amp> <freq_hz> <duration_s> [kp] [kd] [tff]\n"
    "                       安全位置正弦测试；自动使能，结束自动清零失能\n"
    "  turns <n> [speed]    以速度模式转 n 圈，自动停止失能（默认 speed=0.3 rad/s）\n"
    "  estop                 立即失能（急停，等同 disable）\n"
    "  log on|off           开启/关闭200Hz反馈遥测，数据行前缀为 TEL,\n"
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

static int cmd_axis(int argc, char **argv)
{
    uint8_t count = dm_link_get_axis_count();
    if (count == 0) {
        printf("dm_link 尚未初始化（轴数量=0），请检查初始化日志\n");
        return 1;
    }
    if (argc == 1) {
        printf("轴数量=%u 当前轴=%u\n", (unsigned)count, (unsigned)dm_link_get_active_axis());
        for (uint8_t i = 0; i < count; i++) {
            dm_motor_t m;
            dm_link_get_status_axis(i, &m);
            printf("  轴%u: ESC_ID=0x%02X MST_ID=0x%02X online=%s enabled=%s\n",
                   (unsigned)i, (unsigned)m.esc_id, (unsigned)m.mst_id,
                   m.online ? "yes" : "no", m.enabled ? "yes" : "no");
        }
        return 0;
    }
    if (argc != 2) {
        printf("用法: axis [n]\n");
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
    printf("遥测(log): %s\n", telemetry_is_enabled() ? "on (200Hz, 前缀 TEL,)" : "off");
    return 0;
}

static int cmd_enable(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_enable();
    return 0;
}

static int cmd_disable(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_disable();
    return 0;
}

static int cmd_spin(int argc, char **argv)
{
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
    // 设计选择: stop 不发失能帧，只把速度目标归零并保持小阻尼(kd=0.5)，
    // 这样电机以可控方式减速而不是突然失去所有电气阻尼；如需断电级安全，
    // 请显式执行 disable。
    dm_link_set_target(0.0f, 0.0f, 0.0f, 0.5f, 0.0f);
    printf("stop: 速度目标已归零，kd=0.5 阻尼保持。如需彻底断开控制请执行 disable\n");
    return 0;
}

static int cmd_pos(int argc, char **argv)
{
    if (argc != 2) { printf("用法: pos <rad>\n"); return 1; }

    float p;
    if (!parse_float_strict(argv[1], &p)) {
        printf("参数非法: 必须是有限数字(不接受空输入/NaN/Inf/多余字符)\n");
        return 1;
    }

    dm_motor_t m;
    dm_link_get_status(&m);
    float limit = (m.p_max > 0.0f) ? m.p_max : 0.0f;
    float clamped = p;
    if (limit > 0.0f) {
        if (clamped > limit) clamped = limit;
        if (clamped < -limit) clamped = -limit;
    }

    printf("[风险提示] 位置控制没有独立限速，机构惯性/负载可能导致过冲，"
           "请先空载、小幅度测试\n");
    // kp=5.0 是一个保守的默认位置刚度，具体是否合适取决于电机/负载，必要时自行调整。
    dm_link_set_target(clamped, 0.0f, 5.0f, 0.5f, 0.0f);
    printf("目标位置 = %.3f rad (请求 %.3f, PMAX限幅 %.3f) kp=5.0 kd=0.5\n",
           clamped, p, limit);
    printf("提醒: 若电机未使能，该目标不会使其转动，请先执行 enable\n");
    return 0;
}

static int cmd_zero(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_zero_position();
    return 0;
}

static int cmd_clearerr(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_clear_error();
    return 0;
}

static int cmd_setid(int argc, char **argv)
{
    if (argc != 3) {
        printf("用法: setid <esc_id> <mst_id>  (十进制或 0x 前缀十六进制)\n");
        return 1;
    }

    char *end1 = NULL, *end2 = NULL;
    long esc = strtol(argv[1], &end1, 0);
    long mst = strtol(argv[2], &end2, 0);
    if (*end1 != '\0' || *end2 != '\0' || esc <= 0 || esc > 0x7FE || mst < 0 || mst > 0x7FE) {
        printf("参数非法: esc_id 须为 1..0x7FE，mst_id 须为 0..0x7FE，且不能有多余字符\n");
        return 1;
    }

    printf("准备写入 ESC_ID=0x%02lX MST_ID=0x%02lX 并保存，前提是电机当前已失能且在线。\n",
           (unsigned long)esc, (unsigned long)mst);

    char msg[160];
    bool ok = dm_link_setid((uint32_t)esc, (uint32_t)mst, msg, sizeof(msg));
    printf("%s\n", msg);
    if (ok) {
        printf("注意: 固件里配置的 DEFAULT_ESC_ID/DEFAULT_MST_ID 不会自动跟着变，"
               "需要修改 main.c 重新编译烧录，或后续版本加入运行期重新绑定。\n");
    }
    return ok ? 0 : 1;
}

static int cmd_safespin(int argc, char **argv)
{
    (void)argc; (void)argv;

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

    printf("safespin: 即将以 %.2f rad/s 恒速转动 %u ms（固定安全限速，"
           "与全局 spin 限幅 %.2f rad/s 无关），结束后自动清零并失能。\n",
           (double)SAFE_SPIN_MAX_RAD_S, (unsigned)SAFE_SPIN_DURATION_MS,
           (double)dm_link_get_spin_limit());

    char msg[160];
    bool ok = dm_link_run_safe_spin_test(SAFE_SPIN_MAX_RAD_S, SAFE_SPIN_DURATION_MS,
                                          msg, sizeof(msg));
    printf("%s\n", msg);
    return ok ? 0 : 1;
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
        printf("遥测已开启: 200Hz，数据行前缀 \"TEL,\"，表头行前缀 \"TELHDR,\"。\n"
               "注意: 此命令不会使能电机、不会让电机动；需要自行 enable。\n");
    } else {
        printf("遥测已关闭。\n");
    }
    return 0;
}

static int cmd_mit(int argc, char **argv)
{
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
    if (fabsf(tff) > m.t_max) {
        printf("拒绝: |t_ff|=%.3f 超过当前 TMAX=%.3f Nm\n",
               (double)fabsf(tff), (double)m.t_max);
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
    if (kd < 0.0f || kd > 5.0f) {
        printf("拒绝: kd 必须在 0~5 之间\n");
        return 1;
    }
    if (fabsf(tff) > m.t_max) {
        printf("拒绝: |t_ff|=%.3f 超过当前 TMAX=%.3f Nm\n",
               (double)fabsf(tff), (double)m.t_max);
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
    if (argc < 4 || argc > 7) {
        printf("用法: sine <amp_rad> <freq_hz> <duration_s> [kp] [kd] [t_ff]\n");
        return 1;
    }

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
    char msg[192];
    bool ok = dm_link_run_sine_test(amp, freq, duration_ms, kp, kd, tff,
                                    msg, sizeof(msg));
    printf("%s\n", msg);
    return ok ? 0 : 1;
}

static int cmd_turns(int argc, char **argv)
{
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
    if (speed < 0.05f || speed > dm_link_get_spin_limit()) {
        printf("拒绝: 速度必须在 0.05~%.3f rad/s 之间\n",
               (double)dm_link_get_spin_limit());
        return 1;
    }

    float est_s = turns * 6.2831853f / speed;
    float timeout_s = est_s * 3.0f + 5.0f;
    if (timeout_s > (float)SAFE_TURN_MAX_DURATION_MS / 1000.0f) {
        timeout_s = (float)SAFE_TURN_MAX_DURATION_MS / 1000.0f;
    }
    uint32_t timeout_ms = (uint32_t)(timeout_s * 1000.0f + 0.5f);
    printf("准备以 %.3f rad/s 转 %.2f 圈（最小速度增益 kd=%.1f），"
           "最多等 %.0f 秒；期间出现离线/故障会立即中止。\n",
           (double)speed, (double)turns, (double)SAFE_SPIN_KD, (double)timeout_s);

    char msg[192];
    bool ok = dm_link_run_turn_test(turns, speed, timeout_ms, msg, sizeof(msg));
    printf("%s\n", msg);
    return ok ? 0 : 1;
}

static int cmd_estop(int argc, char **argv)
{
    (void)argc; (void)argv;
    dm_link_disable();
    printf("estop: 已立即失能并清零目标\n");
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
    register_cmd("axis", "axis [n] 查看/选择当前轴", &cmd_axis);
    register_cmd("enable", "发送使能帧", &cmd_enable);
    register_cmd("disable", "发送失能帧", &cmd_disable);
    register_cmd("spin", "spin <rad/s> 恒速转动", &cmd_spin);
    register_cmd("stop", "速度目标归零+阻尼保持", &cmd_stop);
    register_cmd("pos", "pos <rad> 位置控制", &cmd_pos);
    register_cmd("zero", "[危险] 当前位置存零", &cmd_zero);
    register_cmd("clearerr", "发送清错帧", &cmd_clearerr);
    register_cmd("setid", "setid <esc> <mst> 改写ID并保存", &cmd_setid);
    register_cmd("safespin", "安全低速转动测试(0.2rad/s, 3秒, 自动停)", &cmd_safespin);
    register_cmd("mit", "mit <p> <v> <kp> <kd> <tff> 直接MIT目标", &cmd_mit);
    register_cmd("gain", "gain <kp> <kd> [tff] 更新当前目标增益", &cmd_gain);
    register_cmd("sine", "sine <amp> <freq> <s> [kp] [kd] [tff] 安全位置正弦", &cmd_sine);
    register_cmd("turns", "turns <n> [speed] 安全多圈速度测试", &cmd_turns);
    register_cmd("estop", "立即失能急停", &cmd_estop);
    register_cmd("log", "log on|off 开启/关闭200Hz遥测(前缀 TEL,)", &cmd_log);
}

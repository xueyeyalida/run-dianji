/*
 * 底盘控制模块(占位参数版, 安全优先).
 *
 * 编写/修改日期: 2027-01-02
 *   2027-01-02 首版(b0d32ee) → 状态同步/标定(cd9bfc8) → 安全保护/运行时参数/CHS(cd9bfc8~decc498)
 *              → 下台阶/自动回零/小轮保护/直线修正/自检(7ef366a)
 *              → GPT 查错修复(decc498) → 二审修复/遥测(0b17db0)
 *   按日期汇总见 docs/底盘代码_开发日期记录.md
 *
 * ============================== 一、轴分配 ==============================
 * CHASSIS_ONLY=1(默认, 只做底盘)时共 8 轴, 轴号固定:
 *   0 全向轮·左前(LF)   1 全向轮·右前(RF)
 *   2 全向轮·左后(LR)   3 全向轮·右后(RR)
 *   4 前抬升            5 后抬升
 *   6 左后小轮          7 右后小轮
 * CHASSIS_ONLY=0 时机械臂占 0-3, 上述 8 轴整体平移到 4-11(宏 CHASSIS_AXIS_* 已处理).
 * 本模块的所有轴操作都通过 CHASSIS_*_MASK 掩码, 只动底盘轴, 不碰机械臂轴.
 *
 * ============================== 二、控制模式 ============================
 *   - 全向轮(0-3): 达妙原生速度模式 CTRL_MODE=3, 控制帧 0x200+ESC_ID,
 *     D[0..3] = float v_des(rad/s). 本模块给的是“轮线速度(m/s) → /半径 → ×方向符号”.
 *   - 抬升(4-5) + 小轮(6-7): MIT 模式 CTRL_MODE=1, 固定 kp=0 + kd 速度型:
 *       · 抬升: 位置环不在电机里做, 而是本模块 100Hz 外环 P+I 算 v_des(圈/s),
 *         再 ×2π 交给 MIT 速度伺服; kd 只负责速度环阻尼, 不用 t_ff 前馈.
 *       · 小轮: 平时使能但目标 0/kd=0(输出力矩 0, 自由随动), 只在 ADVANCING 给 v_des;
 *         停轮后立即失能(断使能)让滚轮真正随动.
 *
 * ============================== 三、上台阶流程 ==========================
 * 阶段顺序: FRONT_STEP → CREEP → LIFTING → ADVANCING → LANDING → DONE
 *   1. FRONT_STEP: 只前抬升收绳到 H_FSTEP(前杆搭上台阶), 后抬升保持 0, 全向轮停止,
 *                  车体仍停在全向轮上.
 *   2. CREEP:      全向轮以 creep_vx 缓慢前移 creep_time 秒, 把车体送到台阶边.
 *   3. LIFTING:    全向轮失能悬空, 前后抬升同时收绳到示教的 H_UP(前/后各自圈数),
 *                  到位后稳定 lift.settle_s 秒.
 *   4. ADVANCING:  后置小轮使能, 以 stair.speed(+trim) 前进 advance_time 秒, 到点停轮失能.
 *   5. LANDING:    前后抬升同时放绳回 H0(0,0), 到位后抬升/小轮失能, DONE.
 * 中途支持 pause(保持当前高度)/resume/stop(停止保持)/confirm(立即落地)/急停.
 *
 * ============================== 四、安全保护 ============================
 *   - 上台阶前置检查: H_UP/H_FSTEP 已示教, 抬升实际在 H0, 8 轴在线/量程已确认/无故障/
 *     发送健康, 抬升温度正常; 全部通过才允许 stair start.
 *   - 阶段中 100Hz 安全监测: 前后进度差、前后力矩差、单轴力矩饱和、抬升卡住无进展、
 *     阶段超时、抬升过温; 触发后自动“暂停并保持当前高度”, 在 CHS 的 paused/reason/
 *     alarm 中给出原因, 排查后可 resume 或 stop, 不会继续硬顶.
 *   - 手动 jog / bench 抬升轴受 [0, lift.max_turns] 软限位; 伺服输出也做同样钳位.
 *   - 行驶指令超时: chassis drive 超过 drive.timeout 未刷新 → 目标清 0 自动减速停车
 *     (APP 实测模式每 0.15s 重发保活).
 *   - 急停: dm_link 锁存后本模块清空所有输出/目标/bench 状态, 只能 estop clear 后恢复.
 *
 * ============================== 五、参数与状态 ==========================
 *   - 顶部宏是“出厂占位默认值”; 运行参数集中在 ch_cfg_t s_cfg, 可用 chassis cfg 在线改,
 *     chassis cfg save 存到 NVS 命名空间 "chassis" 的 "cfg" 键(带 magic/version/size 校验),
 *     H_UP/H_FSTEP 仍分别存 "hup"/"fstep" 键(向后兼容). 上电加载后做范围钳位.
 *   - chassis status 末尾输出一行机器可读 CHS: CHS,key=value,... 给 APP 解析;
 *     中文行仅保留给人工看, 改格式不影响 APP 的结构化解析.
 *   - 控制台命令见 print_help(); 指令在 console 任务里改状态, 实际输出在 100Hz 底盘任务.
 *
 * 注意: 当前默认几何/速度/增益/阈值都是讨论阶段的占位值, 上实车前必须按实物测量和
 * 台架测试逐项标定, 尤其是:
 *   - 全向轮运动学(半径, 轮心半距, 安装角/方向 omni.dir, 单轮限速);
 *   - 抬升外环 P/I 与 MIT kd、最大速度/圈数、软限位;
 *   - 小轮半径/速度/kd 与自动前进时长;
 *   - 保护阈值: 过温/负载差/进度差/卡住超时/阶段超时/行驶超时.
 *
 * ========================= 六、小白阅读路线 ============================
 * 第一次看这个文件, 不要从第一行硬啃到尾, 建议按下面顺序对照注释读:
 *   第1步 认识名词: 看下面“小词典”.
 *   第2步 看 chassis.h: 知道 8 台电机分别接在几号轴(0~7), 以及 mask(分组掩码)是什么.
 *   第3步 看本文件顶部“一~五”总说明, 知道开机/命令/任务各干什么.
 *   第4步 看“内部状态”区: 每个变量就是一块“小黑板”, 记着当前速度/目标/保护计时.
 *   第5步 找 chassis_tick(): 这是 100Hz 的“总调度员”, 按 1~10 的顺序读, 就知道
 *         一帧控制周期里固件到底做了什么.
 *   第6步 按功能块跳读:
 *          全向轮 → omni_inverse()/update_drive()
 *          抬升   → update_lift_feedback()/update_lift_servo()/lift_mark_phase_start()
 *          小轮   → small_set_speed()/small_enable_and_stop()
 *          上台阶 → chassis_stair_start() + stair_enter_landing() + chassis_tick() 状态机
 *          保护   → chassis_safety_monitor()/stair_do_pause()
 *          配置   → ch_cfg_t / chassis_load_cfg() / chassis_console() 里的 cfg 分支
 *   第7步 最后看 chassis_console(): 每个 `chassis xxx` 命令如何修改状态变量.
 * 记住: 命令只改“目标/标志”, 电机目标由 chassis_tick 每 10ms 重新算/重发, 这样
 * 即使某条命令只执行一次, 电机也会持续按最新目标动作.
 *
 * ========================= 七、小词典(给新手) ==========================
 *   CAN / TWAI : 电机和 ESP32 之间的一根“公共对讲机总线”, 1Mbps. ESP32 自带 TWAI 外设,
 *                外部加 SN65HVD230 收发器转成 CAN 电平; 每台电机有 ESC_ID(命令帧号)和
 *                MST_ID(反馈帧号), 同一条总线上可以挂多台电机.
 *   速度模式   : 达妙驱动器自带的模式 CTRL_MODE=3: 控制帧 0x200+ESC_ID 发 4 字节 float
 *                v_des(目标角速度 rad/s), 驱动器内部自己稳速度; 全向轮用它.
 *   MIT 模式   : CTRL_MODE=1: 一帧同时给 p_des/v_des/kp/kd/t_ff 五个目标. 本模块给抬升
 *                和小轮固定 kp=0, 只用 v_des + kd (kd 相当于“速度误差 × kd = 输出力矩”),
 *                所以它本质上是“速度伺服”. 位置环放在 ESP32 里算.
 *   位置外环 P+I: 外环看“当前圈数距目标还差多少”(误差):
 *                P = kp×误差(差得越多收得越快), I = ki×误差累计(消掉长期静差).
 *                外环算出 v_des(圈/s) 再交给 MIT 内环执行 —— 就像“老板定快慢, 电机负责执行”.
 *   kp / kd    : kp 位置比例增益(这里外环用), ki 积分增益, kd 速度阻尼增益(MIT 内环).
 *                增益越大越“硬”越快, 但太大容易抖/过流/发热, 要实车标定.
 *   圈数回绕   : 达妙反馈的 pos 只在 -p_max ~ +p_max 之间, 转过半圈会从 +pmax 跳回 -pmax;
 *                update_lift_feedback() 发现跳变就补 ±2*p_max, 展开成连续累计圈数.
 *   示教       : 不用公式算“抬多高要收几圈绳”(绳会叠层/杆会弯), 而是手动把机构停到
 *                想要的位置, 把当前圈数记下来(H_FSTEP/H_UP), 以后照这个圈数复现.
 *   NVS        : ESP32 flash 里的一小块“断电不丢的小本本”, 存 H_UP/H_FSTEP/参数.
 *   状态机     : 把流程拆成几个明确阶段, 每个 10ms 只看“现在在哪个阶段、下一步条件满足没”,
 *                是嵌入式里最常用的流程写法.
 *   互斥       : 两边不能同时用同一批电机/同一组输出, 所以一边在动时另一边直接拒绝.
 *   软限位     : 用软件规定“圈数只能在 0~max 之间”, 到边界就把目标速度钳成 0,
 *                不靠机械硬撞限位块.
 * ====================================================================== */
#include "chassis.h"
#include "dm_link.h"
#include "arm.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#define CH_PI 3.14159265358979323846f
#define TWO_PI (2.0f * CH_PI)

static const char *TAG = "chassis";

/* ======================= 占位参数(上实车前标定) =======================
 * 这些宏只在两处使用:
 *   1) 初始化 s_cfg / chassis_reset_defaults() 的默认值;
 *   2) 作为 cfg key 无 NVS 记录时的兜底.
 * 运行时逻辑一律读 s_cfg.<字段>, 不再直接引用这里的宏, 所以可以在线改参.
 * 单位约定: 长度 m, 速度 m/s, 角速度 rad/s, 圈/秒 turns/s, 增益见各注释.
 * ====================================================================== */
// 全向轮(速度模式)
#define CH_OMNI_RADIUS_M        0.076f   // 轮半径 m
#define CH_OMNI_HALF_L          0.25f    // 轮心到几何中心纵向半距 m
#define CH_OMNI_HALF_W          0.22f    // 轮心到几何中心横向半距 m
#define CH_MAX_VX_MPS           0.60f    // 车体最大前后速度
#define CH_MAX_VY_MPS           0.60f    // 车体最大左右速度
#define CH_MAX_W_RADS           1.20f    // 车体最大自转角速度
#define CH_OMNI_ACCEL_MPS2      0.50f    // 轮速斜坡加速度(m/s^2)
// 速度模式(CTRL_MODE=3)不需要 kd/t_ff; 以下旧宏保留仅作备注
#define CH_OMNI_KD              1.50f    // 已不使用(原 MIT 模式占位)
// 全向轮方向默认值: 按实车装向填 ±1(左前, 右前, 左后, 右后); 运行时可 chassis cfg 修改
static const float s_omni_dir_default[4] = {1.0f, 1.0f, 1.0f, 1.0f};

// 行驶失联保护: 超过该时间没有新的 chassis drive 指令则自动减速停车 (APP 实测每 0.15s 重发)
#define CH_DRIVE_TIMEOUT_S       0.50f
#define CH_OMNI_MAX_WHEEL_MPS    1.00f   // 单轮最大线速度
// 抬升安全保护默认值
#define CH_LIFT_PROGRESS_DIFF    0.25f   // 同时抬升/落地时前后进度差阈值(0~1)
#define CH_LIFT_LOAD_DIFF        3.0f    // 前后抬升力矩差告警/保护阈值 N·m
#define CH_LIFT_LOAD_FRAC        0.85f   // 单轴 |力矩| > frac * t_max 判为饱和
#define CH_LIFT_TEMP_LIMIT       80.0f   // 抬升 MOS/线圈温度保护阈值 °C
#define CH_LIFT_HOLD_TIMEOUT     120.0f  // 手动悬空保持超时提醒 s
#define CH_LIFT_STALL_TIMEOUT    2.0f    // 抬升未到位且 2s 无进展判卡住
#define CH_LIFT_PHASE_TIMEOUT    15.0f   // LIFTING/LANDING 阶段最长允许时间 s
#define CH_SMALL_DIFF_WARN       0.05f   // 小轮左右速度差告警 m/s
#define CH_SMALL_CUR_WARN        8.0f    // 小轮电流(等效)告警 A
// 抬升力矩换算等效电流系数(仅用于告警显示/CHS; 实车标定)
#define CH_LIFT_TORQUE_PER_A     0.35f
#define CH_SMALL_TORQUE_PER_A    0.08f
// 抬升自动回零默认值: 低速放绳(默认 -1 方向)到机械底端, 力矩超阈值+几乎不转判堵转,
// 然后反方向回退 backoff 圈释放张力, 并把回退后位置作为新的 0 点(方便后续 H0 检查).
#define CH_LIFT_HOME_SPEED       0.15f
#define CH_LIFT_HOME_TORQUE      1.0f
#define CH_LIFT_HOME_BACKOFF     0.20f
#define CH_LIFT_HOME_TIMEOUT     25.0f
#define CH_LIFT_HOME_DIR         (-1.0f)
// 全向轮直线修正系数: 直行(vy≈0)时自动叠加 vy += straight_trim * vx, 补偿跑偏
#define CH_OMNI_STRAIGHT_TRIM    0.0f
#define CH_BENCH_TIMEOUT_S       2.0f    // bench 单轴点动保活超时(APP 每 0.3s 重发)

// 抬升
#define CH_LIFT_MAX_TURNS       8.0f     // 最大累计圈数(软限位)
#define CH_LIFT_MAX_TURNS_S     0.80f    // 正常回放最大速度(圈/s)
#define CH_LIFT_JOG_TURNS_S     0.40f    // 手动收放最大速度(圈/s, 内部限幅用)
#define CH_LIFT_KP              3.0f     // 位置外环 P(圈/s 每圈误差)
#define CH_LIFT_KI              1.0f     // 位置外环 I(圈/s^2 每圈误差)
#define CH_LIFT_KD              1.50f    // MIT 模式阻尼 kd (kp=0, v_des 由外环给)
#define CH_LIFT_ARRIVE_TOL      0.04f    // 到位容差(圈)
#define CH_LIFT_SETTLE_S        0.50f    // 抬升到位后保持稳定时间(s)
#define CH_LIFT_SYNC_WARN       0.15f    // 前后差告警阈值(圈)

// 小轮
#define CH_SMALL_RADIUS_M       0.030f   // 占位: 小轮半径
#define CH_SMALL_SPEED_MPS      0.15f    // 默认前进速度
#define CH_SMALL_MAX_RADS       12.0f    // 小轮最大角速度(限制)
#define CH_SMALL_KD             1.00f    // MIT 模式阻尼 kd (kp=0, v_des 直接给)
#define CH_STAIR_ADVANCE_TIME   2.0f     // 默认小轮自动前进时长 s
#define CH_STAIR_CREEP_TIME     1.0f     // 默认前杆上台后全向轮前移时长 s
#define CH_STAIR_CREEP_VX       0.35f    // 默认前移 vx (归一化 -1..1)

/* ====================== 运行时可配参数(NVS 保存) ======================
 * 设计目的:
 *   - APP 参数页 / 标定向导 / 台架调试可实时下发参数, 不用每次改宏重新编译烧录;
 *   - 整块结构体一次写入 NVS("chassis"/"cfg"), 带 magic/version/size 校验;
 *   - 字段增删必须升 CH_CFG_VERSION, 旧版本 NVS 会被忽略并回退默认值;
 *   - 每个字段都对应一个 chassis cfg key(见 cfg_get_float/cfg_set_float), 也对应下面范围钳位.
 *
 * 字段含义/单位:
 *   全向轮:
 *     omni_radius     轮半径(m), 轮线速度 m/s ↔ 电机 rad/s 的换算系数
 *     omni_half_l/w   轮心到几何中心的纵/横半距(m), 只影响自转项 k=(half_l+half_w)*0.7071
 *     omni_max_vx/vy  车体最大前后/左右速度(m/s), 归一化指令 ±1 映射到该值
 *     omni_max_w      车体最大自转角速度(rad/s), 归一化 w ±1 映射到该值
 *     omni_max_wheel  单轮最大线速度(m/s), 逆解叠加后逐轮再做一次限幅
 *     omni_accel      轮速斜坡加速度(m/s^2), 防止指令突变打滑/过流
 *     omni_dir[4]     四轮方向符号 ±1(左前/右前/左后/右后), 不改接线只改符号即可纠向
 *   抬升:
 *     lift_max_turns  最大累计圈数(软限位 [0, max]); 由 H_UP/H_FSTEP 示教决定, 留余量
 *     lift_speed      正常伺服/回放最大速度(turns/s), 同时限制 P+I 输出
 *     lift_jog_speed  手动 jog 最大速度(turns/s)
 *     lift_kp/ki      位置外环 P( (turns/s)/turn )、I( (turns/s^2)/turn ); 积分限幅 ±4
 *     lift_kd         MIT 速度环阻尼 kd(kp=0), 越大越硬/电流越大
 *     lift_arrive_tol 到位容差(turn), 两轴都进入容差才算 lift_at_target()
 *     lift_settle_s   LIFTING 到位后保持稳定时间(s), 防止还在晃就放小轮
 *     lift_sync_warn  前后圈数差提示阈值(turn), 仅用于状态/APP 提示
 *     lift_progress_diff  同时抬升/落地时前后进度差阈值(0~1), 超过则暂停保持
 *     lift_load_diff  前后抬升力矩差阈值(N·m), 超过 0.4s 暂停保持
 *     lift_load_frac  单轴 |torque| > frac * t_max 判为饱和(0~1), 持续 0.25s 暂停
 *     lift_temp_limit 抬升 MOS/线圈温度保护阈值(°C), 流程中触发暂停保持
 *     lift_hold_timeout 手动/暂停悬空保持超时(s), 超时只告警不自动落地
 *     lift_stall_timeout 未到位且误差长时间不减小(turn 不降 0.01)判卡住(s)
 *     lift_phase_timeout FRONT_STEP/LIFTING/LANDING 单阶段最长允许时间(s)
 *   小轮:
 *     small_radius    小轮半径(m), m/s ↔ rad/s
 *     small_speed     ADVANCING 默认前进速度(m/s); 同一 key 在 APP 叫 stair.speed
 *     small_max_rads  小轮角速度限幅(rad/s)
 *     small_kd        小轮 MIT 速度环 kd(kp=0)
 *     small_diff_warn 小轮左右速度差告警阈值(m/s), 仅保存/回显
 *     small_cur_warn  小轮等效电流告警阈值(A), 仅保存/回显
 *   上台阶默认值(可被 stair start 三个参数覆盖):
 *     creep_time / creep_vx / advance_time
 *   行驶:
 *     drive_timeout   drive 指令失联超时(s), 0.5s 未刷新自动清目标减速停车
 * ====================================================================== */
typedef struct {
    uint32_t magic;       // CH_CFG_MAGIC, 判断 NVS 里是否为本模块参数结构
    uint16_t version;     // CH_CFG_VERSION, 结构布局版本
    uint16_t size;        // sizeof(ch_cfg_t), 防止结构体大小变化读到旧数据
    // 全向轮
    float omni_radius, omni_half_l, omni_half_w;
    float omni_max_vx, omni_max_vy, omni_max_w, omni_max_wheel, omni_accel;
    float omni_dir[4];
    float omni_straight_trim;   // 直行 vy 修正系数(vy += trim*vx, 仅 |vy|<0.05 生效)
    // 抬升
    float lift_max_turns, lift_speed, lift_jog_speed, lift_kp, lift_ki, lift_kd;
    float lift_arrive_tol, lift_settle_s, lift_sync_warn;
    float lift_progress_diff, lift_load_diff, lift_load_frac, lift_temp_limit;
    float lift_hold_timeout, lift_stall_timeout, lift_phase_timeout;
    float lift_home_speed, lift_home_torque, lift_home_backoff, lift_home_timeout;
    float lift_home_dir;        // ±1: 自动回零寻底方向(默认 -1 = 放绳下降找底)
    // 小轮
    float small_radius, small_speed, small_max_rads, small_kd;
    float small_diff_warn, small_cur_warn;
    // 上台阶默认时长(可被 stair start 参数覆盖)
    float creep_time, creep_vx, advance_time;
    // 行驶/单轴点动失联超时
    float drive_timeout;
    float bench_timeout;        // chassis bench 指令超时(s), 超时清零目标
} ch_cfg_t;

#define CH_CFG_MAGIC   0x43484731u   /* "CHG1" */
#define CH_CFG_VERSION 3u            /* v3: v2 + bench.timeout */

static ch_cfg_t s_cfg = {
    .magic = CH_CFG_MAGIC, .version = CH_CFG_VERSION, .size = (uint16_t)sizeof(ch_cfg_t),
    .omni_radius = CH_OMNI_RADIUS_M, .omni_half_l = CH_OMNI_HALF_L,
    .omni_half_w = CH_OMNI_HALF_W, .omni_max_vx = CH_MAX_VX_MPS,
    .omni_max_vy = CH_MAX_VY_MPS, .omni_max_w = CH_MAX_W_RADS,
    .omni_max_wheel = CH_OMNI_MAX_WHEEL_MPS, .omni_accel = CH_OMNI_ACCEL_MPS2,
    .omni_dir = {1.0f, 1.0f, 1.0f, 1.0f},
    .omni_straight_trim = CH_OMNI_STRAIGHT_TRIM,
    .lift_max_turns = CH_LIFT_MAX_TURNS, .lift_speed = CH_LIFT_MAX_TURNS_S,
    .lift_jog_speed = CH_LIFT_JOG_TURNS_S, .lift_kp = CH_LIFT_KP,
    .lift_ki = CH_LIFT_KI, .lift_kd = CH_LIFT_KD,
    .lift_arrive_tol = CH_LIFT_ARRIVE_TOL, .lift_settle_s = CH_LIFT_SETTLE_S,
    .lift_sync_warn = CH_LIFT_SYNC_WARN, .lift_progress_diff = CH_LIFT_PROGRESS_DIFF,
    .lift_load_diff = CH_LIFT_LOAD_DIFF, .lift_load_frac = CH_LIFT_LOAD_FRAC,
    .lift_temp_limit = CH_LIFT_TEMP_LIMIT, .lift_hold_timeout = CH_LIFT_HOLD_TIMEOUT,
    .lift_stall_timeout = CH_LIFT_STALL_TIMEOUT,
    .lift_phase_timeout = CH_LIFT_PHASE_TIMEOUT,
    .lift_home_speed = CH_LIFT_HOME_SPEED, .lift_home_torque = CH_LIFT_HOME_TORQUE,
    .lift_home_backoff = CH_LIFT_HOME_BACKOFF, .lift_home_timeout = CH_LIFT_HOME_TIMEOUT,
    .lift_home_dir = CH_LIFT_HOME_DIR,
    .small_radius = CH_SMALL_RADIUS_M, .small_speed = CH_SMALL_SPEED_MPS,
    .small_max_rads = CH_SMALL_MAX_RADS, .small_kd = CH_SMALL_KD,
    .small_diff_warn = CH_SMALL_DIFF_WARN, .small_cur_warn = CH_SMALL_CUR_WARN,
    .creep_time = CH_STAIR_CREEP_TIME, .creep_vx = CH_STAIR_CREEP_VX,
    .advance_time = CH_STAIR_ADVANCE_TIME, .drive_timeout = CH_DRIVE_TIMEOUT_S,
    .bench_timeout = CH_BENCH_TIMEOUT_S,
};

/* ============================== 内部状态 ===============================
 * 状态全部是 chassis.c 内的文件级 static 变量, 只有 chassis 任务(100Hz)、console 命令任务、
 * 以及机械臂互斥查询 chassis_is_active() 访问; 不加锁(与工程现有 dm_link 用法一致),
 * 设计原则: 命令只写“期望状态/标志”, 电机目标统一在 chassis_tick 里每 10ms 重发.
 * ====================================================================== */
typedef enum {
    CH_MODE_IDLE = 0,   // 空闲/纯抬升伺服/台架点动(互不干扰, 看各自 active 标志)
    CH_MODE_DRIVE,      // 全向轮行驶: 允许 drive, 受驱动超时保护, 拒绝 stair start
    CH_MODE_STAIR,      // 上台阶状态机运行中: 全向轮互锁, 只由状态机写目标
} ch_mode_t;

typedef enum {
    CH_STAIR_IDLE = 0,     // 未开始, 也没有暂停保持
    CH_STAIR_FRONT_STEP,   // 阶段1: 前抬升单独收线到 H_FSTEP(前杆上台阶), 后抬升保持 0, 车体仍在地面
    CH_STAIR_CREEP,        // 阶段2: 四全向轮以 creep_vx 前移 creep_time 秒, 把车体靠到台阶
    CH_STAIR_LIFTING,      // 阶段3: 四全向轮失能悬空, 前后抬升同时收线到各自 H_UP, 到位稳定 settle_s
    CH_STAIR_ADVANCING,    // 阶段4: 后置小轮使能前进 advance_time 秒, 抬升保持 H_UP
    CH_STAIR_LANDING,      // 上台阶阶段5: 前后抬升同时放绳回 H0(0,0), 落地后抬升/小轮失能
    // ---- 下台阶全自动流程(把上台阶流程完全倒过来, 由 chassis stair down 启动) ----
    CH_STAIR_DOWN_LIFT,    // 下1: 前后同时收绳到 H_UP(抬底盘, 对应上台阶 LANDING 的逆动作)
    CH_STAIR_DOWN_BACK,    // 下2: 后置小轮反转 advance_time 秒(把车体从台阶上退回, 对应 ADVANCING 逆动作)
    CH_STAIR_DOWN_LOWER,   // 下3: 前后放绳到 [前=H_FSTEP, 后=0](前杆仍搭台阶, 对应 LIFTING 逆动作)
    CH_STAIR_DOWN_CREEP,   // 下4: 全向轮以 -creep_vx 后退 creep_time 秒(对应 CREEP 逆动作)
    CH_STAIR_DOWN_RELEASE, // 下5: 前抬升单独放绳到 0(前杆离开台阶), 后保持 0(对应 FRONT_STEP 逆动作)
    CH_STAIR_DONE,         // 流程正常完成(等待下一次 start)
    CH_STAIR_ESTOP,        // 急停锁存或流程中抬升离线/失能/故障强制中止
} ch_stair_state_t;

/* 抬升自动回零状态机:
 *   IDLE    : 未在回零;
 *   SEEK    : 两轴以 lift.home_dir*home_speed 低速放绳, 检测到“力矩超阈值且几乎不转”判到底;
 *   BACKOFF : 到底后反方向收绳 lift.home_backoff 圈释放张力, 到位后把当前位置记为新 0 点并回 IDLE.
 *   任何阶段被急停/disable/stair/bench/手动 lift 命令打断都会立即退出回 IDLE. */
typedef enum {
    CH_HOME_IDLE = 0,
    CH_HOME_SEEK,
    CH_HOME_BACKOFF,
} ch_home_state_t;

static bool s_task_started = false;
static ch_mode_t s_mode = CH_MODE_IDLE;

/* 全向轮: 命令层只保存归一化矢量 s_drive_cmd, 任务层每 tick 逆解+斜坡得到 s_wheel_cmd_mps */
static float s_drive_cmd[3] = {0.0f, 0.0f, 0.0f};  // 归一化 vx, vy, w (-1..1)
static float s_wheel_cmd_mps[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // 斜坡后的轮线速度目标 m/s
static bool s_drive_enabled = false;               // 全向轮是否由本模块输出(速度模式使能)

/* 抬升:
 *   raw_turns = 上电以来按 p_max 回绕展开的绝对累计圈数, 只增/减不跳变;
 *   turns     = raw_turns - zero_turns, 所有示教、目标、软限位都用它;
 *   target    + target_valid 决定是否走外环位置伺服; jog 时对应轴 target_valid=false;
 *   integral  = 位置外环积分项, 限幅 ±4 防积分饱和; 到位或 jog/pause 时清零/衰减;
 *   servo_active = 抬升轴已使能并由本模块每 tick 下发目标(无论伺服还是 jog 都要为 true).
 */
static float s_lift_raw_turns[2] = {0.0f, 0.0f};   // 上电以来累计的未偏移圈数
static float s_lift_zero_turns[2] = {0.0f, 0.0f};  // 设零时的 raw 基准
static float s_lift_last_pos[2] = {0.0f, 0.0f};    // 上次单圈反馈 pos(rad), 用于算回绕差
static bool s_lift_has_last[2] = {false, false};   // 是否已有上次反馈(首帧只记录不计增量)
static float s_lift_turns[2] = {0.0f, 0.0f};       // 相对零点的当前圈数
static float s_lift_target[2] = {0.0f, 0.0f};      // 相对零点的目标圈数
static bool s_lift_target_valid[2] = {false, false};
static float s_lift_integral[2] = {0.0f, 0.0f};
static bool s_lift_jog_active = false;             // 手动 jog 模式(速度直通, 不走位置环)
static float s_lift_jog_speed[2] = {0.0f, 0.0f};   // jog 速度 圈/s, 正=收绳抬升
static bool s_lift_servo_active = false;           // 抬升轴使能且由本模块伺服
static bool s_lift_arrived_logged[2] = {false, false}; // 到位日志只打一次
static float s_hup_turns[2] = {0.0f, 0.0f};        // 示教 H_UP: 前后抬底盘到位圈数(存 NVS)
static bool s_hup_valid = false;
static float s_h_fstep = 0.0f;          // 阶段1: 前杆上台阶(只前抬升)圈数(存 NVS)
static bool s_h_fstep_valid = false;
/* 抬升坐标是否可信: 上电默认 false(不知道机构停在哪), 必须经 lift home 或 lift zero 建立零点;
 * 运行中任一抬升轴离线/故障也立即置 false, 恢复后不能直接沿用旧坐标做软限位/落地,
 * 需要重新回零/设零. 依赖坐标的 goto/trim/示教/自动流程在无效时拒绝. */
static bool s_lift_coord_valid = false;
static bool s_fault_latched = false;    // 底盘流程故障锁存(区别于 dm_link 全局急停)
static int64_t s_bench_last_cmd_us = 0;
static bool s_omni_cmd_ok = false;
static bool s_small_cmd_ok = false;
static float s_omni_bad_t = 0.0f;
static float s_small_cmd_bad_t = 0.0f;

/* 小轮: trim 是用户在爬台阶页 +/- 的左右微调(m/s), 叠加到 stair.speed 上 */
static float s_small_trim[2] = {0.0f, 0.0f};       // m/s 微调(左, 右)
static float s_small_speed_mps[2] = {0.0f, 0.0f};  // 最近一次下发给小轮的目标 m/s
static bool s_small_active = false;                // ADVANCING 阶段 true; 使能但零力矩时为 false

/* 上台阶状态机:
 *   s_mode==CH_MODE_STAIR 表示流程占用中(含暂停); s_stair_state 给出当前阶段;
 *   s_paused 时保存 s_pause_state 以便 resume 恢复原阶段;
 *   s_advance_t/s_creep_t/s_settle_t 分别是 ADVANCING/CREEP/LIFTING 到位稳定的计时器.
 *   三个时长默认取 s_cfg, stair start 的参数会覆盖本次运行的 s_creep_time/s_creep_vx/s_advance_time.
 */
static ch_stair_state_t s_stair_state = CH_STAIR_IDLE;
static bool s_paused = false;
static float s_advance_time = CH_STAIR_ADVANCE_TIME;
static float s_advance_t = 0.0f;
static float s_settle_t = 0.0f;
static float s_creep_time = CH_STAIR_CREEP_TIME;
static float s_creep_vx = CH_STAIR_CREEP_VX;
static float s_creep_t = 0.0f;
static ch_stair_state_t s_pause_state = CH_STAIR_IDLE; // 暂停前所处阶段(resume 用)
static bool s_stair_down = false;      // false=上台阶流程, true=下台阶流程(CHS dir=UP/DOWN)

/* 抬升自动回零 */
static ch_home_state_t s_home_state = CH_HOME_IDLE;
static float s_home_t = 0.0f;          // 回零总耗时(s)
static float s_home_stall_t[2] = {0.0f, 0.0f}; // 单轴堵转判定计时(s)
static bool s_home_bottom[2] = {false, false}; // 单轴已到底
static float s_home_bottom_raw[2] = {0.0f, 0.0f}; // 到底时的 raw_turns(零点基准)

/* 单轴台架测试(chassis bench <motor 0..7> <rad_s>):
 *   idx 用 APP 习惯的 0..7 编号(0-3 全向轮, 4-5 抬升, 6-7 小轮), 内部经 bench_axis_of() 映射到轴号;
 *   bench_active 时 chassis_tick 每 10ms 只给该轴下发目标, 其它运动输出在命令入口已停止;
 *   bench_clear() 会先把该轴目标清零再清标志, 防止停止后还保持上一次速度.
 */
static bool s_bench_active = false;
static int s_bench_idx = -1;
static float s_bench_rad_s = 0.0f;

/* 最近一次状态快照(update_lift_feedback 每 tick 刷新, 命令/打印/安全监测直接读):
 *   s_lift_torque = 反馈力矩(N·m), s_lift_temp = MOS/线圈较高温度(°C),
 *   s_lift_online/fault = 在线与 fb_err>=5 故障快照. */
static bool s_axes_ok_cache = false;
static bool s_lift_online[2] = {false, false};
static bool s_lift_fault[2] = {false, false};
static float s_lift_vel_turns_s[2] = {0.0f, 0.0f};
static float s_lift_torque[2] = {0.0f, 0.0f};
static float s_lift_temp[2] = {0.0f, 0.0f};
static uint8_t s_lift_fb_err[2] = {0, 0};
// 小轮反馈快照(update_small_feedback 每 tick 刷新, 供小轮保护判断)
static bool s_small_online[2] = {false, false};
static bool s_small_fault[2] = {false, false};
static float s_small_vel_rads[2] = {0.0f, 0.0f};
static float s_small_torque[2] = {0.0f, 0.0f};
static float s_small_temp[2] = {0.0f, 0.0f};
static float s_small_alert_t = 0.0f;

/* 安全保护/监测状态:
 *   s_alarm_mask 是“实时告警位图”, 每 tick 由 chassis_safety_monitor() 重新计算并写入 CHS 的 alarm=;
 *   各 *_t 是持续时间计时器(消抖: 条件需持续一小段才触发保护, 避免瞬时噪声误停);
 *   s_pause_reason 是最近一次暂停原因(手动或保护触发), 暂停时随 CHS 的 reason= 上报.
 *   告警位定义与 APP _chassis_alerts() 中的 bits 表一一对应(新增位只追加不改旧位).
 */
#define CH_ALARM_TEMP      (1u << 0)   // 抬升 MOS/线圈温度 >= alarms.lift_temp
#define CH_ALARM_HOLD      (1u << 1)   // 悬空保持时间 >= alarms.hold_timeout(只告警)
#define CH_ALARM_LOAD_DIFF (1u << 2)   // 前后抬升力矩差 > alarms.lift_load_diff
#define CH_ALARM_PROGRESS  (1u << 3)   // LIFTING/LANDING 前后进度差 > alarms.progress_diff
#define CH_ALARM_STALL     (1u << 4)   // 抬升未到位且 lift.stall_timeout 内无进展
#define CH_ALARM_PHASE_TO  (1u << 5)   // 抬升/落地阶段耗时 >= lift.phase_timeout
#define CH_ALARM_SMALL     (1u << 6)   // 小轮告警(预留, 当前固件未置位)
#define CH_ALARM_SAT       (1u << 7)   // 单轴 |torque| > lift.load_frac * t_max 且持续 0.25s
static uint32_t s_alarm_mask = 0;
static int64_t s_drive_last_us = 0;      // 最近一次收到 chassis drive 的 esp_timer 微秒时间
static bool s_drive_timeout_warned = false; // 同一次失联只报一次日志
static float s_lift_hold_t = 0.0f;       // 非 jog 伺服且抬升>0.2 圈时的累计悬空时间(s)
static float s_stair_phase_t = 0.0f;     // FRONT_STEP/LIFTING/LANDING 当前阶段已耗时(s)
static float s_lift_seg_start[2] = {0.0f, 0.0f}; // 进入 LIFTING/LANDING 时的起始圈数(算进度)
static float s_lift_stall_t[2] = {0.0f, 0.0f};   // 单轴误差长时间不减小计时(s)
static float s_lift_err_ref[2] = {0.0f, 0.0f};   // 单轴参考误差(上次显著减小后的误差)
static float s_load_diff_t = 0.0f;       // 力矩差超限持续时间(s)
static float s_sat_t[2] = {0.0f, 0.0f};  // 单轴力矩饱和持续时间(s)
static char s_pause_reason[48] = "";     // 暂停原因(UTF-8 中文, 无逗号, 直接进 CHS)
static bool s_prev_paused = false;       // 预留
static uint32_t s_last_printed_alarm = 0; // 预留/调试
static float s_prog_diff_t = 0.0f;       // 进度差超限持续时间(s)

static const char *stair_state_name(ch_stair_state_t s);
static void bench_clear(void);
static void small_stop_and_disable(void);
static void chassis_abort_stair_fault(const char *why);

static float clampf(float v, float lo, float hi)
{
    // NaN 不能穿过比较(否则会污染速度/配置并使保护判断失效): NaN 统一回退到下界
    if (!(v == v)) return lo;
    return v < lo ? lo : (v > hi ? hi : v);
}

static bool chassis_axes_ready(char *msg, size_t msg_len)
{
    uint8_t n = dm_link_get_axis_count();
    bool ok = (n >= CHASSIS_REQUIRED_AXES);
    s_axes_ok_cache = ok;
    if (!ok && msg && msg_len) {
#if CHASSIS_ONLY
        snprintf(msg, msg_len,
                 "底盘需要 %d 轴(0-3 全向轮, 4-5 抬升, 6-7 小轮), 当前配置 %u 轴; "
                 "请先 axis count/add 配好并重启",
                 CHASSIS_REQUIRED_AXES, (unsigned)n);
#else
        snprintf(msg, msg_len,
                 "底盘需要至少 %d 轴(0-3 机械臂, 4-11 底盘), 当前配置 %u 轴; "
                 "请先 axis count/add 配好并重启",
                 CHASSIS_REQUIRED_AXES, (unsigned)n);
#endif
    }
    return ok;
}

/* ============================ NVS: H_UP ================================
 * NVS 命名空间 "chassis"(和 APP 的设置文件无关, 存在 ESP32 flash 里):
 *   "hup"   : float[2] {前圈数, 后圈数}, lift teach 写入; 上电加载为 H_UP.
 *   "fstep" : float    前杆上台阶圈数, lift teachfront 写入; 上电加载为 H_FSTEP.
 *   "cfg"   : ch_cfg_t 运行时参数, chassis cfg save 写入, 见下面参数管理.
 * 读取时校验 blob 长度和 isfinite; 数据缺失/损坏时不置 valid 标志, 对应流程会被拒绝.
 * ====================================================================== */
static void chassis_load_hup(void)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READONLY, &h) != ESP_OK) return;
    float buf[2] = {0.0f, 0.0f};
    size_t len = sizeof(buf);
    esp_err_t e_hup = nvs_get_blob(h, "hup", buf, &len);
    if (e_hup == ESP_OK && len == sizeof(buf) &&
        isfinite(buf[0]) && isfinite(buf[1]) && buf[0] >= 0.0f && buf[1] >= 0.0f &&
        buf[0] <= s_cfg.lift_max_turns && buf[1] <= s_cfg.lift_max_turns) {
        s_hup_turns[0] = buf[0];
        s_hup_turns[1] = buf[1];
        s_hup_valid = true;
        ESP_LOGI(TAG, "从 NVS 读取 H_UP: 前 %.2f 圈 / 后 %.2f 圈",
                 (double)buf[0], (double)buf[1]);
    } else if (e_hup == ESP_OK && len == sizeof(buf)) {
        ESP_LOGW(TAG, "NVS 中的 H_UP 超出当前 lift.max_turns=%.2f 或数值非法, 已忽略, 请重新示教",
                 (double)s_cfg.lift_max_turns);
    }
    float fv = 0.0f;
    size_t flen = sizeof(fv);
    esp_err_t e_f = nvs_get_blob(h, "fstep", &fv, &flen);
    if (e_f == ESP_OK && flen == sizeof(fv) &&
        isfinite(fv) && fv >= 0.0f && fv <= s_cfg.lift_max_turns) {
        s_h_fstep = fv;
        s_h_fstep_valid = true;
        ESP_LOGI(TAG, "从 NVS 读取 H_FSTEP: 前 %.2f 圈", (double)fv);
    } else if (e_f == ESP_OK && flen == sizeof(fv)) {
        ESP_LOGW(TAG, "NVS 中的 H_FSTEP 超出当前 lift.max_turns=%.2f 或数值非法, 已忽略, 请重新示教",
                 (double)s_cfg.lift_max_turns);
    }
    nvs_close(h);
}

static void chassis_save_fstep(void)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "保存 H_FSTEP 失败: 打不开 NVS 命名空间 chassis");
        return;
    }
    float v = s_h_fstep;
    esp_err_t err = nvs_set_blob(h, "fstep", &v, sizeof(v));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "H_FSTEP 已保存 NVS: 前 %.2f 圈", (double)v);
    } else {
        ESP_LOGW(TAG, "保存 H_FSTEP 失败: %s", esp_err_to_name(err));
    }
}

static void chassis_save_hup(void)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "保存 H_UP 失败: 打不开 NVS 命名空间 chassis");
        return;
    }
    float buf[2] = {s_hup_turns[0], s_hup_turns[1]};
    esp_err_t err = nvs_set_blob(h, "hup", buf, sizeof(buf));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "H_UP 已保存 NVS: 前 %.2f / 后 %.2f 圈",
                 (double)buf[0], (double)buf[1]);
    } else {
        ESP_LOGW(TAG, "保存 H_UP 失败: %s", esp_err_to_name(err));
    }
}

/* ========================= 运行时可配参数管理 ==========================
 * 参数生命周期:
 *   1) 上电 chassis_init() → chassis_load_cfg(): 读 NVS "cfg", 校验后 sanitize 并应用;
 *      没读到/校验失败则用静态初始化 s_cfg(= 顶部宏默认值);
 *   2) chassis cfg set <key> <value>: 只改 RAM 里的 s_cfg, 立刻生效(下次 tick 用新值);
 *      set 前检查 busy(上台阶/驱动/抬升伺服/bench 进行中一律拒绝, 防止运行中改增益/限幅);
 *   3) chassis cfg save: 把 s_cfg 整块写入 NVS 并 commit;
 *   4) chassis cfg reset [save]: 恢复宏默认, 可选同时写 NVS;
 *   5) chassis cfg list(默认): 按 CFG,key,value 行逐条打印当前 RAM 值.
 * cfg_get_float/cfg_set_float 是 key ↔ 字段的映射表; 新增字段时这三处(表/print/结构体)要同步.
 * ====================================================================== */
static void chassis_reset_defaults(void)
{
    ch_cfg_t d = {
        .magic = CH_CFG_MAGIC, .version = CH_CFG_VERSION, .size = (uint16_t)sizeof(ch_cfg_t),
        .omni_radius = CH_OMNI_RADIUS_M, .omni_half_l = CH_OMNI_HALF_L,
        .omni_half_w = CH_OMNI_HALF_W, .omni_max_vx = CH_MAX_VX_MPS,
        .omni_max_vy = CH_MAX_VY_MPS, .omni_max_w = CH_MAX_W_RADS,
        .omni_max_wheel = CH_OMNI_MAX_WHEEL_MPS, .omni_accel = CH_OMNI_ACCEL_MPS2,
        .omni_dir = {s_omni_dir_default[0], s_omni_dir_default[1],
                     s_omni_dir_default[2], s_omni_dir_default[3]},
        .omni_straight_trim = CH_OMNI_STRAIGHT_TRIM,
        .lift_max_turns = CH_LIFT_MAX_TURNS, .lift_speed = CH_LIFT_MAX_TURNS_S,
        .lift_jog_speed = CH_LIFT_JOG_TURNS_S, .lift_kp = CH_LIFT_KP,
        .lift_ki = CH_LIFT_KI, .lift_kd = CH_LIFT_KD,
        .lift_arrive_tol = CH_LIFT_ARRIVE_TOL, .lift_settle_s = CH_LIFT_SETTLE_S,
        .lift_sync_warn = CH_LIFT_SYNC_WARN, .lift_progress_diff = CH_LIFT_PROGRESS_DIFF,
        .lift_load_diff = CH_LIFT_LOAD_DIFF, .lift_load_frac = CH_LIFT_LOAD_FRAC,
        .lift_temp_limit = CH_LIFT_TEMP_LIMIT, .lift_hold_timeout = CH_LIFT_HOLD_TIMEOUT,
        .lift_stall_timeout = CH_LIFT_STALL_TIMEOUT,
        .lift_phase_timeout = CH_LIFT_PHASE_TIMEOUT,
        .lift_home_speed = CH_LIFT_HOME_SPEED, .lift_home_torque = CH_LIFT_HOME_TORQUE,
        .lift_home_backoff = CH_LIFT_HOME_BACKOFF, .lift_home_timeout = CH_LIFT_HOME_TIMEOUT,
        .lift_home_dir = CH_LIFT_HOME_DIR,
        .small_radius = CH_SMALL_RADIUS_M, .small_speed = CH_SMALL_SPEED_MPS,
        .small_max_rads = CH_SMALL_MAX_RADS, .small_kd = CH_SMALL_KD,
        .small_diff_warn = CH_SMALL_DIFF_WARN, .small_cur_warn = CH_SMALL_CUR_WARN,
        .creep_time = CH_STAIR_CREEP_TIME, .creep_vx = CH_STAIR_CREEP_VX,
        .advance_time = CH_STAIR_ADVANCE_TIME, .drive_timeout = CH_DRIVE_TIMEOUT_S,
        .bench_timeout = CH_BENCH_TIMEOUT_S,
    };
    s_cfg = d;
}

static void chassis_cfg_sanitize(void)
{
    s_cfg.magic = CH_CFG_MAGIC;
    s_cfg.version = CH_CFG_VERSION;
    s_cfg.size = (uint16_t)sizeof(ch_cfg_t);
    s_cfg.omni_radius = clampf(s_cfg.omni_radius, 0.005f, 0.30f);
    s_cfg.omni_half_l = clampf(s_cfg.omni_half_l, 0.01f, 1.0f);
    s_cfg.omni_half_w = clampf(s_cfg.omni_half_w, 0.01f, 1.0f);
    s_cfg.omni_max_vx = clampf(s_cfg.omni_max_vx, 0.05f, 3.0f);
    s_cfg.omni_max_vy = clampf(s_cfg.omni_max_vy, 0.05f, 3.0f);
    s_cfg.omni_max_w = clampf(s_cfg.omni_max_w, 0.10f, 6.0f);
    s_cfg.omni_max_wheel = clampf(s_cfg.omni_max_wheel, 0.05f, 5.0f);
    s_cfg.omni_accel = clampf(s_cfg.omni_accel, 0.05f, 10.0f);
    for (int i = 0; i < 4; i++) {
        s_cfg.omni_dir[i] = (s_cfg.omni_dir[i] < 0.0f) ? -1.0f : 1.0f;
    }
    s_cfg.omni_straight_trim = clampf(s_cfg.omni_straight_trim, -0.5f, 0.5f);
    s_cfg.lift_max_turns = clampf(s_cfg.lift_max_turns, 0.5f, 50.0f);
    s_cfg.lift_speed = clampf(s_cfg.lift_speed, 0.05f, 5.0f);
    s_cfg.lift_jog_speed = clampf(s_cfg.lift_jog_speed, 0.02f, 2.0f);
    s_cfg.lift_kp = clampf(s_cfg.lift_kp, 0.1f, 50.0f);
    s_cfg.lift_ki = clampf(s_cfg.lift_ki, 0.0f, 20.0f);
    s_cfg.lift_kd = clampf(s_cfg.lift_kd, 0.10f, 5.0f);
    s_cfg.lift_arrive_tol = clampf(s_cfg.lift_arrive_tol, 0.005f, 0.50f);
    s_cfg.lift_settle_s = clampf(s_cfg.lift_settle_s, 0.0f, 5.0f);
    s_cfg.lift_sync_warn = clampf(s_cfg.lift_sync_warn, 0.02f, 2.0f);
    s_cfg.lift_progress_diff = clampf(s_cfg.lift_progress_diff, 0.02f, 1.0f);
    s_cfg.lift_load_diff = clampf(s_cfg.lift_load_diff, 0.10f, 50.0f);
    s_cfg.lift_load_frac = clampf(s_cfg.lift_load_frac, 0.10f, 1.0f);
    s_cfg.lift_temp_limit = clampf(s_cfg.lift_temp_limit, 40.0f, 150.0f);
    s_cfg.lift_hold_timeout = clampf(s_cfg.lift_hold_timeout, 5.0f, 3600.0f);
    s_cfg.lift_stall_timeout = clampf(s_cfg.lift_stall_timeout, 0.3f, 30.0f);
    s_cfg.lift_phase_timeout = clampf(s_cfg.lift_phase_timeout, 1.0f, 120.0f);
    s_cfg.lift_home_speed = clampf(s_cfg.lift_home_speed, 0.02f, 1.0f);
    s_cfg.lift_home_torque = clampf(s_cfg.lift_home_torque, 0.05f, 20.0f);
    s_cfg.lift_home_backoff = clampf(s_cfg.lift_home_backoff, 0.0f, 2.0f);
    s_cfg.lift_home_timeout = clampf(s_cfg.lift_home_timeout, 2.0f, 300.0f);
    s_cfg.lift_home_dir = (s_cfg.lift_home_dir >= 0.0f) ? 1.0f : -1.0f;
    s_cfg.small_radius = clampf(s_cfg.small_radius, 0.005f, 0.20f);
    s_cfg.small_speed = clampf(s_cfg.small_speed, 0.01f, 2.0f);
    s_cfg.small_max_rads = clampf(s_cfg.small_max_rads, 0.5f, 100.0f);
    s_cfg.small_kd = clampf(s_cfg.small_kd, 0.05f, 5.0f);
    s_cfg.small_diff_warn = clampf(s_cfg.small_diff_warn, 0.005f, 1.0f);
    s_cfg.small_cur_warn = clampf(s_cfg.small_cur_warn, 0.1f, 50.0f);
    s_cfg.creep_time = clampf(s_cfg.creep_time, 0.0f, 10.0f);
    s_cfg.creep_vx = clampf(s_cfg.creep_vx, -1.0f, 1.0f);
    s_cfg.advance_time = clampf(s_cfg.advance_time, 0.1f, 30.0f);
    s_cfg.drive_timeout = clampf(s_cfg.drive_timeout, 0.05f, 10.0f);
    s_cfg.bench_timeout = clampf(s_cfg.bench_timeout, 0.1f, 60.0f);
}

static void chassis_apply_cfg_defaults(void)
{
    s_creep_time = s_cfg.creep_time;
    s_creep_vx = s_cfg.creep_vx;
    s_advance_time = s_cfg.advance_time;
}

static void chassis_load_cfg(void)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READONLY, &h) != ESP_OK) return;
    ch_cfg_t buf;
    size_t len = sizeof(buf);
    esp_err_t err = nvs_get_blob(h, "cfg", &buf, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(buf) || buf.magic != CH_CFG_MAGIC ||
        buf.version != CH_CFG_VERSION || buf.size != (uint16_t)sizeof(buf)) {
        return;
    }
    // 逐字段检查有限性: 损坏的 NaN/Inf 不能被 clamp 静默变成边界值(如轮半径变成 0.005),
    // 整块拒绝并回退默认参数, 避免用错误标定值跑电机.
    {
        const float *fp = &buf.omni_radius;
        size_t nfloats = (sizeof(buf) - (size_t)((const char *)fp - (const char *)&buf)) /
                         sizeof(float);
        for (size_t k = 0; k < nfloats; k++) {
            if (!isfinite(fp[k])) {
                ESP_LOGW(TAG, "NVS 参数含非法值(NaN/Inf) 第%u项, 已忽略并回退默认参数",
                         (unsigned)k);
                return;
            }
        }
    }
    s_cfg = buf;
    chassis_cfg_sanitize();
    chassis_apply_cfg_defaults();
    ESP_LOGI(TAG, "从 NVS 读取底盘参数: 轮半径 %.3f 抬升增益 %.2f/%.2f/%.2f 最大圈数 %.1f",
             (double)s_cfg.omni_radius, (double)s_cfg.lift_kp, (double)s_cfg.lift_ki,
             (double)s_cfg.lift_kd, (double)s_cfg.lift_max_turns);
}

static void chassis_save_cfg(bool verbose)
{
    nvs_handle_t h;
    if (nvs_open("chassis", NVS_READWRITE, &h) != ESP_OK) {
        if (verbose) printf("保存参数失败: 打不开 NVS 命名空间 chassis\n");
        return;
    }
    s_cfg.magic = CH_CFG_MAGIC;
    s_cfg.version = CH_CFG_VERSION;
    s_cfg.size = (uint16_t)sizeof(ch_cfg_t);
    esp_err_t err = nvs_set_blob(h, "cfg", &s_cfg, sizeof(s_cfg));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "底盘参数已保存 NVS");
        if (verbose) printf("底盘参数已保存 NVS(%u 字节)\n", (unsigned)sizeof(s_cfg));
    } else {
        ESP_LOGW(TAG, "保存底盘参数失败: %s", esp_err_to_name(err));
        if (verbose) printf("保存参数失败: %s\n", esp_err_to_name(err));
    }
}

/* 参数名 -> 值指针/范围; 用于 chassis cfg set/list/help */
static bool cfg_get_float(const char *key, float *out)
{
    struct { const char *k; float *p; } tab[] = {
        {"omni.radius", &s_cfg.omni_radius}, {"omni.half_l", &s_cfg.omni_half_l},
        {"omni.half_w", &s_cfg.omni_half_w}, {"omni.max_vx", &s_cfg.omni_max_vx},
        {"omni.max_vy", &s_cfg.omni_max_vy}, {"omni.max_w", &s_cfg.omni_max_w},
        {"omni.max_wheel", &s_cfg.omni_max_wheel}, {"omni.accel", &s_cfg.omni_accel},
        {"omni.straight_trim", &s_cfg.omni_straight_trim},
        {"lift.max_turns", &s_cfg.lift_max_turns}, {"lift.speed", &s_cfg.lift_speed},
        {"lift.jog_speed", &s_cfg.lift_jog_speed}, {"lift.kp", &s_cfg.lift_kp},
        {"lift.ki", &s_cfg.lift_ki}, {"lift.kd", &s_cfg.lift_kd},
        {"lift.arrive_tol", &s_cfg.lift_arrive_tol}, {"lift.settle_s", &s_cfg.lift_settle_s},
        {"lift.sync_warn", &s_cfg.lift_sync_warn},
        {"alarms.progress_diff", &s_cfg.lift_progress_diff},
        {"alarms.lift_load_diff", &s_cfg.lift_load_diff},
        {"lift.load_frac", &s_cfg.lift_load_frac},
        {"alarms.lift_temp", &s_cfg.lift_temp_limit},
        {"alarms.hold_timeout", &s_cfg.lift_hold_timeout},
        {"lift.stall_timeout", &s_cfg.lift_stall_timeout},
        {"lift.phase_timeout", &s_cfg.lift_phase_timeout},
        {"lift.home_speed", &s_cfg.lift_home_speed},
        {"lift.home_torque", &s_cfg.lift_home_torque},
        {"lift.home_backoff", &s_cfg.lift_home_backoff},
        {"lift.home_timeout", &s_cfg.lift_home_timeout},
        {"lift.home_dir", &s_cfg.lift_home_dir},
        {"small.radius", &s_cfg.small_radius}, {"stair.speed", &s_cfg.small_speed},
        {"small.max_rads", &s_cfg.small_max_rads}, {"small.kd", &s_cfg.small_kd},
        {"alarms.small_diff", &s_cfg.small_diff_warn},
        {"alarms.small_current", &s_cfg.small_cur_warn},
        {"stair.creep_time", &s_cfg.creep_time}, {"stair.creep_vx", &s_cfg.creep_vx},
        {"stair.advance_time", &s_cfg.advance_time},
        {"drive.timeout", &s_cfg.drive_timeout},
        {"bench.timeout", &s_cfg.bench_timeout},
    };
    for (size_t i = 0; i < sizeof(tab) / sizeof(tab[0]); i++) {
        if (strcmp(tab[i].k, key) == 0) {
            *out = *tab[i].p;
            return true;
        }
    }
    return false;
}

static bool cfg_set_float(const char *key, float v)
{
    struct { const char *k; float *p; } tab[] = {
        {"omni.radius", &s_cfg.omni_radius}, {"omni.half_l", &s_cfg.omni_half_l},
        {"omni.half_w", &s_cfg.omni_half_w}, {"omni.max_vx", &s_cfg.omni_max_vx},
        {"omni.max_vy", &s_cfg.omni_max_vy}, {"omni.max_w", &s_cfg.omni_max_w},
        {"omni.max_wheel", &s_cfg.omni_max_wheel}, {"omni.accel", &s_cfg.omni_accel},
        {"omni.straight_trim", &s_cfg.omni_straight_trim},
        {"lift.max_turns", &s_cfg.lift_max_turns}, {"lift.speed", &s_cfg.lift_speed},
        {"lift.jog_speed", &s_cfg.lift_jog_speed}, {"lift.kp", &s_cfg.lift_kp},
        {"lift.ki", &s_cfg.lift_ki}, {"lift.kd", &s_cfg.lift_kd},
        {"lift.arrive_tol", &s_cfg.lift_arrive_tol}, {"lift.settle_s", &s_cfg.lift_settle_s},
        {"lift.sync_warn", &s_cfg.lift_sync_warn},
        {"alarms.progress_diff", &s_cfg.lift_progress_diff},
        {"alarms.lift_load_diff", &s_cfg.lift_load_diff},
        {"lift.load_frac", &s_cfg.lift_load_frac},
        {"alarms.lift_temp", &s_cfg.lift_temp_limit},
        {"alarms.hold_timeout", &s_cfg.lift_hold_timeout},
        {"lift.stall_timeout", &s_cfg.lift_stall_timeout},
        {"lift.phase_timeout", &s_cfg.lift_phase_timeout},
        {"lift.home_speed", &s_cfg.lift_home_speed},
        {"lift.home_torque", &s_cfg.lift_home_torque},
        {"lift.home_backoff", &s_cfg.lift_home_backoff},
        {"lift.home_timeout", &s_cfg.lift_home_timeout},
        {"lift.home_dir", &s_cfg.lift_home_dir},
        {"small.radius", &s_cfg.small_radius}, {"stair.speed", &s_cfg.small_speed},
        {"small.max_rads", &s_cfg.small_max_rads}, {"small.kd", &s_cfg.small_kd},
        {"alarms.small_diff", &s_cfg.small_diff_warn},
        {"alarms.small_current", &s_cfg.small_cur_warn},
        {"stair.creep_time", &s_cfg.creep_time}, {"stair.creep_vx", &s_cfg.creep_vx},
        {"stair.advance_time", &s_cfg.advance_time},
        {"drive.timeout", &s_cfg.drive_timeout},
        {"bench.timeout", &s_cfg.bench_timeout},
    };
    for (size_t i = 0; i < sizeof(tab) / sizeof(tab[0]); i++) {
        if (strcmp(tab[i].k, key) == 0) {
            *tab[i].p = v;
            return true;
        }
    }
    return false;
}

static void chassis_print_cfg(void)
{
    printf("CFG,omni.radius,%.4f\n", (double)s_cfg.omni_radius);
    printf("CFG,omni.half_l,%.4f\n", (double)s_cfg.omni_half_l);
    printf("CFG,omni.half_w,%.4f\n", (double)s_cfg.omni_half_w);
    printf("CFG,omni.max_vx,%.3f\n", (double)s_cfg.omni_max_vx);
    printf("CFG,omni.max_vy,%.3f\n", (double)s_cfg.omni_max_vy);
    printf("CFG,omni.max_w,%.3f\n", (double)s_cfg.omni_max_w);
    printf("CFG,omni.max_wheel,%.3f\n", (double)s_cfg.omni_max_wheel);
    printf("CFG,omni.accel,%.3f\n", (double)s_cfg.omni_accel);
    printf("CFG,omni.dir,%.0f,%.0f,%.0f,%.0f\n",
           (double)s_cfg.omni_dir[0], (double)s_cfg.omni_dir[1],
           (double)s_cfg.omni_dir[2], (double)s_cfg.omni_dir[3]);
    printf("CFG,omni.straight_trim,%.4f\n", (double)s_cfg.omni_straight_trim);
    printf("CFG,lift.max_turns,%.3f\n", (double)s_cfg.lift_max_turns);
    printf("CFG,lift.speed,%.3f\n", (double)s_cfg.lift_speed);
    printf("CFG,lift.jog_speed,%.3f\n", (double)s_cfg.lift_jog_speed);
    printf("CFG,lift.kp,%.3f\n", (double)s_cfg.lift_kp);
    printf("CFG,lift.ki,%.3f\n", (double)s_cfg.lift_ki);
    printf("CFG,lift.kd,%.3f\n", (double)s_cfg.lift_kd);
    printf("CFG,lift.arrive_tol,%.3f\n", (double)s_cfg.lift_arrive_tol);
    printf("CFG,lift.settle_s,%.3f\n", (double)s_cfg.lift_settle_s);
    printf("CFG,lift.sync_warn,%.3f\n", (double)s_cfg.lift_sync_warn);
    printf("CFG,alarms.progress_diff,%.3f\n", (double)s_cfg.lift_progress_diff);
    printf("CFG,alarms.lift_load_diff,%.3f\n", (double)s_cfg.lift_load_diff);
    printf("CFG,lift.load_frac,%.3f\n", (double)s_cfg.lift_load_frac);
    printf("CFG,alarms.lift_temp,%.1f\n", (double)s_cfg.lift_temp_limit);
    printf("CFG,alarms.hold_timeout,%.1f\n", (double)s_cfg.lift_hold_timeout);
    printf("CFG,lift.stall_timeout,%.2f\n", (double)s_cfg.lift_stall_timeout);
    printf("CFG,lift.phase_timeout,%.2f\n", (double)s_cfg.lift_phase_timeout);
    printf("CFG,lift.home_speed,%.3f\n", (double)s_cfg.lift_home_speed);
    printf("CFG,lift.home_torque,%.3f\n", (double)s_cfg.lift_home_torque);
    printf("CFG,lift.home_backoff,%.3f\n", (double)s_cfg.lift_home_backoff);
    printf("CFG,lift.home_timeout,%.2f\n", (double)s_cfg.lift_home_timeout);
    printf("CFG,lift.home_dir,%.0f\n", (double)s_cfg.lift_home_dir);
    printf("CFG,small.radius,%.4f\n", (double)s_cfg.small_radius);
    printf("CFG,stair.speed,%.3f\n", (double)s_cfg.small_speed);
    printf("CFG,small.max_rads,%.3f\n", (double)s_cfg.small_max_rads);
    printf("CFG,small.kd,%.3f\n", (double)s_cfg.small_kd);
    printf("CFG,alarms.small_diff,%.3f\n", (double)s_cfg.small_diff_warn);
    printf("CFG,alarms.small_current,%.3f\n", (double)s_cfg.small_cur_warn);
    printf("CFG,stair.creep_time,%.3f\n", (double)s_cfg.creep_time);
    printf("CFG,stair.creep_vx,%.3f\n", (double)s_cfg.creep_vx);
    printf("CFG,stair.advance_time,%.3f\n", (double)s_cfg.advance_time);
    printf("CFG,drive.timeout,%.3f\n", (double)s_cfg.drive_timeout);
    printf("CFG,bench.timeout,%.3f\n", (double)s_cfg.bench_timeout);
}

/* ========================= 抬升反馈展开计数 ============================
 * 达妙 MIT 反馈的 pos 是 [-p_max, +p_max] rad 的单圈值, 而抬升绳要累计多圈示教/回放.
 * 这里每 tick 对前/后抬升轴做“回绕展开”:
 *   delta = 本次 pos - 上次 pos;
 *   delta > +p_max 说明正向跨过 +p_max 回绕到 -p_max → delta -= 2*p_max;
 *   delta < -p_max 说明反向跨过 -p_max 回绕到 +p_max → delta += 2*p_max;
 *   raw_turns += delta / 2π; turns = raw_turns - zero_turns.
 * 首帧/离线/故障时不累加, 只重置 has_last, 重新在线后从新位置继续计数(不会产生假跳变).
 * 同时刷新 s_lift_online/fault/torque/temp/vel 快照给安全监测和状态输出使用.
 * 注意: 设零(lift zero)只改 zero_turns, 不改 raw_turns.
 * ====================================================================== */
static void update_lift_feedback(void)
{
    for (int i = 0; i < 2; i++) {
        uint8_t axis = (uint8_t)(CHASSIS_AXIS_LIFT_F + i);
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        s_lift_online[i] = m.online;
        s_lift_fault[i] = (m.fb_err >= 5);
        s_lift_torque[i] = m.torque;
        s_lift_fb_err[i] = m.fb_err;
        s_lift_temp[i] = (float)(m.t_mos > m.t_rotor ? m.t_mos : m.t_rotor);
        if (!m.online || m.fb_err >= 5 || !(m.p_max > 0.0f)) {
            s_lift_has_last[i] = false;
            s_lift_coord_valid = false;   // 反馈中断/故障: 旧坐标不再可信
            continue;
        }
        if (!s_lift_has_last[i]) {
            s_lift_last_pos[i] = m.pos;
            s_lift_has_last[i] = true;
        } else {
            float delta = m.pos - s_lift_last_pos[i];
            float span = 2.0f * m.p_max;
            if (delta > m.p_max) delta -= span;
            else if (delta < -m.p_max) delta += span;
            s_lift_raw_turns[i] += delta / TWO_PI;
            s_lift_last_pos[i] = m.pos;
        }
        s_lift_turns[i] = s_lift_raw_turns[i] - s_lift_zero_turns[i];
        s_lift_vel_turns_s[i] = m.vel / TWO_PI;
    }
}

/* 小轮反馈快照: 与 update_lift_feedback 同理, 每 tick 读两轴 online/fault/vel/torque/温度,
 * 给小轮保护判断(ADVANCING 速度差/过流/离线)以及状态输出使用. */
static void update_small_feedback(void)
{
    for (int i = 0; i < 2; i++) {
        dm_motor_t m;
        dm_link_get_status_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i), &m);
        s_small_online[i] = m.online;
        s_small_fault[i] = (m.fb_err >= 5);
        s_small_vel_rads[i] = m.vel;
        s_small_torque[i] = m.torque;
        s_small_temp[i] = (float)(m.t_mos > m.t_rotor ? m.t_mos : m.t_rotor);
    }
}

/* ============================== 全向轮 ================================
 * 指令链: chassis drive 归一化 vx/vy/w → s_drive_cmd → omni_inverse() 得四轮线速度目标
 *         → update_drive() 逐轮按 omni.accel 做斜坡 + 单轮限幅 → 速度模式 v_des(rad/s).
 * 逆解目前是四角全向轮 X 型占位公式(不是实车标定公式):
 *   输出各含 vx/vy 贡献和自转贡献 k*w, k=(half_l+half_w)*0.7071;
 *   如果实车装向不同, 优先不改公式, 用 omni.dir 的 ±1 纠正单轮方向/布局.
 * 抬底盘(LIFTING/ADVANCING/LANDING)前会失能全向轮(悬空互锁), 避免车体被顶起后轮子空转/打架.
 * ====================================================================== */
static void omni_inverse(float vx_n, float vy_n, float w_n, float out_mps[4])
{
    float vxn = clampf(vx_n, -1.0f, 1.0f);
    float vyn = clampf(vy_n, -1.0f, 1.0f);
    // 直线修正: 只在“直行”(vy 指令接近 0)时叠加 omni.straight_trim * vx,
    // 用来补偿直线标定测出的横向跑偏; 用户主动给 vy 横移时不干预.
    if (fabsf(vyn) < 0.05f && fabsf(s_cfg.omni_straight_trim) > 1e-5f) {
        vyn = clampf(vyn + s_cfg.omni_straight_trim * vxn, -1.0f, 1.0f);
    }
    float vx = vxn * s_cfg.omni_max_vx;
    float vy = vyn * s_cfg.omni_max_vy;
    float wz = clampf(w_n, -1.0f, 1.0f) * s_cfg.omni_max_w;
    // 占位逆解: 按四角全向轮常规布局(左前/右前/左后/右后).
    // 上实车必须按真实安装角, 滚子方向与正反装向重新标定!
    const float k = (s_cfg.omni_half_l + s_cfg.omni_half_w) * 0.70710678f;
    out_mps[0] = vx - vy - k * wz;  // 左前
    out_mps[1] = vx + vy + k * wz;  // 右前
    out_mps[2] = vx + vy - k * wz;  // 左后
    out_mps[3] = vx - vy + k * wz;  // 右后
}

static bool update_drive(float dt)
{
    if (!s_drive_enabled) return false;
    float target[4];
    omni_inverse(s_drive_cmd[0], s_drive_cmd[1], s_drive_cmd[2], target);
    float max_step = s_cfg.omni_accel * dt;
    bool ok = true;
    for (int i = 0; i < 4; i++) {
        // 单轮最大线速度限幅(独立于逆解结果, 防止转弯/横移叠加超速)
        target[i] = clampf(target[i], -s_cfg.omni_max_wheel, s_cfg.omni_max_wheel);
        float err = target[i] - s_wheel_cmd_mps[i];
        float step = clampf(err, -max_step, max_step);
        s_wheel_cmd_mps[i] += step;
        float rad_s = (s_wheel_cmd_mps[i] / s_cfg.omni_radius) * s_cfg.omni_dir[i];
        ok &= dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + i),
                                      0.0f, rad_s, 0.0f, 0.0f, 0.0f);
    }
    return ok;
}

/* ============================== 抬升伺服 ================================
 * 外环(本模块) + 内环(驱动器 MIT 速度环 kp=0, kd=lift.kd):
 *   位置环: err = target - turns(相对零点圈数);
 *           integral += err*dt(限幅 ±4, 接近目标 0.01 圈内 ×0.98 衰减);
 *           v_turns_s = kp*err + ki*integral, 再限制在 ±lift.speed;
 *           向 0 以下或 max_turns 以上继续运动的方向强制置 0(软限位, 与 jog/命令层限位一致).
 *   输出: v_des = v_turns_s*2π rad/s, kp=0, kd=lift.kd, t_ff=0.
 * 三种工作子态:
 *   - jog: 有 jog_speed 的轴直接走速度(不走位置环), 无 jog_speed 的轴用 target 保持当前位置;
 *          方向向外且已到软限位时速度钳 0(命令层会清 jog_speed, 这里兜底).
 *   - 位置伺服(target_valid): 手动 goto/trim、上台阶 FRONT_STEP/LIFTING/LANDING、暂停保持.
 *   - 没目标也没 jog: 下发 v_des=0,kp=0,kd=lift.kd(turns_s=0) → 保持零速(带阻尼保持).
 * lift_both_enabled() 检查两轴 online/enabled/fb_err<5; 任一异常时若在流程阶段直接转 ESTOP,
 * 避免单侧继续收/放绳造成翻车; 天气/超时等其他保护由 chassis_safety_monitor 负责暂停.
 * ====================================================================== */
static bool lift_both_enabled(void)
{
    for (int i = 0; i < 2; i++) {
        dm_motor_t m;
        dm_link_get_status_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i), &m);
        if (!m.online || !m.enabled || m.fb_err >= 5) return false;
    }
    return true;
}

static void update_lift_servo(float dt)
{
    if (!s_lift_servo_active) return;
    if (!lift_both_enabled()) {
        // 单侧离线/失能/故障: 不能只返回让健康侧继续执行旧目标!
        // 流程中统一中止并停全向轮/小轮/清抬升目标; 普通伺服保持则撤销输出.
        if (s_mode == CH_MODE_STAIR) {
            chassis_abort_stair_fault("抬升轴离线/失能/故障");
        } else {
            for (int i = 0; i < 2; i++) {
                (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i),
                                              0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
            s_lift_servo_active = false;
            s_lift_jog_active = false;
            s_lift_target_valid[0] = s_lift_target_valid[1] = false;
            ESP_LOGE(TAG, "抬升轴离线/失能/故障, 已撤销抬升输出");
        }
        return;
    }
    for (int i = 0; i < 2; i++) {
        float v_turns_s = 0.0f;
        if (s_home_state == CH_HOME_SEEK) {
            // 自动回零寻底: 忽略软限位(允许越过当前零点往下找机械底),
            // 已到底的轴给 v=0、kd=0(卸力), 未到底的轴按 home_dir*home_speed 低速走.
            v_turns_s = s_home_bottom[i] ? 0.0f : (s_cfg.lift_home_dir * s_cfg.lift_home_speed);
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i),
                                          0.0f, v_turns_s * TWO_PI, 0.0f,
                                          s_home_bottom[i] ? 0.0f : s_cfg.lift_kd, 0.0f);
            continue;
        }
        if (s_lift_jog_active) {
            if (fabsf(s_lift_jog_speed[i]) > 1e-4f) {
                v_turns_s = clampf(s_lift_jog_speed[i],
                                   -s_cfg.lift_jog_speed, s_cfg.lift_jog_speed);
                s_lift_target_valid[i] = false;
                s_lift_integral[i] = 0.0f;
            } else if (s_lift_target_valid[i]) {
                // 该轴没有 jog, 走位置伺服
                float err = s_lift_target[i] - s_lift_turns[i];
                s_lift_integral[i] = clampf(s_lift_integral[i] + err * dt, -4.0f, 4.0f);
                v_turns_s = s_cfg.lift_kp * err + s_cfg.lift_ki * s_lift_integral[i];
                v_turns_s = clampf(v_turns_s, -s_cfg.lift_speed, s_cfg.lift_speed);
            }
        } else if (s_lift_target_valid[i]) {
            float err = s_lift_target[i] - s_lift_turns[i];
            if (fabsf(err) < 0.01f) {
                // 接近目标时清积分, 避免过冲
                s_lift_integral[i] *= 0.98f;
            } else {
                s_lift_integral[i] = clampf(s_lift_integral[i] + err * dt, -4.0f, 4.0f);
            }
            v_turns_s = s_cfg.lift_kp * err + s_cfg.lift_ki * s_lift_integral[i];
            v_turns_s = clampf(v_turns_s, -s_cfg.lift_speed, s_cfg.lift_speed);
        }
        // 最终方向软限位: 所有速度分支(jog速度/保持轴P+I/位置伺服)共用, 到 0 或 max_turns
        // 禁止继续向外顶; 被挡住时清/衰减积分避免积分饱和.
        // 坐标无效时不能依赖软限位; 自动回零 BACKOFF 允许反向离开止挡(由回零状态机限时).
        if (s_lift_coord_valid && s_home_state != CH_HOME_BACKOFF &&
            ((s_lift_turns[i] <= 0.0f && v_turns_s < 0.0f) ||
             (s_lift_turns[i] >= s_cfg.lift_max_turns && v_turns_s > 0.0f))) {
            v_turns_s = 0.0f;
            s_lift_integral[i] *= 0.9f;
        }
        // 抬升轴: MIT 模式, kp=0 + kd, 用外环算出的 v_des 做速度伺服
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i),
                                      0.0f, v_turns_s * TWO_PI, 0.0f, s_cfg.lift_kd, 0.0f);
    }
}

static bool lift_at_target(void)
{
    if (!s_lift_target_valid[0] || !s_lift_target_valid[1]) return false;
    if (!s_lift_online[0] || !s_lift_online[1] || s_lift_fault[0] || s_lift_fault[1]) {
        return false; // 反馈不新鲜/故障时绝不能判到位
    }
    // 到位=位置进入容差 且 速度足够小(约0.15圈/s): 避免高速冲过容差时误判落地/到位
    return fabsf(s_lift_turns[0] - s_lift_target[0]) <= s_cfg.lift_arrive_tol &&
           fabsf(s_lift_turns[1] - s_lift_target[1]) <= s_cfg.lift_arrive_tol &&
           fabsf(s_lift_vel_turns_s[0]) <= 0.15f &&
           fabsf(s_lift_vel_turns_s[1]) <= 0.15f;
}

/* ============================== 小轮 =================================
 * 小轮只在 ADVANCING 阶段主动出力; 其它时候应保持失能(自由随动), 避免拖阻车体.
 *   small_set_speed(L,R): m/s 目标 / small.radius → rad/s, 限幅 ±small.max_rads,
 *                         MIT kp=0, kd=small.kd, t_ff=0; 把 s_small_active 置 true.
 *   small_enable_and_stop(): stair start 时先使能小轮但给 v=0,kd=0 → 输出力矩 0, 等效随动,
 *                            同时确认两轴 online/enabled/fb_err<5, 任一没就绪返回 false.
 *   small_stop_and_disable(): 停轮时先把目标清零, 再整组失能(不保持力矩).
 * 左右微调 s_small_trim[] 由 chassis trim 命令修改, 在 ADVANCING 每 tick 叠加到 stair.speed.
 * ====================================================================== */
static bool small_set_speed(float left_mps, float right_mps)
{
    float mps[2] = {left_mps, right_mps};
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        float rad_s = clampf(mps[i] / s_cfg.small_radius,
                             -s_cfg.small_max_rads, s_cfg.small_max_rads);
        s_small_speed_mps[i] = mps[i];
        // 小轮: MIT 模式, kp=0 + kd, 直接给 v_des
        ok &= dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                      0.0f, rad_s, 0.0f, s_cfg.small_kd, 0.0f);
    }
    s_small_active = true;
    return ok;
}

static bool small_enable_and_stop(void)
{
    // 调用前小轮轴必须已由 dm_link_enable_mask 使能.
    // 目标速度 0, kd=0, tff=0 → 输出力矩为 0, 等效自由随动.
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        dm_motor_t m;
        dm_link_get_status_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i), &m);
        if (!m.online || !m.enabled || m.fb_err >= 5) {
            ESP_LOGE(TAG, "小轮轴%u未就绪: online=%s enabled=%s fb_err=%u",
                     (unsigned)(CHASSIS_AXIS_SMALL_L + i), m.online ? "yes" : "no",
                     m.enabled ? "yes" : "no", (unsigned)m.fb_err);
            ok = false;
            continue;
        }
        ok &= dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    s_small_active = false;
    return ok;
}

bool chassis_is_active(void)
{
    return s_drive_enabled || s_lift_servo_active || s_small_active ||
           s_mode == CH_MODE_STAIR || s_lift_jog_active || s_bench_active ||
           s_paused;
}

static void small_stop_and_disable(void)
{
    s_small_active = false;
    char msg[128];
    if (dm_link_get_axis_count() >= CHASSIS_REQUIRED_AXES) {
        (void)dm_link_disable_mask(CHASSIS_SMALL_MASK, msg, sizeof(msg));
    }
}

/* 台阶流程故障中止: 与手动暂停不同, 这是不可自动恢复的锁存故障.
 * 动作: 全向轮清目标并失能; 小轮清目标并失能; 抬升两轴清目标(不再保持力矩, 因为故障侧已不可信);
 *       stage=ESTOP, 关闭伺服, 置 s_fault_latched; CHS 的 fault=1 / stair=ESTOP 会告诉 APP.
 * 注意: 双抬升都失能后负载可能下坠, 这是故障情况下避免单侧硬顶/翻车的取舍; 排查后需重新使能/回零. */
static void chassis_abort_stair_fault(const char *why)
{
    s_stair_state = CH_STAIR_ESTOP;
    s_stair_down = false;
    s_paused = false;
    s_fault_latched = true;
    s_lift_coord_valid = false;   // 故障中止后抬升可能已失去保持/下滑, 坐标需重新回零/设零
    s_lift_servo_active = false;
    s_lift_jog_active = false;
    s_lift_target_valid[0] = s_lift_target_valid[1] = false;
    s_home_state = CH_HOME_IDLE;
    s_drive_enabled = false;
    s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
    for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
    for (int i = 0; i < 4; i++) {
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + i),
                                      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    char msg[96];
    if (dm_link_get_axis_count() >= CHASSIS_REQUIRED_AXES) {
        (void)dm_link_disable_mask(CHASSIS_OMNI_MASK, msg, sizeof(msg));
    }
    small_stop_and_disable();
    s_small_active = false;
    for (int i = 0; i < 2; i++) {
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i),
                                      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    snprintf(s_pause_reason, sizeof(s_pause_reason), "%s", why ? why : "故障");
    ESP_LOGE(TAG, "台阶流程故障中止(%s): 全向轮/小轮/抬升目标已清零", why ? why : "");
}

/* 上/下台阶小轮主动阶段的单侧目标速度(m/s): base + trim, 限定在 [0, 小轮最大线速度];
 * 防止负 trim 把前进阶段的小轮目标变成反转, 或叠加后超过小轮最大角速度对应的线速度. */
static float small_stage_mps(int i)
{
    float v = s_cfg.small_speed + s_small_trim[i];
    float lim = s_cfg.small_max_rads * s_cfg.small_radius;
    return clampf(v, 0.0f, lim);
}

/* ---- 台架单轴点动收尾: 目标清零 + 清状态(停止/其它运动命令入口都要调用) ----
 * 为什么不能只清 s_bench_active: dm_link 会一直重发“上一次下发的目标”, 如果停止时
 * 不发零目标, 电机保持原速度继续转. 所以 bench_clear() 必须先向该轴下发
 * kp=0/kd=0/v_des=0/t_ff=0(速度模式也是 v_des=0)的零目标, 再清编号/速度/active.
 * 调用点: bench -1 0、bench 切到新轴、chassis stop/disable/drive、lift jog/goto/trim、
 *         stair start、暂停/急停等(凡是可能接管输出的入口).
 * ---- */
static uint8_t bench_axis_of(int idx)
{
    if (idx < 4) return (uint8_t)(CHASSIS_AXIS_OMNI_LF + idx);
    if (idx < 6) return (uint8_t)(CHASSIS_AXIS_LIFT_F + (idx - 4));
    return (uint8_t)(CHASSIS_AXIS_SMALL_L + (idx - 6));
}

static void bench_clear(void)
{
    // 先把标志清掉再发零目标: 若先发零再清 active, 100Hz tick 可能在中间间隙又按旧
    // active/idx 重发一次旧速度, 之后没人再清零 → 电机保持旧速度继续转.
    int idx = s_bench_idx;
    s_bench_active = false;
    s_bench_idx = -1;
    s_bench_rad_s = 0.0f;
    if (idx >= 0 && idx < 8) {
        uint8_t axis = bench_axis_of(idx);
        // 速度模式给 v_des=0; MIT 给 kp=0 kd=0 tff=0 → 输出力矩 0, 不再保持上次速度
        (void)dm_link_set_target_axis(axis, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
}

/* 取消抬升自动回零并原地保持: 任何手动抬升/台架/流程命令打断回零时调用,
 * 避免回零状态机还在后台偷偷输出速度. */
static void lift_home_cancel_hold(void)
{
    if (s_home_state == CH_HOME_IDLE) return;
    // 中途取消回零: 已经离开原零点/尚未建立新零点, 旧坐标不再可信, 需重新 home 或设零
    s_lift_coord_valid = false;
    s_home_state = CH_HOME_IDLE;
    s_home_t = 0.0f;
    s_home_bottom[0] = s_home_bottom[1] = false;
    for (int i = 0; i < 2; i++) {
        s_lift_target[i] = s_lift_turns[i];
        s_lift_target_valid[i] = true;
        s_lift_integral[i] = 0.0f;
    }
}

/* ---- 阶段起点快照(进度差/卡住/超时检测用) ----
 * 在每次进入 FRONT_STEP / LIFTING / LANDING 以及从暂停恢复这三个阶段时调用:
 *   seg_start[]  = 当前圈数, 用于进度 = (当前-起点)/(目标-起点), 归一化到 0..1;
 *   err_ref[]    = 当前 |目标-当前|, 卡住检测以它为参考, 误差再降 0.01 圈才刷新;
 *   stall_t/sat_t = 清零, phase_t 清零, load_diff_t 清零; 避免把上一阶段的计时带进来误触发.
 * ---- */
static void lift_mark_phase_start(void)
{
    for (int i = 0; i < 2; i++) {
        s_lift_seg_start[i] = s_lift_turns[i];
        s_lift_err_ref[i] = fabsf(s_lift_target[i] - s_lift_turns[i]);
        s_lift_stall_t[i] = 0.0f;
        s_sat_t[i] = 0.0f;
    }
    s_stair_phase_t = 0.0f;
    s_load_diff_t = 0.0f;
    s_prog_diff_t = 0.0f;
    s_small_alert_t = 0.0f;
    s_small_cmd_bad_t = 0.0f;
    s_omni_bad_t = 0.0f;
}

static void stair_hold_current(void)
{
    // 抬升目标改为当前位置, 继续伺服保持
    for (int i = 0; i < 2; i++) {
        s_lift_target[i] = s_lift_turns[i];
        s_lift_target_valid[i] = true;
    }
    s_lift_jog_active = false;
    s_lift_integral[0] = 0.0f;
    s_lift_integral[1] = 0.0f;
}

/* 统一的“暂停并保持”实现: 手动 stair pause 和安全保护触发都走这里.
 * 只对进行中的阶段生效; 若已暂停返回 true(保留第一次的原因, 不被后续触发覆盖).
 * 动作:
 *   - 记录暂停前阶段 s_pause_state 和原因 s_pause_reason;
 *   - ADVANCING: 小轮给 v=0、kd=small.kd 主动刹停(注意不是失能, 避免坡上溜车), small_active=false;
 *   - CREEP: 全向轮目标清 0, update_drive 斜坡减速到 0;
 *   - 所有阶段: lift_target=当前圈数并保持伺服(收/放绳都停在原地, 不靠刹车片, 靠电机出力保持);
 *   - 清 jog/integral, 保证 resume 后从静止平滑重新开始.
 * 返回 true 表示确实处于暂停状态(可能是本次触发或之前已暂停). */
static bool stair_do_pause(const char *reason)
{
    if (s_mode != CH_MODE_STAIR) return false;
    if (s_paused) return true;
    if (s_stair_state != CH_STAIR_FRONT_STEP && s_stair_state != CH_STAIR_CREEP &&
        s_stair_state != CH_STAIR_LIFTING && s_stair_state != CH_STAIR_ADVANCING &&
        s_stair_state != CH_STAIR_LANDING &&
        s_stair_state != CH_STAIR_DOWN_LIFT && s_stair_state != CH_STAIR_DOWN_BACK &&
        s_stair_state != CH_STAIR_DOWN_LOWER && s_stair_state != CH_STAIR_DOWN_CREEP &&
        s_stair_state != CH_STAIR_DOWN_RELEASE) {
        return false;
    }
    s_paused = true;
    s_pause_state = s_stair_state;
    snprintf(s_pause_reason, sizeof(s_pause_reason), "%s",
             (reason && *reason) ? reason : "手动");
    if (s_stair_state == CH_STAIR_ADVANCING || s_stair_state == CH_STAIR_DOWN_BACK) {
        // 停小轮, 保持抬升(目标=当前)
        for (int i = 0; i < 2; i++) {
            dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                    0.0f, 0.0f, 0.0f, s_cfg.small_kd, 0.0f);
        }
        s_small_active = false;
    } else if (s_stair_state == CH_STAIR_CREEP || s_stair_state == CH_STAIR_DOWN_CREEP) {
        // 全向轮停车(斜坡到 0), 抬升保持当前(前杆还搭在台阶上)
        s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
    }
    lift_home_cancel_hold();
    stair_hold_current();
    ESP_LOGW(TAG, "台阶流程已暂停(原状态 %s, 原因: %s)",
             stair_state_name(s_pause_state), s_pause_reason);
    return true;
}

/* ============================ 上台阶状态机 ============================
 * 状态迁移总览(正常流程, 每步都可由 stair pause 暂停/stop 中断):
 *
 *   IDLE/DONE --stair start--> FRONT_STEP --前轴到位--> CREEP --计满 creep_time-->
 *   LIFTING --到 H_UP 且稳定 settle_s--> ADVANCING --计满 advance_time 或 confirm-->
 *   LANDING --到 H0--> DONE(抬升/小轮失能, mode=IDLE)
 *
 * 任何阶段: 急停/抬升离线失能故障 → ESTOP; 安全监测触发 → 暂停保持; stop → 停止保持(回 IDLE).
 * FRONT_STEP: 目标[前=H_FSTEP, 后=0], 后轴其实是在 0 做位置伺服保持(不是失能), 防止前杆上台阶时
 *             后组被带动松弛; 此时全向轮在 start 时已给零目标并失能.
 * CREEP:      设 drive_cmd=(creep_vx,0,0) 且 s_drive_enabled=true, 由 update_drive 斜坡输出;
 *             到时把全向轮目标清零并整组失能(悬空互锁), 转入 LIFTING.
 * LIFTING:    目标[前=H_UP[0], 后=H_UP[1]], 两轴同时收绳抬底盘; 到目标后先稳定 settle_s,
 *             再让小轮给速度进入 ADVANCING; 若小轮目标下发失败则直接转 LANDING 落地.
 * ADVANCING:  每 tick 重发小轮速度(让 trim 运行中修改立即生效); 到时 stair_enter_landing().
 * LANDING:    目标[0,0], 两轴同时放绳; 到目标后先失能抬升+小轮, 置 DONE 与 IDLE.
 * 注意: 到位判定 lift_at_target() 要求两个轴 target_valid 且都在 lift.arrive_tol 内.
 * ====================================================================== */
static void stair_enter_landing(const char *why)
{
    s_stair_state = CH_STAIR_LANDING;
    s_small_active = false;
    s_advance_t = 0.0f;
    s_lift_target[0] = 0.0f;
    s_lift_target[1] = 0.0f;
    s_lift_target_valid[0] = true;
    s_lift_target_valid[1] = true;
    s_lift_integral[0] = 0.0f;
    s_lift_integral[1] = 0.0f;
    lift_mark_phase_start();
    for (int i = 0; i < 2; i++) {
        dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + i),
                                0.0f, 0.0f, 0.0f, s_cfg.small_kd, 0.0f);
    }
    small_stop_and_disable();
    ESP_LOGW(TAG, "台阶流程进入 LANDING: %s", why ? why : "");
}

static void stair_reset_to_idle(void)
{
    s_stair_state = CH_STAIR_IDLE;
    s_paused = false;
    s_stair_down = false;
    s_advance_t = 0.0f;
    s_settle_t = 0.0f;
    s_creep_t = 0.0f;
}

/* 抬升自动回零流程(每 tick 推进, 与 update_lift_servo 配合):
 *   SEEK:   两轴低速朝 home_dir 方向走; 单轴“|力矩|>=home_torque 且 |速度|<0.02 圈/s”持续 0.3s
 *           判到底并卸力(v=0,kd=0); 到底时的 raw_turns 记入 home_bottom_raw.
 *   两轴都到底: zero_turns=home_bottom_raw → 当前 turns=0; 反方向抬 home_backoff 圈(释放张力) → BACKOFF.
 *   BACKOFF: 位置伺服到回退目标; 到位后把 zero_turns 更新为当前 raw_turns(回退后位置作为新 0 点),
 *           目标=0 → IDLE, 抬升停在 H0 附近, 后续 stair start 的 H0 检查能直接通过.
 *   超时(home_timeout)或电机离线/故障 → 取消并保持当前圈数, 打印失败原因. */
static void chassis_home_tick(float dt)
{
    if (s_home_state == CH_HOME_IDLE) return;
    if (!s_lift_servo_active || dm_link_is_estopped()) {
        s_home_state = CH_HOME_IDLE;
        s_home_bottom[0] = s_home_bottom[1] = false;
        return;
    }
    s_home_t += dt;
    if (s_home_state == CH_HOME_SEEK) {
        for (int i = 0; i < 2; i++) {
            if (!s_lift_online[i] || s_lift_fault[i]) {
                ESP_LOGE(TAG, "自动回零中止: 第%d个抬升轴离线/故障", i + 1);
                lift_home_cancel_hold();
                return;
            }
        }
        for (int i = 0; i < 2; i++) {
            if (s_home_bottom[i]) continue;
            bool stall = fabsf(s_lift_torque[i]) >= s_cfg.lift_home_torque &&
                         fabsf(s_lift_vel_turns_s[i]) < 0.02f;
            if (stall) {
                s_home_stall_t[i] += dt;
                if (s_home_stall_t[i] >= 0.3f) {
                    s_home_bottom[i] = true;
                    s_home_bottom_raw[i] = s_lift_raw_turns[i];
                    ESP_LOGI(TAG, "%s抬升到底(堵转): 力矩 %.2f N·m, raw %.2f 圈",
                             i == 0 ? "前" : "后", (double)s_lift_torque[i],
                             (double)s_lift_raw_turns[i]);
                }
            } else {
                s_home_stall_t[i] = 0.0f;
            }
        }
        if (s_home_bottom[0] && s_home_bottom[1]) {
            float backoff = s_cfg.lift_home_backoff;
            for (int i = 0; i < 2; i++) {
                s_lift_zero_turns[i] = s_home_bottom_raw[i]; // 先把底端当临时零点
                s_lift_turns[i] = 0.0f;
                s_lift_target[i] = -s_cfg.lift_home_dir * backoff;
                s_lift_target_valid[i] = true;
                s_lift_integral[i] = 0.0f;
            }
            if (backoff < 0.01f) {
                // 不需要回退: 直接把底端作为零点保持
                s_lift_target[0] = s_lift_target[1] = 0.0f;
                s_home_state = CH_HOME_IDLE;
                s_lift_coord_valid = true;
                ESP_LOGI(TAG, "自动回零完成(不回退): 当前底端记为 0 点");
                return;
            }
            lift_mark_phase_start();
            s_home_t = 0.0f;
            s_home_state = CH_HOME_BACKOFF;
            ESP_LOGI(TAG, "自动回零: 两轴到底, 反方向回退 %.2f 圈释放张力", (double)backoff);
            return;
        }
        if (s_home_t >= s_cfg.lift_home_timeout) {
            ESP_LOGE(TAG, "自动回零超时(%.1fs): 未检测到堵转, 保持当前圈数",
                     (double)s_cfg.lift_home_timeout);
            lift_home_cancel_hold();
        }
    } else if (s_home_state == CH_HOME_BACKOFF) {
        if (lift_at_target()) {
            for (int i = 0; i < 2; i++) {
                // 回退后位置作为新的零点: 以后 turns=0 就是“离开机械止挡一点”的安全起点
                s_lift_zero_turns[i] = s_lift_raw_turns[i];
                s_lift_turns[i] = 0.0f;
                s_lift_target[i] = 0.0f;
                s_lift_target_valid[i] = true;
                s_lift_integral[i] = 0.0f;
            }
            s_home_state = CH_HOME_IDLE;
            s_lift_coord_valid = true;
            ESP_LOGI(TAG, "自动回零完成: 回退到位并记为 0 点(前/后已归零)");
        } else if (s_home_t >= s_cfg.lift_home_timeout) {
            ESP_LOGE(TAG, "自动回零回退超时(%.1fs): 保持当前圈数",
                     (double)s_cfg.lift_home_timeout);
            lift_home_cancel_hold();
        }
    }
}

/* ============================ 安全监测 =================================
 * 每 tick 调用一次(100Hz), 只做“监测→告警位→必要时暂停保持”, 不直接改电机目标.
 * 触发原则: 瞬时超限只置告警位; 持续超过消抖时间才暂停(避免 CAN 抖动误停);
 *           暂停后不会自动恢复, 必须人工确认后 stair resume(原阶段继续)或 stop(保持当前高度).
 * 监测项与阈值:
 *   1) 温度: 任一抬升轴 MOS/线圈 >= alarms.lift_temp → 告警; 流程中立即暂停.
 *   2) 力矩饱和: |torque| > lift.load_frac*t_max 持续 0.25s → 告警; LIFTING/LANDING 中暂停.
 *   3) 前后负载差: |tq0-tq1| > alarms.lift_load_diff → 告警; LIFTING/LANDING 持续 0.4s 暂停.
 *      适用场景: 前后重力不同/机械臂重心偏移时, 一侧明显吃力会先报警并停, 不继续硬顶.
 *   4) 进度差: LIFTING/LANDING 中 prog_i=(turns_i-seg_start_i)/(target_i-seg_start_i);
 *      |prog0-prog1| > alarms.progress_diff 且阶段已过 0.3s → 告警, 持续 0.2s 暂停.
 *   5) 卡住: 未到位轴误差连续 lift.stall_timeout 秒没有下降 0.01 圈 → 告警 + 暂停.
 *      FRONT_STEP 只检查前轴; LIFTING/LANDING 两轴都检查.
 *   6) 阶段超时: FRONT_STEP/LIFTING/LANDING 耗时 >= lift.phase_timeout → 告警 + 暂停.
 *   7) 悬空保持: 非 jog 伺服且任一抬升 >0.2 圈时累计 hold_t; >= alarms.hold_timeout 只告警
 *      (CHS hold_t/告警位), 不自动落地, 避免手动示教/调试时被强制放绳.
 * 告警位只在“新出现”时打一条 ESP_LOGW, 避免 100Hz 刷屏.
 * ====================================================================== */
static void chassis_fault_pause(const char *reason)
{
    if (stair_do_pause(reason)) {
        ESP_LOGE(TAG, "安全保护触发: %s; 已暂停并保持当前高度(检查后 chassis stair resume/stop)", reason);
    }
}

static void chassis_safety_monitor(float dt)
{
    uint32_t alarms = 0;
    bool active_stair = (s_mode == CH_MODE_STAIR) && !s_paused;
    bool in_lift_phase = active_stair &&
        (s_stair_state == CH_STAIR_LIFTING || s_stair_state == CH_STAIR_LANDING ||
         s_stair_state == CH_STAIR_DOWN_LIFT || s_stair_state == CH_STAIR_DOWN_LOWER);

    // 1) 抬升温度: 超阈值直接告警; 流程中触发暂停保持
    if (s_lift_temp[0] >= s_cfg.lift_temp_limit ||
        s_lift_temp[1] >= s_cfg.lift_temp_limit) {
        alarms |= CH_ALARM_TEMP;
        if (active_stair) {
            chassis_fault_pause("抬升过温");
            active_stair = false;
            in_lift_phase = false;
        }
    }

    // 2) 单轴力矩饱和 / 3) 前后负载差
    float load_diff = fabsf(s_lift_torque[0] - s_lift_torque[1]);
    if (load_diff > s_cfg.lift_load_diff) alarms |= CH_ALARM_LOAD_DIFF;
    for (int i = 0; i < 2; i++) {
        dm_motor_t m;
        dm_link_get_status_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i), &m);
        bool sat = (m.t_max > 0.0f) &&
                   (fabsf(s_lift_torque[i]) >= s_cfg.lift_load_frac * m.t_max);
        if (sat) {
            s_sat_t[i] += dt;
            if (s_sat_t[i] >= 0.25f) alarms |= CH_ALARM_SAT;
        } else {
            s_sat_t[i] = 0.0f;
        }
    }
    // 力矩饱和在任何活动台阶阶段都触发暂停(含 FRONT_STEP/DOWN_RELEASE 单轴动作段)
    if (active_stair && (alarms & CH_ALARM_SAT)) {
        chassis_fault_pause("单轴力矩饱和");
        active_stair = false;
        in_lift_phase = false;
    }
    if (in_lift_phase) {
        if (load_diff > s_cfg.lift_load_diff) {
            s_load_diff_t += dt;
            if (s_load_diff_t >= 0.4f) {
                chassis_fault_pause("前后负载差过大");
                in_lift_phase = false;
            }
        } else {
            s_load_diff_t = 0.0f;
        }
    }

    // 3b) 小轮保护(仅 ADVANCING / DOWN_BACK 小轮主动出力时):
    //     离线/故障立即告警并暂停; 左右实际速度差(换算 m/s)或单轴等效电流超限持续 0.3s 暂停.
    if (active_stair &&
        (s_stair_state == CH_STAIR_ADVANCING || s_stair_state == CH_STAIR_DOWN_BACK)) {
        bool small_bad = false;
        bool small_fault = false;
        const char *small_reason = "小轮保护触发";
        if (!s_small_cmd_ok) {
            s_small_cmd_bad_t += dt;
            if (s_small_cmd_bad_t >= 0.2f) {
                alarms |= CH_ALARM_SMALL;
                chassis_fault_pause("小轮目标下发失败");
                active_stair = false;
                in_lift_phase = false;
            }
        } else {
            s_small_cmd_bad_t = 0.0f;
        }
        for (int i = 0; i < 2; i++) {
            if (!s_small_online[i] || s_small_fault[i]) {
                small_fault = true;
                small_reason = "小轮离线/故障";
            }
        }
        float diff_mps = fabsf(s_small_vel_rads[0] - s_small_vel_rads[1]) * s_cfg.small_radius;
        float cur0 = fabsf(s_small_torque[0]) / CH_SMALL_TORQUE_PER_A;
        float cur1 = fabsf(s_small_torque[1]) / CH_SMALL_TORQUE_PER_A;
        if (diff_mps > s_cfg.small_diff_warn) {
            small_bad = true;
            small_reason = "小轮左右速度差过大";
        }
        if (cur0 > s_cfg.small_cur_warn || cur1 > s_cfg.small_cur_warn) {
            small_bad = true;
            small_reason = "小轮电流过大";
        }
        if (small_fault) alarms |= CH_ALARM_SMALL;
        if (small_bad) {
            alarms |= CH_ALARM_SMALL;
            s_small_alert_t += dt;
            if (s_small_alert_t >= 0.3f) {
                chassis_fault_pause(small_reason);
                active_stair = false;
                in_lift_phase = false;
            }
        } else if (small_fault) {
            chassis_fault_pause(small_reason);
            active_stair = false;
            in_lift_phase = false;
        } else {
            s_small_alert_t = 0.0f;
        }
    } else {
        s_small_alert_t = 0.0f;
    }

    // 3c) 全向轮阶段(CREEP/DOWN_CREEP)持续检查 4 轮在线/使能/无故障/发送健康/目标提交
    if (active_stair &&
        (s_stair_state == CH_STAIR_CREEP || s_stair_state == CH_STAIR_DOWN_CREEP)) {
        bool omni_ok = s_omni_cmd_ok;
        for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
            if (!(CHASSIS_OMNI_MASK & (1u << axis))) continue;
            dm_motor_t m;
            dm_link_get_status_axis(axis, &m);
            if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err >= 5 ||
                !dm_link_tx_healthy(axis)) {
                omni_ok = false;
            }
        }
        if (!omni_ok) {
            s_omni_bad_t += dt;
            if (s_omni_bad_t >= 0.2f) {
                chassis_fault_pause("全向轮离线/故障/目标下发失败");
                active_stair = false;
                in_lift_phase = false;
            }
        } else {
            s_omni_bad_t = 0.0f;
        }
    } else {
        s_omni_bad_t = 0.0f;
    }

    // 4) 前后进度差 + 5) 抬升卡住 + 6) 阶段超时
    if (active_stair &&
        (s_stair_state == CH_STAIR_FRONT_STEP || s_stair_state == CH_STAIR_LIFTING ||
         s_stair_state == CH_STAIR_LANDING || s_stair_state == CH_STAIR_DOWN_LIFT ||
         s_stair_state == CH_STAIR_DOWN_LOWER || s_stair_state == CH_STAIR_DOWN_RELEASE)) {
        s_stair_phase_t += dt;
        if (s_stair_state == CH_STAIR_LIFTING || s_stair_state == CH_STAIR_LANDING ||
            s_stair_state == CH_STAIR_DOWN_LIFT || s_stair_state == CH_STAIR_DOWN_LOWER) {
            float prog[2];
            bool short_travel = false;
            for (int i = 0; i < 2; i++) {
                float den = s_lift_target[i] - s_lift_seg_start[i];
                if (fabsf(den) < 0.05f) {
                    prog[i] = 0.0f;
                    short_travel = true; // 某轴行程太短, 不做进度差比较(避免误判)
                } else {
                    prog[i] = clampf((s_lift_turns[i] - s_lift_seg_start[i]) / den,
                                     0.0f, 1.0f);
                }
            }
            float pdiff = short_travel ? 0.0f : fabsf(prog[0] - prog[1]);
            if (pdiff > s_cfg.lift_progress_diff) {
                alarms |= CH_ALARM_PROGRESS;
                if (s_stair_phase_t > 0.3f) {
                    s_prog_diff_t += dt;
                    if (s_prog_diff_t >= 0.2f) {
                        chassis_fault_pause("前后抬升进度差过大");
                        active_stair = false;
                    }
                }
            } else {
                s_prog_diff_t = 0.0f;
            }
        }
        // 卡住检测: 未到位且误差长时间不减小
        int i0 = 0, i1 = 1;
        if (s_stair_state == CH_STAIR_FRONT_STEP || s_stair_state == CH_STAIR_DOWN_RELEASE) {
            i1 = 0; // 这两阶段只有前抬升在动, 后轴保持在 0 不用查卡住
        }
        for (int i = i0; i <= i1; i++) {
            if (!s_lift_target_valid[i]) continue;
            float err = fabsf(s_lift_target[i] - s_lift_turns[i]);
            if (err <= s_cfg.lift_arrive_tol) {
                s_lift_err_ref[i] = 0.0f;
                s_lift_stall_t[i] = 0.0f;
                continue;
            }
            if (err < s_lift_err_ref[i] - 0.01f || s_lift_err_ref[i] <= 0.0f) {
                s_lift_err_ref[i] = err;
                s_lift_stall_t[i] = 0.0f;
            } else {
                s_lift_stall_t[i] += dt;
                if (s_lift_stall_t[i] >= s_cfg.lift_stall_timeout) {
                    alarms |= CH_ALARM_STALL;
                    chassis_fault_pause("抬升卡住无进展");
                    active_stair = false;
                    break;
                }
            }
        }
        if (active_stair && s_stair_phase_t >= s_cfg.lift_phase_timeout) {
            alarms |= CH_ALARM_PHASE_TO;
            chassis_fault_pause("阶段超时");
            active_stair = false;
        }
    }

    // 7) 手动/暂停悬空保持超时(仅告警, 不自动落地; 自动回零过程中不计)
    if (s_lift_servo_active && !s_lift_jog_active && s_home_state == CH_HOME_IDLE &&
        (s_lift_turns[0] > 0.2f || s_lift_turns[1] > 0.2f)) {
        s_lift_hold_t += dt;
        if (s_lift_hold_t >= s_cfg.lift_hold_timeout) alarms |= CH_ALARM_HOLD;
    } else {
        s_lift_hold_t = 0.0f;
    }

    uint32_t newly = alarms & ~s_alarm_mask;
    s_alarm_mask = alarms;
    if (newly) {
        ESP_LOGW(TAG, "底盘告警: mask=0x%02lx (温度=%s 保持超时=%s 负载差=%s 进度差=%s "
                 "卡住=%s 阶段超时=%s 小轮=%s 力矩饱和=%s)",
                 (unsigned long)alarms,
                 (alarms & CH_ALARM_TEMP) ? "YES" : "-",
                 (alarms & CH_ALARM_HOLD) ? "YES" : "-",
                 (alarms & CH_ALARM_LOAD_DIFF) ? "YES" : "-",
                 (alarms & CH_ALARM_PROGRESS) ? "YES" : "-",
                 (alarms & CH_ALARM_STALL) ? "YES" : "-",
                 (alarms & CH_ALARM_PHASE_TO) ? "YES" : "-",
                 (alarms & CH_ALARM_SMALL) ? "YES" : "-",
                 (alarms & CH_ALARM_SAT) ? "YES" : "-");
    }
    s_last_printed_alarm = alarms;
}

/* ============================== 主任务 =================================
 * chassis_tick 每 10ms 执行一次, 固定顺序(顺序有依赖, 不要随意调换):
 *   1) chassis_axes_ready: 轴数不够直接返回(没配置底盘轴时什么都不做);
 *   2) update_lift_feedback: 刷新抬升圈数/速度/力矩/温度快照;
 *   3) 急停检测: dm_link 锁存后清空所有 active/目标/告警计时, 等待 estop clear;
 *   4) 行驶失联保护: DRIVE 模式下 drive_cmd 非零且超过 drive.timeout 未刷新 → 清 0;
 *      之后 update_drive 会按 omni.accel 斜坡减速, 不直接断使能, 避免急刹失稳;
 *   5) update_lift_servo: 只要抬升伺服 active 就每 tick 重发 v_des(无论 IDLE/DRIVE/STAIR);
 *   6) 上台阶状态机: 仅 mode==STAIR 且未暂停时推进, 只改目标/标志;
 *   7) update_drive: 全向轮逆解+斜坡输出(FRONT_STEP 时 drive_enabled=false, 不输出);
 *   8) bench 输出: 台架单轴点动目标重发(抬升轴做软限位);
 *   9) chassis_safety_monitor: 安全监测, 可能触发暂停;
 *  10) 抬升到位日志: 每轴到位只打一次日志.
 * 注意: 保护暂停是在本 tick 末尾才置位, 下一 tick 状态机看到 s_paused 就不再推进,
 * 所以同一 tick 内最多只多走一个 10ms 周期, 不会继续大幅运动.
 * ====================================================================== */
static void chassis_tick(float dt)
{
    if (!chassis_axes_ready(NULL, 0)) return;

    update_lift_feedback();
    update_small_feedback();

    // 急停: 只清本模块状态; dm_link 已经断电/锁存, 需 estop clear.
    if (dm_link_is_estopped()) {
        if (s_stair_state != CH_STAIR_ESTOP) {
            ESP_LOGE(TAG, "检测到全轴急停锁存: 底盘停止输出");
        }
        s_stair_state = CH_STAIR_ESTOP;
        s_lift_servo_active = false;
        s_lift_jog_active = false;
        s_drive_enabled = false;
        s_small_active = false;
        s_bench_active = false;
        s_bench_idx = -1;
        s_paused = false;
        s_stair_down = false;
        s_fault_latched = false;
        s_home_state = CH_HOME_IDLE;
        s_home_bottom[0] = s_home_bottom[1] = false;
        s_lift_target_valid[0] = s_lift_target_valid[1] = false;
        s_alarm_mask = 0;
        s_lift_hold_t = 0.0f;
        for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
        return;
    }

    // 行驶失联保护: 超过 drive.timeout 没有新的 chassis drive 指令 → 自动减速停车.
    // 不再要求 s_mode==CH_MODE_DRIVE: lift jog/goto 会把 mode 改成 IDLE 但仍保留行驶输出,
    // 只看"是否真的在驱动且不在台阶流程内部 CREEP"才判断超时.
    if (s_drive_enabled && s_mode != CH_MODE_STAIR && s_cfg.drive_timeout > 0.0f) {
        bool nonzero = fabsf(s_drive_cmd[0]) > 1e-6f || fabsf(s_drive_cmd[1]) > 1e-6f ||
                       fabsf(s_drive_cmd[2]) > 1e-6f;
        int64_t age_us = esp_timer_get_time() - s_drive_last_us;
        if (nonzero && age_us > (int64_t)(s_cfg.drive_timeout * 1e6f)) {
            s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
            if (!s_drive_timeout_warned) {
                ESP_LOGW(TAG, "行驶指令超时(%.2fs 未刷新): 自动减速停车",
                         (double)s_cfg.drive_timeout);
                s_drive_timeout_warned = true;
            }
        }
    }

    // 抬升自动回零状态机(先推进状态/零点, 再让下面的 servo 按新状态输出)
    chassis_home_tick(dt);

    // 抬升伺服(无论在哪个模式, 只要抬升轴由本模块伺服就运行)
    update_lift_servo(dt);

    // 上台阶流程推进(暂停时不推进)
    if (s_mode == CH_MODE_STAIR && !s_paused) {
        switch (s_stair_state) {
        case CH_STAIR_FRONT_STEP:
            // 阶段1: 只有前杆升到 H_FSTEP(后组目标 0 保持不动), 车体仍在全向轮上
            if (lift_at_target()) {
                s_creep_t = 0.0f;
                s_drive_cmd[0] = s_creep_vx;
                s_drive_cmd[1] = 0.0f;
                s_drive_cmd[2] = 0.0f;
                s_drive_enabled = true;
                s_stair_state = CH_STAIR_CREEP;
                ESP_LOGI(TAG, "前杆上台阶到位(H_FSTEP=%.2f 圈): 全向轮前移 %.2fs (vx=%+.2f)",
                         (double)s_h_fstep, (double)s_creep_time, (double)s_creep_vx);
            }
            break;
        case CH_STAIR_CREEP:
            // 阶段2: 全向轮缓慢前移一小段(update_drive 在下面执行斜坡输出)
            // 每 tick 重写目标: 暂停时 pause 会把 drive_cmd 清 0, resume 后下一 tick 这里自动恢复前移
            s_drive_cmd[0] = s_creep_vx;
            s_drive_cmd[1] = 0.0f;
            s_drive_cmd[2] = 0.0f;
            s_drive_enabled = true;
            s_creep_t += dt;
            if (s_creep_t >= s_creep_time) {
                s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
                for (int i = 0; i < 4; i++) dm_link_set_target_axis(
                        (uint8_t)(CHASSIS_AXIS_OMNI_LF + i), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                s_drive_enabled = false;
                char dmsg[96];
                if (!dm_link_disable_mask(CHASSIS_OMNI_MASK, dmsg, sizeof(dmsg))) {
                    chassis_abort_stair_fault("全向轮悬空失能失败");
                    break;
                }
                s_lift_target[0] = s_hup_turns[0];
                s_lift_target[1] = s_hup_turns[1];
                s_lift_target_valid[0] = s_lift_target_valid[1] = true;
                s_lift_integral[0] = s_lift_integral[1] = 0.0f;
                s_settle_t = 0.0f;
                s_stair_state = CH_STAIR_LIFTING;
                lift_mark_phase_start();
                ESP_LOGI(TAG, "全向轮前移到位(%.2fs): 前后电机同时收线抬底盘到 H_UP(前%.2f/后%.2f圈), 全向轮失能",
                         (double)s_creep_t, (double)s_hup_turns[0], (double)s_hup_turns[1]);
            }
            break;
        case CH_STAIR_LIFTING:
            if (lift_at_target()) {
                s_settle_t += dt;
                if (s_settle_t >= s_cfg.lift_settle_s) {
                    s_settle_t = 0.0f;
                    s_advance_t = 0.0f;
                    s_small_cmd_ok = small_set_speed(small_stage_mps(0), small_stage_mps(1));
                    if (!s_small_cmd_ok) {
                        ESP_LOGE(TAG, "小轮速度下发失败, 转 LANDING");
                        stair_enter_landing("小轮目标下发失败");
                    } else {
                        s_stair_state = CH_STAIR_ADVANCING;
                        ESP_LOGI(TAG, "抬升到位并稳定 %.1fs: 小轮使能前进(自动 %.1fs 后落地)",
                                 (double)s_cfg.lift_settle_s, (double)s_advance_time);
                    }
                }
            } else {
                // 离开容差必须重新计时, 防止断续进入容差凑满稳定时间
                s_settle_t = 0.0f;
            }
            break;
        case CH_STAIR_ADVANCING:
            s_advance_t += dt;
            // 保持/更新小轮速度(允许中途改 trim 立即生效); 记录目标提交结果给安全监测
            s_small_cmd_ok = small_set_speed(small_stage_mps(0), small_stage_mps(1));
            if (s_advance_t >= s_advance_time) {
                ESP_LOGI(TAG, "自动前进到位(%.2fs): 停小轮 → 收杆落地",
                         (double)s_advance_t);
                stair_enter_landing("自动前进计时到");
            }
            break;
        case CH_STAIR_LANDING:
            if (lift_at_target()) {
                // 落地完成: 先确认到 0 再失能; 失能未被确认时不能报成功, 进故障锁存
                char msg[160];
                if (!dm_link_disable_mask((uint16_t)(CHASSIS_LIFT_MASK | CHASSIS_SMALL_MASK),
                                          msg, sizeof(msg))) {
                    chassis_abort_stair_fault("落地失能未确认");
                    break;
                }
                s_lift_servo_active = false;
                s_small_active = false;
                s_lift_target_valid[0] = s_lift_target_valid[1] = false;
                s_stair_state = CH_STAIR_DONE;
                s_mode = CH_MODE_IDLE;
                ESP_LOGI(TAG, "落地完成(回 H0), 抬升/小轮已失能, 流程结束");
            }
            break;
        /* ---------------- 下台阶全自动流程(上台阶完全倒序) ---------------- */
        case CH_STAIR_DOWN_LIFT:
            // 下1: 前后同时收绳到 H_UP(把底盘顶起), 到位后让小轮反转
            if (lift_at_target()) {
                s_advance_t = 0.0f;
                s_small_cmd_ok = small_set_speed(-small_stage_mps(0), -small_stage_mps(1));
                if (!s_small_cmd_ok) {
                    chassis_abort_stair_fault("小轮目标下发失败");
                    break;
                }
                s_stair_state = CH_STAIR_DOWN_BACK;
                ESP_LOGI(TAG, "下台阶1到位(H_UP): 小轮反转 %.2fs 把车体从台阶退回",
                         (double)s_advance_time);
            }
            break;
        case CH_STAIR_DOWN_BACK:
            // 下2: 小轮反转计时, 到点停小轮并失能, 前后放到 [前=H_FSTEP, 后=0]
            s_advance_t += dt;
            s_small_cmd_ok = small_set_speed(-small_stage_mps(0), -small_stage_mps(1));
            if (s_advance_t >= s_advance_time) {
                small_stop_and_disable();
                s_lift_target[0] = s_h_fstep;
                s_lift_target[1] = 0.0f;
                s_lift_target_valid[0] = s_lift_target_valid[1] = true;
                s_lift_integral[0] = s_lift_integral[1] = 0.0f;
                s_stair_state = CH_STAIR_DOWN_LOWER;
                lift_mark_phase_start();
                ESP_LOGI(TAG, "小轮后退到位(%.2fs): 前后放绳到 前 H_FSTEP=%.2f / 后 0 圈",
                         (double)s_advance_t, (double)s_h_fstep);
            }
            break;
        case CH_STAIR_DOWN_LOWER:
            // 下3: 前后放绳到 [H_FSTEP, 0], 到位后全向轮以 -creep_vx 后退
            if (lift_at_target()) {
                s_creep_t = 0.0f;
                s_drive_cmd[0] = -s_creep_vx;
                s_drive_cmd[1] = 0.0f;
                s_drive_cmd[2] = 0.0f;
                s_drive_enabled = true;
                s_stair_state = CH_STAIR_DOWN_CREEP;
                ESP_LOGI(TAG, "下台阶3到位(前%.2f/后0): 全向轮后退 %.2fs (vx=%+.2f)",
                         (double)s_h_fstep, (double)s_creep_time, (double)(-s_creep_vx));
            }
            break;
        case CH_STAIR_DOWN_CREEP:
            // 下4: 全向轮后退计时, 到点失能全向轮, 前组单独放到 0
            // 同样每 tick 重写目标, 保证暂停/继续后能恢复后退
            s_drive_cmd[0] = -s_creep_vx;
            s_drive_cmd[1] = 0.0f;
            s_drive_cmd[2] = 0.0f;
            s_drive_enabled = true;
            s_creep_t += dt;
            if (s_creep_t >= s_creep_time) {
                s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
                for (int i = 0; i < 4; i++) dm_link_set_target_axis(
                        (uint8_t)(CHASSIS_AXIS_OMNI_LF + i), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                s_drive_enabled = false;
                char dmsg[96];
                if (!dm_link_disable_mask(CHASSIS_OMNI_MASK, dmsg, sizeof(dmsg))) {
                    chassis_abort_stair_fault("全向轮悬空失能失败");
                    break;
                }
                s_lift_target[0] = 0.0f;
                s_lift_target[1] = 0.0f;
                s_lift_target_valid[0] = s_lift_target_valid[1] = true;
                s_lift_integral[0] = s_lift_integral[1] = 0.0f;
                s_stair_state = CH_STAIR_DOWN_RELEASE;
                lift_mark_phase_start();
                ESP_LOGI(TAG, "全向轮后退到位(%.2fs): 前抬升单独放绳到 0, 前杆离开台阶",
                         (double)s_creep_t);
            }
            break;
        case CH_STAIR_DOWN_RELEASE:
            // 下5: 前抬升回到 0, 落地完成失能
            if (lift_at_target()) {
                char msg[160];
                if (!dm_link_disable_mask((uint16_t)(CHASSIS_LIFT_MASK | CHASSIS_SMALL_MASK),
                                          msg, sizeof(msg))) {
                    chassis_abort_stair_fault("落地失能未确认");
                    break;
                }
                s_lift_servo_active = false;
                s_small_active = false;
                s_lift_target_valid[0] = s_lift_target_valid[1] = false;
                s_stair_state = CH_STAIR_DONE;
                s_mode = CH_MODE_IDLE;
                s_stair_down = false;
                ESP_LOGI(TAG, "下台阶完成(前杆离台阶并回 H0), 抬升/小轮已失能, 流程结束");
            }
            break;
        default:
            break;
        }
    }

    // 全向轮速度斜坡输出
    s_omni_cmd_ok = update_drive(dt);

    // 台架单轴点动保活超时: 超过 bench.timeout 没收到新 bench 指令 → 清零目标
    if (s_bench_active && s_cfg.bench_timeout > 0.0f &&
        (esp_timer_get_time() - s_bench_last_cmd_us) >
            (int64_t)(s_cfg.bench_timeout * 1e6f)) {
        ESP_LOGW(TAG, "台架单轴点动指令超时(%.1fs 未刷新): 清零目标",
                 (double)s_cfg.bench_timeout);
        bench_clear();
    }

    // 单轴台架测试：只给选中的那个电机目标（全向轮速度模式 / 抬升小轮 MIT）
    if (s_bench_active && s_bench_idx >= 0 && s_bench_idx < 8 && !s_paused) {
        int idx = s_bench_idx;
        if (idx < 4) {
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + idx),
                                          0.0f, s_bench_rad_s, 0.0f, 0.0f, 0.0f);
        } else if (idx < 6) {
            int i = idx - 4;
            float v_rad = s_bench_rad_s;
            // 台架点动抬升轴也遵守 [0, max_turns] 软限位
            if ((s_lift_turns[i] <= 0.0f && v_rad < 0.0f) ||
                (s_lift_turns[i] >= s_cfg.lift_max_turns && v_rad > 0.0f)) {
                v_rad = 0.0f;
            }
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + i),
                                          0.0f, v_rad, 0.0f, s_cfg.lift_kd, 0.0f);
        } else {
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + (idx - 6)),
                                          0.0f, s_bench_rad_s, 0.0f, s_cfg.small_kd, 0.0f);
        }
    }

    // 安全监测(温度/饱和/负载差/进度差/卡住/超时/悬空保持)
    chassis_safety_monitor(dt);

    // 抬升到位日志
    for (int i = 0; i < 2; i++) {
        if (s_lift_target_valid[i]) {
            bool at = fabsf(s_lift_turns[i] - s_lift_target[i]) <= s_cfg.lift_arrive_tol;
            if (at && !s_lift_arrived_logged[i]) {
                s_lift_arrived_logged[i] = true;
                ESP_LOGI(TAG, "%s抬升到位: %.2f 圈(目标 %.2f)",
                         i == 0 ? "前" : "后",
                         (double)s_lift_turns[i], (double)s_lift_target[i]);
            } else if (!at) {
                s_lift_arrived_logged[i] = false;
            }
        } else {
            s_lift_arrived_logged[i] = false;
        }
    }
}

/* 底盘任务: vTaskDelayUntil 固定 10ms 周期(100Hz), 优先级 8(低于/接近 dm_link 控制任务).
 * dt 由 esp_timer 实际经过时间算; 首次或异常(dt<=0 / >0.25s)回退 0.01s,
 * 防止任务被长时间阻塞后一次积分/计时跳变过大(如抬升积分/creep 计时).
 * 本任务只调用 dm_link_set_target_axis / get_status_axis 等线程安全接口, 不碰寄存器读写. */
static void chassis_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    int64_t last_us = esp_timer_get_time();
    const TickType_t period = pdMS_TO_TICKS(10);
    for (;;) {
        vTaskDelayUntil(&last_wake, period);
        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_us) / 1e6f;
        last_us = now_us;
        if (dt <= 0.0f || dt > 0.25f) dt = 0.01f;
        chassis_tick(dt);
    }
}

/* 初始化(在 dm_link_start 之后由 main.c 调用):
 *   1) 清运行模式;
 *   2) 读 NVS "cfg" 运行时参数并应用默认的 creep/advance 时长;
 *   3) 读 NVS "hup"/"fstep" 示教值;
 *   4) 创建 100Hz 底盘任务(只创建一次; 重复调用只打日志).
 * 初始化阶段不使能任何电机, 不上报力矩; 所有运动必须由后面命令显式触发. */
void chassis_init(void)
{
    s_mode = CH_MODE_IDLE;
    s_stair_state = CH_STAIR_IDLE;
    s_lift_coord_valid = false;   // 上电不知道抬升在哪, 必须回零/设零后才信任坐标
    s_fault_latched = false;
    chassis_load_cfg();
    chassis_apply_cfg_defaults();
    chassis_load_hup();
    // 给 8 个底盘轴设置各自的实际速度上限(用电机 VMAX), 否则 dm_link 默认 0.5rad/s 全局
    // 安全上限会把正常全向轮速度(>0.75rad/s)误判成超速并失能. 读不到 VMAX 时兜底 30rad/s.
    for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
        if (!(CHASSIS_ALL_MASK & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        float lim = (m.v_max > 0.5f && isfinite(m.v_max)) ? (m.v_max * 0.98f) : 30.0f;
        (void)dm_link_set_axis_spin_limit(axis, lim);
    }
    if (!s_task_started) {
        BaseType_t ok = xTaskCreate(chassis_task, "chassis", 4096, NULL, 8, NULL);
        if (ok == pdPASS) {
            s_task_started = true;
            ESP_LOGI(TAG, "底盘任务已启动(100Hz); 当前配置 %u 轴(需要 >= %d 轴)",
                     (unsigned)dm_link_get_axis_count(), CHASSIS_REQUIRED_AXES);
        } else {
            ESP_LOGE(TAG, "底盘任务创建失败");
        }
    } else {
        ESP_LOGI(TAG, "底盘已初始化: H_UP=%s",
                 s_hup_valid ? "有效" : "未示教");
    }
}

/* ============================ 命令辅助函数 ============================= */
static bool parse_float(const char *s, float *out)
{
    if (!s || !*s) return false;
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) return false;
    *out = v;
    return true;
}

/* 确保 mask 中所有轴都处于“已使能且无故障”: 已全部使能直接返回; 有未使能的轴时只对
 * 这些轴调 dm_link_enable_mask(dm_link 会拒绝已使能轴重复使能). 如果组内一部分使能一部分
 * 没使能且不在上面的分支(比如有故障/离线), dm_link_enable_mask 会给出原因, 原样返回给命令.
 * 注意: 这里不处理“已使能但有 fb_err>=5”的轴, 上层会把 all_enabled 判 false 并尝试 enable,
 * dm_link 会因故障拒绝并报错 —— 宁可拒绝也不自动乱切使能. */
static bool ensure_mask_enabled(uint16_t mask, char *msg, size_t msg_len)
{
    uint8_t n = dm_link_get_axis_count();
    // 1) 先对整个掩码做合法性+健康预检, 不漏掉“已使能但故障”的轴
    if (mask == 0) {
        if (msg && msg_len) snprintf(msg, msg_len, "mask=0");
        return false;
    }
    for (uint8_t axis = 0; axis < DM_LINK_MAX_AXES; axis++) {
        if (!(mask & (1u << axis))) continue;
        if (axis >= n) {
            if (msg && msg_len) snprintf(msg, msg_len, "mask 包含不存在的轴%u(当前%u轴)", (unsigned)axis, (unsigned)n);
            return false;
        }
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online) {
            if (msg && msg_len) snprintf(msg, msg_len, "轴%u 离线(TIMEOUT/未上电)", (unsigned)axis);
            return false;
        }
        if (!m.ranges_ok) {
            if (msg && msg_len) snprintf(msg, msg_len, "轴%u 量程/模式未确认", (unsigned)axis);
            return false;
        }
        if (m.fb_err >= 5) {
            if (msg && msg_len) snprintf(msg, msg_len, "轴%u 故障码 %u", (unsigned)axis, (unsigned)m.fb_err);
            return false;
        }
        if (!dm_link_tx_healthy(axis)) {
            if (msg && msg_len) snprintf(msg, msg_len, "轴%u 控制帧连续发送失败", (unsigned)axis);
            return false;
        }
    }
    // 2) 找出未使能轴; 全部已使能且无故障 → 直接确认返回
    uint16_t enable_needed = 0;
    for (uint8_t axis = 0; axis < n; axis++) {
        if (!(mask & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.enabled) enable_needed |= (uint16_t)(1u << axis);
    }
    if (enable_needed == 0) return true;
    // 3) 只使能未使能的轴, 成功后再逐轴复核(使能+无故障), 失败回滚本次新使能的轴
    if (!dm_link_enable_mask(enable_needed, msg, msg_len)) return false;
    for (uint8_t axis = 0; axis < n; axis++) {
        if (!(enable_needed & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.enabled || m.fb_err >= 5) {
            char dmsg[96];
            (void)dm_link_disable_mask(enable_needed, dmsg, sizeof(dmsg));
            if (msg && msg_len) snprintf(msg, msg_len, "轴%u 使能确认失败(回滚本次使能)", (unsigned)axis);
            return false;
        }
    }
    return true;
}

static void print_lift_status(void)
{
    printf("抬升: 前 %+.2f 圈(目标 %s%.2f) 后 %+.2f 圈(目标 %s%.2f) H_UP=%s\n",
           (double)s_lift_turns[0], s_lift_target_valid[0] ? "" : "-",
           s_lift_target_valid[0] ? (double)s_lift_target[0] : (double)0.0,
           (double)s_lift_turns[1], s_lift_target_valid[1] ? "" : "-",
           s_lift_target_valid[1] ? (double)s_lift_target[1] : (double)0.0,
           s_hup_valid ? "有效" : "未示教");
    if (s_hup_valid) {
        printf("      H_UP: 前 %.2f 圈 / 后 %.2f 圈\n",
               (double)s_hup_turns[0], (double)s_hup_turns[1]);
    }
    if (s_h_fstep_valid) {
        printf("      H_FSTEP: 前 %.2f 圈\n", (double)s_h_fstep);
    } else {
        printf("      H_FSTEP: 未示教\n");
    }
    printf("      伺服=%s jog=%s 小轮=%s\n",
           s_lift_servo_active ? "ON" : "OFF",
           s_lift_jog_active ? "ON" : "OFF",
           s_small_active ? "ON" : "OFF");
}

/* 机器可读状态行(APP 解析用; 逗号分隔 key=value, 新字段只追加, 不改旧 key 含义):
 *   mode=IDLE/DRIVE/STAIR     当前大模式
 *   stair=IDLE/FRONT_STEP/... 上台阶阶段
 *   paused=0/1, reason=...    是否暂停及原因(手动/保护触发; 无则 "-")
 *   drive/small/servo/jog/estop = 0/1 各输出状态
 *   bench=idx, bench_v=rad/s  台架单轴点动编号(-1=无)与速度
 *   alarm=位图(见 CH_ALARM_*)
 *   front/rear=当前圈数; tf/tr=目标是否有效; target_f/target_r=目标圈数
 *   hup=0/1, hup_f/hup_r; fstep=0/1, fstep_v
 *   hold_t=悬空累计秒; t0/t1=抬升温度°C; tq0/tq1=抬升力矩N·m
 * 中文行里的格式可读性调整不影响 APP, 因为 APP 优先解析 CHS.
 * 注意: 行内不出现逗号(原因字符串只含中文/字母), 所以直接按逗号切分安全. */
static void print_chs_line(void)
{
    const char *mode = s_mode == CH_MODE_IDLE ? "IDLE" :
                       (s_mode == CH_MODE_DRIVE ? "DRIVE" : "STAIR");
    printf("CHS,mode=%s,stair=%s,dir=%s,paused=%d,reason=%s,drive=%d,small=%d,estop=%d,"
           "fault=%d,coord=%d,ready=%d,"
           "bench=%d,bench_v=%.3f,servo=%d,jog=%d,home=%d,alarm=%lu,"
           "front=%.3f,rear=%.3f,tf=%d,tr=%d,target_f=%.3f,target_r=%.3f,"
           "hup=%d,hup_f=%.3f,hup_r=%.3f,fstep=%d,fstep_v=%.3f,"
           "hold_t=%.1f,t0=%.1f,t1=%.1f,tq0=%.3f,tq1=%.3f\n",
           mode, stair_state_name(s_stair_state), s_stair_down ? "DOWN" : "UP",
           s_paused ? 1 : 0,
           (s_paused && s_pause_reason[0]) ? s_pause_reason : "-",
           s_drive_enabled ? 1 : 0, s_small_active ? 1 : 0,
           dm_link_is_estopped() ? 1 : 0,
           s_fault_latched ? 1 : 0, s_lift_coord_valid ? 1 : 0,
           (dm_link_get_axis_count() >= CHASSIS_REQUIRED_AXES) ? 1 : 0,
           s_bench_active ? s_bench_idx : -1, (double)s_bench_rad_s,
           s_lift_servo_active ? 1 : 0, s_lift_jog_active ? 1 : 0,
           (int)s_home_state,
           (unsigned long)s_alarm_mask,
           (double)s_lift_turns[0], (double)s_lift_turns[1],
           s_lift_target_valid[0] ? 1 : 0, s_lift_target_valid[1] ? 1 : 0,
           s_lift_target_valid[0] ? (double)s_lift_target[0] : 0.0,
           s_lift_target_valid[1] ? (double)s_lift_target[1] : 0.0,
           s_hup_valid ? 1 : 0, (double)s_hup_turns[0], (double)s_hup_turns[1],
           s_h_fstep_valid ? 1 : 0, (double)s_h_fstep,
           (double)s_lift_hold_t, (double)s_lift_temp[0], (double)s_lift_temp[1],
           (double)s_lift_torque[0], (double)s_lift_torque[1]);
}

static const char *stair_state_name(ch_stair_state_t s)
{
    switch (s) {
    case CH_STAIR_IDLE: return "IDLE";
    case CH_STAIR_FRONT_STEP: return "FRONT_STEP";
    case CH_STAIR_CREEP: return "CREEP";
    case CH_STAIR_LIFTING: return "LIFTING";
    case CH_STAIR_ADVANCING: return "ADVANCING";
    case CH_STAIR_LANDING: return "LANDING";
    case CH_STAIR_DOWN_LIFT: return "DOWN_LIFT";
    case CH_STAIR_DOWN_BACK: return "DOWN_BACK";
    case CH_STAIR_DOWN_LOWER: return "DOWN_LOWER";
    case CH_STAIR_DOWN_CREEP: return "DOWN_CREEP";
    case CH_STAIR_DOWN_RELEASE: return "DOWN_RELEASE";
    case CH_STAIR_DONE: return "DONE";
    case CH_STAIR_ESTOP: return "ESTOP";
    default: return "?";
    }
}

/* 固件侧上台阶前置检查(不能只靠 APP): 在 H0 / 8 轴在线+量程+无故障+发送健康 / 温度正常 */
/* 前置检查逐项说明(和 APP 的爬台阶检查清单基本对应, 但固件侧必须独立再验一遍):
 *   1) 抬升实际在 H0: |turns[0]|、|turns[1]| <= 0.15 圈(防止半空/前杆没放平就起步);
 *   2) 遍历 CHASSIS_ALL_MASK 中的每个轴(mask 按 CHASSIS_ONLY 平移):
 *        online      = 最近 500ms 收到过反馈(否则视为离线/TIMEOUT/未上电);
 *        ranges_ok   = PMAX/VMAX/TMAX/CTRL_MODE 已读回确认(否则 dm_link 拒绝使能);
 *        fb_err < 5  = 无驱动器故障码(>=5 为故障); 0=失能, 1=使能均正常;
 *        dm_link_tx_healthy = ctrl_task 连续发送失败未超限(CAN 发送健康);
 *   3) 抬升温度: 前/后均 < alarms.lift_temp.
 * 返回 false 时 msg 写明第一个失败原因, 由 stair start 打印并拒绝.
 * 注意: 本函数只读状态, 不使能电机; 后面的 ensure_mask_enabled 才真正使能. */
static bool chassis_stair_preflight(char *msg, size_t msg_len)
{
    // 使用 tick 维护的反馈快照, 不在命令任务里再展开反馈(避免与 100Hz 任务重复累计)
    if (!s_lift_coord_valid) {
        snprintf(msg, msg_len,
                 "拒绝: 抬升坐标无效(上电/离线后尚未回零), 先 chassis lift home 或确认在H0后 lift zero");
        return false;
    }
    if (fabsf(s_lift_turns[0]) > 0.15f || fabsf(s_lift_turns[1]) > 0.15f) {
        snprintf(msg, msg_len,
                 "拒绝: 抬升不在 H0(当前 前%+.2f/后%+.2f 圈), 先 chassis lift goto 0 0",
                 (double)s_lift_turns[0], (double)s_lift_turns[1]);
        return false;
    }
    for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
        if (!(CHASSIS_ALL_MASK & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (!m.online) {
            snprintf(msg, msg_len, "拒绝: 轴%u 离线(TIMEOUT/未上电), 检查 CAN/供电/ID",
                     (unsigned)axis);
            return false;
        }
        if (!m.ranges_ok) {
            snprintf(msg, msg_len, "拒绝: 轴%u 量程/控制模式未确认", (unsigned)axis);
            return false;
        }
        if (m.fb_err >= 5) {
            snprintf(msg, msg_len, "拒绝: 轴%u 故障码 %u, 先排查/清故障",
                     (unsigned)axis, (unsigned)m.fb_err);
            return false;
        }
        if (!dm_link_tx_healthy(axis)) {
            snprintf(msg, msg_len, "拒绝: 轴%u 控制帧连续发送失败", (unsigned)axis);
            return false;
        }
    }
    if (s_lift_temp[0] >= s_cfg.lift_temp_limit ||
        s_lift_temp[1] >= s_cfg.lift_temp_limit) {
        snprintf(msg, msg_len, "拒绝: 抬升温过高(前%.0f/后%.0f°C >= %.0f°C)",
                 (double)s_lift_temp[0], (double)s_lift_temp[1],
                 (double)s_cfg.lift_temp_limit);
        return false;
    }
    return true;
}

/* 启动全自动上台阶(新流程):
 *   参数: creep_time(0~10s) / creep_vx(-1~1 归一化) / advance_time(0.1~30s);
 *   校验顺序: 轴数 → 急停 → H_UP/H_FSTEP 是否示教 → 参数范围 → 是否已有流程进行中
 *            → 固件前置检查(在 H0/在线/无故障/发送健康/温度) → 使能全部底盘轴
 *            → 小轮零力矩随动初始化 → 全向轮清零 → 设置 FRONT_STEP 目标.
 *   启动动作: 清 bench; 使能全部底盘轴(失败则按全向轮/抬升/小轮三组分别尝试, 给出具体原因);
 *            小轮先 kd=0 无力矩; 全向轮目标清零并失能; 抬升 servo_active=true,
 *            目标[前=H_FSTEP, 后=0]; mode=STAIR; state=FRONT_STEP; 各类计时/分段清零.
 *   成功返回 0, 拒绝返回 1; 失败路径不会留下半启动的运动输出(只有使能/小轮随动状态). */
/* 启动全自动上台阶/下台阶(down=false 上台阶, true 下台阶倒序流程):
 *   下台阶阶段: DOWN_LIFT(前后收绳到 H_UP) → DOWN_BACK(小轮反转 advance_time) →
 *               DOWN_LOWER(放绳到 前=H_FSTEP/后=0) → DOWN_CREEP(全向轮 -creep_vx 后退) →
 *               DOWN_RELEASE(前抬升单独放到 0) → DONE.
 *   参数校验/前置检查/使能与上台阶共用, 区别只在初始状态和目标. */
static int chassis_stair_start(bool down, float creep_time, float creep_vx, float advance_time)
{
    char msg[192];
    if (!chassis_axes_ready(msg, sizeof(msg))) {
        printf("%s\n", msg);
        return 1;
    }
    if (dm_link_is_estopped()) {
        printf("拒绝: 急停锁存中, 先 estop clear\n");
        return 1;
    }
    if (!s_hup_valid) {
        printf("拒绝: 尚未示教 H_UP(先 chassis lift teach <前圈> <后圈>)\n");
        return 1;
    }
    if (!s_h_fstep_valid) {
        printf("拒绝: 尚未示教 H_FSTEP(先 chassis lift teachfront <前圈>)\n");
        return 1;
    }
    if (!chassis_stair_preflight(msg, sizeof(msg))) {
        printf("%s\n", msg);
        return 1;
    }
    if (creep_time < 0.0f || creep_time > 10.0f) {
        printf("拒绝: 全向轮前移/后退时长必须在 0~10 秒\n");
        return 1;
    }
    if (creep_vx < -1.0f || creep_vx > 1.0f) {
        printf("拒绝: 前移/后退 vx 必须在 -1~1\n");
        return 1;
    }
    if (advance_time < 0.1f || advance_time > 30.0f) {
        printf("拒绝: 小轮自动前进/后退时长必须在 0.1~30 秒\n");
        return 1;
    }
    if (s_mode == CH_MODE_STAIR &&
        s_stair_state != CH_STAIR_IDLE && s_stair_state != CH_STAIR_DONE &&
        s_stair_state != CH_STAIR_ESTOP) {
        printf("拒绝: 已有台阶流程正在进行(%s)\n", stair_state_name(s_stair_state));
        return 1;
    }
    if (s_drive_enabled) {
        printf("拒绝: 全向轮仍在行驶输出, 先 chassis stop 再进入台阶流程\n");
        return 1;
    }
    if (s_lift_jog_active) {
        printf("拒绝: 手动 jog 进行中, 先 chassis lift jog 0 0\n");
        return 1;
    }
    if (s_home_state != CH_HOME_IDLE) {
        printf("拒绝: 抬升自动回零进行中, 先等待完成或 chassis lift home abort\n");
        return 1;
    }
    bench_clear();
    // 阶段1/2 需要全向轮, 因此这里使能全部底盘轴: 全向轮先在 FRONT_STEP 停住,
    // CREEP 才给速度; 小轮目标 0 无力矩自由随动, 到 ADVANCING 才给速度。
    // 统一整组使能: ensure_mask_enabled 会先对全组做健康预检、只使能未使能轴、失败回滚本次新使能轴.
    // 不再逐组回退(之前逐组失败时前面已使能的组没有回滚, 会留下半启动状态).
    if (!ensure_mask_enabled(CHASSIS_ALL_MASK, msg, sizeof(msg))) {
        printf("底盘轴使能失败: %s\n", msg);
        return 1;
    }
    if (!small_enable_and_stop()) {
        // 启动失败回滚: 把本次使能的底盘轴统一失能, 不留半启动状态
        char rmsg[96];
        (void)dm_link_disable_mask(CHASSIS_ALL_MASK, rmsg, sizeof(rmsg));
        s_drive_enabled = false;
        s_lift_servo_active = false;
        s_small_active = false;
        s_lift_target_valid[0] = s_lift_target_valid[1] = false;
        printf("小轮初始化(零力矩随动)失败, 已失能底盘轴回滚: %s\n", rmsg);
        return 1;
    }
    s_fault_latched = false;
    // 全向轮先停止(阶段1车体静止)
    s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
    for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
    for (int i = 0; i < 4; i++) {
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + i),
                                      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    s_drive_enabled = false;
    s_lift_servo_active = true;
    s_lift_jog_active = false;
    s_stair_down = down;
    if (!down) {
        // 上台阶阶段1: 前组到 H_FSTEP, 后组保持 0
        s_lift_target[0] = s_h_fstep;
        s_lift_target[1] = 0.0f;
        s_stair_state = CH_STAIR_FRONT_STEP;
    } else {
        // 下台阶阶段1: 前后同时收绳到 H_UP(把底盘顶起)
        s_lift_target[0] = s_hup_turns[0];
        s_lift_target[1] = s_hup_turns[1];
        s_stair_state = CH_STAIR_DOWN_LIFT;
    }
    s_lift_target_valid[0] = s_lift_target_valid[1] = true;
    s_lift_integral[0] = s_lift_integral[1] = 0.0f;
    s_lift_arrived_logged[0] = s_lift_arrived_logged[1] = false;
    s_mode = CH_MODE_STAIR;
    s_paused = false;
    s_pause_reason[0] = '\0';
    s_advance_time = advance_time;
    s_creep_time = creep_time;
    s_creep_vx = creep_vx;
    s_advance_t = 0.0f;
    s_creep_t = 0.0f;
    s_settle_t = 0.0f;
    lift_mark_phase_start();
    s_prog_diff_t = 0.0f;
    if (!down) {
        ESP_LOGW(TAG, "一键上台阶开始(新流程全自动): 前杆到 H_FSTEP(%.2f) -> 全向轮前移 %.2fs(vx=%+.2f)"
                 " -> 前后同时抬到 H_UP(前%.2f/后%.2f) -> 小轮前进 %.2fs -> 前后同时收杆落地",
                 (double)s_h_fstep, (double)creep_time, (double)creep_vx,
                 (double)s_hup_turns[0], (double)s_hup_turns[1], (double)advance_time);
        printf("已开始全自动上台阶(新流程); 可 chassis stair pause/resume/stop/confirm\n");
    } else {
        ESP_LOGW(TAG, "一键下台阶开始(倒序流程): 前后收绳到 H_UP(%.2f/%.2f) -> 小轮反转 %.2fs"
                 " -> 放绳到 前%.2f/后0 -> 全向轮后退 %.2fs(vx=%+.2f) -> 前组回 0 落地",
                 (double)s_hup_turns[0], (double)s_hup_turns[1], (double)advance_time,
                 (double)s_h_fstep, (double)creep_time, (double)(-creep_vx));
        printf("已开始全自动下台阶(倒序流程); 可 chassis stair pause/resume/stop/confirm\n");
    }
    return 0;
}

/* 恢复前复检: 暂停原因可能仍存在(过温/离线/故障/发送坏/坐标无效), 不满足就继续暂停. */
static bool chassis_resume_ready(char *msg, size_t n)
{
    if (dm_link_is_estopped()) {
        snprintf(msg, n, "急停锁存中");
        return false;
    }
    if (s_lift_temp[0] >= s_cfg.lift_temp_limit || s_lift_temp[1] >= s_cfg.lift_temp_limit) {
        snprintf(msg, n, "抬升温度仍超限(前%.0f/后%.0f°C)", (double)s_lift_temp[0], (double)s_lift_temp[1]);
        return false;
    }
    if (!s_lift_online[0] || !s_lift_online[1] || s_lift_fault[0] || s_lift_fault[1]) {
        snprintf(msg, n, "抬升轴离线/失能/故障未恢复");
        return false;
    }
    if (!s_lift_coord_valid) {
        snprintf(msg, n, "抬升坐标无效(离线后需重新回零/设零)");
        return false;
    }
    ch_stair_state_t st = s_pause_state;
    if (st == CH_STAIR_CREEP || st == CH_STAIR_DOWN_CREEP) {
        for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
            if (!(CHASSIS_OMNI_MASK & (1u << axis))) continue;
            dm_motor_t m;
            dm_link_get_status_axis(axis, &m);
            if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err >= 5 ||
                !dm_link_tx_healthy(axis)) {
                snprintf(msg, n, "全向轮轴%u 离线/未使能/故障/发送异常", (unsigned)axis);
                return false;
            }
        }
    }
    if (st == CH_STAIR_ADVANCING || st == CH_STAIR_DOWN_BACK) {
        for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
            if (!(CHASSIS_SMALL_MASK & (1u << axis))) continue;
            dm_motor_t m;
            dm_link_get_status_axis(axis, &m);
            if (!m.online || !m.ranges_ok || !m.enabled || m.fb_err >= 5 ||
                !dm_link_tx_healthy(axis)) {
                snprintf(msg, n, "小轮轴%u 离线/未使能/故障/发送异常", (unsigned)axis);
                return false;
            }
        }
    }
    return true;
}

static int chassis_stair_pause(bool pause)
{
    if (s_mode != CH_MODE_STAIR) {
        printf("当前不在台阶流程中\n");
        return 1;
    }
    if (pause) {
        if (s_paused) {
            printf("已经处于暂停(%s)\n", s_pause_reason[0] ? s_pause_reason : "手动");
            return 0;
        }
        if (!stair_do_pause("手动")) {
            printf("当前状态 %s 无需暂停\n", stair_state_name(s_stair_state));
            return 0;
        }
        printf("已暂停: 小轮停, 抬升保持当前圈数(原因: %s)\n", s_pause_reason);
        return 0;
    }
    if (!s_paused) {
        printf("当前未暂停\n");
        return 0;
    }
    {
        char rmsg[128];
        if (!chassis_resume_ready(rmsg, sizeof(rmsg))) {
            printf("拒绝恢复(仍保持暂停): %s\n", rmsg);
            return 1;
        }
    }
    s_paused = false;
    s_pause_reason[0] = '\0';
    s_prog_diff_t = 0.0f;
    // 按暂停前的状态恢复目标
    if (s_pause_state == CH_STAIR_FRONT_STEP) {
        s_lift_target[0] = s_h_fstep;
        s_lift_target[1] = 0.0f;
        lift_mark_phase_start();
    } else if (s_pause_state == CH_STAIR_CREEP) {
        // CREEP 状态会在下一 tick 重新写 drive_cmd
    } else if (s_pause_state == CH_STAIR_LIFTING) {
        s_lift_target[0] = s_hup_turns[0];
        s_lift_target[1] = s_hup_turns[1];
        s_settle_t = 0.0f;
        lift_mark_phase_start();
    } else if (s_pause_state == CH_STAIR_ADVANCING) {
        if (!small_set_speed(small_stage_mps(0), small_stage_mps(1))) {
            printf("恢复小轮速度失败\n");
        }
    } else if (s_pause_state == CH_STAIR_LANDING) {
        s_lift_target[0] = 0.0f;
        s_lift_target[1] = 0.0f;
        lift_mark_phase_start();
    } else if (s_pause_state == CH_STAIR_DOWN_LIFT) {
        s_lift_target[0] = s_hup_turns[0];
        s_lift_target[1] = s_hup_turns[1];
        lift_mark_phase_start();
    } else if (s_pause_state == CH_STAIR_DOWN_BACK) {
        if (!small_set_speed(-small_stage_mps(0), -small_stage_mps(1))) {
            printf("恢复小轮反转速度失败\n");
        }
    } else if (s_pause_state == CH_STAIR_DOWN_LOWER) {
        s_lift_target[0] = s_h_fstep;
        s_lift_target[1] = 0.0f;
        lift_mark_phase_start();
    } else if (s_pause_state == CH_STAIR_DOWN_CREEP) {
        // DOWN_CREEP 每 tick 会重写 drive_cmd(-creep_vx)
    } else if (s_pause_state == CH_STAIR_DOWN_RELEASE) {
        s_lift_target[0] = 0.0f;
        s_lift_target[1] = 0.0f;
        lift_mark_phase_start();
    }
    s_lift_integral[0] = s_lift_integral[1] = 0.0f;
    ESP_LOGW(TAG, "台阶流程继续(%s)", stair_state_name(s_pause_state));
    printf("已继续\n");
    return 0;
}

static int chassis_stair_stop(void)
{
    if (s_mode != CH_MODE_STAIR) {
        printf("当前不在台阶流程中\n");
        return 0;
    }
    // 先置 paused 挡住 100Hz 任务继续推进阶段, 再清理输出; 最后才真正复位状态.
    s_paused = true;
    s_pause_reason[0] = '\0';
    s_prog_diff_t = 0.0f;
    // 停全向轮/小轮, 抬升保持当前位置
    s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
    for (int i = 0; i < 4; i++) {
        (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + i),
                                      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    s_drive_enabled = false;
    {
        char dmsg[96];
        if (dm_link_get_axis_count() >= CHASSIS_REQUIRED_AXES) {
            (void)dm_link_disable_mask(CHASSIS_OMNI_MASK, dmsg, sizeof(dmsg));
        }
    }
    small_stop_and_disable();
    // 使用 tick 快照, 不在此处并发展开反馈
    s_lift_target[0] = s_lift_turns[0];
    s_lift_target[1] = s_lift_turns[1];
    s_lift_target_valid[0] = s_lift_target_valid[1] = true;
    s_lift_integral[0] = s_lift_integral[1] = 0.0f;
    s_lift_jog_active = false;
    stair_reset_to_idle();
    s_mode = CH_MODE_IDLE;
    ESP_LOGW(TAG, "台阶流程已停止: 小轮停/失能, 抬升保持当前高度");
    printf("已停止: 抬升保持当前高度(回 H0: chassis lift goto 0 0)\n");
    return 0;
}

/* 上电静态自检(不使能、不运动): 检查 8 台电机在线/量程/故障/发送健康/温度/急停/H0/示教值,
 * 输出一行机器可读结果 CHK,ok=... 给 APP 解析并写入日志/报告; 需要动态验证转动请用 bench/台架自测.
 * 返回 0 表示静态检查全部通过(注意: 不代表 H_UP/H_FSTEP 已示教, 那两项单独列出). */
static int chassis_selftest(void)
{
    char msg[192];
    if (!chassis_axes_ready(msg, sizeof(msg))) {
        printf("CHK,ok=0,reason=axes\n%s\n", msg);
        return 1;
    }
    // 使用 tick 刷新好的快照(不在 console 任务里并发展开反馈)
    int online = 0, ranges = 0, faults = 0, tx_bad = 0;
    for (uint8_t axis = 0; axis < dm_link_get_axis_count(); axis++) {
        if (!(CHASSIS_ALL_MASK & (1u << axis))) continue;
        dm_motor_t m;
        dm_link_get_status_axis(axis, &m);
        if (m.online) online++;
        if (m.ranges_ok) ranges++;
        if (m.fb_err >= 5) faults++;
        if (!dm_link_tx_healthy(axis)) tx_bad++;
    }
    bool temp_ok = s_lift_temp[0] < s_cfg.lift_temp_limit &&
                   s_lift_temp[1] < s_cfg.lift_temp_limit;
    bool estop_ok = !dm_link_is_estopped();
    bool h0_ok = fabsf(s_lift_turns[0]) <= 0.15f && fabsf(s_lift_turns[1]) <= 0.15f;
    bool ok = (online == 8) && (ranges == 8) && (faults == 0) && (tx_bad == 0) &&
              temp_ok && estop_ok;
    printf("CHK,ok=%d,online=%d/8,ranges=%d/8,faults=%d,tx_bad=%d,temp=%d,estop=%d,"
           "h0=%d,hup=%d,fstep=%d,hup_f=%.2f,hup_r=%.2f,fstep_v=%.2f,t0=%.0f,t1=%.0f\n",
           ok ? 1 : 0, online, ranges, faults, tx_bad, temp_ok ? 1 : 0,
           estop_ok ? 1 : 0, h0_ok ? 1 : 0, s_hup_valid ? 1 : 0,
           s_h_fstep_valid ? 1 : 0, (double)s_hup_turns[0], (double)s_hup_turns[1],
           (double)s_h_fstep, (double)s_lift_temp[0], (double)s_lift_temp[1]);
    return ok ? 0 : 1;
}

static void print_help(void)
{
    printf("用法: chassis <子命令>\n"
           "  status                         查看底盘状态\n"
#if CHASSIS_ONLY
           "  enable | disable               使能/失能底盘 8 轴 (0~7)\n"
#else
           "  enable | disable               使能/失能底盘 8 轴 (4~11)\n"
#endif
           "  drive <vx> <vy> <w>            全向轮车体矢量(归一化 -1..1; 0 0 0 停车)\n"
           "  stop                           停止底盘输出(全向轮零速, 抬升保持)\n"
           "  lift jog <f> <r>               手动收放(圈/秒, 正=收绳抬升; 0 0 松开)\n"
           "  lift goto <f> <r>              抬升到目标圈数(相对零点)\n"
           "  lift trim <front|rear> <d>     抬升单侧微调(圈)\n"
           "  lift teach <f> <r>             示教 H_UP(前后抬底盘圈数, 存 NVS)\n"
           "  lift teachfront <f>            示教 H_FSTEP(阶段1前杆上台阶圈数, 存 NVS)\n"
           "  lift zero                      设当前为抬升零点\n"
           "  lift home [abort]              自动回零(低速到底堵转判零→回退 home_backoff 圈)\n"
           "  lift status                    查看抬升状态\n"
           "  trim <left> <right>            小轮微调(m/s)\n"
           "  bench <motor 0..7> <rad_s>    单轴台架点动(-1 0 停止; 台架空载)\n"
           "  selftest                       上电静态自检(不使能/不运动; 输出 CHK 行)\n"
           "  cfg [list]                     查看运行时可配参数(CFG,key,value)\n"
           "  cfg set <key> <value>          改参数(如 omni.max_vx 0.5 / omni.dir 1,1,-1,1)\n"
           "  cfg save | reset [save]        保存 NVS / 恢复默认(可选保存)\n"
           "  stair start <creep_s> <creep_vx> <advance_s>  全自动上台阶新流程\n"
           "  stair down <creep_s> <creep_vx> <advance_s>   全自动下台阶(上台阶流程倒序)\n"
           "  stair pause|resume|stop|confirm 暂停/继续/停止保持/立即落地\n"
           "  help                           本帮助\n");
}

/* ================================ 命令入口 =============================
 * 控制台命令由 console_cmds.c 注册为 `chassis <sub> ...`, 在 console 任务上下文中执行
 * (非中断, 可调 dm_link 阻塞接口). 代码组织:
 *   - 先处理只读命令 status/help/cfg list(不需要底盘轴就绪/不受机械臂互斥限制);
 *   - 再检查轴数就绪、机械臂组目标是否占用(arm_busy 时拒绝所有运动命令);
 *   - enable/disable/stop/bench/drive/trim/lift/stair/cfg 各分支只修改状态和目标,
 *     实际电机输出由 chassis_tick 下个周期生效;
 *   - 所有命令失败路径都打印中文原因并 return, 不返回 C 错误码(给串口人看).
 * 典型安全互锁:
 *   - STAIR 进行中: 拒绝 drive/lift jog/goto/trim/bench/stair start;
 *   - cfg set/save/reset: 任何输出(STAIR/DRIVE/抬升伺服/bench)进行中都拒绝;
 *   - 急停锁存: dm_link 拒绝所有使能/目标, 本模块 tick 清输出.
 * ====================================================================== */
void chassis_console(int argc, char **argv)
{
    if (argc < 2) {
        print_help();
        return;
    }
    const char *sub = argv[1];
    char msg[192];

    // 机械臂组目标活动时拒绝底盘运动命令, 避免互相打架(只认正在活动的组目标)
    bool arm_busy = dm_link_get_group_mask() != 0 ||
                    dm_link_get_group_state() == DM_GROUP_RUNNING;
    // 只读命令不受机械臂组目标占用限制; lift 只有查看状态(无参数/status)算只读,
    // lift jog/goto/trim/zero/teach/teachfront 是运动/配置类, 必须参与 arm_busy 互斥.
    bool lift_only_status = (strcmp(sub, "lift") == 0) &&
                            (argc < 3 || strcmp(argv[2], "status") == 0);
    bool is_status = (strcmp(sub, "status") == 0 || strcmp(sub, "help") == 0 ||
                      lift_only_status || strcmp(sub, "cfg") == 0 ||
                      strcmp(sub, "selftest") == 0);

    // cfg list 只读本地配置, 不依赖底盘轴数/在线, 必须放在轴数检查之前
    if (strcmp(sub, "cfg") == 0 && (argc < 3 || strcmp(argv[2], "list") == 0)) {
        chassis_print_cfg();
        return;
    }
    if (strcmp(sub, "status") == 0) {
        if (!chassis_axes_ready(msg, sizeof(msg))) {
            printf("%s\n", msg);
            print_chs_line();   // 缺轴也输出机器可读状态(ready=0), 方便 APP 显示原因
            return;
        }
        const char *mode = s_mode == CH_MODE_IDLE ? "IDLE" :
                           (s_mode == CH_MODE_DRIVE ? "DRIVE" : "STAIR");
        printf("底盘: 模式=%s 台阶=%s%s 全向轮=%s 小轮=%s 急停=%s\n",
               mode, stair_state_name(s_stair_state),
               s_paused ? "(暂停)" : "", s_drive_enabled ? "ON" : "OFF",
               s_small_active ? "ON" : "OFF",
               dm_link_is_estopped() ? "锁存" : "正常");
        printf("  drive cmd: vx=%+.2f vy=%+.2f w=%+.2f | 轮速(rad/s): %.2f %.2f %.2f %.2f\n",
               (double)s_drive_cmd[0], (double)s_drive_cmd[1], (double)s_drive_cmd[2],
               (double)(s_wheel_cmd_mps[0] / s_cfg.omni_radius * s_cfg.omni_dir[0]),
               (double)(s_wheel_cmd_mps[1] / s_cfg.omni_radius * s_cfg.omni_dir[1]),
               (double)(s_wheel_cmd_mps[2] / s_cfg.omni_radius * s_cfg.omni_dir[2]),
               (double)(s_wheel_cmd_mps[3] / s_cfg.omni_radius * s_cfg.omni_dir[3]));
        printf("  小轮: trim L%+.3f R%+.3f m/s | 自动前进 %.2fs (已 %.2fs)\n",
               (double)s_small_trim[0], (double)s_small_trim[1],
               (double)s_advance_time, (double)s_advance_t);
        if (s_paused) {
            printf("  暂停原因: %s\n", s_pause_reason[0] ? s_pause_reason : "-");
        }
        print_lift_status();
        print_chs_line();
        return;
    }
    if (strcmp(sub, "help") == 0) {
        print_help();
        return;
    }
    if (!chassis_axes_ready(msg, sizeof(msg))) {
        printf("%s\n", msg);
        return;
    }
    if (arm_busy && !is_status) {
        printf("拒绝: 机械臂运动/组目标活动中; 先 all stop 或 arm 失能\n");
        return;
    }

    /* cfg: 运行时参数查看/修改/保存. list 只读随时可用; set/save/reset 要求底盘无输出,
     * 防止在运动/伺服中改 kp/限幅/半径导致输出突变.
     * omni.dir 特殊处理为 4 个逗号分隔 ±1; 其它 key 走 cfg_set_float 的数值映射表,
     * 修改后统一 sanitize+apply defaults, 再读回打印实际生效值(经过钳位后的值). */
    if (strcmp(sub, "selftest") == 0) {
        (void)chassis_selftest();
        return;
    }
    if (strcmp(sub, "cfg") == 0) {
        if (argc < 3 || strcmp(argv[2], "list") == 0) {
            chassis_print_cfg();
            return;
        }
        const char *op = argv[2];
        // 参数修改忙碌判定: 台阶流程/驱动/台架/回零/手动jog/抬升确实在运动或悬空保持时拒绝;
        // 抬升伺服只是停在 H0(圈数≈0、目标≈当前)保持时允许改参数(否则示教/回H0后永远无法保存参数).
        bool lift_moving_or_lifted = s_lift_jog_active || (s_home_state != CH_HOME_IDLE) ||
            (s_lift_servo_active && (
                fabsf(s_lift_turns[0]) > 0.2f || fabsf(s_lift_turns[1]) > 0.2f ||
                (s_lift_target_valid[0] &&
                 fabsf(s_lift_target[0] - s_lift_turns[0]) > 0.05f) ||
                (s_lift_target_valid[1] &&
                 fabsf(s_lift_target[1] - s_lift_turns[1]) > 0.05f)));
        bool busy = (s_mode == CH_MODE_STAIR) || s_paused || s_drive_enabled ||
                    s_bench_active || lift_moving_or_lifted;
        if (strcmp(op, "set") == 0) {
            if (argc != 5) {
                printf("用法: chassis cfg set <key> <value>（omni.dir 用 1,1,-1,1；list 查看 key）\n");
                return;
            }
            if (busy) {
                printf("拒绝: 底盘输出进行中, 先 chassis stop / stair stop\n");
                return;
            }
            if (strcmp(argv[3], "omni.dir") == 0) {
                const char *p = argv[4];
                float d[4];
                bool ok = true;
                for (int i = 0; i < 4; i++) {
                    char *end = NULL;
                    d[i] = strtof(p, &end);
                    if (end == p || !isfinite(d[i])) { ok = false; break; }
                    if (i < 3) {
                        if (*end != ',') { ok = false; break; }
                        p = end + 1;
                    } else if (*end != '\0') {
                        ok = false;
                    }
                }
                if (!ok) {
                    printf("参数非法: omni.dir 需要 4 个逗号分隔的 ±1, 例如 1,1,-1,1\n");
                    return;
                }
                for (int i = 0; i < 4; i++) s_cfg.omni_dir[i] = d[i];
                chassis_cfg_sanitize();
                printf("CFG,omni.dir,%.0f,%.0f,%.0f,%.0f\n",
                       (double)s_cfg.omni_dir[0], (double)s_cfg.omni_dir[1],
                       (double)s_cfg.omni_dir[2], (double)s_cfg.omni_dir[3]);
                return;
            }
            float v;
            if (!parse_float(argv[4], &v)) {
                printf("参数非法: value 必须为有限数字\n");
                return;
            }
            if (!cfg_set_float(argv[3], v)) {
                printf("未知参数: %s（用 chassis cfg list 查看可配 key）\n", argv[3]);
                return;
            }
            chassis_cfg_sanitize();
            chassis_apply_cfg_defaults();
            // 下调 lift.max_turns 后重新验证示教值, 超出软限位的示教自动作废
            if (s_hup_valid && (s_hup_turns[0] > s_cfg.lift_max_turns ||
                                s_hup_turns[1] > s_cfg.lift_max_turns)) {
                s_hup_valid = false;
                printf("提示: H_UP 超出新的 lift.max_turns=%.2f, 已作废, 请重新示教\n",
                       (double)s_cfg.lift_max_turns);
            }
            if (s_h_fstep_valid && s_h_fstep > s_cfg.lift_max_turns) {
                s_h_fstep_valid = false;
                printf("提示: H_FSTEP 超出新的 lift.max_turns=%.2f, 已作废, 请重新示教\n",
                       (double)s_cfg.lift_max_turns);
            }
            float got = 0.0f;
            (void)cfg_get_float(argv[3], &got);
            printf("CFG,%s,%.4f（已生效；chassis cfg save 保存 NVS）\n", argv[3], (double)got);
            return;
        }
        if (strcmp(op, "save") == 0) {
            if (busy) {
                printf("拒绝: 底盘输出进行中, 先 chassis stop / stair stop\n");
                return;
            }
            chassis_save_cfg(true);
            return;
        }
        if (strcmp(op, "reset") == 0) {
            if (busy) {
                printf("拒绝: 底盘输出进行中, 先 chassis stop / stair stop\n");
                return;
            }
            chassis_reset_defaults();
            chassis_apply_cfg_defaults();
            printf("底盘参数已恢复默认\n");
            if (argc >= 4 && strcmp(argv[3], "save") == 0) chassis_save_cfg(true);
            return;
        }
        printf("未知 cfg 子命令: %s（list / set / save / reset）\n", op);
        return;
    }
    if (strcmp(sub, "enable") == 0) {
        if (s_mode == CH_MODE_STAIR || s_paused) {
            printf("拒绝: 台阶流程进行中(含暂停保持), 不能重新使能底盘轴\n");
            return;
        }
        if (dm_link_enable_mask(CHASSIS_ALL_MASK, msg, sizeof(msg))) {
            printf("%s\n", msg);
        } else {
            printf("%s\n", msg);
        }
        return;
    }
    if (strcmp(sub, "disable") == 0) {
        bench_clear();
        s_home_state = CH_HOME_IDLE;
        s_home_bottom[0] = s_home_bottom[1] = false;
        s_drive_enabled = false;
        s_lift_servo_active = false;
        s_lift_jog_active = false;
        s_lift_target_valid[0] = s_lift_target_valid[1] = false;
        s_small_active = false;
        if (s_mode == CH_MODE_STAIR) {
            s_mode = CH_MODE_IDLE;
            s_stair_state = CH_STAIR_IDLE;
            s_paused = false;
        }
        // disable 是所有底盘输出的总复位: 同时清掉故障锁存/下台阶标志/暂停原因, 让后续 enable 从干净状态开始
        s_stair_down = false;
        s_fault_latched = false;
        s_pause_reason[0] = '\0';
        s_home_state = CH_HOME_IDLE;
        for (int i = 0; i < 3; i++) s_drive_cmd[i] = 0.0f;
        for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
        bool ok = dm_link_disable_mask(CHASSIS_ALL_MASK, msg, sizeof(msg));
        printf("%s\n", msg);
        (void)ok;
        return;
    }
    if (strcmp(sub, "stop") == 0) {
        bench_clear();
        // 台阶流程必须优先处理: 之前先按 s_drive_enabled 把 mode 改 IDLE 会跳过 stair_stop,
        // 留下 CREEP 阶段与小轮/全向轮状态不一致.
        if (s_mode == CH_MODE_STAIR) {
            (void)chassis_stair_stop();
            return;
        }
        for (int i = 0; i < 3; i++) s_drive_cmd[i] = 0.0f;
        for (int i = 0; i < 4; i++) s_wheel_cmd_mps[i] = 0.0f;
        bool was_drive = s_drive_enabled || s_mode == CH_MODE_DRIVE;
        for (int i = 0; i < 4; i++) {
            (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + i),
                                          0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
        if (was_drive && dm_link_get_axis_count() >= CHASSIS_REQUIRED_AXES) {
            char dmsg[96];
            (void)dm_link_disable_mask(CHASSIS_OMNI_MASK, dmsg, sizeof(dmsg));
        }
        s_drive_enabled = false;
        if (was_drive) s_mode = CH_MODE_IDLE;
        // 抬升保持当前(如果在自动回零也一并取消, 原地保持, 并清积分防止继续输出速度)
        lift_home_cancel_hold();
        if (s_lift_servo_active) {
            s_lift_jog_active = false;
            s_lift_target[0] = s_lift_turns[0];
            s_lift_target[1] = s_lift_turns[1];
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
            s_lift_integral[0] = s_lift_integral[1] = 0.0f;
        }
        printf("底盘已停止: 全向轮零速并失能, 抬升保持当前\n");
        return;
    }
    /* bench: 单轴台架点动(APP 标定/台架自测用), idx 0..7 按 APP 底盘电机编号.
     *   停止: `bench -1 0` 或任意 axis 且 |rad|<1e-4 → bench_clear() 发零目标并清状态;
     *   启动: 拒绝 STAIR 中; |rad|<=12 rad/s; 先 bench_clear 清上一台, 停掉 drive/抬升/小轮
     *         输出, 只对目标轴 ensure_mask_enabled(单轴), 再置 active; 实际目标在 tick 重发.
     *   抬升轴(4/5)在 tick 中按 s_lift_turns 做 [0,max] 软限位; 小轮(6/7)给 MIT kd=small.kd,
     *   全向轮(0-3)走速度模式 v_des. 台架测试请先架空/卸载. */
    if (strcmp(sub, "bench") == 0) {
        long idx = -1;
        float rad = 0.0f;
        char *endp = NULL;
        if (argc != 4) {
            printf("用法: chassis bench <motor 0..7> <rad_s>（-1 0 停止；单轴小速度台架空载）\n");
            return;
        }
        idx = strtol(argv[2], &endp, 10);
        if (endp == argv[2] || *endp != '\0' || idx < -1 || idx > 7 ||
            !parse_float(argv[3], &rad) || !isfinite(rad)) {
            printf("参数非法: motor 0..7 或 -1, rad_s 必须有限\n");
            return;
        }
        if (s_mode == CH_MODE_STAIR) {
            printf("拒绝: 台阶流程进行中，先 chassis stair stop\n");
            return;
        }
        if (s_home_state != CH_HOME_IDLE) {
            printf("拒绝: 抬升自动回零进行中，先 chassis lift home abort 或 chassis stop\n");
            return;
        }
        if (idx < 0 || fabsf(rad) < 1e-4f) {
            bench_clear();
            printf("单轴台架点动已停止(目标已清零)\n");
            return;
        }
        if (fabsf(rad) > 12.0f) {
            printf("拒绝: 单轴点动 |rad_s| 不能超过 12.0\n");
            return;
        }
        // 同轴保活/调速度: APP 每 0.3s 会重发 bench 同一轴; 这里只刷新速度和时间戳,
        // 绝不能走下面的 bench_clear() → 否则每 0.3s 给当前轴发一次零目标造成顿挫.
        if (s_bench_active && s_bench_idx == (int)idx) {
            s_bench_rad_s = rad;
            s_bench_last_cmd_us = esp_timer_get_time();
            return;
        }
        // 抬升悬空时禁止切台架测试(切到 bench 会把抬升伺服输出清 0, 负载会掉下来)
        if ((s_lift_servo_active || s_lift_jog_active) &&
            (fabsf(s_lift_turns[0]) > 0.2f || fabsf(s_lift_turns[1]) > 0.2f)) {
            printf("拒绝: 抬升处于悬空保持(前%+.2f/后%+.2f 圈), 先回 H0 再台架测试\n",
                   (double)s_lift_turns[0], (double)s_lift_turns[1]);
            return;
        }
        // 先把上一台台架目标清零, 再把仍可能残留的旧输出全部显式撤销:
        // 之前 drive 的全向轮/抬升伺服/小轮目标在 dm_link 里还会继续被重发,
        // 只清本地标志会让旧轴继续跑. 这里逐组发零目标并停掉状态.
        bench_clear();
        bool had_drive = s_drive_enabled ||
                         fabsf(s_drive_cmd[0]) > 1e-6f || fabsf(s_drive_cmd[1]) > 1e-6f ||
                         fabsf(s_drive_cmd[2]) > 1e-6f;
        s_drive_enabled = false;
        for (int k = 0; k < 3; k++) s_drive_cmd[k] = 0.0f;
        for (int k = 0; k < 4; k++) s_wheel_cmd_mps[k] = 0.0f;
        if (had_drive) {
            for (int k = 0; k < 4; k++) {
                (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_OMNI_LF + k),
                                              0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
        }
        lift_home_cancel_hold();
        s_home_state = CH_HOME_IDLE;
        s_home_bottom[0] = s_home_bottom[1] = false;
        if (s_lift_servo_active || s_lift_jog_active) {
            for (int k = 0; k < 2; k++) {
                (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_LIFT_F + k),
                                              0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
        }
        s_lift_servo_active = false;
        s_lift_jog_active = false;
        s_lift_target_valid[0] = s_lift_target_valid[1] = false;
        if (s_small_active) {
            small_stop_and_disable();
        } else {
            for (int k = 0; k < 2; k++) {
                (void)dm_link_set_target_axis((uint8_t)(CHASSIS_AXIS_SMALL_L + k),
                                              0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
        }
        s_small_active = false;
        uint8_t axis;
        uint16_t mask;
        if (idx < 4) {
            axis = (uint8_t)(CHASSIS_AXIS_OMNI_LF + idx);
        } else if (idx < 6) {
            axis = (uint8_t)(CHASSIS_AXIS_LIFT_F + (idx - 4));
        } else {
            axis = (uint8_t)(CHASSIS_AXIS_SMALL_L + (idx - 6));
        }
        mask = (uint16_t)(1u << axis);
        if (!ensure_mask_enabled(mask, msg, sizeof(msg))) {
            printf("单轴使能失败: %s\n", msg);
            return;
        }
        s_bench_idx = (int)idx;
        s_bench_rad_s = rad;
        s_bench_active = true;
        s_bench_last_cmd_us = esp_timer_get_time();
        s_mode = CH_MODE_IDLE;
        printf("单轴台架点动: 电机%ld (轴%u) v_des=%+.2f rad/s(超时 %.1fs 自动停)；停止用 chassis bench -1 0\n",
               idx, (unsigned)axis, (double)rad, (double)s_cfg.bench_timeout);
        return;
    }
    /* drive: 全向轮行驶矢量(归一化 -1..1). 拒绝 STAIR 中(悬空互锁); 清 bench; 记录时间戳
     * s_drive_last_us 给失联保护(超过 drive.timeout 没新 drive 自动停车); 首次使能全向轮组;
     * mode=DRIVE. 输出目标不在此直接发, 由 update_drive 斜坡产生. 0 0 0 也会使能并斜坡到 0. */
    if (strcmp(sub, "drive") == 0) {
        float dv[3];
        if (argc != 5 ||
            !parse_float(argv[2], &dv[0]) ||
            !parse_float(argv[3], &dv[1]) ||
            !parse_float(argv[4], &dv[2])) {
            printf("用法: chassis drive <vx> <vy> <w>(归一化 -1..1)\n");
            return;
        }
        if (s_mode == CH_MODE_STAIR) {
            printf("拒绝: 台阶流程进行中(全向轮悬空互锁)\n");
            return;
        }
        if (s_home_state != CH_HOME_IDLE) {
            printf("拒绝: 抬升自动回零进行中，先 chassis lift home abort 或 chassis stop\n");
            return;
        }
        // 抬升悬空/流程停止后保持高度时, 禁止全向轮驱动(悬空互锁)
        if ((s_lift_servo_active || s_lift_jog_active) &&
            (fabsf(s_lift_turns[0]) > 0.2f || fabsf(s_lift_turns[1]) > 0.2f)) {
            printf("拒绝: 抬升未回 H0(前%+.2f/后%+.2f 圈悬空保持), 先 lift goto 0 0\n",
                   (double)s_lift_turns[0], (double)s_lift_turns[1]);
            return;
        }
        bench_clear();
        s_drive_cmd[0] = clampf(dv[0], -1.0f, 1.0f);
        s_drive_cmd[1] = clampf(dv[1], -1.0f, 1.0f);
        s_drive_cmd[2] = clampf(dv[2], -1.0f, 1.0f);
        if (!s_drive_enabled) {
            if (!ensure_mask_enabled(CHASSIS_OMNI_MASK, msg, sizeof(msg))) {
                printf("全向轮使能失败: %s\n", msg);
                s_drive_cmd[0] = s_drive_cmd[1] = s_drive_cmd[2] = 0.0f;
                return;
            }
            s_drive_enabled = true;
        }
        // 运动提交成功后再记录保活时间(避免使能阻塞耗时导致刚使能就判超时)
        s_drive_last_us = esp_timer_get_time();
        s_drive_timeout_warned = false;
        s_mode = CH_MODE_DRIVE;
        printf("全向轮矢量已设置: vx=%+.2f vy=%+.2f w=%+.2f\n",
               (double)s_drive_cmd[0], (double)s_drive_cmd[1], (double)s_drive_cmd[2]);
        return;
    }
    if (strcmp(sub, "trim") == 0) {
        float tl = 0.0f, tr = 0.0f;
        if (argc != 4 || !parse_float(argv[2], &tl) || !parse_float(argv[3], &tr)) {
            printf("用法: chassis trim <left_mps> <right_mps>\n");
            return;
        }
        // 先全部解析/校验再一次性提交, 避免左值生效右值非法时留下半更新
        s_small_trim[0] = clampf(tl, -0.5f, 0.5f);
        s_small_trim[1] = clampf(tr, -0.5f, 0.5f);
        printf("小轮微调: 左 %+.3f 右 %+.3f m/s\n",
               (double)s_small_trim[0], (double)s_small_trim[1]);
        return;
    }
    if (strcmp(sub, "lift") == 0) {
        if (argc < 3) {
            print_lift_status();
            return;
        }
        const char *op = argv[2];
        if (strcmp(op, "status") == 0) {
            print_lift_status();
            return;
        }
        if (strcmp(op, "home") == 0) {
            // 自动回零: 可带 abort 取消; 需要底盘无流程/无 bench/无驱动
            if (argc >= 4 && strcmp(argv[3], "abort") == 0) {
                if (s_home_state == CH_HOME_IDLE) {
                    printf("当前没有自动回零在进行\n");
                } else {
                    lift_home_cancel_hold();
                    printf("抬升自动回零已取消, 保持当前圈数\n");
                }
                return;
            }
            if (s_mode == CH_MODE_STAIR) {
                printf("拒绝: 台阶流程进行中，先 chassis stair stop\n");
                return;
            }
            if (s_mode == CH_MODE_DRIVE || s_drive_enabled) {
                printf("拒绝: 全向轮行驶中，先 chassis stop\n");
                return;
            }
            if (s_bench_active) {
                printf("拒绝: 台架单轴点动进行中，先 chassis bench -1 0\n");
                return;
            }
            if (dm_link_is_estopped()) {
                printf("拒绝: 急停锁存中, 先 estop clear\n");
                return;
            }
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            update_lift_feedback();
            s_lift_servo_active = true;
            s_mode = CH_MODE_IDLE;
            s_lift_jog_active = false;
            s_lift_target_valid[0] = s_lift_target_valid[1] = false;
            s_home_state = CH_HOME_SEEK;
            s_home_t = 0.0f;
            s_home_bottom[0] = s_home_bottom[1] = false;
            s_home_stall_t[0] = s_home_stall_t[1] = 0.0f;
            printf("抬升自动回零开始: 方向 %+.0f × %.2f 圈/s, 堵转力矩 %.2f N·m, 回退 %.2f 圈, 超时 %.0fs\n",
                   (double)s_cfg.lift_home_dir, (double)s_cfg.lift_home_speed,
                   (double)s_cfg.lift_home_torque, (double)s_cfg.lift_home_backoff,
                   (double)s_cfg.lift_home_timeout);
            printf("期间可用 chassis lift home abort 或 chassis stop 取消\n");
            return;
        }
        if (strcmp(op, "zero") == 0) {
            if (s_mode == CH_MODE_STAIR || s_paused) {
                printf("拒绝: 台阶流程进行中(含暂停保持), 不能设零; 先 stair stop\n");
                return;
            }
            if (s_home_state != CH_HOME_IDLE || s_bench_active || s_lift_jog_active) {
                printf("拒绝: 自动回零/台架点动/手动 jog 进行中, 不能设零; 先停止\n");
                return;
            }
            if (!s_lift_online[0] || !s_lift_online[1] ||
                s_lift_fault[0] || s_lift_fault[1]) {
                printf("拒绝: 抬升反馈不在线或有故障, 不能设零(需要两轴反馈新鲜)\n");
                return;
            }
            s_lift_zero_turns[0] = s_lift_raw_turns[0];
            s_lift_zero_turns[1] = s_lift_raw_turns[1];
            s_lift_turns[0] = s_lift_turns[1] = 0.0f;
            s_lift_target[0] = s_lift_target[1] = 0.0f;
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
            s_lift_integral[0] = s_lift_integral[1] = 0.0f;
            s_lift_coord_valid = true;
            printf("已设当前抬升位置为零点(前/后圈数归零); 坐标有效\n");
            if (s_hup_valid || s_h_fstep_valid) {
                printf("提示: 零点已变, 旧 H_UP/H_FSTEP 是相对旧零点的圈数; 如位置与之前不同请重新示教\n");
            }
            return;
        }
        if (strcmp(op, "teach") == 0) {
            float tf = 0.0f, tr = 0.0f;
            if (argc != 5 || !parse_float(argv[3], &tf) || !parse_float(argv[4], &tr)) {
                printf("用法: chassis lift teach <front_turns> <rear_turns>\n");
                return;
            }
            if (tf < 0.0f || tr < 0.0f || tf > s_cfg.lift_max_turns ||
                tr > s_cfg.lift_max_turns) {
                printf("拒绝: H_UP 圈数必须在 0~%.1f (未修改原示教值)\n",
                       (double)s_cfg.lift_max_turns);
                return;
            }
            if (s_mode == CH_MODE_STAIR || s_paused) {
                printf("拒绝: 台阶流程进行中不能改 H_UP 示教值\n");
                return;
            }
            if (!s_lift_coord_valid) {
                printf("拒绝: 抬升坐标无效(尚未回零), 先 lift home 或 lift zero\n");
                return;
            }
            s_hup_turns[0] = tf;
            s_hup_turns[1] = tr;
            s_hup_valid = true;
            chassis_save_hup();
            printf("H_UP 已记录: 前 %.2f 圈 / 后 %.2f 圈\n", (double)tf, (double)tr);
            return;
        }
        if (strcmp(op, "teachfront") == 0) {
            float fv = 0.0f;
            if (argc != 4 || !parse_float(argv[3], &fv)) {
                printf("用法: chassis lift teachfront <front_turns>\n");
                return;
            }
            if (fv < 0.0f || fv > s_cfg.lift_max_turns) {
                printf("拒绝: H_FSTEP 必须在 0~%.1f 圈(未修改原示教值)\n",
                       (double)s_cfg.lift_max_turns);
                return;
            }
            if (s_mode == CH_MODE_STAIR || s_paused) {
                printf("拒绝: 台阶流程进行中不能改 H_FSTEP 示教值\n");
                return;
            }
            if (!s_lift_coord_valid) {
                printf("拒绝: 抬升坐标无效(尚未回零), 先 lift home 或 lift zero\n");
                return;
            }
            s_h_fstep = fv;
            s_h_fstep_valid = true;
            chassis_save_fstep();
            printf("H_FSTEP 已记录: 前 %.2f 圈(阶段1前杆上台阶)\n", (double)fv);
            return;
        }
        if (strcmp(op, "jog") == 0) {
            float f, r;
            if (argc != 5 || !parse_float(argv[3], &f) || !parse_float(argv[4], &r)) {
                printf("用法: chassis lift jog <front_turns_s> <rear_turns_s>(0 0 停止)\n");
                return;
            }
            if (s_mode == CH_MODE_STAIR) {
                printf("拒绝: 台阶流程进行中\n");
                return;
            }
            if (s_home_state != CH_HOME_IDLE) {
                lift_home_cancel_hold();
                printf("抬升 jog 接管: 已取消自动回零\n");
            }
            if (fabsf(f) < 1e-4f && fabsf(r) < 1e-4f) {
                if (s_lift_jog_active) {
                    s_lift_jog_active = false;
                    update_lift_feedback();
                    s_lift_target[0] = s_lift_turns[0];
                    s_lift_target[1] = s_lift_turns[1];
                    s_lift_target_valid[0] = s_lift_target_valid[1] = true;
                    s_lift_integral[0] = s_lift_integral[1] = 0.0f;
                    printf("抬升 jog 停止, 保持当前圈数\n");
                }
                return;
            }
            float jf = clampf(f, -s_cfg.lift_jog_speed, s_cfg.lift_jog_speed);
            float jr = clampf(r, -s_cfg.lift_jog_speed, s_cfg.lift_jog_speed);
            if (!s_lift_coord_valid) {
                printf("提示: 抬升坐标无效(尚未回零), 手动 jog 不受软限位, 到目标后请 lift home/zero\n");
            } else {
                // 软限位: 已到 0 或最大圈数时禁止继续向外放/收
                if ((s_lift_turns[0] <= 0.0f && jf < 0.0f) ||
                    (s_lift_turns[0] >= s_cfg.lift_max_turns && jf > 0.0f)) {
                    printf("前抬升已在软限位(%.2f 圈), 忽略该方向\n", (double)s_lift_turns[0]);
                    jf = 0.0f;
                }
                if ((s_lift_turns[1] <= 0.0f && jr < 0.0f) ||
                    (s_lift_turns[1] >= s_cfg.lift_max_turns && jr > 0.0f)) {
                    printf("后抬升已在软限位(%.2f 圈), 忽略该方向\n", (double)s_lift_turns[1]);
                    jr = 0.0f;
                }
            }
            if (fabsf(jf) < 1e-4f && fabsf(jr) < 1e-4f && !s_lift_jog_active) {
                return;
            }
            lift_home_cancel_hold();
            bench_clear();
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            s_lift_servo_active = true;
            s_mode = CH_MODE_IDLE;
            s_lift_jog_active = true;
            s_lift_jog_speed[0] = jf;
            s_lift_jog_speed[1] = jr;
            // 某轴速度 0 时用当前位置做伺服保持
            s_lift_target[0] = s_lift_turns[0];
            s_lift_target[1] = s_lift_turns[1];
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
            printf("抬升 jog: 前 %+.2f 圈/s 后 %+.2f 圈/s(0 0 停止; 软限位 0~%.1f 圈)\n",
                   (double)s_lift_jog_speed[0], (double)s_lift_jog_speed[1],
                   (double)s_cfg.lift_max_turns);
            return;
        }
        if (strcmp(op, "goto") == 0) {
            float f, r;
            if (argc != 5 || !parse_float(argv[3], &f) || !parse_float(argv[4], &r)) {
                printf("用法: chassis lift goto <front_turns> <rear_turns>\n");
                return;
            }
            if (s_mode == CH_MODE_STAIR) {
                printf("拒绝: 台阶流程进行中\n");
                return;
            }
            if (s_home_state != CH_HOME_IDLE) {
                printf("拒绝: 抬升自动回零进行中, 先等待完成或 chassis lift home abort\n");
                return;
            }
            if (!s_lift_coord_valid) {
                printf("拒绝: 抬升坐标无效(尚未回零), 先 chassis lift home 或确认H0后 lift zero\n");
                return;
            }
            if (f < 0.0f || r < 0.0f || f > s_cfg.lift_max_turns || r > s_cfg.lift_max_turns) {
                printf("拒绝: 目标圈数必须在 0~%.1f\n", (double)s_cfg.lift_max_turns);
                return;
            }
            lift_home_cancel_hold();
            bench_clear();
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            s_lift_servo_active = true;
            s_mode = CH_MODE_IDLE;
            s_lift_jog_active = false;
            s_lift_target[0] = f;
            s_lift_target[1] = r;
            s_lift_target_valid[0] = s_lift_target_valid[1] = true;
            s_lift_integral[0] = s_lift_integral[1] = 0.0f;
            s_lift_arrived_logged[0] = s_lift_arrived_logged[1] = false;
            printf("抬升目标: 前 %.2f 圈 / 后 %.2f 圈\n", (double)f, (double)r);
            return;
        }
        if (strcmp(op, "trim") == 0) {
            if (argc != 5) {
                printf("用法: chassis lift trim <front|rear> <delta_turns>\n");
                return;
            }
            float delta;
            if (!parse_float(argv[4], &delta)) {
                printf("参数非法: delta\n");
                return;
            }
            int idx = -1;
            if (strcmp(argv[3], "front") == 0) idx = 0;
            else if (strcmp(argv[3], "rear") == 0) idx = 1;
            if (idx < 0) {
                printf("参数非法: 只支持 front 或 rear\n");
                return;
            }
            if (s_mode == CH_MODE_STAIR) {
                printf("拒绝: 台阶流程进行中\n");
                return;
            }
            if (s_lift_jog_active) {
                printf("拒绝: 手动 jog 进行中, 先 chassis lift jog 0 0 再微调\n");
                return;
            }
            if (s_home_state != CH_HOME_IDLE) {
                printf("拒绝: 抬升自动回零进行中, 先等待完成或 chassis lift home abort\n");
                return;
            }
            if (!s_lift_coord_valid) {
                printf("拒绝: 抬升坐标无效(尚未回零), 先 chassis lift home 或 lift zero\n");
                return;
            }
            lift_home_cancel_hold();
            bench_clear();
            if (!s_lift_servo_active && !ensure_mask_enabled(CHASSIS_LIFT_MASK, msg, sizeof(msg))) {
                printf("抬升使能失败: %s\n", msg);
                return;
            }
            s_lift_servo_active = true;
            for (int i = 0; i < 2; i++) {
                if (!s_lift_target_valid[i]) s_lift_target[i] = s_lift_turns[i];
            }
            s_lift_target[idx] = clampf(s_lift_target[idx] + delta, 0.0f,
                                        s_cfg.lift_max_turns);
            s_lift_target_valid[idx] = true;
            s_lift_integral[idx] = 0.0f;
            printf("%s抬升微调 %+.2f 圈 → 目标 %.2f 圈\n",
                   idx == 0 ? "前" : "后", (double)delta, (double)s_lift_target[idx]);
            return;
        }
        printf("未知 lift 子命令: %s(用 chassis help)\n", op);
        return;
    }
    if (strcmp(sub, "stair") == 0) {
        if (argc < 3) {
            printf("用法: chassis stair start|down <creep_s> <creep_vx> <advance_s> | pause|resume|stop|confirm\n");
            return;
        }
        const char *op = argv[2];
        if (strcmp(op, "start") == 0 || strcmp(op, "down") == 0) {
            bool down = (strcmp(op, "down") == 0);
            float ctime = s_cfg.creep_time;
            float cvx = s_cfg.creep_vx;
            float adv = s_cfg.advance_time;
            if (argc == 3) {
                // 无参: 全部用当前配置 s_cfg 的默认 creep_time/creep_vx/advance_time
            } else if (argc == 4 && parse_float(argv[3], &adv)) {
                // 旧式: stair start <advance_time>, creep 用当前配置默认
            } else if (argc == 6 &&
                       parse_float(argv[3], &ctime) &&
                       parse_float(argv[4], &cvx) &&
                       parse_float(argv[5], &adv)) {
                // 新式: stair start|down <creep_s> <creep_vx> <advance_s>
            } else {
                printf("用法: chassis stair %s [<creep_s> <creep_vx>] <advance_s>\n", op);
                return;
            }
            (void)chassis_stair_start(down, ctime, cvx, adv);
            return;
        }
        if (strcmp(op, "pause") == 0) {
            (void)chassis_stair_pause(true);
            return;
        }
        if (strcmp(op, "resume") == 0) {
            (void)chassis_stair_pause(false);
            return;
        }
        if (strcmp(op, "stop") == 0) {
            (void)chassis_stair_stop();
            return;
        }
        if (strcmp(op, "confirm") == 0) {
            if (s_paused) {
                printf("已暂停, 先 resume\n");
                return;
            }
            if (s_mode == CH_MODE_STAIR && s_stair_state == CH_STAIR_ADVANCING) {
                ESP_LOGW(TAG, "人工提前落地确认");
                stair_enter_landing("人工提前落地");
                printf("已触发提前落地\n");
                return;
            }
            if (s_mode == CH_MODE_STAIR && s_stair_state == CH_STAIR_DOWN_BACK) {
                // 下台阶倒序: 小轮后退可人工提前结束 → 直接进入 DOWN_LOWER(放绳到 H_FSTEP/0)
                ESP_LOGW(TAG, "人工提前结束小轮后退");
                small_stop_and_disable();
                s_lift_target[0] = s_h_fstep;
                s_lift_target[1] = 0.0f;
                s_lift_target_valid[0] = s_lift_target_valid[1] = true;
                s_lift_integral[0] = s_lift_integral[1] = 0.0f;
                s_stair_state = CH_STAIR_DOWN_LOWER;
                lift_mark_phase_start();
                printf("已结束小轮后退, 进入 DOWN_LOWER\n");
                return;
            }
            printf("当前阶段无需 confirm(仅 ADVANCING / DOWN_BACK 可用)\n");
            return;
        }
        printf("未知 stair 子命令: %s\n", op);
        return;
    }
    printf("未知 chassis 子命令: %s(用 chassis help)\n", sub);
}

/* 消除未使用告警: 保留给后续调试输出 */
static void __attribute__((unused)) chassis_dump_vars(void)
{
    (void)s_axes_ok_cache;
    (void)s_lift_online;
    (void)s_lift_fault;
    (void)s_lift_vel_turns_s;
    (void)s_lift_jog_speed;
    (void)s_lift_zero_turns;
    (void)s_lift_fb_err;
    (void)s_last_printed_alarm;
    (void)s_prev_paused;
}

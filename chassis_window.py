#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘调试窗口（T-0008 小车底盘）。

编写/修改日期：2027-01-02
  首版 b0d32ee → 固件同步/检查清单/标定 decac7b → 实测反馈/参数下发 cd9bfc8
  → 位置命名/降卡顿 264c460 → 小白注释 98e2168 → 下台阶/回零/自检/配置读写 7ef366a
  → GPT 查错修复 decc498 → 保活/回读/断线保护 0b17db0
  按日期汇总见 docs/底盘代码_开发日期记录.md

============================== 页面结构 ==============================
共 7 个页签（tk.Notebook）：
  1. 底盘总览：8 台电机在线/使能/故障/速度/力矩/温度，抬升/小轮/全向轮摘要，
               底盘专属告警横幅、开窗预检、停止/失能/急停。
  2. 全向轮：  vx/vy/w 滑条与按住移动按钮、四轮目标/实际、俯视示意、里程计（预览）。
  3. 抬升示教：前后累计圈数/速度/电流/温度，按住收放绳、单组/单侧点动与微调，
               记 H_UP / H_FSTEP、前往 H_UP、回 H0、设零点、循环测试。
  4. 爬台阶：  一键上台阶新流程（FRONT_STEP→CREEP→LIFTING→ADVANCING→LANDING→DONE），
               步骤进度条、开始前检查清单、暂停/继续/停止保持/立即落地/急停、
               小轮 trim、流程事件日志。
  5. 底盘曲线：抬升圈数、抬升等效电流、全向轮速度、小轮速度 4 张实时曲线；
               CSV 导出、清空。
  6. 参数/高度点/报告：参数编辑（保存时同步下发固件）、高度预设、台阶/载荷方案预设、
               预览循环测试、HTML 测试报告。
  7. 标定 / 单轴测试：全向轮方向点动+取反、直线测试/偏差记录、抬升引导示教、
               8 轴单轴点动（按住才动）、一键台架自测。

============================== 两种运行模式 ============================
预览模式（reader.port_name == "DEMO"）：
    所有状态都在本窗口内模拟（全向轮运动学为占位示意、抬升一阶惯性、小轮一阶惯性），
    不发送串口命令，用于无硬件时把界面/流程/保护提示完整点一遍。
串口实测模式（其他端口名）：
    - 周期任务 _tick() 每 100ms 跑一次：
        a) _sync_from_firmware(): 每 0.5s 发 `chassis status`，优先解析末尾 CHS 结构化行，
           同步模式/阶段/暂停原因/圈数/目标/H_UP/H_FSTEP/告警位；旧固件退回中文解析；
        b) _update_real_measurements(): 把主曲线 TEL2 的轴反馈换算成曲线/告警变量
           （全向轮/小轮速度 m/s、抬升等效电流、温度等）；
        c) 行驶保活：omni_cmd 非零时每 0.15s 重发 chassis drive（固件 0.5s 失联自动停车）；
        d) 记录曲线历史、刷新界面/画图；单轴台架自测也在这里推进计时和判定。

============================== 轴号约定 ================================
主曲线数据的物理轴号有两种布局，启动后由 _axis_latest() 根据收到的 TEL2 自动识别：
    axis_base=4：机械臂 4 轴(0-3) + 底盘 8 轴(4-11)
                 4 左前全向轮 5 右前 6 左后 7 右后 8 前抬升 9 后抬升 10 左小轮 11 右小轮
    axis_base=0：纯底盘固件 CHASSIS_ONLY=1，底盘 8 轴就是 0-7
                 0 左前 1 右前 2 左后 3 右后 4 前抬升 5 后抬升 6 左小轮 7 右小轮
窗口内部统一用“逻辑轴” CHASSIS_AXES=[4..11] 作字典键，读取时再按 axis_base 映射到实际轴；
_axis_latest() 返回的 vel：全向轮/小轮已乘半径变成 m/s，抬升仍是 rad/s。

============================== 固件命令协议 ============================
    chassis status                     查询状态（回复末尾 CHS,key=value,... 行）
    chassis cfg list|set|save|reset    运行时参数下发/保存（APP 保存参数/方向标定时发）
    chassis drive <vx> <vy> <w>        归一化 -1..1；实测每 0.15s 保活重发
    chassis stop                       全向轮零速 + 抬升保持 + 清 bench
    chassis bench <motor 0..7> <rad_s> 单轴台架点动（-1 0 停止并清零目标）
    chassis trim <left> <right>        小轮微调 m/s
    chassis lift jog <front> <rear>    圈/秒（正=收绳抬升；0 0 停止保持）
    chassis lift trim <front|rear> <d> 圈
    chassis lift goto <front> <rear>   目标累计圈数
    chassis lift teach <front> <rear>  示教 H_UP（存固件 NVS）
    chassis lift teachfront <turns>    示教 H_FSTEP（前杆上台阶圈数）
    chassis lift zero                  设当前为零点
    chassis stair start <creep_s> <creep_vx> <advance_s>  全自动上台阶新流程
    chassis stair confirm|pause|resume|stop               立即落地/暂停/继续/停止保持
    estop                              全局急停

============================== 配置与数据 ==============================
设置保存在 app_settings.json 的 "chassis" 段（_load_chassis_cfg/_save_chassis_cfg）；
预览与实测共用同一份 cfg，实测下发通过 FIRMWARE_CFG_MAP 映射到固件 chassis cfg key。
固件告警位（CHS alarm=）与 _chassis_alerts() 中 bits 表对应：
    0x01 过温 0x02 保持超时 0x04 负载差 0x08 进度差
    0x10 卡住 0x20 阶段超时 0x40 小轮 0x80 单轴力矩饱和

============================== 小白阅读路线 ============================
第一次读这个文件，建议这样看（不用从头硬啃到尾）：
  1. 先看 CHASSIS_AXES / MOTOR_POS_NAMES：8 台电机的“位置名”和内部逻辑轴号；
  2. 再看 DEFAULT_CHASSIS_CFG + PARAM_SPECS + FIRMWARE_CFG_MAP：
     左边是 APP 参数默认值，右边是它们和固件 chassis cfg key 的对应关系；
  3. 看 _sim_* 三个函数：预览模式怎么用简单的一阶惯性模拟电机（只是为了无硬件走流程）；
  4. 看 _tick()：整个窗口每 100ms 的“总循环”——
       预览：模拟 → 推进上台阶/循环测试 → 记曲线 → 刷界面；
       实测：_sync_from_firmware()（每 0.5s 问固件 status，读回 CHS 行）→
             _update_real_measurements()（读主曲线 TEL2 遥测换算电流/温度/速度）→
             行驶指令保活 → 记曲线 → 刷界面；
  5. 看 _parse_chs_line()/_parse_chassis_status()：CHS 是固件用逗号分隔的 key=value 状态行，
     旧固件没有 CHS 时回退解析中文文本；
  6. 看 _refresh_ui()：只用位置名显示，且只刷新当前可见页签（避免卡顿）；
  7. 看按钮回调：_stair_start()、_lift_jog_start()、_bench_ui_start()、_save_params() 等，
     它们最终都是改状态或调用 _send("chassis ...") 把命令发给固件；
  8. 看 _chassis_alerts()：吧 APP 自己算的告警和固件 CHS 告警位/暂停原因合并成顶部红字。
一句话记住分工：**固件负责 100Hz 实时控制和安全保护；APP 负责显示、示教、发命令、
记录和报告；预览模式只是 APP 里的模拟器，不代表实车动力学。**
"""
from __future__ import annotations

import csv
import datetime
import json
import math
import os
import time
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog, filedialog

try:
    import matplotlib
    matplotlib.use("TkAgg", force=True)
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    _HAS_MPL = True
except Exception:  # noqa: BLE001
    Figure = None
    FigureCanvasTkAgg = None
    _HAS_MPL = False

# 底盘 8 台电机按“安装位置”命名（界面/日志/报告统一用位置名，不显示 轴0/轴1 这种编号）：
# 逻辑键固定 4..11，实际物理轴号按 axis_base 映射为 0~7 或 4~11（仅内部/固件命令使用）。
CHASSIS_AXES = [
    (4, "左前全向轮"),
    (5, "右前全向轮"),
    (6, "左后全向轮"),
    (7, "右后全向轮"),
    (8, "前抬升"),
    (9, "后抬升"),
    (10, "左后小轮"),
    (11, "右后小轮"),
]
AXIS_NAMES = {a: n for a, n in CHASSIS_AXES}
# 台架点动编号 0..7 与位置名一一对应（0-3 全向轮, 4-5 抬升, 6-7 小轮）
MOTOR_POS_NAMES = [
    "左前全向轮", "右前全向轮", "左后全向轮", "右后全向轮",
    "前抬升", "后抬升", "左后小轮", "右后小轮",
]
OMNI_AXES = (4, 5, 6, 7)
LIFT_AXES = (8, 9)
SMALL_AXES = (10, 11)
# 上台阶 5 阶段 / 下台阶(倒序) 5 阶段 / 全部运行阶段
STAIR_UP_STATES = ("FRONT_STEP", "CREEP", "LIFTING", "ADVANCING", "LANDING")
STAIR_DOWN_STATES = ("DOWN_LIFT", "DOWN_BACK", "DOWN_LOWER", "DOWN_CREEP", "DOWN_RELEASE")
STAIR_RUN_STATES = STAIR_UP_STATES + STAIR_DOWN_STATES
# 只有前抬升单独动或全向轮在动的阶段(前后圈数差/负载差属正常, 不告警)
SINGLE_FRONT_OR_CREEP = ("FRONT_STEP", "CREEP", "DOWN_CREEP", "DOWN_RELEASE")
STEP_NAMES_UP = ["1 预备", "2 前杆上台", "3 全向轮前移", "4 抬升底盘",
                 "5 小轮前进", "6 收杆落地", "7 完成"]
STEP_NAMES_DOWN = ["1 预备", "2 下·抬底盘", "3 下·小轮后退", "4 下·放绳到台阶",
                   "5 下·全向轮后退", "6 下·前杆离台", "7 完成"]
FAULT_NAMES = {
    0: "失能", 1: "使能", 8: "过压", 9: "欠压", 10: "过流",
    11: "MOS过温", 12: "线圈过温", 13: "通讯丢失", 14: "过载",
}

# 底盘默认配置（与固件 ch_cfg_t 默认值保持一致；section/key 对应 app_settings.json 的 chassis 段）：
#   h_up/h_fstep  示教高度：H_UP 前后抬底盘圈数、H_FSTEP 前杆上台阶圈数（None=未示教）
#   h_presets     手动保存的高度点列表；profiles 是“台阶/载荷方案”（含 H_FSTEP/H_UP/流程时长）
#   lift.*        抬升回放/手动速度、最大圈数、前后差/负载差/进度差告警阈值、外环 P/I、MIT kd
#   omni.*        全向轮半径、车体限速、单轮限速、方向符号 dir_signs、直线标定备注
#   small.*       小轮半径、MIT kd（stair.speed 控制前进速度）
#   stair.*       小轮前进速度/时长、前移 creep 时长/vx
#   alarms.*      抬升温度、悬空保持超时、小轮速度差/电流、前后负载差、进度差阈值
DEFAULT_CHASSIS_CFG = {
    "h_up": {"front": None, "rear": None, "source": ""},
    "h_fstep": None,      # 阶段1：前杆上台阶（只示教前抬升圈数）
    "h_presets": [],
    "lift": {"speed": 0.6, "jog_speed": 0.4, "max_turns": 8.0, "sync_warn": 0.15,
             "kp": 3.0, "ki": 1.0, "kd": 1.5,
             "home_speed": 0.15, "home_torque": 1.0, "home_backoff": 0.20,
             "home_timeout": 25.0, "home_dir": -1.0},
    "omni": {"radius": 0.076, "max_vx": 0.6, "max_vy": 0.6, "max_w": 1.2,
             "max_wheel": 1.0, "dir_signs": [1, 1, 1, 1],
             "straight_trim": 0.0, "calib_note": ""},
    "small": {"radius": 0.030, "kd": 1.0},
    "stair": {"speed": 0.15, "advance_time": 2.0,
              "creep_time": 1.0, "creep_vx": 0.35},
    "bench": {"timeout": 2.0},
    "alarms": {"lift_temp": 80.0, "hold_timeout": 120.0,
               "small_diff": 0.05, "small_current": 8.0,
               "lift_load_diff": 3.0, "progress_diff": 0.25},
    "profiles": [],
}

PARAM_SPECS = [
    ("lift", "speed", "抬升回放速度 (圈/s)"),
    ("lift", "jog_speed", "手动收放速度 (圈/s)"),
    ("lift", "max_turns", "抬升最大圈数"),
    ("lift", "sync_warn", "前后圈数差告警 (圈)"),
    ("lift", "kp", "抬升外环 P"),
    ("lift", "ki", "抬升外环 I"),
    ("lift", "kd", "抬升 MIT kd"),
    ("lift", "home_speed", "自动回零放绳速度 (圈/s)"),
    ("lift", "home_torque", "自动回零堵转力矩阈值 (N·m)"),
    ("lift", "home_backoff", "自动回零回退圈数"),
    ("lift", "home_timeout", "自动回零超时 (s)"),
    ("lift", "home_dir", "自动回零寻底方向 (-1放绳/+1收绳)"),
    ("omni", "radius", "全向轮半径 (m)"),
    ("omni", "straight_trim", "直线修正系数 vy/vx（自动标定）"),
    ("omni", "max_vx", "全向轮最大 vx (m/s)"),
    ("omni", "max_vy", "全向轮最大 vy (m/s)"),
    ("omni", "max_w", "全向轮最大自转 (rad/s)"),
    ("omni", "max_wheel", "单轮最大线速度 (m/s)"),
    ("small", "radius", "小轮半径 (m)"),
    ("small", "kd", "小轮 MIT kd"),
    ("stair", "speed", "小轮前进速度 (m/s)"),
    ("stair", "advance_time", "小轮自动前进时长 (s)"),
    ("stair", "creep_time", "前杆上台后全向轮前移时长 (s)"),
    ("stair", "creep_vx", "全向轮前移 vx（归一化）"),
    ("bench", "timeout", "单轴点动保活超时 (s)"),
    ("alarms", "lift_temp", "抬升温度告警 (°C)"),
    ("alarms", "hold_timeout", "悬空保持超时 (s)"),
    ("alarms", "small_diff", "小轮左右速度差告警 (m/s)"),
    ("alarms", "small_current", "小轮电流告警 (A)"),
    ("alarms", "lift_load_diff", "前后抬升负载差告警 (A 或 N·m)"),
    ("alarms", "progress_diff", "前后抬升进度差告警 (0~1)"),
]

# APP 参数路径 -> 固件 chassis cfg key（数值项；omni.dir 单独处理）
FIRMWARE_CFG_MAP = {
    ("lift", "speed"): "lift.speed",
    ("lift", "jog_speed"): "lift.jog_speed",
    ("lift", "max_turns"): "lift.max_turns",
    ("lift", "sync_warn"): "lift.sync_warn",
    ("lift", "kp"): "lift.kp",
    ("lift", "ki"): "lift.ki",
    ("lift", "kd"): "lift.kd",
    ("lift", "home_speed"): "lift.home_speed",
    ("lift", "home_torque"): "lift.home_torque",
    ("lift", "home_backoff"): "lift.home_backoff",
    ("lift", "home_timeout"): "lift.home_timeout",
    ("lift", "home_dir"): "lift.home_dir",
    ("omni", "radius"): "omni.radius",
    ("omni", "straight_trim"): "omni.straight_trim",
    ("omni", "max_vx"): "omni.max_vx",
    ("omni", "max_vy"): "omni.max_vy",
    ("omni", "max_w"): "omni.max_w",
    ("omni", "max_wheel"): "omni.max_wheel",
    ("small", "radius"): "small.radius",
    ("small", "kd"): "small.kd",
    ("stair", "speed"): "stair.speed",
    ("stair", "advance_time"): "stair.advance_time",
    ("stair", "creep_time"): "stair.creep_time",
    ("stair", "creep_vx"): "stair.creep_vx",
    ("bench", "timeout"): "bench.timeout",
    ("alarms", "lift_temp"): "alarms.lift_temp",
    ("alarms", "hold_timeout"): "alarms.hold_timeout",
    ("alarms", "small_diff"): "alarms.small_diff",
    ("alarms", "small_current"): "alarms.small_current",
    ("alarms", "lift_load_diff"): "alarms.lift_load_diff",
    ("alarms", "progress_diff"): "alarms.progress_diff",
}


def _load_chassis_cfg():
    try:
        from app_tools import load_app_settings
        data = load_app_settings()
    except Exception:
        data = {}
    cfg = {
        "h_up": dict(DEFAULT_CHASSIS_CFG["h_up"]),
        "h_presets": [],
        "lift": dict(DEFAULT_CHASSIS_CFG["lift"]),
        "omni": dict(DEFAULT_CHASSIS_CFG["omni"]),
        "small": dict(DEFAULT_CHASSIS_CFG["small"]),
        "stair": dict(DEFAULT_CHASSIS_CFG["stair"]),
        "bench": dict(DEFAULT_CHASSIS_CFG["bench"]),
        "alarms": dict(DEFAULT_CHASSIS_CFG["alarms"]),
        "profiles": [],
    }
    got = data.get("chassis") if isinstance(data, dict) else None
    if isinstance(got, dict):
        for section in ("h_up", "lift", "omni", "small", "stair", "bench", "alarms"):
            val = got.get(section)
            if isinstance(val, dict):
                cfg[section].update(val)
        if isinstance(got.get("h_presets"), list):
            cfg["h_presets"] = [dict(p) for p in got["h_presets"] if isinstance(p, dict)]
        if isinstance(got.get("profiles"), list):
            cfg["profiles"] = [dict(p) for p in got["profiles"] if isinstance(p, dict)]
        if not isinstance(cfg.get("omni", {}).get("dir_signs"), list) or \
                len(cfg["omni"].get("dir_signs", [])) != 4:
            cfg["omni"]["dir_signs"] = [1, 1, 1, 1]
        if got.get("h_fstep") is not None:
            try:
                cfg["h_fstep"] = float(got["h_fstep"])
            except (TypeError, ValueError):
                pass
    return cfg


def _save_chassis_cfg(cfg):
    try:
        from app_tools import load_app_settings, save_app_settings
        data = load_app_settings()
        data["chassis"] = cfg
        save_app_settings(data)
        return True
    except Exception:
        return False


def _fmt_turn(v):
    return "—" if v is None else f"{float(v):+.2f} 圈"


class ChassisWindow:
    """底盘调试窗口控制器。

    职责划分：
      - _build_*   创建各页签控件，只做界面布局，不直接发命令；
      - _on_* / 按钮回调  修改状态/调用 _send() 发固件命令，预览模式只改本地模拟变量；
      - _tick()    每 100ms 的定时循环（预览模拟 / 实测同步+保活+测量），然后刷新 UI/曲线；
      - _sim_*     预览模式的简化模型：全向轮逆解+一阶惯性、抬升速度限幅+惯性、小轮惯性；
      - _tick_sequence() 预览的上台阶状态机；实测的上台阶阶段以固件 CHS 为准同步到 seq_state；
      - _chassis_alerts() 汇总 APP 侧计算告警 + 固件告警位/暂停原因，只做显示不自动停机。

    参数：
      parent  Tk 父窗口；plot 主曲线窗口对象（实测时通过 plot.axis_data 读 TEL2 轴数据，
              axis_data[axis] 为 dict，键: t/pos/vel/torque/t_mos/t_rotor/online/enabled/fb_err）；
      reader  串口对象，需有 port_name/connected/send_cmd/get_recent_lines，可选 push_log。
    注意：所有 _send() 都是异步串口命令，不等回执；需要确认状态的地方依赖下一次
    chassis status/CHS 轮询或 TEL2 反馈。
    """

    def __init__(self, parent, plot, reader):
        self.parent = parent
        self.plot = plot
        self.reader = reader
        self.closed = False
        self.preview = getattr(reader, "port_name", "") == "DEMO"
        self.cfg = _load_chassis_cfg()
        self._last_cmd_t = 0.0
        # 实测模式下底盘轴的起始编号：4 = 机械臂4轴+底盘8轴(4~11)；
        # 0 = 纯底盘固件 CHASSIS_ONLY=1（8 轴 0~7）。由收到的 TEL2 自动判断。
        self.axis_base = 4
        self._axis_base_checked = False

        # ---- 预览模拟状态 ----
        self.omni_cmd = [0.0, 0.0, 0.0]          # vx, vy, w（归一化）
        self.omni_actual = [0.0, 0.0, 0.0, 0.0]  # 四轮实际 m/s
        self.omni_target = [0.0, 0.0, 0.0, 0.0]  # 四轮目标 m/s
        self.omni_angle = [0.0, 0.0, 0.0, 0.0]
        self.odom = [0.0, 0.0, 0.0]              # x, y, yaw
        self.lift_turns = [0.0, 0.0]             # 前、后（圈）
        self.lift_target = [None, None]
        self.lift_vel = [0.0, 0.0]
        self.lift_current = [0.0, 0.0]
        self.lift_temp = [35.0, 35.0]
        self.jog_dir = 0
        self.small_enabled = False
        self.small_target = [0.0, 0.0]
        self.small_actual = [0.0, 0.0]
        self.small_angle = [0.0, 0.0]
        self.small_current = [0.0, 0.0]
        self.small_trim = [0.0, 0.0]
        self.estop = False
        self.mode_text = "行驶待机"

        # ---- 爬台阶流程 ----
        self.seq_state = "IDLE"
        self.paused = False
        self._seq_wait = 0.0
        self._advance_t = 0.0
        self._creep_t = 0.0
        self.single_jog = None     # (idx, direction) 单组示教点动
        self._lift_hold = 0.0
        self._hover_t = 0.0
        self._tick_t = time.monotonic()
        self._last_ui_t = 0.0
        self._last_plot_t = 0.0
        # 界面刷新缓存/降频：只更新当前可见页签；文本未变化不 configure/set，减少 Tk 重绘卡顿
        self._ui_cache = {}
        self._last_omni_draw_t = 0.0
        self._chart_visible_prev = False
        self._last_alarm_sig = ""
        self._event_lines = []
        # 实测模式固件状态同步
        self.fw_status = None
        self._last_status_req_t = 0.0
        self._axes_current = {}
        self._lift_seg_start = [0.0, 0.0]
        # 标定 / 单轴测试
        self._bench_override = None      # (motor_idx 0..7, rad_s) 预览模拟单轴
        self._bench_queue = []           # [(idx, rad_s, dur, label)]
        self._bench_current = None
        self._bench_t = 0.0
        self._bench_results = []
        self.bench_summary = ""
        self._profile_list = None
        self._preflight_hard_ok = False
        self._straight_test_end = None
        self._last_drive_tx_t = 0.0
        self._fw_pause_reason = ""
        self._fw_alarm_mask = 0
        self._fw_hup_seen = None
        self._fw_loaded_cfg = False
        self._fw_home = 0
        self._fw_chk_sig = ""
        self.fw_selftest = ""
        self.fw_cfg_values = {}
        self._expect_fw_cfg_until = 0.0
        self._cfg_push_pending = False
        self.stair_down = False
        self._homing_preview = 0
        # 实测状态保护: 记录最后一条新状态内容/时间, 断线或状态过期时停止保活与动作
        self._last_status_sig = ""
        self._last_status_rx_t = 0.0
        self._fw_status_rx_t = time.monotonic()
        self._last_tel_t = 0.0
        self._last_reader_rx_t = 0.0
        self._fw_stale = False
        self._fw_stale_logged = False
        self._fw_fault = False
        self._fw_coord_valid = True
        self._fw_ready = True
        self._estop_guard_until = 0.0
        self._estop_clear_pending = False
        # 单轴台架保活 / 直线测试参数
        self._bench_last_tx_t = 0.0
        self._bench_base_vel = 0.0
        self._straight_test_vx = 0.30
        self._straight_test_t = 2.0
        self._straight_test_end = None
        # 测试状态（预览循环测试）
        self._test_state = "IDLE"      # IDLE / UP / DOWN / DONE
        self._test_cycles = 0
        self._test_target = 3
        self._test_t0 = 0.0
        # 底盘曲线历史（最近约 60 秒 @10Hz）
        self.hist = {
            "t": deque(maxlen=900),
            "front": deque(maxlen=900), "rear": deque(maxlen=900),
            "lift_cur_f": deque(maxlen=900), "lift_cur_r": deque(maxlen=900),
            "lift_temp_f": deque(maxlen=900),
            "w0": deque(maxlen=900), "w1": deque(maxlen=900),
            "w2": deque(maxlen=900), "w3": deque(maxlen=900),
            "small_l": deque(maxlen=900), "small_r": deque(maxlen=900),
            "small_cur_l": deque(maxlen=900), "small_cur_r": deque(maxlen=900),
            "stair_speed": deque(maxlen=900),
        }
        self._chart_t = 0.0
        self._stair_odom = 0.0
        # 参数页变量
        self.param_vars = {}
        self.preset_list = None
        self.lbl_active_hup = None

        self._build_ui()
        self._update_sequence_buttons()
        self._refresh_ui(force=True)
        self._schedule()

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        self.top = tk.Toplevel(self.parent)
        self.top.title("底盘调试 - T-0008")
        self.top.geometry("1120x980")
        self.top.minsize(1000, 880)
        self.top.option_add("*Font", "{Microsoft YaHei UI} 12")
        self.font = ("Microsoft YaHei UI", 12)
        self.font_b = ("Microsoft YaHei UI", 12, "bold")
        self.font_big = ("Microsoft YaHei UI", 18, "bold")
        self.top.protocol("WM_DELETE_WINDOW", self.close)

        title_row = tk.Frame(self.top)
        title_row.pack(fill="x", padx=12, pady=(10, 2))
        tk.Label(title_row, text="T-0008 小车底盘", font=("Microsoft YaHei UI", 16, "bold")
                 ).pack(side="left")
        mode_txt = "预览模拟（不连主控）" if self.preview else "串口实测（底盘指令为约定协议）"
        self.mode_badge = tk.Label(title_row, text=mode_txt, font=self.font_b,
                                   fg="#1b5e20" if self.preview else "#8a4b00")
        self.mode_badge.pack(side="left", padx=12)
        self.top_status = tk.Label(title_row, text="", font=self.font, anchor="w")
        self.top_status.pack(side="right")

        self.nb = ttk.Notebook(self.top)
        self.nb.pack(fill="both", expand=True, padx=10, pady=(4, 6))
        self.alarm_var = tk.StringVar(value="")
        self.alarm_banner = tk.Label(self.top, textvariable=self.alarm_var,
                                     font=("Microsoft YaHei UI", 12, "bold"),
                                     fg="#b00020", anchor="w")
        self.alarm_banner.pack(fill="x", padx=12)

        self.tab_overview = tk.Frame(self.nb)
        self.tab_omni = tk.Frame(self.nb)
        self.tab_lift = tk.Frame(self.nb)
        self.tab_stair = tk.Frame(self.nb)
        self.tab_chart = tk.Frame(self.nb)
        self.tab_params = tk.Frame(self.nb)
        self.tab_calib = tk.Frame(self.nb)
        self.nb.add(self.tab_overview, text=" 底盘总览 ")
        self.nb.add(self.tab_omni, text=" 全向轮 ")
        self.nb.add(self.tab_lift, text=" 抬升示教 ")
        self.nb.add(self.tab_stair, text=" 爬台阶 ")
        self.nb.add(self.tab_chart, text=" 底盘曲线 ")
        self.nb.add(self.tab_params, text=" 参数 / 高度点 / 报告 ")
        self.nb.add(self.tab_calib, text=" 标定 / 单轴测试 ")

        self._build_overview()
        self._build_omni()
        self._build_lift()
        self._build_stair()
        self._build_chart()
        self._build_params()
        self._build_calib()
        # 切换页签时立刻刷新一次当前页(曲线页同时强制重画)，弥补“隐藏页不刷新”的时间差
        try:
            self.nb.bind("<<NotebookTabChanged>>", self._on_tab_changed)
        except Exception:
            pass

    def _on_tab_changed(self, _event=None):
        self._refresh_ui(force=True)
        if self._tab_visible(self.tab_chart):
            self._update_chart(force=True)

    def _tab_visible(self, tab):
        try:
            return self.nb.select() == str(tab)
        except Exception:
            return True

    def _apply_step_names(self, down):
        """切换爬台阶步骤条文字: 上台阶 5 阶段 / 下台阶倒序 5 阶段。"""
        names = STEP_NAMES_DOWN if down else STEP_NAMES_UP
        for lb, nm in zip(self.step_labels, names):
            self._ui_set(lb, text=nm)

    def _var_set(self, var, text):
        """StringVar 内容未变时不 set，减少 Tk 重绘/变量跟踪开销。"""
        key = "var:" + str(var)
        if self._ui_cache.get(key) == text:
            return
        self._ui_cache[key] = text
        try:
            var.set(text)
        except Exception:
            pass

    def _ui_set(self, widget, **kw):
        """控件 configure 前比较缓存，只有实际变化的属性才下发。"""
        key = "w:" + str(widget)
        cache = self._ui_cache.setdefault(key, {})
        changed = {}
        for k, v in kw.items():
            if cache.get(k) != v:
                cache[k] = v
                changed[k] = v
        if changed:
            try:
                widget.configure(**changed)
            except Exception:
                pass

    def _build_overview(self):
        f = self.tab_overview
        top = tk.Frame(f)
        top.pack(fill="x", padx=10, pady=8)
        tk.Label(top, text="当前模式：", font=self.font_b).pack(side="left")
        self.lbl_mode = tk.Label(top, text="—", font=self.font_b)
        self.lbl_mode.pack(side="left")
        tk.Label(top, text="   里程计：", font=self.font_b).pack(side="left")
        self.lbl_odom = tk.Label(top, text="x 0.00  y 0.00  yaw 0.0°", font=self.font)
        self.lbl_odom.pack(side="left")

        grid = tk.Frame(f)
        grid.pack(fill="x", padx=10, pady=4)
        self.cards = {}
        self.card_boxes = {}
        for idx, (axis, name) in enumerate(CHASSIS_AXES):
            # 卡片标题直接用安装位置名（左前全向轮/前抬升/左后小轮…），不显示轴号
            box = tk.LabelFrame(grid, text=name, font=self.font_b)
            box.grid(row=idx // 4, column=idx % 4, sticky="nsew", padx=5, pady=5)
            self.card_boxes[axis] = box
            grid.columnconfigure(idx % 4, weight=1)
            v_state = tk.StringVar(value="—")
            v_line1 = tk.StringVar(value="—")
            v_line2 = tk.StringVar(value="—")
            tk.Label(box, textvariable=v_state, font=self.font_b, anchor="w").pack(
                fill="x", padx=6, pady=(4, 0))
            tk.Label(box, textvariable=v_line1, font=self.font, anchor="w").pack(
                fill="x", padx=6)
            tk.Label(box, textvariable=v_line2, font=self.font, anchor="w").pack(
                fill="x", padx=6, pady=(0, 4))
            self.cards[axis] = {"state": v_state, "line1": v_line1, "line2": v_line2}

        info = tk.Frame(f)
        info.pack(fill="x", padx=10, pady=6)
        self.lbl_overview_lift = tk.Label(info, text="", font=self.font, anchor="w",
                                          justify="left")
        self.lbl_overview_lift.pack(fill="x")

        chk = tk.LabelFrame(f, text="开窗自检 / 互锁", font=self.font_b)
        chk.pack(fill="x", padx=10, pady=6)
        self.lbl_precheck = tk.Label(chk, text="", font=self.font, anchor="w", justify="left")
        self.lbl_precheck.pack(fill="x", padx=8, pady=6)

        btns = tk.Frame(f)
        btns.pack(fill="x", padx=10, pady=(8, 10))
        tk.Button(btns, text="底盘停止\n(chassis stop)", font=self.font_b, height=2,
                  command=self._chassis_stop).pack(side="left", padx=4)
        tk.Button(btns, text="底盘全部失能\n(chassis disable all)", font=self.font_b, height=2,
                  command=self._chassis_disable_all).pack(side="left", padx=4)
        tk.Button(btns, text="重新自检", font=self.font_b, height=2,
                  command=lambda: self._refresh_ui(force=True)).pack(side="left", padx=4)
        tk.Button(btns, text="急停（全局）\nestop", font=("Microsoft YaHei UI", 14, "bold"),
                  fg="white", bg="#b71c1c", activebackground="#d32f2f", height=2,
                  command=self._estop).pack(side="right", padx=4)

        self.lbl_summary = tk.Label(f, text="", font=self.font, anchor="w", justify="left")
        self.lbl_summary.pack(fill="x", padx=10, pady=4)

    def _build_omni(self):
        f = self.tab_omni
        note = ("预览模式下为运动学示意（占位参数：最大 vx/vy/w 见设置）；"
                "真实运动学参数（轮半径、轮心位置、滚子方向）待实车标定后替换。")
        tk.Label(f, text=note, font=self.font, fg="#555555", anchor="w",
                 justify="left", wraplength=1000).pack(fill="x", padx=10, pady=(8, 2))

        body = tk.Frame(f)
        body.pack(fill="both", expand=True, padx=10, pady=4)
        left = tk.Frame(body)
        left.pack(side="left", fill="y")
        right = tk.Frame(body)
        right.pack(side="left", fill="both", expand=True, padx=(12, 0))

        # 俯视示意
        tk.Label(left, text="俯视示意（上方为车头）", font=self.font_b).pack(anchor="w")
        self.canvas_omni = tk.Canvas(left, width=440, height=330, bg="#f7f7f7",
                                     highlightthickness=1, highlightbackground="#cccccc")
        self.canvas_omni.pack(pady=4)

        # 方向按住按钮
        pad = tk.Frame(left)
        pad.pack(pady=4)
        mk = self._hold_btn
        mk(pad, "↑ 前", 1, 0, 0, 0, 1).grid(row=0, column=1, padx=3, pady=3)
        mk(pad, "← 左", 0, 1, 0, 1, 0).grid(row=1, column=0, padx=3, pady=3)
        tk.Button(pad, text="■ 停", font=self.font_b, width=8,
                  command=self._omni_stop).grid(row=1, column=1, padx=3, pady=3)
        mk(pad, "右 →", 0, -1, 0, 1, 2).grid(row=1, column=2, padx=3, pady=3)
        mk(pad, "↓ 后", -1, 0, 0, 2, 1).grid(row=2, column=1, padx=3, pady=3)
        mk(pad, "⟲ 左转", 0, 0, 1, 3, 0).grid(row=1, column=3, padx=3, pady=3)
        mk(pad, "⟳ 右转", 0, 0, -1, 3, 1).grid(row=1, column=4, padx=3, pady=3)
        tk.Label(pad, text="按住移动，松手停", font=self.font, fg="#666666"
                 ).grid(row=2, column=0, columnspan=2, pady=2)

        # 矢量滑条
        ctl = tk.LabelFrame(right, text="车体矢量（归一化，-1..1）", font=self.font_b)
        ctl.pack(fill="x", pady=4)
        self.vx_var = tk.DoubleVar(value=0.0)
        self.vy_var = tk.DoubleVar(value=0.0)
        self.w_var = tk.DoubleVar(value=0.0)
        self.lbl_vx = tk.Label(ctl, text="vx 前后 +0.00", font=self.font)
        self.lbl_vy = tk.Label(ctl, text="vy 左右 +0.00", font=self.font)
        self.lbl_w = tk.Label(ctl, text="w 自转 +0.00", font=self.font)
        for row, (text, var, lbl) in enumerate([
                ("vx 前后", self.vx_var, self.lbl_vx),
                ("vy 左右", self.vy_var, self.lbl_vy),
                ("w  自转", self.w_var, self.lbl_w)]):
            tk.Label(ctl, text=text, font=self.font, width=8, anchor="w").grid(
                row=row, column=0, padx=6, pady=2)
            sc = tk.Scale(ctl, variable=var, from_=-1.0, to=1.0, resolution=0.01,
                          orient="horizontal", length=360, showvalue=False,
                          font=self.font)
            sc.grid(row=row, column=1, padx=6, pady=2)
            lbl.grid(row=row, column=2, padx=6, sticky="w")
        row = tk.Frame(ctl)
        row.grid(row=3, column=0, columnspan=3, pady=4)
        tk.Button(row, text="应用矢量", font=self.font_b,
                  command=self._omni_from_sliders).pack(side="left", padx=4)
        tk.Button(row, text="停止", font=self.font_b,
                  command=self._omni_stop).pack(side="left", padx=4)
        tk.Button(row, text="里程计清零", font=self.font_b,
                  command=self._odom_reset).pack(side="left", padx=4)

        wheels = tk.LabelFrame(right, text="四轮目标 / 实际（示意 m/s）", font=self.font_b)
        wheels.pack(fill="x", pady=4)
        self.wheel_vars = []
        own = ["左前", "右前", "左后", "右后"]
        for i, nm in enumerate(own):
            v = tk.StringVar(value=f"{nm}: —")
            tk.Label(wheels, textvariable=v, font=self.font, anchor="w").pack(
                fill="x", padx=8, pady=2)
            self.wheel_vars.append(v)

        tips = tk.Label(right, text=("说明：全向轮在“抬升未回 H0 / 小轮主动”时会被互锁禁止；"
                                     "当前预览仅演示界面与数据流，真实轮速/里程计由固件上报后接入。"),
                        font=self.font, fg="#555555", anchor="w", justify="left",
                        wraplength=520)
        tips.pack(fill="x", pady=6)

    def _hold_btn(self, parent, text, vx, vy, w, r, c):
        b = tk.Button(parent, text=text, font=self.font_b, width=8)
        b.bind("<ButtonPress-1>", lambda _e, vx=vx, vy=vy, w=w: self._omni_apply(vx, vy, w))
        b.bind("<ButtonRelease-1>", lambda _e: self._omni_stop())
        b.bind("<Leave>", lambda _e: None)
        return b

    def _build_lift(self):
        f = self.tab_lift
        note = ("抬升位置依靠“电机圈数示教 → 复现”：手动抬到目标高度记下 H_UP（前/后两个累计圈数），"
                "之后前往 H_UP 即回到同一高度。悬空时靠电机出力保持，注意温度与保持时长。")
        tk.Label(f, text=note, font=self.font, fg="#555555", anchor="w", justify="left",
                 wraplength=1040).pack(fill="x", padx=10, pady=(8, 4))

        disp = tk.Frame(f)
        disp.pack(fill="x", padx=10, pady=4)
        self.lift_big_vars = []
        for i, nm in enumerate(("前抬升", "后抬升")):
            box = tk.LabelFrame(disp, text=nm, font=self.font_b)
            box.grid(row=0, column=i, sticky="nsew", padx=6)
            disp.columnconfigure(i, weight=1)
            v = tk.StringVar(value="+0.00 圈")
            tk.Label(box, textvariable=v, font=("Microsoft YaHei UI", 28, "bold")
                     ).pack(padx=10, pady=6)
            sub = tk.StringVar(value="速度 0.00 圈/s  电流 0.0 A  温度 35°C")
            tk.Label(box, textvariable=sub, font=self.font).pack(padx=8, pady=(0, 8))
            self.lift_big_vars.append((v, sub))
        self.lbl_lift_diff = tk.Label(f, text="前后圈数差：+0.00 圈   |   状态：空闲   |   悬空保持：0.0 s",
                                      font=self.font_b, anchor="w")
        self.lbl_lift_diff.pack(fill="x", padx=12, pady=4)

        # 手动收放（按住才动）
        manual = tk.LabelFrame(f, text="手动收放 / 示教（按住才动，松手即停）", font=self.font_b)
        manual.pack(fill="x", padx=10, pady=4)
        row = tk.Frame(manual)
        row.pack(pady=6)
        for text, direction in (("▲ 收绳 / 抬升（按住）", 1), ("▼ 放绳 / 下降（按住）", -1)):
            b = tk.Button(row, text=text, font=("Microsoft YaHei UI", 13, "bold"),
                          width=20, height=2)
            b.bind("<ButtonPress-1>", lambda _e, d=direction: self._lift_jog_start(d))
            b.bind("<ButtonRelease-1>", lambda _e: self._lift_jog_stop())
            b.pack(side="left", padx=6)
        tk.Button(row, text="记下当前为 H_UP", font=self.font_b, height=2,
                  command=self._lift_teach).pack(side="left", padx=6)
        tk.Button(row, text="记下前杆为 H_FSTEP", font=self.font_b, height=2,
                  command=self._lift_teach_fstep).pack(side="left", padx=6)
        tk.Button(row, text="前往 H_UP", font=self.font_b, height=2,
                  command=self._lift_goto_hup).pack(side="left", padx=6)
        tk.Button(row, text="回 H0", font=self.font_b, height=2,
                  command=self._lift_goto_h0).pack(side="left", padx=6)

        row2 = tk.Frame(manual)
        row2.pack(pady=(0, 8))
        tk.Label(row2, text="单侧微调（±0.05 圈）：", font=self.font).pack(side="left", padx=4)
        for text, idx, delta in (("前 -", 0, -0.05), ("前 +", 0, 0.05),
                                 ("后 -", 1, -0.05), ("后 +", 1, 0.05)):
            tk.Button(row2, text=text, font=self.font, width=6,
                      command=lambda i=idx, d=delta: self._lift_trim(i, d)).pack(side="left", padx=3)
        tk.Button(row2, text="设当前为零点", font=self.font,
                  command=self._lift_set_zero).pack(side="left", padx=(16, 3))

        row3 = tk.Frame(manual)
        row3.pack(pady=(0, 8))
        tk.Label(row3, text="单组示教点动（只动前组或后组，按住才动；用于示教 H_FSTEP）：",
                 font=self.font).pack(side="left", padx=4)
        for text, idx, d in (("前组收 ▲", 0, 1), ("前组放 ▼", 0, -1),
                             ("后组收 ▲", 1, 1), ("后组放 ▼", 1, -1)):
            b = tk.Button(row3, text=text, font=self.font, width=9)
            b.bind("<ButtonPress-1>", lambda _e, i=idx, dd=d: self._single_jog_start(i, dd))
            b.bind("<ButtonRelease-1>", lambda _e: self._single_jog_stop())
            b.pack(side="left", padx=3)

        presets = tk.LabelFrame(f, text="高度预设（圈数）", font=self.font_b)
        presets.pack(fill="x", padx=10, pady=4)
        self.lbl_hup = tk.Label(presets, text="", font=self.font, anchor="w", justify="left")
        self.lbl_hup.pack(fill="x", padx=8, pady=6)
        tk.Label(presets, text=("提示：H_UP 记的是“抬起并承受车重后”的实际位置；绳缠绕层数/杆弯曲会变，"
                                "不要用毫米公式去算，直接示教圈数复现；改高度重新示教覆盖即可。"),
                 font=self.font, fg="#555555", anchor="w", justify="left", wraplength=1000
                 ).pack(fill="x", padx=8, pady=(0, 6))

    def _build_stair(self):
        f = self.tab_stair
        tk.Label(f, text="一键上台阶（新流程）：前杆先上台 → 全向轮微前移 → 前后同时抬底盘 → 小轮前进 → 前后同时收杆落地",
                 font=("Microsoft YaHei UI", 14, "bold"), anchor="w").pack(
            fill="x", padx=10, pady=(10, 4))
        tk.Label(f, text=("说明：人工把车开到台阶前、前杆碰到台阶后按一次“一键上台阶”，其余全自动："
                          "①前电机单独收线把前杆抬上台阶（车体仍在地面）→ ②全向轮缓慢前移一小段 → "
                          "③前后电机同时收线把底盘顶起 → ④后置小轮前进 → ⑤前、后电机同时收杆落地。"
                          "流程中随时可暂停/停止/急停，也可点“立即落地”提前结束前进。"),
                 font=self.font, fg="#555555", anchor="w", justify="left", wraplength=1020
                 ).pack(fill="x", padx=12, pady=(0, 2))

        steps_row = tk.Frame(f)
        steps_row.pack(fill="x", padx=10, pady=4)
        self.step_labels = []
        for i, nm in enumerate(STEP_NAMES_UP):
            lb = tk.Label(steps_row, text=nm, font=self.font_b, relief="groove",
                          width=11, pady=6)
            lb.pack(side="left", padx=1)
            self.step_labels.append(lb)

        self.lbl_stair_state = tk.Label(f, text="当前状态：IDLE", font=self.font_b, anchor="w")
        self.lbl_stair_state.pack(fill="x", padx=12, pady=4)
        self.lbl_stair_pre = tk.Label(f, text="", font=self.font, anchor="w", justify="left",
                                      fg="#444444")
        self.lbl_stair_pre.pack(fill="x", padx=12, pady=2)
        self.lbl_checklist = tk.Label(f, text="", font=self.font, anchor="w",
                                      justify="left", fg="#1b5e20")
        self.lbl_checklist.pack(fill="x", padx=12, pady=2)

        btns = tk.Frame(f)
        btns.pack(fill="x", padx=10, pady=6)
        self.btn_stair_start = tk.Button(
            btns, text="一键上台阶", font=("Microsoft YaHei UI", 14, "bold"),
            fg="white", bg="#1565c0", activebackground="#1e88e5", width=12, height=2,
            command=lambda: self._stair_start(False))
        self.btn_stair_start.pack(side="left", padx=4)
        self.btn_stair_down = tk.Button(
            btns, text="一键下台阶", font=("Microsoft YaHei UI", 14, "bold"),
            fg="white", bg="#2e7d32", activebackground="#388e3c", width=12, height=2,
            command=lambda: self._stair_start(True))
        self.btn_stair_down.pack(side="left", padx=4)
        self.btn_stair_land = tk.Button(
            btns, text="立即落地", font=("Microsoft YaHei UI", 13, "bold"),
            width=11, height=2, command=self._stair_confirm)
        self.btn_stair_land.pack(side="left", padx=4)
        self.btn_stair_pause = tk.Button(
            btns, text="暂停", font=self.font_b, width=9, height=2,
            command=self._stair_pause)
        self.btn_stair_pause.pack(side="left", padx=4)
        self.btn_stair_hold = tk.Button(
            btns, text="停止并保持", font=self.font_b, width=11, height=2,
            command=self._stair_hold)
        self.btn_stair_hold.pack(side="left", padx=4)
        self.btn_stair_estop = tk.Button(
            btns, text="急停", font=("Microsoft YaHei UI", 13, "bold"), fg="white",
            bg="#b71c1c", activebackground="#d32f2f", width=8, height=2,
            command=self._estop)
        self.btn_stair_estop.pack(side="left", padx=4)

        trim_row = tk.Frame(f)
        trim_row.pack(fill="x", padx=10, pady=2)
        tk.Label(trim_row, text="小轮左右微调（m/s）：", font=self.font).pack(side="left")
        for text, idx, delta in (("左 -", 0, -0.01), ("左 +", 0, 0.01),
                                 ("右 -", 1, -0.01), ("右 +", 1, 0.01)):
            tk.Button(trim_row, text=text, font=self.font, width=5,
                      command=lambda i=idx, d=delta: self._trim_small(i, d)).pack(side="left", padx=2)
        self.lbl_trim = tk.Label(trim_row, text="左 +0.00 / 右 +0.00", font=self.font)
        self.lbl_trim.pack(side="left", padx=10)
        tk.Button(trim_row, text="微调归零", font=self.font,
                  command=self._trim_small_reset).pack(side="left", padx=4)

        self.lbl_small = tk.Label(f, text="", font=self.font, anchor="w", justify="left")
        self.lbl_small.pack(fill="x", padx=12, pady=2)

        logf = tk.LabelFrame(f, text="流程事件（同时写入主界面事件标记）", font=self.font_b)
        logf.pack(fill="both", expand=True, padx=10, pady=6)
        self.stair_log = tk.Text(logf, height=9, font=self.font, wrap="word")
        scroll = tk.Scrollbar(logf, command=self.stair_log.yview)
        self.stair_log.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.stair_log.pack(side="left", fill="both", expand=True, padx=4, pady=4)
        self.stair_log.insert("end", "说明：人工到位后点“一键上台阶”：前杆上台→全向轮前移→前后同时抬底盘→小轮前进→前后同时收杆落地，全自动；随时可暂停/停止，急停为全局失能。\n")
        self.stair_log.configure(state="disabled")

    def _build_chart(self):
        f = self.tab_chart
        row = tk.Frame(f)
        row.pack(fill="x", padx=10, pady=(8, 2))
        tk.Label(row, text="底盘实时曲线（最近约 30 秒；预览为模拟数据，实测读 4~11 轴反馈）",
                 font=self.font_b).pack(side="left")
        tk.Button(row, text="导出底盘曲线CSV", font=self.font,
                  command=self._export_chart_csv).pack(side="right", padx=4)
        tk.Button(row, text="清空曲线", font=self.font,
                  command=self._clear_chart_hist).pack(side="right", padx=4)
        if not _HAS_MPL:
            tk.Label(f, text="缺少 matplotlib，无法显示曲线（不影响其他页面）。",
                     font=self.font, fg="#b00020").pack(pady=20)
            self.chart_fig = None
            self.chart_canvas = None
            return
        try:
            matplotlib.rcParams["font.sans-serif"] = [
                "Microsoft YaHei", "SimHei", "DejaVu Sans"]
            matplotlib.rcParams["axes.unicode_minus"] = False
        except Exception:
            pass
        self.chart_fig = Figure(figsize=(9.6, 6.6), dpi=100)
        axes = self.chart_fig.subplots(4, 1, sharex=True)
        self.chart_axes = axes
        self.chart_lines = {}
        spec = [
            (0, "抬升圈数 (圈)", [("front", "前抬升", "#1565c0"), ("rear", "后抬升", "#ef6c00")]),
            (1, "抬升电流 (A)", [("lift_cur_f", "前电流", "#1565c0"), ("lift_cur_r", "后电流", "#ef6c00")]),
            (2, "全向轮速度 (m/s)", [("w0", "左前", "#1f77b4"), ("w1", "右前", "#ff7f0e"),
                                     ("w2", "左后", "#2ca02c"), ("w3", "右后", "#d62728")]),
            (3, "小轮速度 (m/s)", [("small_l", "左后小轮", "#6a1b9a"), ("small_r", "右后小轮", "#00838f")]),
        ]
        for idx, ylabel, lines in spec:
            ax = axes[idx]
            ax.set_ylabel(ylabel, fontsize=9)
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
            for key, lab, color in lines:
                (ln,) = ax.plot([], [], label=lab, color=color, linewidth=1.5)
                self.chart_lines[key] = ln
            ax.legend(loc="upper right", fontsize=8, ncol=2)
        axes[-1].set_xlabel("时间 (s)", fontsize=9)
        self.chart_fig.tight_layout(pad=1.0)
        self.chart_canvas = FigureCanvasTkAgg(self.chart_fig, master=f)
        self.chart_canvas.get_tk_widget().pack(fill="both", expand=True, padx=8, pady=4)

    def _build_params(self):
        f = self.tab_params
        left = tk.LabelFrame(f, text="参数（保存后立即生效，并写入 app_settings.json）",
                             font=self.font_b)
        left.pack(side="left", fill="both", expand=True, padx=(10, 6), pady=8)
        self.param_vars = {}
        for r, (section, key, label) in enumerate(PARAM_SPECS):
            tk.Label(left, text=label, font=self.font, anchor="w").grid(
                row=r, column=0, sticky="w", padx=8, pady=3)
            try:
                val = self.cfg.get(section, {}).get(key, DEFAULT_CHASSIS_CFG[section][key])
            except Exception:
                val = 0.0
            var = tk.StringVar(value=f"{float(val):g}")
            self.param_vars[(section, key)] = var
            tk.Entry(left, textvariable=var, width=10, font=self.font).grid(
                row=r, column=1, sticky="w", padx=8, pady=3)
        tk.Button(left, text="保存参数", font=self.font_b,
                  command=self._save_params).grid(row=len(PARAM_SPECS), column=0,
                                                  columnspan=2, pady=(8, 2))
        io_row = tk.Frame(left)
        io_row.grid(row=len(PARAM_SPECS) + 1, column=0, columnspan=2, pady=(0, 8))
        tk.Button(io_row, text="导出配置 JSON", font=self.font,
                  command=self._export_cfg_json).pack(side="left", padx=2)
        tk.Button(io_row, text="导入配置 JSON", font=self.font,
                  command=self._import_cfg_json).pack(side="left", padx=2)
        tk.Button(io_row, text="读取固件参数并对比", font=self.font,
                  command=self._read_fw_cfg).pack(side="left", padx=2)

        right = tk.Frame(f)
        right.pack(side="left", fill="both", expand=True, padx=(6, 10), pady=8)

        presets = tk.LabelFrame(right, text="高度点预设（圈数）", font=self.font_b)
        presets.pack(fill="both", expand=True, pady=(0, 6))
        self.lbl_active_hup = tk.Label(presets, text="", font=self.font, anchor="w")
        self.lbl_active_hup.pack(fill="x", padx=8, pady=4)
        lb_row = tk.Frame(presets)
        lb_row.pack(fill="both", expand=True, padx=8, pady=2)
        self.preset_list = tk.Listbox(lb_row, height=7, font=self.font,
                                      exportselection=False)
        pscroll = tk.Scrollbar(lb_row, command=self.preset_list.yview)
        self.preset_list.configure(yscrollcommand=pscroll.set)
        pscroll.pack(side="right", fill="y")
        self.preset_list.pack(side="left", fill="both", expand=True)
        prow = tk.Frame(presets)
        prow.pack(fill="x", padx=6, pady=4)
        tk.Button(prow, text="记下当前为新高度点", font=self.font,
                  command=self._preset_add).pack(side="left", padx=2)
        tk.Button(prow, text="前往所选", font=self.font,
                  command=self._preset_goto).pack(side="left", padx=2)
        tk.Button(prow, text="设为 H_UP", font=self.font,
                  command=self._preset_set_hup).pack(side="left", padx=2)
        tk.Button(prow, text="覆盖所选为当前", font=self.font,
                  command=self._preset_overwrite).pack(side="left", padx=2)
        tk.Button(prow, text="删除所选", font=self.font,
                  command=self._preset_delete).pack(side="left", padx=2)

        prof = tk.LabelFrame(right, text="台阶/载荷方案预设（H_FSTEP + H_UP + 流程参数）",
                             font=self.font_b)
        prof.pack(fill="both", expand=False, pady=(0, 6))
        prof_row = tk.Frame(prof)
        prof_row.pack(fill="x", padx=6, pady=4)
        self._profile_list = tk.Listbox(prof_row, height=4, font=self.font,
                                        exportselection=False)
        self._profile_list.pack(side="left", fill="both", expand=True)
        pscroll2 = tk.Scrollbar(prof_row, command=self._profile_list.yview)
        self._profile_list.configure(yscrollcommand=pscroll2.set)
        pscroll2.pack(side="right", fill="y")
        pbtns = tk.Frame(prof)
        pbtns.pack(fill="x", padx=6, pady=(0, 4))
        tk.Button(pbtns, text="保存当前为方案", font=self.font,
                  command=self._profile_save).pack(side="left", padx=2)
        tk.Button(pbtns, text="载入所选", font=self.font,
                  command=self._profile_load).pack(side="left", padx=2)
        tk.Button(pbtns, text="删除所选", font=self.font,
                  command=self._profile_delete).pack(side="left", padx=2)

        tests = tk.LabelFrame(right, text="测试 / 报告", font=self.font_b)
        tests.pack(fill="x", pady=(0, 2))
        trow = tk.Frame(tests)
        trow.pack(fill="x", padx=6, pady=5)
        tk.Button(trow, text="抬升循环测试 (3 次)", font=self.font,
                  command=self._start_lift_cycle_test).pack(side="left", padx=2)
        tk.Button(trow, text="停止测试", font=self.font,
                  command=self._stop_lift_cycle_test).pack(side="left", padx=2)
        tk.Button(trow, text="生成底盘测试报告", font=self.font,
                  command=self._export_report).pack(side="left", padx=2)
        self.lbl_test = tk.Label(tests, text="循环测试：空闲", font=self.font,
                                 anchor="w", justify="left")
        self.lbl_test.pack(fill="x", padx=8, pady=(0, 6))
        tk.Label(tests, text=("说明：循环测试在预览模式下按 H_UP 自动往返 3 次并统计到达圈数误差、"
                              "最大前后差与最高温度；实测模式仅提示需固件支持。报告包含参数、高度点、"
                              "事件日志和当前曲线截图。"),
                 font=self.font, fg="#555555", anchor="w", justify="left",
                 wraplength=420).pack(fill="x", padx=8, pady=(0, 6))
        self._refresh_preset_list()
        self._refresh_profile_list()

    def _build_calib(self):
        f = self.tab_calib
        # ---- 左：标定向导 ----
        left = tk.Frame(f)
        left.pack(side="left", fill="both", expand=True, padx=(10, 5), pady=8)
        omni = tk.LabelFrame(left, text="全向轮方向 / 直线标定（台架空载、车轮离地时做）",
                             font=self.font_b)
        omni.pack(fill="x", pady=(0, 6))
        tk.Label(omni, text=("逐个点动一个轮子（小速度），看实际转动方向；不对就勾选“取反”。"
                             "保存后把 4 个符号填进 chassis.c 的 s_omni_dir[]（顺序：左前/右前/左后/右后）。"),
                 font=self.font, fg="#555555", anchor="w", justify="left", wraplength=470
                 ).pack(fill="x", padx=8, pady=4)
        own = ["左前(0)", "右前(1)", "左后(2)", "右后(3)"]
        self.omni_sign_vars = []
        for i in range(4):
            row = tk.Frame(omni)
            row.pack(fill="x", padx=8, pady=2)
            tk.Label(row, text=f"轮{i} {own[i][:2]}", font=self.font, width=10,
                     anchor="w").pack(side="left")
            b = tk.Button(row, text="点动 +2 rad/s（按住）", font=self.font)
            b.bind("<ButtonPress-1>", lambda _e, i=i: self._bench_single_start(i, 2.0))
            b.bind("<ButtonRelease-1>", lambda _e: self._bench_single_stop())
            b.pack(side="left", padx=4)
            try:
                sign_i = int(self.cfg["omni"].get("dir_signs", [1, 1, 1, 1])[i])
            except Exception:
                sign_i = 1
            var = tk.IntVar(value=1 if sign_i < 0 else 0)
            tk.Checkbutton(row, text="取反", variable=var, font=self.font).pack(side="left", padx=4)
            self.omni_sign_vars.append(var)
        orow = tk.Frame(omni)
        orow.pack(fill="x", padx=8, pady=4)
        tk.Button(orow, text="保存方向符号", font=self.font_b,
                  command=self._save_omni_signs).pack(side="left", padx=2)
        tk.Button(orow, text="直线测试(1m)", font=self.font,
                  command=self._calib_straight_test).pack(side="left", padx=6)
        self.lbl_calib_note = tk.Label(omni, text="", font=self.font, fg="#444444",
                                       anchor="w", justify="left", wraplength=470)
        self.lbl_calib_note.pack(fill="x", padx=8, pady=2)

        guided = tk.LabelFrame(left, text="抬升引导示教（H_FSTEP → H_UP）", font=self.font_b)
        guided.pack(fill="both", expand=True, pady=(0, 6))
        tk.Label(guided, text="步骤：①回 H0 → ②只动前组点动到“前杆落上台阶” → ③记下 H_FSTEP → "
                              "④前后同时点动到“底盘抬起到位” → ⑤记下 H_UP。",
                 font=self.font, fg="#555555", anchor="w", justify="left", wraplength=470
                 ).pack(fill="x", padx=8, pady=4)
        g1 = tk.Frame(guided)
        g1.pack(fill="x", padx=8, pady=2)
        tk.Label(g1, text="①", font=self.font_b).pack(side="left")
        tk.Button(g1, text="回 H0", font=self.font,
                  command=self._lift_goto_h0).pack(side="left", padx=2)
        tk.Button(g1, text="设当前为零点", font=self.font,
                  command=self._lift_set_zero).pack(side="left", padx=2)
        tk.Button(g1, text="自动回零", font=self.font,
                  command=self._lift_auto_home).pack(side="left", padx=2)
        g2 = tk.Frame(guided)
        g2.pack(fill="x", padx=8, pady=2)
        tk.Label(g2, text="②③ 前组:", font=self.font_b).pack(side="left")
        for text, d in (("收 ▲", 1), ("放 ▼", -1)):
            b = tk.Button(g2, text=text, font=self.font, width=5)
            b.bind("<ButtonPress-1>", lambda _e, dd=d: self._single_jog_start(0, dd))
            b.bind("<ButtonRelease-1>", lambda _e: self._single_jog_stop())
            b.pack(side="left", padx=2)
        tk.Button(g2, text="记下 H_FSTEP", font=self.font,
                  command=self._lift_teach_fstep).pack(side="left", padx=6)
        g3 = tk.Frame(guided)
        g3.pack(fill="x", padx=8, pady=2)
        tk.Label(g3, text="④⑤ 前后同时:", font=self.font_b).pack(side="left")
        for text, d in (("收 ▲", 1), ("放 ▼", -1)):
            b = tk.Button(g3, text=text, font=self.font, width=5)
            b.bind("<ButtonPress-1>", lambda _e, dd=d: self._lift_jog_start(dd))
            b.bind("<ButtonRelease-1>", lambda _e: self._lift_jog_stop())
            b.pack(side="left", padx=2)
        tk.Button(g3, text="记下 H_UP", font=self.font,
                  command=self._lift_teach).pack(side="left", padx=6)
        self.lbl_guided = tk.Label(guided, text="", font=self.font, anchor="w",
                                   justify="left")
        self.lbl_guided.pack(fill="x", padx=8, pady=4)

        # ---- 右：单轴测试 / 自动台架自测 ----
        right = tk.Frame(f)
        right.pack(side="left", fill="both", expand=True, padx=(5, 10), pady=8)
        single = tk.LabelFrame(right, text="单轴点动（8 台底盘电机任选）", font=self.font_b)
        single.pack(fill="x", pady=(0, 6))
        r1 = tk.Frame(single)
        r1.pack(fill="x", padx=8, pady=4)
        tk.Label(r1, text="电机:", font=self.font).pack(side="left")
        # 下拉框只显示安装位置名；内部编号来自 CHASSIS_AXES 顺序 0..7
        labels = [n for _a, n in CHASSIS_AXES]
        self._bench_axis_labels = labels
        self.bench_axis_var = tk.StringVar(value=labels[0])
        ttk.Combobox(r1, textvariable=self.bench_axis_var, values=labels,
                     state="readonly", width=18, font=self.font).pack(side="left", padx=4)
        tk.Label(r1, text="rad/s:", font=self.font).pack(side="left", padx=(8, 2))
        self.bench_speed_var = tk.StringVar(value="1.0")
        tk.Entry(r1, textvariable=self.bench_speed_var, width=6, font=self.font).pack(side="left")
        r2 = tk.Frame(single)
        r2.pack(fill="x", padx=8, pady=4)
        # 按住才动
        self._bench_start_btn = tk.Button(r2, text="启动点动（按住才动）", font=self.font_b)
        self._bench_start_btn.bind("<ButtonPress-1>", lambda _e: self._bench_ui_start())
        self._bench_start_btn.bind("<ButtonRelease-1>", lambda _e: self._bench_ui_stop())
        self._bench_start_btn.pack(side="left", padx=2)
        tk.Button(r2, text="停止", font=self.font,
                  command=self._bench_ui_stop).pack(side="left", padx=6)
        tk.Label(single, text="说明：点动直接让该电机按给定角速度转（全向轮速度模式；抬升/小轮 MIT kp=0+kd），"
                              "台架测试请先架空/卸载，随时松手或点停止。",
                 font=self.font, fg="#555555", anchor="w", justify="left", wraplength=470
                 ).pack(fill="x", padx=8, pady=(0, 4))

        auto = tk.LabelFrame(right, text="一键台架自测 / 报告", font=self.font_b)
        auto.pack(fill="x", pady=(0, 6))
        arow = tk.Frame(auto)
        arow.pack(fill="x", padx=8, pady=4)
        tk.Button(arow, text="一键台架自测（8 台电机）", font=self.font_b,
                  command=self._start_bench_auto).pack(side="left", padx=2)
        tk.Button(arow, text="停止自测", font=self.font,
                  command=self._stop_bench_auto).pack(side="left", padx=2)
        tk.Button(arow, text="上电自检（静态）", font=self.font,
                  command=self._static_selfcheck).pack(side="left", padx=2)
        tk.Button(arow, text="记录直线偏差", font=self.font,
                  command=self._record_straight_offset).pack(side="left", padx=2)
        self.lbl_bench = tk.Label(auto, text="台架自测：空闲", font=self.font,
                                  anchor="w", justify="left", wraplength=470)
        self.lbl_bench.pack(fill="x", padx=8, pady=4)
        tk.Label(auto, text="流程：全向轮 4 轴各小速度 0.5s → 抬升前/后各 0.4s → 小轮左/右各 0.4s；"
                            "每轴记录在线/是否动作/结果，结束后自动写入报告。预览模式为模拟通过。",
                 font=self.font, fg="#555555", anchor="w", justify="left", wraplength=470
                 ).pack(fill="x", padx=8, pady=(0, 4))

    # -------------------------------------------------------------- helpers
    def _send(self, cmd, log=True):
        """向固件发送一条约定命令（预览下只写日志；log=False 用于周期重发不刷屏）。"""
        if not cmd:
            return
        if log:
            self._log_event(f"发送: {cmd}")
        try:
            self.reader.send_cmd(cmd)
        except Exception as exc:  # noqa: BLE001
            if log:
                self._log_event(f"发送失败: {exc}")

    def _log_event(self, text):
        try:
            self._event_lines.append((time.strftime("%Y-%m-%d %H:%M:%S"), str(text)))
            if len(self._event_lines) > 500:
                self._event_lines = self._event_lines[-500:]
        except Exception:
            pass
        try:
            if hasattr(self.reader, "push_log"):
                self.reader.push_log(f"[底盘] {text}")
        except Exception:
            pass
        ts = time.strftime("%H:%M:%S")
        try:
            self.stair_log.configure(state="normal")
            self.stair_log.insert("end", f"[{ts}] {text}\n")
            # 只保留最近 300 行，避免长时间运行后 Text 控件累积过慢
            try:
                nlines = int(self.stair_log.index("end-1c").split(".")[0])
                if nlines > 320:
                    self.stair_log.delete("1.0", f"{nlines - 300}.0")
            except Exception:
                pass
            self.stair_log.see("end")
            self.stair_log.configure(state="disabled")
        except Exception:
            pass
        try:
            if hasattr(self.plot, "add_event"):
                self.plot.add_event(f"[底盘] {text}")
        except Exception:
            pass

    def _lift_index(self, idx):
        return 0 if idx == 0 else 1

    def _hup(self):
        h = self.cfg.get("h_up", {})
        f, r = h.get("front"), h.get("rear")
        if f is None or r is None:
            return None
        return [float(f), float(r)]

    # ------------------------------------------------- firmware status / preflight
    def _parse_chs_line(self, line):
        """解析固件机器可读状态行 `CHS,key=value,...`; 失败返回 None。"""
        s = str(line).strip()
        if not s.startswith("CHS,"):
            return None
        d = {}
        for item in s.split(",")[1:]:
            if "=" not in item:
                continue
            k, v = item.split("=", 1)
            d[k.strip()] = v.strip()
        # 残缺 CHS 不能当成安全状态: 必须包含阶段/急停/前后圈数等关键字段
        if not all(k in d for k in ("mode", "stair", "paused", "estop", "front", "rear")):
            return None

        def fnum(k, default=None):
            try:
                return float(d[k])
            except Exception:
                return default

        def inum(k, default=0):
            try:
                return int(float(d[k]))
            except Exception:
                try:
                    return int(str(d[k]), 0)   # 兼容 alarm=0x40 这种十六进制写法
                except Exception:
                    return default

        front = fnum("front", 0.0)
        rear = fnum("rear", 0.0)
        if front is None or rear is None:
            return None
        return {
            "mode": d.get("mode", "?"), "stair": d.get("stair", "IDLE"),
            "dir": d.get("dir", "UP"),
            "paused": inum("paused") != 0, "reason": d.get("reason", "-"),
            "omni": inum("drive") != 0, "small": inum("small") != 0,
            "estop": inum("estop") != 0, "lift": [front, rear],
            "servo": inum("servo") != 0, "jog": inum("jog") != 0,
            "home": inum("home", 0),
            "fault": inum("fault", 0) != 0,
            "coord": inum("coord", 1) != 0,
            "ready": inum("ready", 1) != 0,
            "tf": inum("tf") != 0, "tr": inum("tr") != 0,
            "target_f": fnum("target_f", 0.0), "target_r": fnum("target_r", 0.0),
            "hup": inum("hup") != 0, "hup_f": fnum("hup_f", 0.0),
            "hup_r": fnum("hup_r", 0.0),
            "fstep_valid": inum("fstep") != 0, "h_fstep": fnum("fstep_v"),
            "bench": inum("bench", -1), "bench_v": fnum("bench_v", 0.0),
            "alarm": inum("alarm", 0), "hold_t": fnum("hold_t", 0.0),
            "temp": [fnum("t0", 0.0) or 0.0, fnum("t1", 0.0) or 0.0],
            "torque": [fnum("tq0", 0.0) or 0.0, fnum("tq1", 0.0) or 0.0],
            "source": "chs",
        }

    def _parse_chassis_status(self, lines):
        """解析固件 `chassis status` 输出；找不到返回 None。优先 CHS 结构化行，旧固件退回中文解析。"""
        import re
        # 1) 新固件: 最后一条 CHS 行
        for idx in range(len(lines) - 1, -1, -1):
            st = self._parse_chs_line(lines[idx])
            if st is not None:
                return st
        # 2) 旧固件: 中文文本
        last = None
        for idx in range(len(lines) - 1, -1, -1):
            s = str(lines[idx]).strip()
            if s.startswith("底盘:"):
                last = idx
                break
        if last is None:
            return None
        head = str(lines[last])
        m = re.search(r"模式=(\S+)\s+台阶=(\S+?)(\(暂停\))?\s+全向轮=(\S+)\s+小轮=(\S+)\s+急停=(\S+)", head)
        if not m:
            return None
        st = {"mode": m.group(1), "stair": m.group(2), "dir": "UP",
              "paused": bool(m.group(3)), "omni": m.group(4) == "ON",
              "small": m.group(5) == "ON", "estop": "锁存" in m.group(6),
              "lift": None, "h_fstep": None, "servo": False, "source": "text",
              "fault": False, "coord": True, "ready": True, "home": 0,
              "reason": "-", "alarm": 0}
        for j in range(last + 1, min(len(lines), last + 10)):
            s = str(lines[j]).strip()
            if not s:
                continue
            ml = re.search(r"^抬升:\s*前\s*([+-]?[\d.]+)\s*圈.*?后\s*([+-]?[\d.]+)\s*圈", s)
            if ml:
                st["lift"] = [float(ml.group(1)), float(ml.group(2))]
                continue
            mf = re.search(r"H_FSTEP:\s*(?:前\s*)?([+-]?[\d.]+)\s*圈", s)
            if mf:
                st["h_fstep"] = float(mf.group(1))
                continue
            ms = re.search(r"伺服=(\S+)\s+jog=(\S+)\s+小轮=(\S+)", s)
            if ms:
                st["servo"] = ms.group(1) == "ON"
        return st

    def _telemetry_latest_t(self):
        """主曲线 axis_data 中最新的 TEL2 时间戳(秒); 没有数据返回 0。"""
        data = getattr(self.plot, "axis_data", {}) or {}
        tmax = 0.0
        for d in data.values():
            try:
                tq = d.get("t")
                if tq:
                    v = float(tq[-1])
                    if v > tmax:
                        tmax = v
            except Exception:
                continue
        return tmax

    def _mark_fw_stale(self, why):
        """固件状态过期/断线: 停止保活与本地待执行动作, 不再使用旧数据判断安全。"""
        self._fw_stale = True
        self.omni_cmd = [0.0, 0.0, 0.0]
        self._bench_override = None
        self._bench_queue = []
        self._bench_current = None
        self.jog_dir = 0
        self.single_jog = None
        self.small_enabled = False
        self.small_target = [0.0, 0.0]
        self.mode_text = f"通信异常：{why}"
        if not self._fw_stale_logged:
            self._fw_stale_logged = True
            self._log_event(f"固件状态过期/断线（{why}）：已停止重发运动指令，等待恢复")

    def _sync_from_firmware(self, dt):
        """实测模式：每 0.5s 请求一次 `chassis status` 并同步界面状态。

        流程：
          1) 断开串口则直接返回（保留上次状态显示）；
          2) 距上次请求 >=0.5s 就 send_cmd("chassis status")，不发日志避免刷屏；
          3) 取最近串口行交给 _parse_chassis_status()（优先 CHS 结构化行）；
          4) 用固件回显覆盖 APP 本地状态：seq_state（阶段）、paused、small_enabled、
             lift_turns（当前圈数，避免 APP 自己积分漂移）、estop（锁存/清除跟随固件）；
          5) 记录固件暂停原因 _fw_pause_reason、告警位图 _fw_alarm_mask，供告警横幅显示；
          6) 新固件 CHS 还带目标圈数 tf/tr/target_f/target_r 和 NVS 里的 H_UP/H_FSTEP：
             流程中/暂停时同步目标，H_UP/H_FSTEP 与本地配置不一致时写回 app_settings.json；
          7) mode_text 显示“固件:模式/阶段（暂停:原因）”。

        注意：这是轮询同步（最多约 0.5s 延迟），暂停/继续按钮会先乐观改本地状态，
        下一次 CHS 到达后仍以固件为准；急停只跟随固件 CHS 的 estop 字段。
        """
        if self.preview:
            return
        try:
            connected = bool(getattr(self.reader, "connected", False))
        except Exception:
            connected = False
        now = time.monotonic()
        # 遥测新鲜度优先用 SerialReader 实际收到 TEL/CHS 的时间戳(即使曲线被冻结也能判活);
        # 没有该字段的旧 reader/测试桩才退回看 plot.axis_data 的 t 是否在增长.
        rx_ts = 0.0
        has_reader_ts = False
        for attr in ("last_chs_rx_t", "last_tel_rx_t"):
            if hasattr(self.reader, attr):
                has_reader_ts = True
                try:
                    rx_ts = max(rx_ts, float(getattr(self.reader, attr) or 0.0))
                except Exception:
                    pass
        if has_reader_ts:
            if rx_ts > getattr(self, "_last_reader_rx_t", 0.0):
                self._last_reader_rx_t = rx_ts
                self._fw_status_rx_t = now
        else:
            tel_t = self._telemetry_latest_t()
            if tel_t > getattr(self, "_last_tel_t", 0.0) + 1e-6:
                self._last_tel_t = tel_t
                self._fw_status_rx_t = now
        if not connected:
            self._mark_fw_stale("串口断开")
            return
        if now - self._last_status_req_t >= 0.5:
            self._last_status_req_t = now
            try:
                self.reader.send_cmd("chassis status")
            except Exception:
                return
        try:
            lines = self.reader.get_recent_lines()
        except Exception:
            lines = []
        st = self._parse_chassis_status(lines)
        if not st:
            if now - getattr(self, "_fw_status_rx_t", 0.0) > 1.5:
                self._mark_fw_stale("固件遥测/状态超时")
            return
        # 状态内容变化也算“固件活着”的证据(即使 TEL2 暂未到)
        sig = "|".join(str(st.get(k, "")) for k in (
            "mode", "stair", "dir", "paused", "reason", "small", "estop",
            "fault", "coord", "ready", "home", "alarm", "lift", "ready"))
        status_changed = (sig != self._last_status_sig)
        if status_changed:
            self._last_status_sig = sig
            self._fw_status_rx_t = now
        if now - getattr(self, "_fw_status_rx_t", 0.0) > 1.5:
            self._mark_fw_stale("固件遥测/状态超时")
            return
        if self._fw_stale:
            self._fw_stale = False
            self._fw_stale_logged = False
            self._log_event("固件状态恢复：重新同步，需确认后再发运动命令")
        prev_status = self.fw_status or {}
        self.fw_status = st
        self._fw_fault = bool(st.get("fault", False))
        self._fw_coord_valid = bool(st.get("coord", True))
        self._fw_ready = bool(st.get("ready", True))
        if not self._fw_ready:
            self.mode_text = "固件底盘轴未就绪(轴数不足)"
            return
        prev = self.seq_state
        stair = st["stair"]
        if stair in ("IDLE", "DONE", "ESTOP") or stair in STAIR_RUN_STATES:
            if stair != prev and (stair in ("LIFTING", "LANDING", "DOWN_LIFT", "DOWN_LOWER")):
                self._lift_seg_start = list(self.lift_turns)
            self.seq_state = stair
        else:
            # 未知/残缺阶段不覆盖本地状态
            self._mark_fw_stale("未知台阶阶段 " + str(stair))
            return
        if st.get("source") == "chs":
            new_down = (st.get("dir") == "DOWN")
            if new_down != self.stair_down:
                self.stair_down = new_down
                self._apply_step_names(new_down)
        self.paused = st["paused"]
        self.small_enabled = st["small"] and not self.paused
        if self.small_enabled:
            base = float(self.cfg.get("stair", {}).get("speed", 0.15))
            self.small_target = [base + self.small_trim[0], base + self.small_trim[1]]
        else:
            self.small_target = [0.0, 0.0]
        if st.get("lift") is not None:
            self.lift_turns = list(st["lift"])
        # 急停状态: 发急停后有 1.2s 保护窗口忽略旧回包; 解除需等 CHS 真正 estop=0
        if st["estop"]:
            self.estop = True
            self._estop_clear_pending = False
        elif self.estop:
            if now < self._estop_guard_until:
                pass  # 仍可能是急停前的旧状态回包, 忽略
            elif stair == "ESTOP":
                pass  # 固件流程仍处 ESTOP, 不能仅凭 estop 位清本地
            else:
                self.estop = False
                self._estop_clear_pending = False
        reason = st.get("reason") or ""
        if reason == "-":
            reason = ""
        self._fw_pause_reason = reason if self.paused else ""
        if self.paused and reason and reason != prev_status.get("reason") and reason != "-":
            self._log_event(f"固件已暂停：原因={reason}")
        self._fw_alarm_mask = int(st.get("alarm", 0) or 0)
        # 新固件 CHS 带目标/H_UP/H_FSTEP，实时同步
        if st.get("source") == "chs":
            if (self.seq_state in STAIR_RUN_STATES or self.paused):
                self.lift_target = [
                    st["target_f"] if st.get("tf") else None,
                    st["target_r"] if st.get("tr") else None,
                ]
            if st.get("hup"):
                hf, hr = float(st["hup_f"]), float(st["hup_r"])
                hup = self.cfg.get("h_up") or {}
                if hup.get("front") is None or abs(float(hup.get("front", 0)) - hf) > 0.005 \
                        or hup.get("rear") is None or abs(float(hup.get("rear", 0)) - hr) > 0.005:
                    self.cfg["h_up"] = {"front": hf, "rear": hr,
                                        "source": "固件 NVS"}
                    _save_chassis_cfg(self.cfg)
                    self._log_event(f"已从固件同步 H_UP={hf:+.2f}/{hr:+.2f} 圈")
            if st.get("fstep_valid") and st.get("h_fstep") is not None:
                fv = float(st["h_fstep"])
                old = self._fstep()
                if old is None or abs(old - fv) > 0.005:
                    self.cfg["h_fstep"] = fv
                    _save_chassis_cfg(self.cfg)
                    self._log_event(f"已从固件同步 H_FSTEP={fv:+.2f} 圈")
        # 自动回零状态(home: 0 空闲 / 1 寻底 / 2 回退): 从运行变空闲时记一条完成日志
        if st.get("source") == "chs":
            prev_home = self._fw_home
            self._fw_home = int(st.get("home", 0) or 0)
            if self._fw_home != 0:
                home_txt = {1: "寻底/堵转检测", 2: "回退释放张力"}.get(self._fw_home, "进行中")
                self.mode_text = f"固件:{st['mode']}/{stair} 自动回零:{home_txt}"
            elif prev_home != 0:
                self._log_event("固件自动回零完成：回退后位置已记为 0 点")
        self._fw_loaded_cfg = True
        if self._fw_home == 0:
            self.mode_text = f"固件:{st['mode']}/{stair}" + (
                f"（暂停:{reason}）" if self.paused and reason else "")
        if self._fw_fault:
            self.mode_text += "（固件故障锁存: 需 stop/重新使能或回零）"
        if not self._fw_coord_valid:
            self.mode_text += "（抬升坐标无效: 请自动回零/确认H0后设零）"
        # 解析固件静态自检行 CHK,...(只在新结果出现时记日志)
        for line in reversed(lines):
            chk = self._parse_chk_line(line)
            if chk is None:
                continue
            sig = "|".join(f"{k}={v}" for k, v in sorted(chk.items()))
            if sig != self._fw_chk_sig:
                self._fw_chk_sig = sig
                ok = chk.get("ok") == "1"
                msg = (f"固件自检{'通过' if ok else '未通过'}：在线 {chk.get('online', '?')}，"
                       f"量程 {chk.get('ranges', '?')}，故障 {chk.get('faults', '?')}，"
                       f"发送异常 {chk.get('tx_bad', '?')}，"
                       f"温度{'OK' if chk.get('temp') == '1' else '异常'}，"
                       f"急停{'锁存' if chk.get('estop') != '1' else '正常'}，"
                       f"抬升在H0={'是' if chk.get('h0') == '1' else '否'}，"
                       f"H_UP={'已示教' if chk.get('hup') == '1' else '未示教'}，"
                       f"H_FSTEP={'已示教' if chk.get('fstep') == '1' else '未示教'}")
                self.fw_selftest = msg
                self._log_event(msg)
            break
        # 读取固件参数 CFG,key,value 行并对比(点击“读取固件参数并对比”后 1.5s 内有效)
        if time.monotonic() < self._expect_fw_cfg_until:
            vals = {}
            for line in lines:
                s = str(line).strip()
                if s.startswith("CFG,"):
                    parts = s.split(",")
                    if len(parts) >= 3:
                        vals[parts[1]] = ",".join(parts[2:])
            if vals:
                self.fw_cfg_values = vals
                self._expect_fw_cfg_until = 0.0
                self._cfg_compare_with_fw(vals)

    def _preflight_checklist(self):
        """爬楼前检查清单：返回 [(ok, text)]；最后一项为人工确认项。"""
        items = []
        hup = self._hup()
        fstep = self._fstep()
        items.append((hup is not None, "H_UP 已示教"))
        items.append((fstep is not None, "H_FSTEP 已示教"))
        h0_ok = abs(self.lift_turns[0]) <= 0.15 and abs(self.lift_turns[1]) <= 0.15
        if self.preview:
            items.append((h0_ok, "抬升在 H0"))
            items.append((True, "8 台电机在线（预览模拟）"))
            items.append((True, "无故障码（预览模拟）"))
        else:
            axes = self._axes_current or self._axis_latest()
            online = sum(1 for a, _n in CHASSIS_AXES
                         if axes.get(a, {}).get("online"))
            items.append((not self._fw_stale, "固件状态新鲜" if not self._fw_stale else "固件状态过期/断线"))
            items.append((bool(self._fw_ready), "固件轴数就绪（8 轴）" if self._fw_ready else "固件底盘轴数不足"))
            items.append((online == 8, f"8 台电机在线（{online}/8）"))
            errs = [AXIS_NAMES[a] for a, _n in CHASSIS_AXES
                    if axes.get(a, {}).get("fb_err", 0) >= 5]
            items.append((not errs, "无故障码" if not errs else "故障：" + "、".join(errs)))
            items.append((bool(self._fw_coord_valid),
                          "抬升坐标有效" if self._fw_coord_valid else "抬升坐标无效（需自动回零/设零）"))
            items.append((not self._fw_fault, "固件无故障锁存" if not self._fw_fault else "固件故障锁存中"))
            items.append((h0_ok, "抬升在 H0"))
        items.append((not self.estop, "急停未锁存"))
        try:
            tmax = max(self.lift_temp)
            tlim = float(self.cfg.get("alarms", {}).get("lift_temp", 80.0))
            items.append((tmax < tlim, f"抬升温度正常（{tmax:.0f}°C < {tlim:.0f}°C）"))
        except Exception:
            pass
        items.append((True, "人工确认：机械臂已收起/固定，车辆已对正台阶"))
        return items

    # ------------------------------------------------- profiles (台阶/载荷方案)
    def _profile_items(self):
        items = self.cfg.get("profiles")
        if not isinstance(items, list):
            items = []
            self.cfg["profiles"] = items
        return items

    def _refresh_profile_list(self):
        if self._profile_list is None:
            return
        try:
            self._profile_list.delete(0, tk.END)
            for p in self._profile_items():
                hup = p.get("h_up") or {}
                try:
                    txt = (f"{p.get('name', '?')}：FSTEP={float(p.get('h_fstep', 0)):+.2f} "
                           f"H_UP=({float(hup.get('front', 0)):+.2f}/{float(hup.get('rear', 0)):+.2f}) "
                           f"creep={float(p.get('creep_time', 1.0)):.1f}s adv={float(p.get('advance_time', 2.0)):.1f}s")
                except Exception:
                    txt = f"{p.get('name', '?')}"
                self._profile_list.insert(tk.END, txt)
        except Exception:
            pass

    def _profile_save(self):
        if self.estop:
            return
        name = simpledialog.askstring(
            "方案预设", "给当前台阶/载荷方案起个名字（例如 一级台阶-臂收起）：",
            initialvalue=f"方案{len(self._profile_items()) + 1}", parent=self.top)
        if not name:
            return
        name = name.strip()[:30]
        hup = self.cfg.get("h_up", {})
        stair = self.cfg.get("stair", {})
        data = {
            "name": name,
            "h_fstep": self._fstep(),
            "h_up": {"front": hup.get("front"), "rear": hup.get("rear")},
            "creep_time": stair.get("creep_time", 1.0),
            "creep_vx": stair.get("creep_vx", 0.35),
            "advance_time": stair.get("advance_time", 2.0),
            "speed": stair.get("speed", 0.15),
            "note": f"保存于 {time.strftime('%Y-%m-%d %H:%M:%S')}",
        }
        items = self._profile_items()
        for i, p in enumerate(items):
            if p.get("name") == name:
                items[i] = data
                break
        else:
            items.append(data)
        _save_chassis_cfg(self.cfg)
        self._refresh_profile_list()
        self._log_event(f"方案「{name}」已保存")

    def _profile_load(self):
        if self._profile_list is None:
            return
        sel = self._profile_list.curselection()
        if not sel:
            messagebox.showinfo("方案", "请先选中一个方案", parent=self.top)
            return
        items = self._profile_items()
        i = int(sel[0])
        if not (0 <= i < len(items)):
            return
        p = items[i]
        if p.get("h_fstep") is not None:
            self.cfg["h_fstep"] = float(p["h_fstep"])
        hup = p.get("h_up") or {}
        if hup.get("front") is not None and hup.get("rear") is not None:
            self.cfg["h_up"] = {"front": float(hup["front"]),
                                "rear": float(hup["rear"]),
                                "source": f"方案 {p.get('name', '')}"}
        stair = self.cfg.setdefault("stair", {})
        for k in ("creep_time", "creep_vx", "advance_time", "speed"):
            if p.get(k) is not None:
                stair[k] = float(p[k])
        self.cfg["lift"]["speed"] = float(self.cfg.get("lift", {}).get("speed", 0.6))
        _save_chassis_cfg(self.cfg)
        self._sync_param_vars()
        self._refresh_preset_list()
        self._log_event(f"已载入方案「{p.get('name', '')}」：H_FSTEP={self.cfg.get('h_fstep')} H_UP={self.cfg.get('h_up')}")
        if not self.preview:
            if self._fw_stale or self._lift_active_sequence():
                self._log_event("方案已保存到APP，但固件当前不可下发(状态过期/流程中)；请空闲时点“保存参数”并重新示教")
            else:
                # 实测载入方案后必须把新的 H_UP/H_FSTEP 和流程参数同步到固件, 否则固件仍用旧示教值
                hup_now = self._hup()
                fstep_now = self._fstep()
                if hup_now is not None:
                    self._send(f"chassis lift teach {hup_now[0]:.3f} {hup_now[1]:.3f}")
                if fstep_now is not None:
                    self._send(f"chassis lift teachfront {fstep_now:.3f}")
                self._push_params_to_firmware(log=True)
                self._log_event("已把方案的高度点/参数下发固件")

    def _profile_delete(self):
        if self._profile_list is None:
            return
        sel = self._profile_list.curselection()
        if not sel:
            return
        items = self._profile_items()
        i = int(sel[0])
        if 0 <= i < len(items):
            name = items.pop(i).get("name", "")
            _save_chassis_cfg(self.cfg)
            self._refresh_profile_list()
            self._log_event(f"已删除方案「{name}」")

    def _sync_param_vars(self):
        for section, key, _label in PARAM_SPECS:
            var = self.param_vars.get((section, key))
            if var is None:
                continue
            try:
                v = self.cfg.get(section, {}).get(key, DEFAULT_CHASSIS_CFG[section][key])
                var.set(f"{float(v):g}")
            except Exception:
                pass

    # ------------------------------------------------- calibration / bench test
    def _save_omni_signs(self):
        signs = [(-1 if v.get() else 1) for v in self.omni_sign_vars]
        self.cfg["omni"]["dir_signs"] = signs
        _save_chassis_cfg(self.cfg)
        self._log_event(
            "全向轮方向符号已保存(左前/右前/左后/右后)=" + ",".join(str(s) for s in signs))
        if not self.preview:
            why = self._cfg_busy_reason()
            if why:
                self._log_event(f"方向符号已存APP，但未下发固件：{why}")
                self.lbl_calib_note.configure(
                    text="已保存方向符号：" + " / ".join(str(s) for s in signs)
                         + f"（仅APP；未下发固件：{why}）")
                return
            self._send("chassis cfg set omni.dir " + ",".join(str(s) for s in signs), log=False)
            self._send("chassis cfg save", log=False)
            self._send("chassis cfg", log=False)
            self._expect_fw_cfg_until = time.monotonic() + 2.0
            self._cfg_push_pending = True
            self._log_event("方向符号已发送固件，等待 CFG 回读确认…")
        self.lbl_calib_note.configure(
            text="已保存方向符号：" + " / ".join(str(s) for s in signs)
                 + ("（预览模拟生效）" if self.preview else "（已发送固件 omni.dir + save，等待回读）"))

    def _calib_straight_test(self):
        if self.estop:
            return
        if self._lift_active_sequence():
            self._log_event("台阶流程进行中，不能做直线测试")
            return
        if not self.preview and self._fw_stale:
            self._log_event("固件状态过期/断线，不能做直线测试")
            return
        # 按钮叫“直线测试(1m)”就真的走 1m: 距离 = vx*max_vx*t → 算出时长, 限制在 1~8s
        vx_cmd = 0.30
        max_vx = float(self.cfg.get("omni", {}).get("max_vx", 0.6)) or 0.6
        t_test = max(1.0, min(8.0, 1.0 / (vx_cmd * max_vx)))
        self._straight_test_vx = vx_cmd
        self._straight_test_t = t_test
        self._straight_test_end = time.monotonic() + t_test
        # 实测同样走 _omni_apply：APP 每 0.15s 重发 chassis drive（固件 0.5s 失联自动停车）
        self._omni_apply(vx_cmd, 0.0, 0.0)
        if self.omni_cmd[0] <= 0.0:
            self._straight_test_end = None
            return
        self._log_event(f"直线测试开始：vx={vx_cmd:.2f} 速度 {vx_cmd * max_vx:.2f} m/s，走约 1m（{t_test:.1f} 秒）后自动停；停后用“记录直线偏差”")
        if getattr(self, "lbl_calib_note", None) is not None:
            self.lbl_calib_note.configure(text=f"直线测试中… 约 {t_test:.1f} 秒后自动停车（目标 1m）")

    def _record_straight_offset(self):
        """直线测试记录: 输入横向偏移(cm, 左负右正), 自动换算 omni.straight_trim 修正系数并下发。

        计算: 测试 2 秒、vx=0.30；若实测横向偏移 lat(m)，说明平均横移速度 = lat/2s，
        需要叠加反向归一化 vy = -(lat/2) / max_vy；相对 vx 指令 0.30 的系数
        trim = vy_norm / 0.30，固件直行时自动加 vy += trim*vx。
        """
        val = simpledialog.askfloat(
            "直线标定", f"直线测试 {float(getattr(self, '_straight_test_t', 2.0)):.1f} 秒(vx={float(getattr(self, '_straight_test_vx', 0.30)):.2f})后，实测横向偏移 cm（左负右正；不偏填 0）：",
            parent=self.top)
        if val is None or not math.isfinite(float(val)):
            return
        max_vy = float(self.cfg.get("omni", {}).get("max_vy", 0.6)) or 0.6
        lat_m = float(val) / 100.0
        t_test = max(0.1, float(getattr(self, "_straight_test_t", 2.0)))
        vx_cmd = float(getattr(self, "_straight_test_vx", 0.30))
        vy_corr_mps = -lat_m / t_test
        vy_norm = vy_corr_mps / max_vy
        trim = max(-0.5, min(0.5, vy_norm / vx_cmd))
        trim = round(trim, 4)
        self.cfg.setdefault("omni", {})["straight_trim"] = trim
        note = (f"{time.strftime('%H:%M:%S')} 直线偏移 {float(val):+.2f} cm → "
                f"straight_trim={trim:+.4f}")
        self.cfg["omni"]["calib_note"] = (self.cfg["omni"].get("calib_note", "") + " | " + note).strip(" |")
        _save_chassis_cfg(self.cfg)
        self._sync_param_vars()
        self._log_event("直线标定闭环：" + note +
                        "（之后直行会自动反向补偿；可重新测试并记录多次迭代修正）")
        if not self.preview:
            why = self._cfg_busy_reason()
            if why:
                self._log_event(f"直线修正已存APP，但未下发固件：{why}")
                self.lbl_calib_note.configure(text=note + f"（仅APP；未下发固件：{why}）")
                return
            self._send(f"chassis cfg set omni.straight_trim {trim:.4f}", log=False)
            self._send("chassis cfg save", log=False)
            self._send("chassis cfg", log=False)
            self._expect_fw_cfg_until = time.monotonic() + 2.0
            self._cfg_push_pending = True
            self._log_event("直线修正已发送固件，等待 CFG 回读确认…")
        self.lbl_calib_note.configure(
            text=note + ("（预览生效）" if self.preview else "（已发送固件 + 保存，等待回读）"))

    def _bench_single_start(self, idx, rad_s):
        if self.estop:
            self._log_event("急停锁存中，不能做单轴测试")
            return
        if self._lift_active_sequence() or self.small_enabled:
            self._log_event("台阶流程/小轮运行中，先停止再单轴测试")
            return
        if not self.preview and self._fw_stale:
            self._log_event("固件状态过期/断线，不能做单轴测试")
            return
        # 单轴点动前取消本地行驶/抬升点动等待(固件 bench 入口也会撤销旧输出)
        self.omni_cmd = [0.0, 0.0, 0.0]
        for v in (self.vx_var, self.vy_var, self.w_var):
            try:
                v.set(0.0)
            except Exception:
                pass
        self.jog_dir = 0
        self.single_jog = None
        self.lift_target = [None, None]
        self._bench_current = None
        self._bench_override = (int(idx), float(rad_s))
        mname = MOTOR_POS_NAMES[int(idx)] if 0 <= int(idx) < len(MOTOR_POS_NAMES) else str(idx)
        self.mode_text = f"单轴测试 {mname} {rad_s:+.2f} rad/s"
        self._log_event(f"单轴点动: {mname} v_des={rad_s:+.2f} rad/s")
        if not self.preview:
            self._bench_last_tx_t = time.monotonic()
            self._send(f"chassis bench {int(idx)} {float(rad_s):.3f}")

    def _bench_single_stop(self):
        if self._bench_override is None and self._bench_current is None:
            return
        if self._bench_current is None:
            self._bench_override = None
            if self.preview:
                self.mode_text = "行驶待机"
            else:
                self._send("chassis bench -1 0")
                self._bench_last_tx_t = time.monotonic()

    def _bench_ui_start(self):
        try:
            label = self.bench_axis_var.get().strip()
            idx = self._bench_axis_labels.index(label)
            rad = float(self.bench_speed_var.get())
            if not math.isfinite(rad) or abs(rad) > 12.0:
                raise ValueError("rad 超出 ±12")
        except Exception:
            self._log_event("单轴点动参数非法(角度需为 ±12 内有限数字)")
            return
        # 单轴测试时清空自测队列
        self._bench_queue = []
        self._bench_current = None
        self._bench_single_start(idx, rad)

    def _bench_ui_stop(self):
        self._bench_queue = []
        self._bench_current = None
        self._bench_override = None
        self.mode_text = "行驶待机"
        if not self.preview:
            self._send("chassis bench -1 0")

    def _start_bench_auto(self):
        if self.estop:
            self._log_event("急停锁存中，不能开始台架自测")
            return
        if self._lift_active_sequence() or self.small_enabled:
            self._log_event("台阶流程/小轮运行中，先停止再开始台架自测")
            return
        if not self.preview and self._fw_stale:
            self._log_event("固件状态过期/断线，不能开始台架自测")
            return
        # 清掉本地行驶/抬升等待动作, 避免保活继续发 drive 与 bench 抢轴
        self.omni_cmd = [0.0, 0.0, 0.0]
        for v in (self.vx_var, self.vy_var, self.w_var):
            try:
                v.set(0.0)
            except Exception:
                pass
        self.jog_dir = 0
        self.single_jog = None
        self.lift_target = [None, None]
        if not self.preview and self._hup() is not None:
            self._log_event("开始一键台架自测：请确认车轮离地/抬升在H0并卸载")
        self._bench_queue = [
            (0, 1.0, 0.5, MOTOR_POS_NAMES[0]),
            (1, 1.0, 0.5, MOTOR_POS_NAMES[1]),
            (2, 1.0, 0.5, MOTOR_POS_NAMES[2]),
            (3, 1.0, 0.5, MOTOR_POS_NAMES[3]),
            (4, 0.5, 0.4, MOTOR_POS_NAMES[4]),
            (5, 0.5, 0.4, MOTOR_POS_NAMES[5]),
            (6, 2.0, 0.4, MOTOR_POS_NAMES[6]),
            (7, 2.0, 0.4, MOTOR_POS_NAMES[7]),
        ]
        self._bench_current = None
        self._bench_t = 0.0
        self._bench_results = []
        self.bench_summary = ""
        self._log_event("一键台架自测开始：8 台电机依次小速度点动")
        self.lbl_bench.configure(text="台架自测：进行中…")

    def _stop_bench_auto(self):
        self._bench_queue = []
        self._bench_current = None
        self._bench_override = None
        if not self.preview:
            self._send("chassis bench -1 0")
            self._bench_last_tx_t = time.monotonic()
        self.lbl_bench.configure(text="台架自测：已停止")
        self._log_event("台架自测已停止")

    def _tick_bench_auto(self, dt):
        if self._bench_current is None:
            if not self._bench_queue:
                return
            self._bench_current = self._bench_queue.pop(0)
            self._bench_t = 0.0
            idx, rad, _dur, label = self._bench_current
            self._bench_override = (idx, rad)
            self.mode_text = f"台架自测 {label}"
            self._bench_base_vel = 0.0
            if not self.preview:
                axes = self._axis_latest()
                self._bench_base_vel = float(axes.get(4 + idx, {}).get("vel", 0.0))
                self._bench_last_tx_t = time.monotonic()
                self._send(f"chassis bench {idx} {rad:.3f}")
            self.lbl_bench.configure(text=f"台架自测：正在测 {label} ({rad:+.2f} rad/s)")
            return
        idx, rad, dur, label = self._bench_current
        if not self.preview and time.monotonic() - self._bench_last_tx_t >= 0.3:
            # bench 指令保活(固件 bench.timeout 未刷新会自动停)
            self._bench_last_tx_t = time.monotonic()
            self._send(f"chassis bench {idx} {rad:.3f}", log=False)
        self._bench_t += dt
        if self._bench_t < dur:
            return
        # 结果判定
        ok = True
        detail = "OK"
        if self.preview:
            detail = "模拟通过"
        else:
            if self._fw_stale:
                ok = False
                detail = "固件状态过期/断线，无法判定"
            else:
                axes = self._axes_current or self._axis_latest()
                a = axes.get(4 + idx, {})   # _axis_latest 的逻辑键固定为 4..11
                online = bool(a.get("online"))
                thr = 0.02 if idx < 4 else (0.1 if idx < 6 else 0.01)  # m/s 或 rad/s
                moved = abs(float(a.get("vel", 0.0)) - self._bench_base_vel) > thr
                # 只有在线、速度相对本步开始前有明显变化才判 PASS
                ok = online and moved
                detail = ("在线/有转动" if ok else
                          ("离线" if not online else "在线但未检测到转动"))
            self._send("chassis bench -1 0")
        self._bench_results.append((label, ok, detail))
        self._log_event(f"台架自测 {label}: {'PASS' if ok else 'FAIL'} ({detail})")
        self._bench_current = None
        self._bench_override = None
        if not self._bench_queue:
            self._finish_bench_auto()

    def _finish_bench_auto(self):
        npass = sum(1 for _l, ok, _d in self._bench_results if ok)
        total = len(self._bench_results)
        lines = [f"{lbl}: {'PASS' if ok else 'FAIL'} ({d})"
                 for lbl, ok, d in self._bench_results]
        self.bench_summary = f"台架自测 {npass}/{total} 通过；" + "；".join(lines)
        self.mode_text = "行驶待机"
        self._log_event(self.bench_summary)
        self.lbl_bench.configure(text=f"台架自测完成 {npass}/{total} 通过")
        if not self.preview:
            self._send("chassis bench -1 0")

    # ------------------------------------------------- params / presets / report
    def _save_params(self):
        new_vals = {}
        for section, key, label in PARAM_SPECS:
            var = self.param_vars.get((section, key))
            if var is None:
                continue
            try:
                v = float(var.get().strip())
            except (TypeError, ValueError):
                messagebox.showerror("参数", f"「{label}」不是有效数字", parent=self.top)
                return
            if not math.isfinite(v):
                messagebox.showerror("参数", f"「{label}」必须是有限数字(不能是 NaN/Inf)", parent=self.top)
                return
            # 允许为负/零的参数: 自动回零方向(±1)、直线修正系数(可负)、前移 vx(可负)、回退圈数(可0)
            if (section, key) not in {("lift", "home_dir"), ("omni", "straight_trim"),
                                      ("stair", "creep_vx"), ("lift", "home_backoff")}:
                if v <= 0:
                    messagebox.showerror("参数", f"「{label}」必须大于 0", parent=self.top)
                    return
            if (section, key) == ("lift", "home_dir"):
                v = -1.0 if v < 0 else 1.0
            elif (section, key) == ("omni", "straight_trim"):
                v = max(-0.5, min(0.5, v))
            elif (section, key) == ("stair", "creep_vx"):
                v = max(-1.0, min(1.0, v))
            new_vals.setdefault(section, {})[key] = v
        for section, kv in new_vals.items():
            self.cfg.setdefault(section, {}).update(kv)
        # 圈数差告警同时更新 lift.sync_warn（与旧字段保持一致）
        ok = _save_chassis_cfg(self.cfg)
        self._log_event("参数已保存" + ("（已写入 app_settings.json）" if ok else "（仅本次有效）"))
        if not self.preview:
            self._push_params_to_firmware(log=True)
        if self.small_enabled and self.seq_state == "ADVANCING":
            base = float(self.cfg["stair"]["speed"])
            self.small_target = [base + self.small_trim[0], base + self.small_trim[1]]
        self._sync_param_vars()

    def _cfg_busy_reason(self):
        """返回当前不能下发 cfg 的原因; 空串表示可以下发。
        对应固件 chassis cfg set/save 的 busy 规则: 台阶流程/驱动/台架/回零/jog/悬空保持都拒绝;
        抬升停在 H0 保持时固件允许改参数."""
        if self.preview:
            return ""
        if self._fw_stale:
            return "固件状态过期/断线"
        if self._lift_active_sequence() or self.paused:
            return "台阶流程进行中"
        if self._bench_override is not None or self._bench_current is not None:
            return "台架单轴点动/自测进行中"
        if self.jog_dir != 0 or self.single_jog is not None:
            return "手动抬升 jog 进行中"
        if any(abs(v) > 1e-6 for v in self.omni_cmd):
            return "全向轮行驶中（先点底盘停止）"
        if abs(self.lift_turns[0]) > 0.2 or abs(self.lift_turns[1]) > 0.2:
            return "抬升悬空保持（先回 H0）"
        if self._fw_fault:
            return "固件故障锁存中"
        return ""

    def _push_params_to_firmware(self, log=True):
        """把参数页配置逐条下发到固件(chassis cfg set ... + save)，并读回 CFG 校验。"""
        if self.preview:
            return 0
        why = self._cfg_busy_reason()
        if why:
            if log:
                self._log_event(f"参数未下发固件：{why}（APP 配置已保存，可停止后重新点保存）")
                try:
                    messagebox.showinfo("参数", f"APP 配置已保存，但未下发固件：\n{why}\n请先停止/回 H0，再点保存参数。", parent=self.top)
                except Exception:
                    pass
            return 0
        sent = 0
        for section, key, _label in PARAM_SPECS:
            fw_key = FIRMWARE_CFG_MAP.get((section, key))
            if not fw_key:
                continue
            try:
                v = float(self.cfg.get(section, {}).get(key))
            except (TypeError, ValueError):
                continue
            self._send(f"chassis cfg set {fw_key} {v:.4f}", log=False)
            sent += 1
        try:
            signs = [(-1 if int(s) < 0 else 1)
                     for s in (self.cfg.get("omni", {}).get("dir_signs") or [1, 1, 1, 1])]
            if len(signs) != 4:
                signs = [1, 1, 1, 1]
        except Exception:
            signs = [1, 1, 1, 1]
        self._send("chassis cfg set omni.dir " + ",".join(str(s) for s in signs), log=False)
        self._send("chassis cfg save", log=False)
        # 读回固件实际生效值, 由 _sync_from_firmware 解析 CFG 行后对比确认(固件会钳位/可能拒绝)
        self._send("chassis cfg", log=False)
        self._expect_fw_cfg_until = time.monotonic() + 2.0
        self._cfg_push_pending = True
        if log:
            self._log_event(
                f"已发送 {sent + 2} 条参数命令(含 omni.dir + save)，正在等待固件 CFG 回读确认…")
        return sent + 2

    def _preset_items(self):
        presets = self.cfg.get("h_presets")
        if not isinstance(presets, list):
            presets = []
            self.cfg["h_presets"] = presets
        return presets

    def _refresh_preset_list(self):
        if self.preset_list is None:
            return
        try:
            self.preset_list.delete(0, tk.END)
            for p in self._preset_items():
                self.preset_list.insert(
                    tk.END, f"{p.get('name', '?')}：前 {float(p.get('front', 0)):+.2f} 圈 / "
                            f"后 {float(p.get('rear', 0)):+.2f} 圈")
            hup = self._hup()
            if self.lbl_active_hup is not None:
                self.lbl_active_hup.configure(
                    text=("当前 H_UP：" + (f"前 {hup[0]:+.2f} / 后 {hup[1]:+.2f} 圈"
                                           if hup is not None else "未示教")))
        except Exception:
            pass

    def _preset_selected_index(self):
        if self.preset_list is None:
            return None
        sel = self.preset_list.curselection()
        if not sel:
            messagebox.showinfo("高度点", "请先在列表里选中一个高度点", parent=self.top)
            return None
        return int(sel[0])

    def _preset_add(self):
        if self.estop:
            return
        idx = self._preset_selected_index() if False else None
        name = simpledialog.askstring(
            "高度点", "给当前高度点起个名字（例如 一级台阶/二级台阶）：",
            initialvalue=f"H{len(self._preset_items()) + 1}", parent=self.top)
        if not name:
            return
        name = name.strip()[:24] or f"H{len(self._preset_items()) + 1}"
        f, r = round(self.lift_turns[0], 2), round(self.lift_turns[1], 2)
        presets = self._preset_items()
        for p in presets:
            if p.get("name") == name:
                p.update({"front": f, "rear": r,
                          "source": time.strftime("%Y-%m-%d %H:%M:%S")})
                break
        else:
            presets.append({"name": name, "front": f, "rear": r,
                            "source": time.strftime("%Y-%m-%d %H:%M:%S")})
        _save_chassis_cfg(self.cfg)
        self._refresh_preset_list()
        self._log_event(f"高度点「{name}」= 前 {f:+.2f} / 后 {r:+.2f} 圈")

    def _preset_goto(self):
        i = self._preset_selected_index()
        if i is None:
            return
        presets = self._preset_items()
        if not (0 <= i < len(presets)):
            return
        p = presets[i]
        self._lift_goto(float(p.get("front", 0)), float(p.get("rear", 0)),
                        f"前往 {p.get('name', '高度点')}")

    def _preset_set_hup(self):
        i = self._preset_selected_index()
        if i is None:
            return
        presets = self._preset_items()
        if not (0 <= i < len(presets)):
            return
        p = presets[i]
        self.cfg["h_up"] = {"front": float(p.get("front", 0)),
                            "rear": float(p.get("rear", 0)),
                            "source": f"预设 {p.get('name', '')} {time.strftime('%Y-%m-%d %H:%M:%S')}"}
        _save_chassis_cfg(self.cfg)
        self._refresh_preset_list()
        self._log_event(f"H_UP 已设为高度点「{p.get('name', '')}」")
        if not self.preview:
            if self._fw_stale or self._lift_active_sequence():
                self._log_event("H_UP 已保存到APP，但当前无法下发固件(状态过期/流程中)")
            else:
                hup_now = self._hup()
                if hup_now is not None:
                    self._send(f"chassis lift teach {hup_now[0]:.3f} {hup_now[1]:.3f}")
                    self._log_event("已下发固件 H_UP 示教值")

    def _preset_overwrite(self):
        i = self._preset_selected_index()
        if i is None or self.estop:
            return
        presets = self._preset_items()
        if not (0 <= i < len(presets)):
            return
        presets[i]["front"] = round(self.lift_turns[0], 2)
        presets[i]["rear"] = round(self.lift_turns[1], 2)
        presets[i]["source"] = time.strftime("%Y-%m-%d %H:%M:%S")
        _save_chassis_cfg(self.cfg)
        self._refresh_preset_list()
        self._log_event(f"高度点「{presets[i].get('name', '')}」已更新为当前圈数")

    def _preset_delete(self):
        i = self._preset_selected_index()
        if i is None:
            return
        presets = self._preset_items()
        if 0 <= i < len(presets):
            name = presets.pop(i).get("name", "")
            _save_chassis_cfg(self.cfg)
            self._refresh_preset_list()
            self._log_event(f"已删除高度点「{name}」")

    # ------------------------------------------------- chart / history
    def _clear_chart_hist(self):
        for dq in self.hist.values():
            dq.clear()
        self._chart_t = 0.0
        self._update_chart(force=True)
        self._log_event("底盘曲线历史已清空")

    def _record_history(self, dt):
        """追加一帧底盘曲线数据（4 张图共用 900 点滚动窗口，约 30 秒）。

        预览模式：取模拟变量（lift_turns/lift_current/lift_temp/omni_actual/small_actual 等）；
        实测模式：_update_real_measurements() 已把 TEL2 换算到这些同名变量，这里统一取值，
        所以“固件保护告警”和“APP 告警”看的是同一套真实反馈。
        stair_speed 只在 ADVANCING 且未暂停时非零，用于预览里累计爬楼前进里程 _stair_odom。
        """
        self._chart_t += dt
        h = self.hist
        if self.preview:
            vals = {
                "front": self.lift_turns[0], "rear": self.lift_turns[1],
                "lift_cur_f": self.lift_current[0], "lift_cur_r": self.lift_current[1],
                "lift_temp_f": self.lift_temp[0],
                "w0": self.omni_actual[0], "w1": self.omni_actual[1],
                "w2": self.omni_actual[2], "w3": self.omni_actual[3],
                "small_l": self.small_actual[0], "small_r": self.small_actual[1],
                "small_cur_l": self.small_current[0], "small_cur_r": self.small_current[1],
            }
        else:
            # 实测值已在 _update_real_measurements() 从 TEL2 反馈换算到下面这些变量
            vals = {
                "front": self.lift_turns[0], "rear": self.lift_turns[1],
                "lift_cur_f": self.lift_current[0], "lift_cur_r": self.lift_current[1],
                "lift_temp_f": max(self.lift_temp),
                "w0": self.omni_actual[0], "w1": self.omni_actual[1],
                "w2": self.omni_actual[2], "w3": self.omni_actual[3],
                "small_l": self.small_actual[0], "small_r": self.small_actual[1],
                "small_cur_l": self.small_current[0], "small_cur_r": self.small_current[1],
            }
        h["t"].append(self._chart_t)
        for k, v in vals.items():
            h[k].append(float(v))
        stair_speed = (self.small_actual[0] + self.small_actual[1]) / 2.0 \
            if self.small_enabled and not self.paused else 0.0
        h["stair_speed"].append(stair_speed)
        if self.preview and self.seq_state == "ADVANCING" and not self.paused:
            self._stair_odom += stair_speed * dt

    def _update_chart(self, force=False, ignore_visibility=False):
        # 曲线页不可见时完全跳过 matplotlib 重绘(最大卡顿源)；切到曲线页时由
        # <<NotebookTabChanged>> 调 _update_chart(force=True) 立刻补画并随后 2Hz 刷新。
        # 导出报告截图时传 ignore_visibility=True 临时补画一帧。
        if not _HAS_MPL or getattr(self, "chart_fig", None) is None:
            return
        if not ignore_visibility and not self._tab_visible(self.tab_chart):
            return
        now = time.monotonic()
        if not force and now - self._last_plot_t < 0.5:
            return
        self._last_plot_t = now
        h = self.hist
        if not h["t"]:
            return
        t = list(h["t"])
        try:
            for key, line in self.chart_lines.items():
                if key in h:
                    line.set_data(t, list(h[key]))
            xmax = max(30.0, t[-1])
            xmin = max(0.0, xmax - 30.0)
            for ax in self.chart_axes:
                ax.set_xlim(xmin, xmax)
                ax.relim()
                ax.autoscale_view(scalex=False, scaley=True)
            self.chart_canvas.draw_idle()
        except Exception:
            pass

    def _export_chart_csv(self):
        path = os.path.join(os.getcwd(),
                            datetime.datetime.now().strftime("chassis_chart_%Y%m%d_%H%M%S.csv"))
        cols = ["t", "front", "rear", "lift_cur_f", "lift_cur_r", "lift_temp_f",
                "w0", "w1", "w2", "w3", "small_l", "small_r",
                "small_cur_l", "small_cur_r", "stair_speed"]
        try:
            with open(path, "w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                w.writerow(cols + ["stair_odom_m"])
                n = len(self.hist["t"])
                for i in range(n):
                    row = [self.hist[c][i] for c in cols]
                    row.append(self._stair_odom)
                    w.writerow(row)
            self._log_event(f"底盘曲线CSV已导出: {path}")
            if messagebox is not None:
                messagebox.showinfo("导出", f"已导出:\n{path}", parent=self.top)
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("导出失败", str(exc), parent=self.top)

    # ------------------------------------------------- cycle test / report
    def _start_lift_cycle_test(self):
        if not self.preview:
            self._log_event("抬升循环测试：实测模式需固件支持重复回放与数据记录")
            messagebox.showinfo("循环测试", "当前为串口实测模式：请等待固件支持后再做自动循环测试；"
                                           "预览模式可直接运行。", parent=self.top)
            return
        if self.estop:
            self._log_event("急停锁存中，不能开始循环测试")
            return
        hup = self._hup()
        if hup is None:
            messagebox.showinfo("循环测试", "请先示教 H_UP（抬升页或高度点页）。", parent=self.top)
            return
        if self._lift_active_sequence():
            messagebox.showinfo("循环测试", "请先停止爬台阶流程。", parent=self.top)
            return
        self._test_state = "UP"
        self._test_cycles = 0
        self._test_target = 3
        self._test_t0 = time.monotonic()
        self._test_max_diff = 0.0
        self._test_max_temp = max(self.lift_temp)
        self._test_errors = []
        self.lift_target = [hup[0], hup[1]]
        self.jog_dir = 0
        self.mode_text = "抬升循环测试"
        self._log_event(f"抬升循环测试开始：目标 H_UP 前 {hup[0]:+.2f} / 后 {hup[1]:+.2f} 圈，共 3 次")

    def _stop_lift_cycle_test(self):
        if self._test_state in ("UP", "DOWN"):
            self._test_state = "IDLE"
            self.lift_target = [None, None]
            self.lift_vel = [0.0, 0.0]
            self._log_event("抬升循环测试已停止")

    def _tick_lift_cycle_test(self, dt):
        if self._test_state == "IDLE":
            return
        self._test_max_diff = max(self._test_max_diff,
                                  abs(self.lift_turns[0] - self.lift_turns[1]))
        self._test_max_temp = max(self._test_max_temp, max(self.lift_temp))
        if self._test_state == "DONE":
            return
        if self.lift_target[0] is not None or self.lift_target[1] is not None:
            return
        hup = self._hup()
        if hup is None:
            self._test_state = "IDLE"
            return
        if self._test_state == "UP":
            self._test_errors.append(abs(self.lift_turns[0] - hup[0]) +
                                     abs(self.lift_turns[1] - hup[1]))
            self._test_cycles += 1
            if self._test_cycles >= self._test_target:
                self._test_state = "DONE"
                elapsed = time.monotonic() - self._test_t0
                max_err = max(self._test_errors) if self._test_errors else 0.0
                msg = (f"抬升循环测试完成：{self._test_cycles} 次，用时 {elapsed:.1f}s，"
                       f"末次误差 {self._test_errors[-1]:.3f} 圈，最大误差 {max_err:.3f} 圈，"
                       f"最大前后差 {self._test_max_diff:.3f} 圈，最高温度 {self._test_max_temp:.1f}°C")
                self.mode_text = "抬升循环测试完成"
                self._log_event(msg)
                self.test_summary = msg
                return
            self._test_state = "DOWN"
            self.lift_target = [0.0, 0.0]
            self._log_event(f"循环测试：第 {self._test_cycles} 次抬升到达，下降回 H0")
        elif self._test_state == "DOWN":
            self._test_state = "UP"
            self.lift_target = [hup[0], hup[1]]
            self._log_event(f"循环测试：第 {self._test_cycles + 1} 次抬升")

    def _export_report(self):
        now = datetime.datetime.now()
        stamp = now.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(os.getcwd(), f"chassis_report_{stamp}")
        html_path = base + ".html"
        img_name = None
        if _HAS_MPL and getattr(self, "chart_fig", None) is not None:
            img_name = os.path.basename(base + ".png")
            try:
                self._update_chart(force=True, ignore_visibility=True)
                self.chart_fig.savefig(base + ".png", dpi=110)
            except Exception:
                img_name = None
        try:
            import html as _html
            hup = self._hup()
            rows = []
            rows.append(f"<p><b>生成时间：</b>{_html.escape(now.strftime('%Y-%m-%d %H:%M:%S'))}</p>")
            rows.append(f"<p><b>模式：</b>{'预览模拟' if self.preview else '串口实测'}　"
                        f"<b>状态：</b>{_html.escape(str(self.mode_text))}</p>")
            rows.append("<h2>一、参数</h2><table border='1' cellspacing='0' cellpadding='4'>")
            for section, key, label in PARAM_SPECS:
                try:
                    v = self.cfg.get(section, {}).get(key, "")
                except Exception:
                    v = ""
                rows.append(f"<tr><td>{_html.escape(label)}</td><td>{_html.escape(str(v))}</td></tr>")
            rows.append("</table>")
            rows.append("<h2>二、高度点</h2>")
            fstep = self._fstep()
            rows.append("<p><b>当前 H_UP：</b>" +
                        (f"前 {hup[0]:+.2f} 圈 / 后 {hup[1]:+.2f} 圈" if hup else "未示教") +
                        "　<b>H_FSTEP：</b>" +
                        (f"前 {fstep:+.2f} 圈" if fstep is not None else "未示教") + "</p>")
            presets = self._preset_items()
            if presets:
                rows.append("<table border='1' cellspacing='0' cellpadding='4'>"
                            "<tr><th>名称</th><th>前(圈)</th><th>后(圈)</th><th>记录时间</th></tr>")
                for p in presets:
                    rows.append("<tr><td>" + _html.escape(str(p.get("name", ""))) + "</td><td>" +
                                _html.escape(f"{float(p.get('front', 0)):+.2f}") + "</td><td>" +
                                _html.escape(f"{float(p.get('rear', 0)):+.2f}") + "</td><td>" +
                                _html.escape(str(p.get("source", ""))) + "</td></tr>")
                rows.append("</table>")
            profs = self._profile_items()
            if profs:
                rows.append("<p><b>台阶/载荷方案：</b></p>")
                rows.append("<table border='1' cellspacing='0' cellpadding='4'>"
                            "<tr><th>名称</th><th>H_FSTEP(圈)</th><th>H_UP前/后(圈)</th>"
                            "<th>全向轮前移(s)</th><th>小轮前进(s)</th></tr>")
                for p in profs:
                    hu = p.get("h_up") or {}
                    rows.append(
                        "<tr><td>" + _html.escape(str(p.get("name", ""))) + "</td><td>" +
                        _html.escape(f"{float(p.get('h_fstep') or 0):+.2f}") + "</td><td>" +
                        _html.escape(f"{float(hu.get('front') or 0):+.2f}/{float(hu.get('rear') or 0):+.2f}") +
                        "</td><td>" + _html.escape(str(p.get("creep_time", ""))) +
                        "</td><td>" + _html.escape(str(p.get("advance_time", ""))) + "</td></tr>")
                rows.append("</table>")
            rows.append("<h2>三、测试结果</h2>")
            rows.append(f"<p>{_html.escape(getattr(self, 'test_summary', '未运行循环测试'))}</p>")
            if getattr(self, "bench_summary", ""):
                rows.append("<p><b>台架自测：</b>" + _html.escape(self.bench_summary) + "</p>")
            if getattr(self, "fw_selftest", ""):
                rows.append("<p><b>上电自检：</b>" + _html.escape(self.fw_selftest) + "</p>")
            rows.append("<h2>四、当前状态</h2>")
            rows.append(f"<p>前抬升 {self.lift_turns[0]:+.2f} 圈，后抬升 {self.lift_turns[1]:+.2f} 圈，"
                        f"前后差 {self.lift_turns[0] - self.lift_turns[1]:+.2f} 圈；"
                        f"小轮 左 {self.small_actual[0]:+.2f} / 右 {self.small_actual[1]:+.2f} m/s；"
                        f"爬楼前进里程 {self._stair_odom:.2f} m</p>")
            if img_name:
                rows.append(f"<h2>五、曲线截图</h2><p><img src='{_html.escape(img_name)}' width='900'></p>")
            rows.append("<h2>六、事件日志</h2><pre style='white-space:pre-wrap'>")
            for ts, text in self._event_lines[-300:]:
                rows.append(_html.escape(f"[{ts}] {text}"))
            rows.append("</pre>")
            html = ("<!doctype html><html lang='zh-CN'><head><meta charset='utf-8'>"
                    "<title>T-0008 底盘测试报告</title>"
                    "<style>body{font-family:'Microsoft YaHei',sans-serif;margin:24px;}"
                    "table{border-collapse:collapse;} td,th{padding:4px 8px;}</style></head><body>"
                    "<h1>T-0008 小车底盘 测试报告</h1>" + "\n".join(rows) + "</body></html>")
            with open(html_path, "w", encoding="utf-8") as fp:
                fp.write(html)
            self._log_event(f"底盘测试报告已生成: {html_path}")
            try:
                if messagebox is not None:
                    messagebox.showinfo("报告", f"已生成测试报告:\n{html_path}", parent=self.top)
            except Exception:
                pass
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("报告", f"生成失败: {exc}", parent=self.top)

    # -------------------------------------------------------------- omni
    def _omni_from_sliders(self):
        self._omni_apply(self.vx_var.get(), self.vy_var.get(), self.w_var.get())

    def _omni_apply(self, vx, vy, w):
        if self.estop:
            self._log_event("急停锁存中，先解除急停")
            return
        if self.preview:
            if self.seq_state in ("LIFTING", "ADVANCING", "LANDING", "DOWN_LIFT",
                                  "DOWN_BACK", "DOWN_LOWER", "DOWN_RELEASE"):
                self._log_event("爬台阶流程进行中：全向轮被互锁禁止")
                return
            if self.seq_state in ("FRONT_STEP", "CREEP", "DOWN_CREEP",
                                  "DOWN_RELEASE") or self.lift_turns[0] > 0.2 or self.lift_turns[1] > 0.2:
                self._log_event("抬升未回 H0（悬空互锁）：先用抬升页回 H0 再驱车")
                return
        try:
            vx = max(-1.0, min(1.0, float(vx)))
            vy = max(-1.0, min(1.0, float(vy)))
            w = max(-1.0, min(1.0, float(w)))
        except (TypeError, ValueError):
            self._log_event("全向轮指令非法")
            return
        if not self.preview:
            if self._fw_stale:
                self._log_event("固件状态过期/断线，不能发送行驶指令")
                return
            if self._bench_override is not None or self._bench_current is not None:
                self._bench_ui_stop()
            if self.jog_dir != 0 or self.single_jog is not None:
                self.jog_dir = 0
                self.single_jog = None
                self._send("chassis lift jog 0 0")
                self._log_event("切换行驶：已先停止手动抬升 jog")
        self.vx_var.set(vx)
        self.vy_var.set(vy)
        self.w_var.set(w)
        self.omni_cmd = [vx, vy, w]
        if not self.preview:
            self._send(f"chassis drive {vx:.2f} {vy:.2f} {w:.2f}")
            self._last_drive_tx_t = time.monotonic()

    def _omni_stop(self):
        self.omni_cmd = [0.0, 0.0, 0.0]
        self._straight_test_end = None
        try:
            self.vx_var.set(0.0)
            self.vy_var.set(0.0)
            self.w_var.set(0.0)
        except Exception:
            pass
        if not self.preview:
            self._send("chassis stop")
            self._last_drive_tx_t = time.monotonic()

    def _odom_reset(self):
        self.odom = [0.0, 0.0, 0.0]
        self._log_event("里程计清零")

    # -------------------------------------------------------------- lift
    def _lift_active_sequence(self):
        return self.seq_state in STAIR_RUN_STATES

    def _fstep(self):
        v = self.cfg.get("h_fstep")
        if v is None:
            return None
        try:
            return float(v)
        except (TypeError, ValueError):
            return None

    def _lift_jog_start(self, direction):
        if self.estop:
            self._log_event("急停锁存中，先解除急停")
            return
        if self._lift_active_sequence():
            self._log_event("台阶流程进行中：先在爬台阶页暂停/停止")
            return
        if not self.preview and self._fw_stale:
            self._log_event("固件状态过期/断线，不能抬升 jog")
            return
        # 切到抬升前取消行驶/台架等待动作, 防止同时抢轴
        if not self.preview and any(abs(v) > 1e-6 for v in self.omni_cmd):
            self._send("chassis stop")
            self._log_event("切换抬升：已先停止行驶")
        self.omni_cmd = [0.0, 0.0, 0.0]
        for v in (self.vx_var, self.vy_var, self.w_var):
            try:
                v.set(0.0)
            except Exception:
                pass
        if not self.preview and (self._bench_override is not None or self._bench_current is not None):
            self._bench_ui_stop()
        self.jog_dir = int(direction)
        self.single_jog = None
        self.lift_target = [None, None]
        self.mode_text = "抬升中" if direction > 0 else "下降中"
        if not self.preview:
            spd = float(self.cfg["lift"]["jog_speed"]) * self.jog_dir
            self._send(f"chassis lift jog {spd:.3f} {spd:.3f}")

    def _lift_jog_stop(self):
        if self.jog_dir == 0:
            return
        self.jog_dir = 0
        if self.preview:
            self.mode_text = "抬升停止"
        else:
            self._send("chassis lift jog 0 0")

    def _single_jog_start(self, idx, direction):
        if self.estop:
            self._log_event("急停锁存中，先解除急停")
            return
        if self._lift_active_sequence():
            self._log_event("台阶流程进行中：先暂停/停止")
            return
        if not self.preview and self._fw_stale:
            self._log_event("固件状态过期/断线，不能单组点动")
            return
        if not self.preview and any(abs(v) > 1e-6 for v in self.omni_cmd):
            self._send("chassis stop")
            self._log_event("切换抬升：已先停止行驶")
        self.omni_cmd = [0.0, 0.0, 0.0]
        for v in (self.vx_var, self.vy_var, self.w_var):
            try:
                v.set(0.0)
            except Exception:
                pass
        if not self.preview and (self._bench_override is not None or self._bench_current is not None):
            self._bench_ui_stop()
        self.jog_dir = 0
        self.single_jog = (idx, int(direction))
        self.lift_target = [None, None]
        self.mode_text = ("前组" if idx == 0 else "后组") + ("收绳抬升" if direction > 0 else "放绳下降")
        if not self.preview:
            spd = float(self.cfg["lift"]["jog_speed"]) * direction
            self._send(f"chassis lift jog {spd:.3f} 0" if idx == 0
                       else f"chassis lift jog 0 {spd:.3f}")

    def _single_jog_stop(self):
        if self.single_jog is None:
            return
        self.single_jog = None
        if self.preview:
            self.mode_text = "抬升停止"
        else:
            self._send("chassis lift jog 0 0")

    def _lift_trim(self, idx, delta):
        if self.estop:
            return
        if not self.preview and self._fw_stale:
            self._log_event("固件状态过期/断线，不能发送抬升微调")
            return
        if not self.preview and (self.jog_dir != 0 or self.single_jog is not None):
            self._log_event("手动 jog 进行中，先松开/停止再微调")
            return
        if self.preview:
            self.lift_turns[idx] = max(0.0, min(
                float(self.cfg["lift"]["max_turns"]), self.lift_turns[idx] + delta))
            if self.lift_target[idx] is not None:
                self.lift_target[idx] = max(0.0, min(
                    float(self.cfg["lift"]["max_turns"]), self.lift_target[idx] + delta))
            self._log_event(f"{'前' if idx == 0 else '后'}抬升微调 {delta:+.2f} 圈")
        else:
            name = "front" if idx == 0 else "rear"
            self._send(f"chassis lift trim {name} {delta:+.3f}")

    def _fw_fresh_for_teach(self, what):
        """实测示教/设零必须基于新鲜状态; 过期时拒绝并提示, 防止保存旧圈数/伪造零点。"""
        if self.preview:
            return True
        if self._fw_stale or time.monotonic() - getattr(self, "_fw_status_rx_t", 0.0) > 1.0:
            self._log_event(f"{what}：固件状态过期/断线，请等状态恢复后再操作")
            return False
        if self._lift_active_sequence() or self.paused:
            self._log_event(f"{what}：台阶流程进行中(含暂停保持)不能操作")
            return False
        return True

    def _lift_teach(self):
        if self.estop:
            return
        if not self._fw_fresh_for_teach("记 H_UP"):
            return
        f = round(self.lift_turns[0], 2)
        r = round(self.lift_turns[1], 2)
        max_t = float(self.cfg["lift"]["max_turns"])
        if f < 0 or r < 0 or f > max_t or r > max_t:
            self._log_event(f"拒绝记 H_UP：圈数必须在 0~{max_t:g}")
            return
        src = time.strftime("%Y-%m-%d %H:%M:%S")
        self.cfg["h_up"] = {"front": f, "rear": r, "source": src}
        presets = self._preset_items()
        for p in presets:
            if p.get("name") == "H_UP":
                p.update({"front": f, "rear": r, "source": src})
                break
        else:
            presets.append({"name": "H_UP", "front": f, "rear": r, "source": src})
        ok = _save_chassis_cfg(self.cfg)
        try:
            self._refresh_preset_list()
        except Exception:
            pass
        self._log_event(f"记下 H_UP：前 {f:+.2f} 圈 / 后 {r:+.2f} 圈"
                        + ("（已保存）" if ok else "（保存失败，仅本次有效）"))
        if not self.preview:
            self._send(f"chassis lift teach {f:.3f} {r:.3f}")

    def _lift_teach_fstep(self):
        """阶段1示教：只记录前抬升电机把前杆抬上台阶的圈数（H_FSTEP）。"""
        if self.estop:
            return
        if not self._fw_fresh_for_teach("记 H_FSTEP"):
            return
        f = round(self.lift_turns[0], 2)
        max_t = float(self.cfg["lift"]["max_turns"])
        if f < 0 or f > max_t:
            self._log_event(f"拒绝记 H_FSTEP：圈数必须在 0~{max_t:g}")
            return
        self.cfg["h_fstep"] = f
        ok = _save_chassis_cfg(self.cfg)
        self._log_event(f"记下 H_FSTEP（前杆上台阶）：前 {f:+.2f} 圈"
                        + ("（已保存）" if ok else "（保存失败，仅本次有效）"))
        try:
            self._refresh_preset_list()
        except Exception:
            pass
        if not self.preview:
            self._send(f"chassis lift teachfront {f:.3f}")

    def _lift_goto_hup(self):
        hup = self._hup()
        if hup is None:
            self._log_event("尚未示教 H_UP：先手动抬到高度并点“记下当前为 H_UP”")
            return
        self._lift_goto(hup[0], hup[1], "前往 H_UP")

    def _lift_goto_h0(self):
        self._lift_goto(0.0, 0.0, "回 H0")

    def _lift_goto(self, front, rear, why):
        if self.estop:
            self._log_event("急停锁存中，先解除急停")
            return
        if self._lift_active_sequence():
            self._log_event("台阶流程进行中：先在爬台阶页暂停/停止")
            return
        if not self.preview and self._fw_stale:
            self._log_event("固件状态过期/断线，不能发送抬升目标")
            return
        try:
            max_t = float(self.cfg["lift"]["max_turns"])
            front = max(0.0, min(max_t, float(front)))
            rear = max(0.0, min(max_t, float(rear)))
        except (TypeError, ValueError):
            self._log_event("抬升目标非法")
            return
        if not self.preview and any(abs(v) > 1e-6 for v in self.omni_cmd):
            self._send("chassis stop")
            self._log_event("切换抬升：已先停止行驶")
        self.omni_cmd = [0.0, 0.0, 0.0]
        for v in (self.vx_var, self.vy_var, self.w_var):
            try:
                v.set(0.0)
            except Exception:
                pass
        if not self.preview and (self._bench_override is not None or self._bench_current is not None):
            self._bench_ui_stop()
        self.jog_dir = 0
        self.single_jog = None
        self.lift_target = [front, rear]
        self.mode_text = why
        self._log_event(f"{why}：前 {front:+.2f} / 后 {rear:+.2f} 圈")
        if not self.preview:
            self._send(f"chassis lift goto {front:.3f} {rear:.3f}")

    def _lift_set_zero(self):
        if self.estop:
            return
        if not self._fw_fresh_for_teach("设零点"):
            return
        if self.preview:
            self.lift_turns = [0.0, 0.0]
            self.lift_target = [None, None]
            self._log_event("设当前为抬升零点（预览）")
            return
        # 实测不要先伪造 0/0; 只在固件确认后由 CHS 同步
        self.lift_target = [None, None]
        self._log_event("已发送：设当前为抬升零点 chassis lift zero（等待固件确认）")
        self._send("chassis lift zero")

    def _lift_auto_home(self):
        """抬升自动回零: 固件低速放到机械底端堵转判零 → 回退 home_backoff 圈 → 记新 0 点。"""
        if self.estop:
            self._log_event("急停锁存中，先解除急停")
            return
        if self._lift_active_sequence() or self.paused:
            self._log_event("台阶流程进行中：先在爬台阶页停止")
            return
        if not self.preview and (self._fw_stale or self._fw_fault):
            self._log_event("固件状态过期/断线或故障锁存中，不能自动回零")
            return
        self.jog_dir = 0
        self.single_jog = None
        if self.preview:
            # 预览只模拟结果: 两轴归零并保持
            self.lift_turns = [0.0, 0.0]
            self.lift_target = [0.0, 0.0]
            self.lift_vel = [0.0, 0.0]
            self.mode_text = "自动回零完成(预览)"
            self._log_event("自动回零(预览模拟): 放绳到底检测堵转 → 回退 "
                            f"{float(self.cfg['lift'].get('home_backoff', 0.2)):.2f} 圈 → 记 0 点")
            return
        self.mode_text = "抬升自动回零中…"
        self._log_event("发送: 抬升自动回零 chassis lift home（低速到底堵转判零→回退→记 0 点）")
        self._send("chassis lift home")

    def _parse_chk_line(self, line):
        s = str(line).strip()
        if not s.startswith("CHK,"):
            return None
        d = {}
        for item in s.split(",")[1:]:
            if "=" in item:
                k, v = item.split("=", 1)
                d[k.strip()] = v.strip()
        return d

    def _static_selfcheck(self):
        """上电静态自检: 固件只读检查 8 台在线/量程/故障/发送/温度/急停/H0/示教值, 不使能不动。"""
        if self.preview:
            h0 = abs(self.lift_turns[0]) <= 0.15 and abs(self.lift_turns[1]) <= 0.15
            msg = ("上电静态自检(预览模拟) 通过：在线 8/8，量程 8/8，故障 0，发送异常 0，温度正常，"
                   f"急停{'正常' if not self.estop else '锁存'}，抬升在 H0={'是' if h0 else '否'}，"
                   f"H_UP={'已示教' if self._hup() is not None else '未示教'}，"
                   f"H_FSTEP={'已示教' if self._fstep() is not None else '未示教'}")
            self.fw_selftest = msg
            self._log_event(msg)
            return
        self._log_event("已发送: 上电静态自检 chassis selftest（不使能/不运动）")
        self._send("chassis selftest")

    def _cfg_compare_with_fw(self, vals):
        """比较 APP 配置与固件 CFG 行, 输出不一致清单。"""
        diffs = []
        same = 0
        for (section, key), fw_key in FIRMWARE_CFG_MAP.items():
            if fw_key not in vals:
                continue
            try:
                app_v = float(self.cfg.get(section, {}).get(key))
                fw_v = float(str(vals[fw_key]).split(",")[0])
            except (TypeError, ValueError):
                continue
            if abs(app_v - fw_v) > max(1e-4, abs(fw_v) * 1e-3):
                diffs.append(f"{fw_key}: APP={app_v:g} 固件={fw_v:g}")
            else:
                same += 1
        if "omni.dir" in vals:
            try:
                fw_dir = [int(float(x)) for x in str(vals["omni.dir"]).split(",")[:4]]
                app_dir = [int(x) for x in (self.cfg.get("omni", {}).get("dir_signs") or [1, 1, 1, 1])]
                if fw_dir != app_dir:
                    diffs.append(f"omni.dir: APP={app_dir} 固件={fw_dir}")
                else:
                    same += 1
            except (TypeError, ValueError):
                pass
        pending = bool(getattr(self, "_cfg_push_pending", False))
        self._cfg_push_pending = False
        if diffs:
            if pending:
                msg = (f"参数下发回读：{same} 项一致，但 {len(diffs)} 项不一致(可能被固件拒绝/钳位)；"
                       + "；".join(diffs[:6]) + (" …" if len(diffs) > 6 else ""))
            else:
                msg = (f"固件参数对比：{same} 项一致，{len(diffs)} 项不一致；"
                       + "；".join(diffs[:6]) + (" …" if len(diffs) > 6 else "")
                       + "。点“保存参数”可把 APP 值全部下发给固件。")
        else:
            msg = (f"参数下发成功：固件回读 {same} 项全部一致" if pending
                   else f"固件参数对比：{same} 项全部一致（omni.dir 也一致）")
        self._log_event(msg)
        try:
            self.top_status.configure(text=msg[:60])
        except Exception:
            pass

    def _read_fw_cfg(self):
        if self.preview:
            self._log_event("预览模式没有固件参数可读；实测模式会发送 chassis cfg 并对比")
            return
        self._expect_fw_cfg_until = time.monotonic() + 1.5
        self._log_event("已发送: chassis cfg（读取固件参数并对比）")
        self._send("chassis cfg", log=False)

    def _export_cfg_json(self):
        default_name = "chassis_config_" + time.strftime("%Y%m%d_%H%M%S") + ".json"
        try:
            path = filedialog.asksaveasfilename(
                title="导出底盘配置", defaultextension=".json", initialfile=default_name,
                filetypes=[("JSON 文件", "*.json"), ("所有文件", "*.*")], parent=self.top)
        except Exception:
            path = os.path.join(os.getcwd(), default_name)
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as fp:
                json.dump({"exported_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                           "chassis": self.cfg}, fp, ensure_ascii=False, indent=2)
            self._log_event(f"底盘配置已导出: {path}")
            if messagebox is not None:
                messagebox.showinfo("导出配置", f"已导出配置：\n{path}", parent=self.top)
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("导出配置失败", str(exc), parent=self.top)

    def _import_cfg_json(self):
        try:
            path = filedialog.askopenfilename(
                title="导入底盘配置", filetypes=[("JSON 文件", "*.json"), ("所有文件", "*.*")],
                parent=self.top)
        except Exception:
            path = None
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as fp:
                data = json.load(fp)
            got = data.get("chassis") if isinstance(data, dict) else None
            if not isinstance(got, dict):
                got = data if isinstance(data, dict) else None
            if not isinstance(got, dict):
                raise ValueError("不是有效的底盘配置 JSON")
            for section in ("h_up", "lift", "omni", "small", "stair", "bench", "alarms"):
                src = got.get(section)
                if not isinstance(src, dict):
                    continue
                # 导入前过滤: 数值字段必须是有限数字(防止 NaN/Inf/字符串污染配置)
                clean = {}
                for k, v in src.items():
                    if isinstance(v, bool) or v is None or isinstance(v, str):
                        clean[k] = v
                    elif isinstance(v, (int, float)):
                        if math.isfinite(float(v)):
                            clean[k] = v
                    elif isinstance(v, list):
                        clean[k] = v
                self.cfg.setdefault(section, {}).update(clean)
            if isinstance(got.get("h_presets"), list):
                self.cfg["h_presets"] = [dict(p) for p in got["h_presets"] if isinstance(p, dict)]
            if isinstance(got.get("profiles"), list):
                self.cfg["profiles"] = [dict(p) for p in got["profiles"] if isinstance(p, dict)]
            if got.get("h_fstep") is not None:
                self.cfg["h_fstep"] = float(got["h_fstep"])
            if not isinstance(self.cfg.get("omni", {}).get("dir_signs"), list) or \
                    len(self.cfg["omni"].get("dir_signs", [])) != 4:
                self.cfg["omni"]["dir_signs"] = [1, 1, 1, 1]
            try:
                for i, var in enumerate(getattr(self, "omni_sign_vars", [])):
                    sign_i = int(self.cfg["omni"]["dir_signs"][i])
                    var.set(1 if sign_i < 0 else 0)
            except Exception:
                pass
            _save_chassis_cfg(self.cfg)
            self._sync_param_vars()
            self._refresh_preset_list()
            self._refresh_profile_list()
            self._refresh_ui(force=True)
            self._log_event(f"已导入底盘配置: {path}")
            if not self.preview:
                self._push_params_to_firmware(log=True)
            if messagebox is not None:
                messagebox.showinfo("导入配置", f"已导入配置：\n{path}", parent=self.top)
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("导入配置失败", str(exc), parent=self.top)

    # -------------------------------------------------------------- stair
    def _trim_small(self, idx, delta):
        if not self.preview and self._fw_stale:
            self._log_event("固件状态过期/断线，不能发送小轮微调")
            return
        self.small_trim[idx] = max(-0.5, min(0.5, self.small_trim[idx] + delta))
        self._log_event(f"小轮{'左' if idx == 0 else '右'}微调 {self.small_trim[idx]:+.2f} m/s")
        if not self.preview:
            self._send(f"chassis trim {self.small_trim[0]:.3f} {self.small_trim[1]:.3f}")

    def _trim_small_reset(self):
        self.small_trim = [0.0, 0.0]
        self._log_event("小轮微调归零")
        if not self.preview:
            self._send("chassis trim 0 0")

    def _stair_precondition_ok(self, silent=False):
        reasons = []
        if self.estop:
            reasons.append("急停锁存中")
        hup = self._hup()
        fstep = self._fstep()
        max_t = float(self.cfg.get("lift", {}).get("max_turns", 8.0))
        if hup is None:
            reasons.append("尚未示教 H_UP（前后抬底盘圈数；请到抬升示教页）")
        elif hup[0] < 0 or hup[1] < 0 or hup[0] > max_t or hup[1] > max_t:
            reasons.append(f"H_UP 超出当前最大圈数 0~{max_t:g}，请重新示教或调大 max_turns")
        if fstep is None:
            reasons.append("尚未示教 H_FSTEP（前杆上台阶圈数；抬升页点“记下前杆为 H_FSTEP”）")
        elif fstep < 0 or fstep > max_t:
            reasons.append(f"H_FSTEP 超出当前最大圈数 0~{max_t:g}，请重新示教或调大 max_turns")
        # 自动检查项（最后一项人工确认不算阻塞）
        items = self._preflight_checklist()
        for ok, text in items[:-1]:
            if not ok and text not in reasons:
                reasons.append("检查未通过：" + text)
        if reasons and not silent:
            messagebox.showinfo("爬台阶", "无法开始：\n - " + "\n - ".join(reasons),
                                parent=self.top)
        return not reasons

    def _stair_start(self, down=False):
        """启动全自动上台阶(down=False) / 下台阶(down=True, 上台阶倒序流程)。"""
        down = bool(down)
        if not self._stair_precondition_ok():
            return
        if self._bench_override is not None or self._bench_current is not None:
            self._stop_bench_auto()
        stair_cfg = self.cfg.get("stair", {})
        creep_time = float(stair_cfg.get("creep_time", 1.0))
        creep_vx = float(stair_cfg.get("creep_vx", 0.35))
        adv = float(stair_cfg.get("advance_time", 2.0))
        self.stair_down = down
        self._apply_step_names(down)
        if not self.preview:
            self.seq_state = "DOWN_LIFT" if down else "FRONT_STEP"
            self.paused = False
            self.omni_cmd = [0.0, 0.0, 0.0]
            for var in (self.vx_var, self.vy_var, self.w_var):
                try:
                    var.set(0.0)
                except Exception:
                    pass
            cmd = "down" if down else "start"
            self._log_event(
                f"已发送：一键{'下' if down else '上'}台阶"
                f"（chassis stair {cmd} {creep_time:.2f} {creep_vx:.2f} {adv:.2f}）")
            self._send(f"chassis stair {cmd} {creep_time:.2f} {creep_vx:.2f} {adv:.2f}")
            self._update_sequence_buttons()
            return
        hup = self._hup()
        fstep = self._fstep()
        self.small_enabled = False
        self.small_target = [0.0, 0.0]
        self.omni_cmd = [0.0, 0.0, 0.0]
        for var in (self.vx_var, self.vy_var, self.w_var):
            var.set(0.0)
        self.jog_dir = 0
        self.single_jog = None
        self.paused = False
        self._seq_wait = 0.0
        self._advance_t = 0.0
        self._creep_t = 0.0
        self._lift_hold = 0.0
        self._stair_odom = 0.0
        if not down:
            # 上台阶阶段1：只抬前组到 H_FSTEP，后组保持 0（车体仍在全向轮上）
            self.lift_target = [fstep, 0.0]
            self.seq_state = "FRONT_STEP"
            self.mode_text = "爬台阶·前杆上台"
            self._log_event(
                f"一键上台阶开始（新流程全自动）：前杆到 H_FSTEP({fstep:+.2f}圈) → "
                f"全向轮前移 {creep_time:.1f}s(vx={creep_vx:+.2f}) → 前后同时抬到 H_UP"
                f"({hup[0]:+.2f}/{hup[1]:+.2f}圈) → 小轮前进 {adv:.1f}s → 前后同时收杆落地")
        else:
            # 下台阶阶段1：前后同时收绳到 H_UP（把底盘顶起）
            self.lift_target = [hup[0], hup[1]]
            self.seq_state = "DOWN_LIFT"
            self.mode_text = "爬台阶·下台阶抬底盘"
            self._log_event(
                f"一键下台阶开始（上台阶流程倒序）：前后收绳到 H_UP({hup[0]:+.2f}/{hup[1]:+.2f}圈) → "
                f"小轮反转 {adv:.1f}s → 放绳到 前 H_FSTEP({fstep:+.2f})/后 0 → "
                f"全向轮后退 {creep_time:.1f}s(vx={-creep_vx:+.2f}) → 前组回 0 落地")
        self._update_sequence_buttons()

    def _enter_landing(self, why):
        self.seq_state = "LANDING"
        self._lift_seg_start = list(self.lift_turns)
        self.small_enabled = False
        self.small_target = [0.0, 0.0]
        self.lift_target = [0.0, 0.0]
        self.mode_text = "爬台阶·落地"
        self._log_event(why)
        self._update_sequence_buttons()

    def _stair_confirm(self):
        if not self.preview:
            self._send("chassis stair confirm")
            self._log_event("已发送：立即落地（chassis stair confirm）")
            if self.seq_state == "ADVANCING":
                self.seq_state = "LANDING"
            return
        if self.paused:
            self._log_event("流程已暂停，先点“继续”")
            return
        if self.seq_state == "ADVANCING":
            self._enter_landing("人工提前落地：停小轮并失能 → 收杆落地（回 H0）")
            return
        if self.seq_state == "DOWN_BACK":
            self.small_enabled = False
            self.small_target = [0.0, 0.0]
            self._lift_seg_start = list(self.lift_turns)
            self.lift_target = [self._fstep() or 0.0, 0.0]
            self.seq_state = "DOWN_LOWER"
            self.mode_text = "下台阶·放绳到台阶"
            self._log_event("人工提前结束小轮后退 → 进入下台阶放绳阶段")
            self._update_sequence_buttons()
            return
        self._log_event("当前不在“小轮前进/后退”阶段，无需确认")

    def _stair_pause(self):
        if not self.preview:
            if self.paused:
                self.paused = False
                self._send("chassis stair resume")
                self._log_event("已发送：继续（chassis stair resume）")
            else:
                self.paused = True
                self._send("chassis stair pause")
                self._log_event("已发送：暂停（chassis stair pause）")
            self._update_sequence_buttons()
            return
        if self.seq_state not in STAIR_RUN_STATES:
            return
        self.paused = not self.paused
        if self.paused:
            # 暂停时：抬升保持当前圈数（清目标），全向轮/小轮停止
            self.lift_target = [None, None]
            self.lift_vel = [0.0, 0.0]
            self.small_enabled = False
            self.small_target = [0.0, 0.0]
            self.omni_cmd = [0.0, 0.0, 0.0]
            try:
                self.vx_var.set(0.0)
            except Exception:
                pass
            self.jog_dir = 0
            self.mode_text = "爬台阶·已暂停（抬升保持）"
            self._log_event("暂停：停全向轮/小轮、抬升保持当前位置")
        else:
            self._resume_sequence()
            self.mode_text = "爬台阶·继续"
            self._log_event("继续")
        self._update_sequence_buttons()

    def _resume_sequence(self):
        hup = self._hup()
        fstep = self._fstep()
        if self.seq_state == "FRONT_STEP" and fstep is not None:
            self.lift_target = [fstep, 0.0]
        elif self.seq_state == "CREEP":
            pass  # _tick_sequence 会按 creep_vx 重新设置 omni_cmd
        elif self.seq_state == "LIFTING" and hup is not None:
            self.lift_target = [hup[0], hup[1]]
        elif self.seq_state == "ADVANCING":
            base = float(self.cfg["stair"]["speed"])
            self.small_enabled = True
            self.small_target = [base + self.small_trim[0], base + self.small_trim[1]]
        elif self.seq_state == "LANDING":
            self.lift_target = [0.0, 0.0]
        elif self.seq_state == "DOWN_LIFT" and hup is not None:
            self.lift_target = [hup[0], hup[1]]
        elif self.seq_state == "DOWN_BACK":
            base = float(self.cfg["stair"]["speed"])
            self.small_enabled = True
            self.small_target = [-(base + self.small_trim[0]), -(base + self.small_trim[1])]
        elif self.seq_state == "DOWN_LOWER":
            self.lift_target = [fstep if fstep is not None else 0.0, 0.0]
        elif self.seq_state == "DOWN_CREEP":
            self._tick_sequence_creep(down=True)
        elif self.seq_state == "DOWN_RELEASE":
            self.lift_target = [0.0, 0.0]

    def _stair_hold(self):
        """停止流程但保持当前高度（不自动落地）。"""
        if not self.preview:
            self._send("chassis stair stop")
            self._log_event("已发送：停止（chassis stair stop）")
            self.seq_state = "IDLE"
            self.paused = False
            self._update_sequence_buttons()
            return
        if self.seq_state in STAIR_RUN_STATES or self.paused:
            self.seq_state = "IDLE"
            self.paused = False
            self._advance_t = 0.0
            self._creep_t = 0.0
            self.single_jog = None
            self.lift_target = [None, None]
            self.lift_vel = [0.0, 0.0]
            self.omni_cmd = [0.0, 0.0, 0.0]
            try:
                self.vx_var.set(0.0)
            except Exception:
                pass
            self.jog_dir = 0
            self.small_enabled = False
            self.small_target = [0.0, 0.0]
            self.mode_text = "已停止（抬升保持当前高度）"
            self._log_event("停止流程：全向轮/小轮停；抬升保持当前高度（回 H0 请到抬升页）")
        self._update_sequence_buttons()

    def _cancel_all_local(self):
        """统一取消 APP 侧待执行动作(停止/失能/急停/断线都调用): 清命令、点动、自测队列、流程状态。"""
        self.omni_cmd = [0.0, 0.0, 0.0]
        for v in (self.vx_var, self.vy_var, self.w_var):
            try:
                v.set(0.0)
            except Exception:
                pass
        self._bench_queue = []
        self._bench_current = None
        self._bench_override = None
        self.jog_dir = 0
        self.single_jog = None
        self.lift_target = [None, None]
        self.lift_vel = [0.0, 0.0]
        self.small_enabled = False
        self.small_target = [0.0, 0.0]
        self.paused = False
        self.stair_down = False
        if hasattr(self, "step_labels"):
            self._apply_step_names(False)
        if self.seq_state in STAIR_RUN_STATES:
            self.seq_state = "IDLE"
        self._straight_test_end = None
        self._test_state = "IDLE" if getattr(self, "_test_state", None) != "DONE" else self._test_state

    def _estop(self):
        self._cancel_all_local()
        self.estop = True
        self._estop_guard_until = time.monotonic() + 1.2
        self._estop_clear_pending = False
        self.seq_state = "ESTOP"
        self.mode_text = "急停锁存（全部失能）"
        self._log_event("急停：全部电机失能（悬空时会落下）；解除请在主界面/固件执行 estop clear")
        self._send("estop")
        self._update_sequence_buttons()

    def _clear_estop(self):
        if self.preview:
            self.estop = False
            self.seq_state = "IDLE"
            self.mode_text = "行驶待机"
            self._log_event("解除急停（预览）")
            self._update_sequence_buttons()
            return
        # 实测模式: 只发送解除命令, 等固件 CHS 回报 estop=0 才在界面解除(避免旧状态提前清掉)
        self._estop_clear_pending = True
        self._estop_guard_until = 0.0
        self._log_event("已发送：解除急停 estop clear（等待固件确认）")
        self._send("estop clear")
        self._update_sequence_buttons()

    def _chassis_stop(self):
        self._cancel_all_local()
        self.mode_text = "底盘停止"
        self._send("chassis stop")
        self._log_event("底盘停止（已取消本地点动/流程等待动作）")

    def _chassis_disable_all(self):
        self._cancel_all_local()
        self.lift_current = [0.0, 0.0]
        self.mode_text = "底盘全部失能"
        self._send("chassis disable")
        self._log_event("底盘全部失能")

    # ----------------------------------------------------------- simulation
    def _enable_small(self, on):
        self.small_enabled = bool(on)
        if on:
            base = float(self.cfg["stair"]["speed"])
            self.small_target = [base + self.small_trim[0], base + self.small_trim[1]]
            adv = float(self.cfg["stair"].get("advance_time", 2.0))
            self._log_event(f"抬升到位：保持抬升 → 使能后置小轮并自动前进（{adv:.1f}s 后自动落地）")
        else:
            self.small_target = [0.0, 0.0]

    def _sim_omni(self, dt):
        vx, vy, w = self.omni_cmd
        ocfg = self.cfg["omni"]
        mvx, mvy, mw = float(ocfg["max_vx"]), float(ocfg["max_vy"]), float(ocfg["max_w"])
        max_wh = float(ocfg["max_wheel"])
        # 直线修正与固件 omni_inverse 保持一致: 仅在直行(vy≈0)时叠加 straight_trim*vx
        trim = float(ocfg.get("straight_trim", 0.0))
        vy_eff = vy
        if abs(vy) < 0.05 and abs(trim) > 1e-5:
            vy_eff = max(-1.0, min(1.0, vy + trim * vx))
        # 示意逆解（仅预览展示用，非实车标定公式）
        raw = [
            vx - vy_eff + w * 0.5,
            vx + vy_eff - w * 0.5,
            vx + vy_eff + w * 0.5,
            vx - vy_eff - w * 0.5,
        ]
        signs = ocfg.get("dir_signs") or [1, 1, 1, 1]
        try:
            signs = [1 if int(signs[i]) >= 0 else -1 for i in range(4)]
        except Exception:
            signs = [1, 1, 1, 1]
        self.omni_target = [max(-max_wh, min(max_wh, raw[i] * max_wh * signs[i]))
                            for i in range(4)]
        for i in range(4):
            self.omni_actual[i] += (self.omni_target[i] - self.omni_actual[i]) * min(1.0, dt * 6.0)
            self.omni_angle[i] += self.omni_actual[i] * dt
        # 里程计
        yaw = self.odom[2]
        bvx, bvy = vx * mvx, vy * mvy
        self.odom[0] += (bvx * math.cos(yaw) - bvy * math.sin(yaw)) * dt
        self.odom[1] += (bvx * math.sin(yaw) + bvy * math.cos(yaw)) * dt
        self.odom[2] += w * mw * dt

    def _sim_lift(self, dt):
        lcfg = self.cfg["lift"]
        max_turns = float(lcfg["max_turns"])
        speed = float(lcfg["speed"])
        jog_speed = float(lcfg["jog_speed"])
        for i in range(2):
            prev = self.lift_turns[i]
            target = self.lift_target[i]
            if self.paused:
                vel = 0.0
            elif target is not None:
                err = target - self.lift_turns[i]
                if abs(err) <= max(speed * dt, 1e-4):
                    self.lift_turns[i] = target
                    self.lift_target[i] = None
                    vel = 0.0
                else:
                    step = max(-speed * dt, min(speed * dt, err))
                    self.lift_turns[i] += step
                    vel = step / dt if dt > 0 else 0.0
            else:
                jog = self.jog_dir
                if getattr(self, "single_jog", None) is not None:
                    sj_idx, sj_dir = self.single_jog
                    jog = sj_dir if i == sj_idx else 0
                if jog != 0:
                    self.lift_turns[i] = max(0.0, min(
                        max_turns, self.lift_turns[i] + jog * jog_speed * dt))
                    vel = jog * jog_speed
                else:
                    vel = 0.0
            self.lift_turns[i] = max(0.0, min(max_turns, self.lift_turns[i]))
            self.lift_vel[i] += (vel - self.lift_vel[i]) * min(1.0, dt * 10.0)
            moving_up = vel > 0.02
            moving_down = vel < -0.02
            target_cur = 0.0
            if self.estop:
                target_cur = 0.0
            elif moving_up:
                target_cur = 2.6
            elif moving_down:
                target_cur = 0.6
            elif self.lift_turns[i] > 0.05:
                target_cur = 1.1  # 悬空保持电流
            self.lift_current[i] += (target_cur - self.lift_current[i]) * min(1.0, dt * 4.0)
            tgt_t = 35.0 + self.lift_current[i] * 5.0
            self.lift_temp[i] += (tgt_t - self.lift_temp[i]) * min(1.0, dt * 0.05)

    def _sim_small(self, dt):
        for i in range(2):
            tgt = self.small_target[i] if self.small_enabled and not self.paused else 0.0
            self.small_actual[i] += (tgt - self.small_actual[i]) * min(1.0, dt * 5.0)
            self.small_angle[i] += self.small_actual[i] / 0.03 * dt
            cur = abs(self.small_actual[i]) * 12.0 if self.small_enabled and not self.estop else 0.0
            self.small_current[i] += (cur - self.small_current[i]) * min(1.0, dt * 5.0)

    def _tick_sequence(self, dt):
        if not self.preview or self.paused or self.estop:
            return
        stair_cfg = self.cfg.get("stair", {})
        if self.seq_state == "FRONT_STEP":
            # 阶段1：只抬前杆到 H_FSTEP（后组保持 0），车体仍在全向轮上
            if self.lift_target[0] is not None or self.lift_target[1] is not None:
                return   # 前组未到位
            self._creep_t = 0.0
            self.seq_state = "CREEP"
            self.mode_text = "爬台阶·全向轮前移"
            creep_time = float(stair_cfg.get("creep_time", 1.0))
            creep_vx = float(stair_cfg.get("creep_vx", 0.35))
            self._log_event(
                f"前杆上台阶到位（H_FSTEP={self._fstep():+.2f} 圈）：全向轮前移 {creep_time:.1f}s"
                f"（vx={creep_vx:+.2f}）")
            self._update_sequence_buttons()
        elif self.seq_state == "CREEP":
            creep_time = float(stair_cfg.get("creep_time", 1.0))
            creep_vx = float(stair_cfg.get("creep_vx", 0.35))
            self.omni_cmd = [creep_vx, 0.0, 0.0]
            try:
                self.vx_var.set(creep_vx)
            except Exception:
                pass
            self._creep_t += dt
            self._stair_odom += creep_vx * float(self.cfg["omni"]["max_vx"]) * dt
            if self._creep_t >= creep_time:
                self.omni_cmd = [0.0, 0.0, 0.0]
                try:
                    self.vx_var.set(0.0)
                except Exception:
                    pass
                hup = self._hup()
                self._lift_seg_start = list(self.lift_turns)
                self.lift_target = [hup[0], hup[1]]
                self.seq_state = "LIFTING"
                self._seq_wait = 0.0
                self.mode_text = "爬台阶·前后同时抬升底盘"
                self._log_event(
                    f"全向轮前移到位（{self._creep_t:.1f}s）：前后电机同时收线抬底盘到 H_UP"
                    f"（前 {hup[0]:+.2f} / 后 {hup[1]:+.2f} 圈；此后全向轮失能）")
                self._update_sequence_buttons()
        elif self.seq_state == "LIFTING":
            if self.lift_target[0] is None and self.lift_target[1] is None:
                self._seq_wait += dt
                if self._seq_wait >= 0.5:
                    self._seq_wait = 0.0
                    self.seq_state = "ADVANCING"
                    self.mode_text = "爬台阶·小轮前进"
                    self._enable_small(True)
                    self._update_sequence_buttons()
        elif self.seq_state == "ADVANCING":
            base = float(self.cfg["stair"]["speed"])
            self.small_target = [base + self.small_trim[0], base + self.small_trim[1]]
            # 全自动：按设定的前进时长计时，时间到自动停小轮并收杆落地。
            self._advance_t += dt
            adv = float(self.cfg["stair"].get("advance_time", 2.0))
            if self._advance_t >= adv:
                self._enter_landing(
                    f"自动前进到位（{self._advance_t:.1f}s，约 {self._stair_odom:.2f} m）："
                    "停小轮并失能 → 收杆落地（回 H0）")
        elif self.seq_state == "LANDING":
            if self.lift_target[0] is None and self.lift_target[1] is None \
                    and self.lift_turns[0] <= 0.01 and self.lift_turns[1] <= 0.01:
                self.seq_state = "DONE"
                self.mode_text = "爬台阶完成（已落地，抬升/小轮失能）"
                self.small_enabled = False
                self.small_target = [0.0, 0.0]
                self._log_event("落地完成：已回到 H0，回到行驶待机")
                self._update_sequence_buttons()
        # ---------------- 下台阶全自动流程(上台阶倒序) ----------------
        elif self.seq_state == "DOWN_LIFT":
            # 下1: 前后收绳到 H_UP；到位后小轮反转
            if self.lift_target[0] is None and self.lift_target[1] is None:
                base = float(self.cfg["stair"]["speed"])
                self.small_enabled = True
                self.small_target = [-(base + self.small_trim[0]), -(base + self.small_trim[1])]
                self._advance_t = 0.0
                self.seq_state = "DOWN_BACK"
                self.mode_text = "下台阶·小轮后退"
                self._log_event("下台阶1到位(H_UP)：小轮反转，把车体从台阶退回")
                self._update_sequence_buttons()
        elif self.seq_state == "DOWN_BACK":
            base = float(self.cfg["stair"]["speed"])
            self.small_target = [-(base + self.small_trim[0]), -(base + self.small_trim[1])]
            self._advance_t += dt
            adv = float(self.cfg["stair"].get("advance_time", 2.0))
            if self._advance_t >= adv:
                self.small_enabled = False
                self.small_target = [0.0, 0.0]
                self._lift_seg_start = list(self.lift_turns)
                self.lift_target = [self._fstep() or 0.0, 0.0]
                self.seq_state = "DOWN_LOWER"
                self.mode_text = "下台阶·放绳到台阶"
                self._log_event(f"小轮后退到位（{self._advance_t:.1f}s）：前后放绳到 前 H_FSTEP / 后 0")
                self._update_sequence_buttons()
        elif self.seq_state == "DOWN_LOWER":
            if self.lift_target[0] is None and self.lift_target[1] is None:
                self._creep_t = 0.0
                self._tick_sequence_creep(down=True)
                self.seq_state = "DOWN_CREEP"
                self.mode_text = "下台阶·全向轮后退"
                self._log_event("下台阶3到位：全向轮开始后退")
                self._update_sequence_buttons()
        elif self.seq_state == "DOWN_CREEP":
            creep_time = float(stair_cfg.get("creep_time", 1.0))
            creep_vx = float(stair_cfg.get("creep_vx", 0.35))
            self.omni_cmd = [-creep_vx, 0.0, 0.0]
            try:
                self.vx_var.set(-creep_vx)
            except Exception:
                pass
            self._creep_t += dt
            self._stair_odom -= creep_vx * float(self.cfg["omni"]["max_vx"]) * dt
            if self._creep_t >= creep_time:
                self.omni_cmd = [0.0, 0.0, 0.0]
                try:
                    self.vx_var.set(0.0)
                except Exception:
                    pass
                self.lift_target = [0.0, 0.0]
                self.seq_state = "DOWN_RELEASE"
                self.mode_text = "下台阶·前杆离台"
                self._log_event(f"全向轮后退到位（{self._creep_t:.1f}s）：前抬升单独放绳到 0，前杆离开台阶")
                self._update_sequence_buttons()
        elif self.seq_state == "DOWN_RELEASE":
            if self.lift_target[0] is None and self.lift_target[1] is None \
                    and self.lift_turns[0] <= 0.01 and self.lift_turns[1] <= 0.01:
                self.seq_state = "DONE"
                self.mode_text = "下台阶完成（已落地，抬升/小轮失能）"
                self.small_enabled = False
                self.small_target = [0.0, 0.0]
                self.stair_down = False
                self._apply_step_names(False)
                self._log_event("下台阶完成：已回到 H0，回到行驶待机")
                self._update_sequence_buttons()

    def _tick_sequence_creep(self, down=False):
        """预览: 设置全向轮 creep 指令(下台阶为负方向)。实际计时在 _tick_sequence 里。"""
        creep_vx = float(self.cfg.get("stair", {}).get("creep_vx", 0.35))
        vx = -creep_vx if down else creep_vx
        self.omni_cmd = [vx, 0.0, 0.0]
        try:
            self.vx_var.set(vx)
        except Exception:
            pass

    # ---------------------------------------------------------- read values
    def _axis_latest(self):
        """返回 8 个底盘轴的显示数据。预览为模拟；实测从主曲线数据读取。"""
        out = {}
        if self.preview:
            for i, axis in enumerate(OMNI_AXES):
                out[axis] = {
                    "pos": self.omni_angle[i], "vel": self.omni_actual[i],
                    "torque": abs(self.omni_actual[i]) * 0.8,
                    "tmos": 36.0 + abs(self.omni_actual[i]) * 6.0, "trotor": 38.0,
                    "online": True, "enabled": not self.estop and self.seq_state not in
                    ("LIFTING", "ADVANCING", "LANDING",
                     "DOWN_LIFT", "DOWN_BACK", "DOWN_LOWER", "DOWN_RELEASE"),
                    "fb_err": 0.0 if not self.estop else 0.0,
                }
            for i, axis in enumerate(LIFT_AXES):
                out[axis] = {
                    "pos": self.lift_turns[i] * 2.0 * math.pi,
                    "vel": self.lift_vel[i] * 2.0 * math.pi,
                    "torque": self.lift_current[i] * 0.35,
                    "tmos": self.lift_temp[i], "trotor": self.lift_temp[i] + 2.0,
                    "online": True,
                    "enabled": not self.estop,
                    "fb_err": 0.0,
                }
            for i, axis in enumerate(SMALL_AXES):
                out[axis] = {
                    "pos": self.small_angle[i], "vel": self.small_actual[i],
                    "torque": self.small_current[i] * 0.08,
                    "tmos": 36.0 + self.small_current[i], "trotor": 37.0,
                    "online": True,
                    "enabled": self.small_enabled and not self.estop,
                    "fb_err": 0.0,
                }
            return out
        data = getattr(self.plot, "axis_data", {}) or {}

        # 自动识别底盘轴起始编号(只认“新鲜”数据, 避免上次连接残留的旧轴数据误判):
        #   最近 0.5s 内 8~11 轴有数据 → 混合布局 base=4(底盘 4~11);
        #   否则最近 0.5s 内 0~3 轴有数据 → 纯底盘 CHASSIS_ONLY=1 base=0(底盘 0~7);
        #   都没有新鲜数据(断线/刚启动) → 保持上一次布局.
        tmax = 0.0
        for d in data.values():
            try:
                tq = d.get("t")
                if tq:
                    tmax = max(tmax, float(tq[-1]))
            except Exception:
                continue

        def fresh(a):
            d = data.get(a)
            try:
                tq = d.get("t") if d else None
                return bool(tq and float(tq[-1]) >= tmax - 0.5 and tmax > 0.0)
            except Exception:
                return False

        if any(fresh(a) for a in range(8, 12)):
            self.axis_base = 4
        elif any(fresh(a) for a in range(0, 4)):
            self.axis_base = 0
        else:
            self.axis_base = getattr(self, "axis_base", 4)
        for axis, _name in CHASSIS_AXES:
            actual_axis = axis if self.axis_base == 4 else axis - 4
            d = data.get(actual_axis)
            row = {"pos": 0.0, "vel": 0.0, "torque": 0.0, "tmos": 0.0, "trotor": 0.0,
                   "online": False, "enabled": False, "fb_err": 0.0}
            if d:
                try:
                    if d.get("t"):
                        row.update({
                            "pos": float(d["pos"][-1]), "vel": float(d["vel"][-1]),
                            "torque": float(d["torque"][-1]),
                            "tmos": float(d["t_mos"][-1]), "trotor": float(d["t_rotor"][-1]),
                            "online": bool(d["online"][-1]),
                            "enabled": bool(d["enabled"][-1]),
                            "fb_err": float(d["fb_err"][-1]),
                        })
                except Exception:
                    pass
            # 实测反馈换算成显示单位: 全向轮/小轮用 m/s, 抬升保持 rad/s
            if axis in OMNI_AXES:
                try:
                    row["vel"] *= float(self.cfg["omni"].get("radius", 0.076))
                except Exception:
                    pass
            elif axis in SMALL_AXES:
                try:
                    row["vel"] *= float(self.cfg["small"].get("radius", 0.030))
                except Exception:
                    pass
            out[axis] = row
        return out

    def _update_real_measurements(self):
        """实测模式：把 TEL2 反馈换算到曲线/告警用的电流(等效)、温度、轮速。

        数据来源：_axis_latest() 已按 axis_base(0 或 4) 找到实际轴并把速度换算成显示单位：
          - 全向轮/小轮：vel 已乘半径，单位 m/s；omni_angle/small 相关量取 pos；
          - 抬升：vel 仍是 rad/s，这里 /2π 变圈/s；圈数由 CHS 同步来的 lift_turns 提供；
          - 电流没有直接遥测，用 |torque| 除以占位换算系数近似：
              抬升 0.35 N·m/A，小轮 0.08 N·m/A（仅用于曲线/告警趋势，实车需按电机参数标定）；
          - 抬升温度取 t_mos 与 t_rotor 较大值。
        预览模式不用调用本函数（_sim_lift/_sim_small 已直接维护这些变量）。
        """
        axes = self._axis_latest()
        self._axes_current = axes
        for i, axis in enumerate(OMNI_AXES):
            d = axes[axis]
            self.omni_actual[i] = float(d["vel"])
            self.omni_angle[i] = float(d["pos"])
        for i, axis in enumerate(LIFT_AXES):
            d = axes[axis]
            self.lift_vel[i] = float(d["vel"]) / (2.0 * math.pi)
            self.lift_current[i] = abs(float(d["torque"])) / 0.35
            self.lift_temp[i] = max(float(d["tmos"]), float(d["trotor"]))
        for i, axis in enumerate(SMALL_AXES):
            d = axes[axis]
            self.small_actual[i] = float(d["vel"])
            self.small_current[i] = abs(float(d["torque"])) / 0.08

    # --------------------------------------------------------------- UI upd
    def _update_sequence_buttons(self):
        active = self.seq_state in STAIR_RUN_STATES
        try:
            start_state = ("normal" if (self.seq_state in ("IDLE", "DONE", "ESTOP") and not self.estop)
                           else "disabled")
            self.btn_stair_start.configure(state=start_state)
            try:
                self.btn_stair_down.configure(state=start_state)
            except Exception:
                pass
            self.btn_stair_land.configure(
                state="normal" if (self.seq_state == "ADVANCING" and not self.paused
                                   and not self.estop) else "disabled")
            self.btn_stair_pause.configure(
                text="继续" if self.paused else "暂停",
                state="normal" if (active or self.paused) and not self.estop else "disabled")
            self.btn_stair_hold.configure(
                text="解除急停" if self.estop else "停止并保持",
                state="normal" if (active or self.paused or self.estop) else "disabled")
            if self.estop:
                self.btn_stair_hold.configure(command=self._clear_estop)
            else:
                self.btn_stair_hold.configure(command=self._stair_hold)
        except Exception:
            pass

    def _refresh_ui(self, force=False):
        """刷新界面(10Hz 节流)：只更新当前可见页签，文本未变不下发 configure/set。

        这样隐藏页(全向轮画布、底盘曲线 matplotlib、爬台阶大段文字/检查清单)不再
        每 100ms 白算/白画；切页时由 <<NotebookTabChanged>> 强制刷新一次。
        """
        now = time.monotonic()
        if not force and now - self._last_ui_t < 0.1:
            return
        self._last_ui_t = now
        axes = self._axis_latest()
        self._axes_current = axes
        self._ui_set(self.lbl_mode, text=self.mode_text)
        self._ui_set(
            self.lbl_odom,
            text=(f"x {self.odom[0]:+.2f} m  y {self.odom[1]:+.2f} m  yaw {math.degrees(self.odom[2]):+.1f}°"
                  if self.preview else "实测模式：里程计由固件/APP 接入后显示"))

        diff = self.lift_turns[0] - self.lift_turns[1]
        hold = self._hover_t if (self.lift_turns[0] > 0.2 or self.lift_turns[1] > 0.2) else 0.0
        hup = self._hup()
        fstep = self._fstep()
        sync_lim = float(self.cfg["lift"]["sync_warn"])

        # ---- overview tab ----
        if self._tab_visible(self.tab_overview):
            for axis, name in CHASSIS_AXES:
                d = axes[axis]
                card = self.cards[axis]
                box = self.card_boxes.get(axis)
                if box is not None:
                    # 直接用安装位置名（左前全向轮/前抬升/左后小轮...），不再显示 轴0/轴4
                    self._ui_set(box, text=name)
                if self.estop:
                    state = "急停/失能"
                elif not d["online"]:
                    state = "离线" if not self.preview else "—"
                elif d["fb_err"] >= 8:
                    state = f"故障 {FAULT_NAMES.get(int(d['fb_err']), int(d['fb_err']))}"
                elif d["enabled"]:
                    state = "使能"
                else:
                    state = "失能/随动"
                self._var_set(card["state"], state)
                if axis in OMNI_AXES:
                    self._var_set(card["line1"],
                                  f"速度 {d['vel']:+.2f} m/s   位置 {d['pos']:+.2f} rad")
                    self._var_set(card["line2"],
                                  f"力矩 {d['torque']:+.2f} N·m  温度 {d['tmos']:.0f}°C")
                elif axis in LIFT_AXES:
                    i = 0 if axis == 8 else 1
                    self._var_set(card["line1"],
                                  f"圈数 {self.lift_turns[i]:+.2f} 圈   速度 {self.lift_vel[i]:+.2f} 圈/s")
                    self._var_set(card["line2"],
                                  f"电流 {self.lift_current[i]:.1f} A  温度 {self.lift_temp[i]:.0f}°C")
                else:
                    i = 0 if axis == 10 else 1
                    self._var_set(card["line1"],
                                  f"速度 {d['vel']:+.2f} m/s   目标 {self.small_target[i]:+.2f}")
                    self._var_set(card["line2"],
                                  f"电流 {self.small_current[i]:.1f} A  温度 {d['tmos']:.0f}°C")
            self._ui_set(
                self.lbl_overview_lift,
                text=f"抬升：前 {self.lift_turns[0]:+.2f} 圈 / 后 {self.lift_turns[1]:+.2f} 圈   "
                     f"前后差 {diff:+.2f} 圈   悬空保持 {hold:.1f} s\n"
                     f"小轮：{'使能 · 目标 ' + format(self.small_target[0], '+.2f') + ' / ' + format(self.small_target[1], '+.2f') + ' m/s' if self.small_enabled else '失能随动'}"
                     f"   全向轮：{'矢量 ' + format(self.omni_cmd[0], '+.2f') + ' / ' + format(self.omni_cmd[1], '+.2f') + ' / ' + format(self.omni_cmd[2], '+.2f') if any(self.omni_cmd) else '停止'}")
            self._ui_set(
                self.lbl_summary,
                text=("预览模式：数据为模拟，用于先把界面/流程走通；点击底部各页按钮可体验抬升示教与一键上台阶。"
                      if self.preview else
                      "实测模式：底盘指令走固件 chassis 协议，轴数据读取自主曲线 TEL2（自动识别 0~7 或 4~11 轴）。"))
            online = [a for a, _n in CHASSIS_AXES if axes[a]["online"]]
            items = [
                f"在线电机：{len(online)}/8" + ("（预览模拟全在线）" if self.preview else ""),
                "H_UP 已示教" if hup is not None else "H_UP 未示教（抬升页记下当前高度）",
                "抬升在 H0" if (abs(self.lift_turns[0]) <= 0.15 and abs(self.lift_turns[1]) <= 0.15
                                and (self.preview or self._fw_coord_valid))
                else ("抬升坐标未回零（需自动回零/设零）" if not self.preview and not self._fw_coord_valid
                      else "抬升未回 H0（禁止全向轮驱车）"),
                f"前后圈数差 {diff:+.2f} 圈" + (
                    "（前杆上台阶段，属正常）" if self.seq_state in SINGLE_FRONT_OR_CREEP
                    else ("（超阈值）" if abs(diff) > sync_lim else "（正常）")),
                "急停锁存" if self.estop else "急停正常",
            ]
            self._ui_set(self.lbl_precheck, text="  |  ".join(items))

        # ---- omni tab（画布最多 5Hz 重画） ----
        if self._tab_visible(self.tab_omni):
            self._ui_set(self.lbl_vx, text=f"vx 前后 {self.omni_cmd[0]:+.2f}")
            self._ui_set(self.lbl_vy, text=f"vy 左右 {self.omni_cmd[1]:+.2f}")
            self._ui_set(self.lbl_w, text=f"w 自转 {self.omni_cmd[2]:+.2f}")
            own = ["左前全向轮", "右前全向轮", "左后全向轮", "右后全向轮"]
            for i in range(4):
                self._var_set(
                    self.wheel_vars[i],
                    f"{own[i]}：目标 {self.omni_target[i]:+.2f}   实际 {self.omni_actual[i]:+.2f}   "
                    f"差 {self.omni_target[i] - self.omni_actual[i]:+.2f} m/s")
            if force or now - self._last_omni_draw_t >= 0.2:
                self._last_omni_draw_t = now
                self._draw_omni()

        # ---- lift tab ----
        if self._tab_visible(self.tab_lift):
            for i in range(2):
                big, sub = self.lift_big_vars[i]
                self._var_set(big, f"{self.lift_turns[i]:+.2f} 圈")
                self._var_set(
                    sub,
                    f"速度 {self.lift_vel[i]:+.2f} 圈/s   电流 {self.lift_current[i]:.1f} A   "
                    f"温度 {self.lift_temp[i]:.0f}°C")
            lift_state = "空闲"
            if self.estop:
                lift_state = "急停/失能"
            elif self.paused:
                lift_state = "已暂停·保持"
            elif self.lift_target[0] is not None or self.lift_target[1] is not None:
                lift_state = "前往目标中"
            elif self.jog_dir > 0:
                lift_state = "收绳抬升中"
            elif self.jog_dir < 0:
                lift_state = "放绳下降中"
            warn = "  ⚠ 前后差偏大" if abs(diff) > sync_lim else ""
            self._ui_set(
                self.lbl_lift_diff,
                text=f"前后圈数差：{diff:+.2f} 圈{warn}   |   状态：{lift_state}   |   悬空保持：{hold:.1f} s")
            hup_txt = ("H_UP：未示教（抬到抬底盘高度后点“记下当前为 H_UP”）" if hup is None
                       else f"H_UP：前 {hup[0]:+.2f} 圈 / 后 {hup[1]:+.2f} 圈")
            fstep_txt = ("H_FSTEP：未示教（前杆抬上台阶后点“记下前杆为 H_FSTEP”）"
                         if fstep is None else f"H_FSTEP：前 {fstep:+.2f} 圈")
            self._ui_set(self.lbl_hup, text=hup_txt + "\n" + fstep_txt)

        # ---- stair tab ----
        if self._tab_visible(self.tab_stair):
            state_cn = {
                "IDLE": "空闲（等待开始）", "FRONT_STEP": "前电机单独收线：前杆上台阶（车体仍在地面）",
                "CREEP": "全向轮缓慢前移（前杆已在台阶上）",
                "LIFTING": "前后电机同时收线：抬升底盘到 H_UP（全向轮失能）",
                "ADVANCING": "小轮前进（可左右微调；到时自动落地）",
                "LANDING": "前后同时收杆落地（回 H0）", "DONE": "完成（已落地）",
                "DOWN_LIFT": "下台阶·前后收绳抬底盘到 H_UP",
                "DOWN_BACK": "下台阶·小轮反转退回",
                "DOWN_LOWER": "下台阶·前后放绳到 前 H_FSTEP / 后 0",
                "DOWN_CREEP": "下台阶·全向轮后退",
                "DOWN_RELEASE": "下台阶·前抬升单独放回 0",
                "ESTOP": "急停锁存",
            }.get(self.seq_state, self.seq_state)
            if self.seq_state == "CREEP":
                ct = float(self.cfg.get("stair", {}).get("creep_time", 1.0))
                state_cn = f"全向轮前移（自动 {min(self._creep_t, ct):.1f}/{ct:.1f}s）"
            if self.seq_state == "ADVANCING":
                adv = float(self.cfg.get("stair", {}).get("advance_time", 2.0))
                state_cn = (f"小轮前进（自动 {min(self._advance_t, adv):.1f}/{adv:.1f}s，"
                            f"约 {self._stair_odom:.2f} m；到时自动落地）")
            if self.paused:
                state_cn += " · 已暂停"
            self._ui_set(self.lbl_stair_state, text=f"当前状态：{state_cn}   模式：{self.mode_text}")
            keys = ["H_UP 已示教" if hup is not None else "H_UP 未示教",
                    "H_FSTEP 已示教" if fstep is not None else "H_FSTEP 未示教",
                    "急停已锁存" if self.estop else "急停正常",
                    f"全向轮：{'停止/失能' if (self.seq_state in ('LIFTING','ADVANCING','LANDING','DOWN_LIFT','DOWN_BACK','DOWN_LOWER','DOWN_RELEASE') or not any(self.omni_cmd)) else '矢量输出中'}",
                    f"小轮：{'使能前进中' if self.small_enabled and not self.paused else '失能随动'}"]
            self._ui_set(self.lbl_stair_pre, text="前置检查： " + "  |  ".join(keys))
            try:
                cl = self._preflight_checklist()
                self._preflight_hard_ok = all(ok for ok, _t in cl[:-1])
                self._ui_set(
                    self.lbl_checklist,
                    text="开始前检查： " + "   ".join(("✓ " if ok else "✗ ") + t for ok, t in cl),
                    fg="#1b5e20" if self._preflight_hard_ok else "#b00020")
            except Exception:
                pass
            small_txt = (f"小轮目标（含微调）：左 {self.small_target[0]:+.2f} / 右 {self.small_target[1]:+.2f} m/s   "
                         f"实际：左 {self.small_actual[0]:+.2f} / 右 {self.small_actual[1]:+.2f}   "
                         f"电流：左 {self.small_current[0]:.1f} A / 右 {self.small_current[1]:.1f} A")
            if self.preview:
                small_txt += f"   本次前进：{self._stair_odom:.2f} m"
            self._ui_set(self.lbl_small, text=small_txt)
            self._ui_set(self.lbl_trim, text=f"左 {self.small_trim[0]:+.2f} / 右 {self.small_trim[1]:+.2f}")
            active_idx = {"IDLE": -1, "FRONT_STEP": 1, "CREEP": 2, "LIFTING": 3,
                          "ADVANCING": 4, "LANDING": 5, "DONE": 6, "ESTOP": -1,
                          "DOWN_LIFT": 1, "DOWN_BACK": 2, "DOWN_LOWER": 3,
                          "DOWN_CREEP": 4, "DOWN_RELEASE": 5
                          }.get(self.seq_state, -1)
            bg_idle = self.top.cget("bg")
            for i, lb in enumerate(self.step_labels):
                if i == active_idx:
                    self._ui_set(lb, bg="#bbdefb", fg="#0d47a1")
                elif active_idx >= 0 and i < active_idx:
                    self._ui_set(lb, bg="#c8e6c9", fg="#1b5e20")
                else:
                    self._ui_set(lb, bg=bg_idle, fg="#333333")

        # ---- params / report tab ----
        if self._tab_visible(self.tab_params):
            if self.lbl_active_hup is not None:
                self._ui_set(
                    self.lbl_active_hup,
                    text=("当前 H_UP：" + (f"前 {hup[0]:+.2f} / 后 {hup[1]:+.2f} 圈"
                                           if hup is not None else "未示教")
                          + "　H_FSTEP：" + (f"前 {fstep:+.2f} 圈" if fstep is not None else "未示教")))
            if getattr(self, "lbl_test", None) is not None:
                if self._test_state in ("UP", "DOWN"):
                    self._ui_set(
                        self.lbl_test,
                        text=f"循环测试进行中：第 {min(self._test_cycles + 1, self._test_target)}/"
                             f"{self._test_target} 次（{self._test_state}）")
                elif self._test_state == "DONE":
                    self._ui_set(self.lbl_test, text=getattr(self, "test_summary", "循环测试完成"))
                else:
                    self._ui_set(self.lbl_test, text="循环测试：空闲")

        # ---- calibration tab ----
        if self._tab_visible(self.tab_calib):
            if getattr(self, "lbl_guided", None) is not None:
                self._ui_set(
                    self.lbl_guided,
                    text=f"当前抬升：前 {self.lift_turns[0]:+.2f} 圈 / 后 {self.lift_turns[1]:+.2f} 圈     "
                         f"H_FSTEP=" + ("未示教" if fstep is None else f"{fstep:+.2f}")
                         + "    H_UP=" + ("未示教" if hup is None else f"{hup[0]:+.2f}/{hup[1]:+.2f}"))
            if getattr(self, "lbl_calib_note", None) is not None:
                note = self.cfg.get("omni", {}).get("calib_note", "")
                signs = self.cfg.get("omni", {}).get("dir_signs", [1, 1, 1, 1])
                self._ui_set(
                    self.lbl_calib_note,
                    text=f"方向符号：{signs}    " + (f"标定记录：{note}" if note else "尚无直线标定记录"))

        # ---- alarm banner（各页共享，始终更新但只在文本变化时 set） ----
        alerts = self._chassis_alerts(diff, hold, axes)
        self._var_set(self.alarm_var, ("⚠ " + " | ".join(alerts)) if alerts else "")
        sig = "|".join(alerts)
        if sig and sig != self._last_alarm_sig:
            try:
                if hasattr(self.reader, "push_log"):
                    self.reader.push_log("[底盘告警] " + sig)
                if hasattr(self.plot, "add_event"):
                    self.plot.add_event("[底盘告警] " + sig)
                if hasattr(self, "_event_lines"):
                    self._event_lines.append((time.strftime("%Y-%m-%d %H:%M:%S"),
                                              "告警: " + sig))
            except Exception:
                pass
        self._last_alarm_sig = sig

    def _chassis_alerts(self, diff, hold, axes=None):
        """底盘专属告警（仅提示/显示固件保护状态）。"""
        alerts = []
        if self.estop:
            alerts.append("急停锁存（全部失能）")
        if not self.preview and self._fw_fault:
            alerts.append("固件故障锁存（流程已中止，需排查后重新使能/回零）")
        if not self.preview and not self._fw_coord_valid:
            alerts.append("抬升坐标无效（上电/离线后需自动回零或确认H0后设零）")
        if not self.preview and self._fw_stale:
            alerts.append("固件状态过期/断线（已停止重发运动指令）")
        if not self.preview and self._fw_pause_reason:
            alerts.append(f"固件暂停：{self._fw_pause_reason}")
        if not self.preview and self._fw_alarm_mask:
            bits = [(0x01, "抬升过温"), (0x02, "悬空保持超时"), (0x04, "前后负载差"),
                    (0x08, "前后进度差"), (0x10, "抬升卡住"), (0x20, "阶段超时"),
                    (0x40, "小轮告警"), (0x80, "单轴力矩饱和")]
            names = [nm for bit, nm in bits if self._fw_alarm_mask & bit]
            if names:
                alerts.append("固件告警：" + " / ".join(names))
        try:
            lift_cfg = self.cfg.get("lift", {})
            acfg = self.cfg.get("alarms", {})
            if self.seq_state not in SINGLE_FRONT_OR_CREEP and \
                    abs(diff) > float(lift_cfg.get("sync_warn", 0.15)):
                alerts.append(f"前后抬升圈数差 {diff:+.2f} 圈")
            # 前后抬升负载差（预览用模拟电流 A；实测用反馈力矩 N·m）
            if self.seq_state not in SINGLE_FRONT_OR_CREEP:
                if self.preview:
                    loads = [abs(self.lift_current[0]), abs(self.lift_current[1])]
                    unit = "A"
                elif axes:
                    loads = [abs(float(axes.get(8, {}).get("torque", 0.0))),
                             abs(float(axes.get(9, {}).get("torque", 0.0)))]
                    unit = "N·m"
                else:
                    loads = [0.0, 0.0]
                    unit = ""
                lim = float(acfg.get("lift_load_diff", 3.0))
                if unit and abs(loads[0] - loads[1]) > lim:
                    alerts.append(f"前后抬升负载差 {abs(loads[0]-loads[1]):.1f}{unit}"
                                  f"（前{loads[0]:.1f}/后{loads[1]:.1f}）")
            # 前后抬升进度差（同时抬升/落地阶段）
            if self.seq_state in ("LIFTING", "LANDING"):
                tgt = self.lift_target
                if tgt[0] is not None and tgt[1] is not None:
                    prog = []
                    for i in (0, 1):
                        den = float(tgt[i]) - float(self._lift_seg_start[i])
                        if abs(den) < 0.05:
                            prog.append(1.0)
                        else:
                            prog.append(max(0.0, min(1.0,
                                (self.lift_turns[i] - self._lift_seg_start[i]) / den)))
                    pdiff = abs(prog[0] - prog[1])
                    if pdiff > float(acfg.get("progress_diff", 0.25)):
                        alerts.append(f"前后抬升进度差 {pdiff:.2f}"
                                      f"（前{prog[0]*100:.0f}%/后{prog[1]*100:.0f}%）")
            if max(self.lift_temp) >= float(acfg.get("lift_temp", 80.0)):
                alerts.append(f"抬升温度 {max(self.lift_temp):.0f}°C")
            if hold >= float(acfg.get("hold_timeout", 120.0)):
                alerts.append(f"悬空保持超时 {hold:.0f}s")
            if self.small_enabled and not self.paused:
                sd = abs(self.small_actual[0] - self.small_actual[1])
                if sd > float(acfg.get("small_diff", 0.05)):
                    alerts.append(f"小轮左右速度差 {sd:.2f} m/s")
            if max(self.small_current) >= float(acfg.get("small_current", 8.0)):
                alerts.append(f"小轮电流 {max(self.small_current):.1f} A")
        except Exception:
            pass
        return alerts

    def _draw_omni(self):
        cv = self.canvas_omni
        cv.delete("all")
        w, h = 440, 330
        cx, cy = w / 2, h / 2 + 8
        cv.create_rectangle(cx - 150, cy - 105, cx + 150, cy + 105, width=2, outline="#333333")
        cv.create_text(cx, 14, text="车头 ↑", font=self.font_b)
        # 四轮位置（左前、右前、左后、右后）
        pos = [(cx - 150, cy - 105), (cx + 150, cy - 105),
               (cx - 150, cy + 105), (cx + 150, cy + 105)]
        names = ["左前", "右前", "左后", "右后"]
        for i, (x, y) in enumerate(pos):
            cv.create_oval(x - 24, y - 16, x + 24, y + 16, width=2, outline="#1565c0",
                           fill="#e3f2fd" if self.omni_actual[i] >= 0 else "#ffebee")
            cv.create_text(x, y - 26, text=names[i], font=self.font)
            # 速度箭头（竖直方向示意）
            v = self.omni_actual[i] / max(1e-6, float(self.cfg["omni"]["max_wheel"]))
            dy = -50 * v
            if abs(dy) > 2:
                cv.create_line(x, y + 16, x, y + 16 + dy, arrow="last", width=3, fill="#1b5e20")
            cv.create_text(x, y + 30, text=f"{self.omni_actual[i]:+.2f}", font=self.font)
        # 车体矢量箭头
        vx, vy, w = self.omni_cmd
        ax, ay = cx - 95 * vy, cy - 95 * vx
        if abs(vx) > 0.02 or abs(vy) > 0.02:
            cv.create_line(cx, cy, ax, ay, arrow="last", width=4, fill="#d84315")
        cv.create_text(cx, cy, text=f"vx {vx:+.2f}\nvy {vy:+.2f}\nω {w:+.2f}",
                       font=self.font, fill="#333333")
        if abs(w) > 0.02:
            cv.create_arc(cx - 55, cy - 55, cx + 55, cy + 55, start=30,
                          extent=120 if w > 0 else -120, style="arc", width=3, fill="#6a1b9a")
            cv.create_text(cx + 70, cy - 66, text="自转", font=self.font, fill="#6a1b9a")
        cv.create_text(cx, h - 12,
                       text=f"里程计  x {self.odom[0]:+.2f}  y {self.odom[1]:+.2f}  yaw {math.degrees(self.odom[2]):+.1f}°",
                       font=self.font)

    # ------------------------------------------------------------- ticking
    def _schedule(self):
        if self.closed:
            return
        try:
            self.top.after(100, self._tick)
        except Exception:
            pass

    def _tick(self):
        """100ms 定时循环：模拟/同步 → 推进流程和自测 → 安全计时 → 记录曲线 → 刷 UI。

        预览分支：_sim_omni/_sim_lift/_sim_small 推进物理模拟，再 _tick_sequence 推进
        上台阶状态机、_tick_lift_cycle_test 推进循环测试、_bench_override 模拟单轴点动。
        实测分支：_sync_from_firmware() 同步固件状态、_update_real_measurements() 换算 TEL2
        反馈、omni_cmd 非零时每 0.15s 重发 chassis drive 保活（不刷日志）。
        两个分支共用：直线测试 2s 自动停车、台架自测队列 _tick_bench_auto、悬空保持计时、
        _record_history() 写历史、_refresh_ui()/ _update_chart() 刷新界面。
        异常捕获后只显示在 status 栏并继续调度下一次 tick，避免定时链断掉。
        """
        if self.closed:
            return
        try:
            now = time.monotonic()
            dt = max(0.01, min(0.5, now - self._tick_t))
            self._tick_t = now
            if self.preview:
                if not self.estop:
                    self._sim_omni(dt)
                    self._sim_lift(dt)
                    self._sim_small(dt)
                else:
                    self.omni_actual = [0.0, 0.0, 0.0, 0.0]
                    self.omni_target = [0.0, 0.0, 0.0, 0.0]
                    self.lift_vel = [0.0, 0.0]
                    self.small_actual = [0.0, 0.0]
                    self.lift_current = [0.0, 0.0]
                    self.small_current = [0.0, 0.0]
                self._tick_sequence(dt)
                self._tick_lift_cycle_test(dt)
                # 单轴点动/台架自测的预览模拟
                if not self.estop and self._bench_override is not None:
                    idx, rad = self._bench_override
                    if idx < 4:
                        # 用配置里的有效半径换算预览速度/角度, 与实测口径一致
                        radius = float(self.cfg.get("omni", {}).get("radius", 0.076))
                        v = rad * radius
                        self.omni_actual[idx] = v
                        self.omni_target[idx] = v
                        self.omni_angle[idx] += rad * dt
                    elif idx < 6:
                        i = idx - 4
                        self.lift_turns[i] = max(0.0, min(
                            float(self.cfg["lift"]["max_turns"]),
                            self.lift_turns[i] + rad / (2.0 * math.pi) * dt))
                        self.lift_vel[i] = rad / (2.0 * math.pi)
                        self.lift_current[i] = 1.5
                    else:
                        i = idx - 6
                        radius = float(self.cfg.get("small", {}).get("radius", 0.030))
                        self.small_actual[i] = rad * radius
                        self.small_angle[i] += rad * dt
                        self.small_current[i] = 1.0
            else:
                self._sync_from_firmware(dt)
                self._update_real_measurements()
                # 行驶指令保活: 每 0.15s 重发 chassis drive(不刷日志)，固件 0.5s 失联自动停车;
                # 状态过期/断线时绝不重发
                if (not self.estop and not self._fw_stale and
                        any(abs(v) > 1e-6 for v in self.omni_cmd) and
                        not self._lift_active_sequence() and
                        self.seq_state not in STAIR_RUN_STATES and
                        now - self._last_drive_tx_t >= 0.15):
                    vx, vy, w = self.omni_cmd
                    self._send(f"chassis drive {vx:.2f} {vy:.2f} {w:.2f}", log=False)
                    self._last_drive_tx_t = now
                # 单轴点动(按住)保活: 每 0.3s 重发 chassis bench, 固件 bench.timeout 未刷新会清零
                if (not self._fw_stale and self._bench_override is not None and
                        self._bench_current is None and
                        now - getattr(self, "_bench_last_tx_t", 0.0) >= 0.3):
                    bidx, brad = self._bench_override
                    self._send(f"chassis bench {int(bidx)} {float(brad):.3f}", log=False)
                    self._bench_last_tx_t = now
            # 直线测试自动停车
            if self._straight_test_end is not None and now >= self._straight_test_end:
                self._straight_test_end = None
                self._omni_stop()
                self._log_event("直线测试结束：已自动停车，请记录偏差")
                if getattr(self, "lbl_calib_note", None) is not None:
                    self.lbl_calib_note.configure(text="直线测试结束，请点“记录直线偏差”")
            self._tick_bench_auto(dt)
            # 悬空保持计时
            lifted = self.lift_turns[0] > 0.2 or self.lift_turns[1] > 0.2
            if lifted and not self.estop:
                self._hover_t += dt
            elif not lifted:
                self._hover_t = 0.0
            # 实测状态过期时不把旧值重复记入曲线/报告(避免看起来曲线在动)
            if self.preview or not self._fw_stale:
                self._record_history(dt)
            self._refresh_ui()
            self._update_chart()
        except Exception as exc:  # noqa: BLE001
            try:
                self.top_status.configure(text=f"内部异常: {exc}")
            except Exception:
                pass
        finally:
            self._schedule()

    def close(self):
        # 关窗只销毁界面会丢掉松手回调: 实测模式下先主动发停止/取消单轴点动, 防止电机继续转
        self.closed = True
        if not self.preview:
            try:
                if self._bench_override is not None or self._bench_current is not None:
                    self.reader.send_cmd("chassis bench -1 0")
                if any(abs(v) > 1e-6 for v in self.omni_cmd) or self._lift_active_sequence() \
                        or self.jog_dir != 0 or self.single_jog is not None:
                    self.reader.send_cmd("chassis stop")
            except Exception:
                pass
        try:
            self.top.destroy()
        except Exception:
            pass

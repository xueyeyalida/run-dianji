#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
T-0008 达妙电机 200Hz 遥测曲线显示工具。

编写/修改日期：
  2026-12-23 首版遥测曲线工具(3a3bb39)
  2026-12-24~2026-12-30 监测 GUI/历史/工具/机械臂总览(见 git log)
  2027-01-02 底盘 8 轴总览/位置命名/降刷新负载/遥测时间戳/参数修复
             (0391889 264c460 0b17db0 等；详见 docs/底盘代码_开发日期记录.md)

用法:
    pip install pyserial matplotlib
    python telemetry_plot.py                     # 自动搜索串口，115200
    python telemetry_plot.py --port COM5          # 指定串口
    python telemetry_plot.py --port COM5 --baud 115200 --out my_run.csv
    python telemetry_plot.py --csv telemetry_20261223_120000.csv   # 只回放画图，不连串口
    python telemetry_plot.py --history          # 弹窗选择历史 CSV 回放

行为:
    - GUI 模式连接成功后会自动发送 log on 开始 200Hz 记录；终端模式默认关闭，需要手动输入 log on，
      结束时输入 "log off" 或关闭窗口；CSV 记录会保留下来；
    - 把收到的 "TEL2,axis,t_us,..." 多轴行解析，旧单轴 "TEL,..." 行补 axis=0
      兼容；追加写入带 axis 列的 CSV，并实时刷新当前选中轴；
    - 其它行（"TELHDR2,..."、固件的 ESP_LOGx 输出、命令回显等）会被忽略/原样打印，
      不会污染曲线数据；
    - 关闭绘图窗口或 Ctrl+C 退出时，自动发送 "log off\\n" 并关闭串口；
    - 串口断开/读取异常时会打印清晰错误信息并尝试重连，不会静默卡死；
    - 实时模式下（非 --csv 回放），本程序启动所在的终端本身就是命令输入终端：
      直接在终端里输入固件命令（如 enable、spin 0.2、pos 0.5、safespin、log off 等）
      回车即可通过当前已打开的串口发送给固件，无需再开一个终端占用同一串口。

曲线窗口:
    - 顶部实时显示全部数值：在线/使能/fb_err/温度/kp/kd/t_ff，以及位置、目标、
      误差、速度、目标速度和力矩；
    - 左侧单选按钮切换 位置/速度/力矩/温度/错误码，中间只放大显示当前选中的曲线；
    - 左侧“历史数据”按钮可选择一个测试 CSV，独立打开线图回放窗口；
    - 位置和速度会自动叠加目标值，温度显示 MOS/线圈两条，错误码显示 fb_err；
    - fb_err 非零时终端会打印醒目警告（阈值可按需调整）。
    - 曲线窗口收到异常刷新不会退出；如果绘图窗口被意外销毁会自动重开，
      只有用户手动关闭才退出。终端窗口仍用于输入固件命令，请保持打开。
"""

import argparse
import bisect
import csv
import ctypes
import datetime
import json
import math
import os
import queue
import subprocess
import sys
import threading
import time
import traceback
from collections import deque

import ai_bridge

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("缺少依赖 pyserial，请先运行: pip install pyserial")
    sys.exit(1)

try:
    import matplotlib
    # 本程序固定用 TkAgg：机器上若装了 PyQt5/PyQt6，matplotlib 会自动选 qtagg，
    # 与 PyQt 版本不匹配时导入就抛 ValueError（'Subplots' is not in list），
    # 窗口还没出来就退出。必须在 import pyplot 之前强制指定后端。
    try:
        matplotlib.use("TkAgg", force=True)
    except Exception:
        pass
    import matplotlib.pyplot as plt
    from matplotlib.widgets import RadioButtons, Button, TextBox
    import matplotlib.animation as animation

    matplotlib.rcParams.update({
        "font.size": 14,
        "axes.labelsize": 14,
        "axes.titlesize": 14,
        "xtick.labelsize": 14,
        "ytick.labelsize": 14,
        "legend.fontsize": 13,
        "figure.titlesize": 16,
    })
except ImportError:
    print("缺少依赖 matplotlib，请先运行: pip install matplotlib")
    sys.exit(1)

POSE_FEED_PATH = os.path.join(os.getcwd(), "arm_pose_feed.json")


def write_pose_feed(plot):
    """把 4 个电机的实测角度写给 arm_gl_view.py（OpenGL 3D 查看器）。

    写失败不影响主界面：文件只是给 3D 窗口“跟随实机”用的。
    """
    q = []
    for a in range(4):
        d = plot.axis_data.get(a) or {}
        pos = d.get("pos")
        if not pos:
            return
        q.append(round(float(pos[-1]), 5))
    tmp = POSE_FEED_PATH + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"t": time.time(), "q": q}, f)
        os.replace(tmp, POSE_FEED_PATH)
    except Exception:  # noqa: BLE001
        pass

try:
    import tkinter as tk
    from tkinter import filedialog, messagebox
except ImportError:
    tk = None
    filedialog = None
    messagebox = None

# pythonw 没有控制台，sys.stdout/sys.stderr 可能是 None；避免 print 抛异常。
if sys.stdout is None:
    sys.stdout = open(os.devnull, "w", encoding="utf-8")
if sys.stderr is None:
    sys.stderr = open(os.devnull, "w", encoding="utf-8")

# Windows 自带的中文字体；避免窗口标题/坐标轴中文显示成方块和字体缺失警告。
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False


def _install_chinese_toolbar():
    """把 Matplotlib 自带工具栏的提示和“保存图像”对话框改成中文。"""
    global _toolbar_localized
    if _toolbar_localized or tk is None or filedialog is None or messagebox is None:
        return
    try:
        from matplotlib.backend_bases import NavigationToolbar2
        from matplotlib.backends.backend_tkagg import NavigationToolbar2Tk
    except Exception:  # noqa: BLE001
        return

    # Matplotlib 的工具栏默认提示是英文；图标保持不变，只换掉文字。
    NavigationToolbar2.toolitems = (
        ("主页", "恢复初始视图", "home", "home"),
        ("后退", "返回上一个视图", "back", "back"),
        ("前进", "前进到下一个视图", "forward", "forward"),
        (None, None, None, None),
        ("平移", "左键平移，右键缩放\nx/y 锁定轴，CTRL 锁定纵横比", "move", "pan"),
        ("缩放", "框选区域缩放\nx/y 锁定轴", "zoom_to_rect", "zoom"),
        ("布局", "调整子图边距/布局", "subplots", "configure_subplots"),
        (None, None, None, None),
        ("保存", "保存图像", "filesave", "save_figure"),
    )

    name_map = {
        "Encapsulated Postscript": "EPS 矢量图",
        "Graphics Interchange Format": "GIF 图片",
        "Joint Photographic Experts Group": "JPEG 图片",
        "Portable Document Format": "PDF 文档",
        "PGF code for LaTeX": "PGF (LaTeX)",
        "Portable Network Graphics": "PNG 图片",
        "Postscript": "PS 文件",
        "Raw RGBA bitmap": "RAW 位图",
        "Scalable Vector Graphics": "SVG 矢量图",
        "Tagged Image File Format": "TIFF 图片",
        "WebP Image Format": "WebP 图片",
        "AV1 Image File Format": "AVIF 图片",
    }

    def save_figure_chinese(self, *args):
        filetypes = self.canvas.get_supported_filetypes_grouped()
        label_to_ext = {}
        tk_filetypes = []
        for name, exts in sorted(filetypes.items()):
            label = name_map.get(name, name)
            label_to_ext[label] = exts
            tk_filetypes.append((label, " ".join(f"*.{ext}" for ext in exts)))

        default_extension = self.canvas.get_default_filetype()
        default_name = self.canvas.get_supported_filetypes()[default_extension]
        default_label = name_map.get(default_name, default_name)
        filetype_variable = tk.StringVar(self.canvas.get_tk_widget(), default_label)

        initialdir = os.path.expanduser(matplotlib.rcParams["savefig.directory"])
        initialfile = os.path.splitext(os.path.basename(
            self.canvas.get_default_filename()))[0]
        fname = filedialog.asksaveasfilename(
            master=self.canvas.get_tk_widget().master,
            title="保存图像",
            filetypes=tk_filetypes,
            defaultextension="",
            initialdir=initialdir,
            initialfile=initialfile,
            typevariable=filetype_variable,
        )
        if fname in ["", ()]:
            return None
        if initialdir != "":
            matplotlib.rcParams["savefig.directory"] = os.path.dirname(str(fname))

        if os.path.splitext(fname)[1][1:] != "":
            extension = None
        else:
            extension = label_to_ext.get(
                filetype_variable.get(), [default_extension])[0]
        try:
            self.canvas.figure.savefig(fname, format=extension)
            return fname
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("保存图像失败", str(exc))

    NavigationToolbar2Tk.save_figure = save_figure_chinese
    _toolbar_localized = True


_toolbar_localized = False
_install_chinese_toolbar()


FIELDS = ["t_us", "pos", "vel", "torque", "t_mos", "t_rotor",
          "fb_err", "online", "enabled", "p_des", "v_des", "kp", "kd", "t_ff"]
MULTI_FIELDS = ["axis"] + FIELDS
MAX_AXES = 12  # 0-3 机械臂；4-7 全向轮；8-9 抬升；10-11 后置台阶小轮
MULTI_AXIS_COUNT = 4  # 机械臂四轴视图: M0/M1主臂双输入, M2腕部, M3夹爪
CHASSIS_MONITOR_COUNT = 8  # 底盘八轴总览: 4 全向轮 + 2 抬升 + 2 后置小轮
# 底盘槽位 0..7 的顺序固定, 实际轴号在运行时按收到的 TEL2 自动判断:
#   纯底盘 CHASSIS_ONLY=1 → 轴 0..7; 混合布局 → 轴 4..11
# 小白提示: 这里只写“位置名”, 不写轴号 —— 因为同一套 APP 既要兼容纯底盘固件
# (底盘 8 台占轴 0~7), 也要兼容机械臂+底盘混合固件(底盘占轴 4~11), 用位置名
# 对人最直观; 轴号 ↔ 位置名的换算只在 _monitor_axes() 里做一次.
CHASSIS_MONITOR_NAMES = [
    "左前全向轮", "右前全向轮", "左后全向轮", "右后全向轮",
    "前抬升", "后抬升", "左后小轮", "右后小轮",
]
MONITOR_COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728",
                  "#9467bd", "#8c564b", "#e377c2", "#17becf"]
AXIS_LABELS = [f"轴{i}" for i in range(MAX_AXES)]
PLOT_SERIES = ["t", "pos", "vel", "torque", "t_mos", "t_rotor", "fb_err",
               "online", "enabled", "p_des", "v_des", "kp", "kd", "t_ff"]

MAX_POINTS = 2000  # 实时窗口里最多保留的点数（约10秒@200Hz），CSV里不受此限制
MAX_HISTORY_POINTS = 20000  # 历史回放最多显示的点数；CSV 文件本身不受限制


def _is_esp_serial_port(port):
    """True for ESP32 native USB Serial/JTAG (or a likely Espressif port)."""
    desc = (port.description or "").upper()
    if getattr(port, "vid", None) == 0x303A:  # Espressif VID
        return True
    return ("ESP32" in desc or "JTAG" in desc or "USB 串行设备" in desc
            or "USB SERIAL DEVICE" in desc or "USB SERIAL/JTAG" in desc)


def find_serial_port():
    """自动搜索一个看起来像 ESP32 USB Serial/JTAG 的端口；找不到/有多个就返回 None。"""
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None
    esp_candidates = [p for p in ports if _is_esp_serial_port(p)]
    if len(esp_candidates) == 1:
        return esp_candidates[0].device
    candidates = [p for p in ports if "USB" in (p.description or "").upper()
                  or "JTAG" in (p.description or "").upper()
                  or "CDC" in (p.description or "").upper()]
    pool = esp_candidates if esp_candidates else candidates
    if len(pool) == 1:
        return pool[0].device
    print("检测到多个候选串口，将在GUI中让用户选择；也可用 --port 明确指定:")
    for p in (pool or ports):
        print(f"  {p.device}  {p.description}")
    return None


def choose_serial_port_gui():
    """启动时选择串口。用于不同开发板/不同COM口，可刷新列表。"""
    if tk is None:
        return None
    ports = list(serial.tools.list_ports.comports())

    root = tk.Tk()
    root.title("选择电机监测串口")
    root.geometry("760x500")
    root.resizable(False, False)
    root.option_add("*Font", "{Microsoft YaHei UI} 13")
    tk.Label(root, text="请选择当前开发板的串口：", anchor="w", font=("Microsoft YaHei UI", 13)).pack(
        fill="x", padx=14, pady=(14, 8))
    listbox = tk.Listbox(root, font=("Consolas", 13), activestyle="dotbox")
    listbox.pack(fill="both", expand=True, padx=12, pady=6)
    info = tk.Label(root, text="", anchor="w", fg="#555555", font=("Microsoft YaHei UI", 12))
    info.pack(fill="x", padx=14)

    result = {"port": None}

    def refresh(select_preferred=True):
        listbox.delete(0, tk.END)
        ports[:] = list(serial.tools.list_ports.comports())
        if not ports:
            listbox.insert(tk.END, "  未发现串口，请插好开发板并点击刷新")
            info.configure(text="")
            return
        preferred = find_serial_port()
        preferred_index = 0
        for idx, port in enumerate(ports):
            desc = port.description or ""
            listbox.insert(tk.END, f"{port.device}    {desc}")
            if preferred and port.device == preferred:
                preferred_index = idx
        listbox.selection_clear(0, tk.END)
        listbox.selection_set(preferred_index)
        listbox.activate(preferred_index)
        info.configure(text="找到的候选会自动选中；多块板时请按设备管理器选择。")

    def on_ok(_event=None):
        if not ports:
            return
        selection = listbox.curselection()
        if not selection:
            return
        result["port"] = ports[selection[0]].device
        root.destroy()

    def on_cancel(_event=None):
        root.destroy()

    def on_demo():
        result["port"] = "__demo__"
        root.destroy()

    def on_refresh():
        refresh()

    buttons = tk.Frame(root)
    buttons.pack(fill="x", padx=12, pady=(4, 12))
    tk.Button(buttons, text="刷新", width=10, command=on_refresh,
              font=("Microsoft YaHei UI", 13)).pack(side="left")
    tk.Button(buttons, text="预览模式（无主控）", command=on_demo,
              font=("Microsoft YaHei UI", 13)).pack(side="left", padx=(8, 0))
    tk.Button(buttons, text="取消", width=10, command=on_cancel,
              font=("Microsoft YaHei UI", 13)).pack(side="right")
    tk.Button(buttons, text="确定", width=10, command=on_ok,
              font=("Microsoft YaHei UI", 13)).pack(side="right", padx=6)
    listbox.bind("<Double-Button-1>", on_ok)
    root.protocol("WM_DELETE_WINDOW", on_cancel)
    refresh()
    root.lift()
    root.focus_force()
    root.wait_window()
    return result["port"]


ONE_TURN_MIN_SPEED = 0.05
ONE_TURN_MAX_SPEED = 0.50
INERTIA_CONFIG_FILE = "inertia_config.json"
ALPHA_FILTER_TAU_S = 0.05  # 角加速度一阶低通，避免200Hz速度差分噪声


def load_inertia_values():
    """读取每轴等效惯量J(kg·m²)；未配置则为0。"""
    values = [0.0] * MAX_AXES
    try:
        path = os.path.join(os.getcwd(), INERTIA_CONFIG_FILE)
        with open(path, "r", encoding="utf-8") as f:
            raw = json.load(f)
        if isinstance(raw, dict):
            raw = raw.get("J", [])
        for i, value in enumerate(raw[:MAX_AXES]):
            v = float(value)
            if math.isfinite(v) and v >= 0.0:
                values[i] = v
    except Exception:
        pass
    return values


def save_inertia_values(values):
    path = os.path.join(os.getcwd(), INERTIA_CONFIG_FILE)
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"unit": "kg*m^2", "axis": "J",
                   "J": [float(v) for v in values[:MAX_AXES]]}, f,
                  ensure_ascii=False, indent=2)


DISPLAY_THEMES = ("浅色", "深色")
DISPLAY_FONT_SCALES = (1.0, 1.15, 1.3)

# 告警阈值默认值（可在 app_settings.json 的 alarms 字段覆盖）。
# 只用于本地提示，不会自动下发停机命令，避免误动作。
ALARM_DEFAULTS = {
    "t_mos": 85.0,          # MOS 温度上限 °C
    "t_rotor": 110.0,       # 转子温度上限 °C
    "fb_err": 5.0,          # 反馈错误码达到即告警
    "follow_err": 0.35,     # |p_des - pos| 跟随误差上限 rad
    "loss": 5.0,            # 丢包率上限 %
    "rate_low": 150.0,      # 单轴实测速率下限 Hz
}

# 断线重连策略默认值（app_settings.json 的 reconnect 字段可覆盖）。
RECONNECT_DEFAULTS = {"base": 3.0, "max": 30.0}


def _load_display_settings():
    """读取与工具窗口共用的 app_settings.json 里的主题/字号。

    只取显示相关字段；文件缺失或字段非法时回退默认（浅色/1.0），
    不影响启动和数据采集。
    """
    out = {}
    try:
        path = os.path.join(os.getcwd(), "app_settings.json")
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        if not isinstance(data, dict):
            return out
        if data.get("theme") in DISPLAY_THEMES:
            out["theme"] = data["theme"]
        try:
            scale = float(data.get("font_scale", 1.0))
        except (TypeError, ValueError):
            scale = 1.0
        if 0.8 <= scale <= 1.8:
            out["font_scale"] = scale
    except Exception:  # noqa: BLE001
        pass
    return out


def _load_app_settings():
    """读取 app_settings.json 全量（失败返回空 dict）。"""
    try:
        path = os.path.join(os.getcwd(), "app_settings.json")
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except Exception:  # noqa: BLE001
        return {}


def load_alarm_config():
    """告警阈值：默认值 + 用户在设置里改的 alarms 字段。"""
    cfg = dict(ALARM_DEFAULTS)
    user = _load_app_settings().get("alarms")
    if isinstance(user, dict):
        for key, val in user.items():
            if key not in cfg:
                continue
            try:
                val = float(val)
            except (TypeError, ValueError):
                continue
            if val > 0.0:
                cfg[key] = val
    return cfg


def load_reconnect_config():
    """断线重连：base 起步间隔、max 最大间隔（秒），指数退避。"""
    cfg = dict(RECONNECT_DEFAULTS)
    user = _load_app_settings().get("reconnect")
    if isinstance(user, dict):
        for key in ("base", "max"):
            try:
                val = float(user.get(key, cfg[key]))
            except (TypeError, ValueError):
                continue
            if 0.2 <= val <= 120.0:
                cfg[key] = val
    if cfg["max"] < cfg["base"]:
        cfg["max"] = cfg["base"]
    return cfg


def ask_inertia_values(parent, values, default_axis=0):
    """每轴等效惯量J输入窗口；J·α由监视器实时计算。"""
    if tk is None:
        return None
    top = tk.Toplevel(parent)
    top.title("惯量设置 J")
    top.geometry("840x740")
    top.minsize(780, 680)
    top.resizable(True, True)
    top.transient(parent)
    top.grab_set()
    top.option_add("*Font", "{Microsoft YaHei UI} 13")
    font = ("Microsoft YaHei UI", 13)

    tk.Label(top, text="每轴等效惯量 J（kg·m²）", font=font).pack(
        anchor="w", padx=18, pady=(14, 4))
    tk.Label(top, text="运动惯量力矩 = J·α；α 由速度差分并低通滤波得到。",
             fg="#555555", font=font, wraplength=780,
             justify="left").pack(anchor="w", padx=18, pady=(0, 10))

    row_frame = tk.Frame(top)
    row_frame.pack(fill="both", expand=True, padx=18)
    vars_ = []
    for axis in range(MAX_AXES):
        r, c = divmod(axis, 2)
        tk.Label(row_frame, text=f"轴{axis}", font=font).grid(
            row=r, column=c * 2, sticky="e", padx=(8, 4), pady=8)
        var = tk.StringVar(value=f"{values[axis] if axis < len(values) else 0.0:.6f}")
        vars_.append(var)
        tk.Entry(row_frame, textvariable=var, width=14, font=font).grid(
            row=r, column=c * 2 + 1, sticky="w", padx=(0, 20), pady=8)
    for c in (1, 3):
        row_frame.columnconfigure(c, weight=1)

    error_var = tk.StringVar(value="")
    tk.Label(top, textvariable=error_var, fg="#b00020", font=font).pack(
        anchor="w", padx=18)

    def on_ok():
        out = []
        for axis, var in enumerate(vars_):
            try:
                v = float(var.get())
            except ValueError:
                error_var.set(f"轴{axis} J 不是数字")
                return
            if not math.isfinite(v) or v < 0.0:
                error_var.set(f"轴{axis} J 必须是非负有限数")
                return
            out.append(v)
        result["values"] = out
        top.destroy()

    result = {"values": None}
    btns = tk.Frame(top)
    btns.pack(fill="x", padx=18, pady=(8, 14))
    tk.Button(btns, text="取消", width=10, font=font,
              command=top.destroy).pack(side="right")
    tk.Button(btns, text="保存", width=10, font=font,
              command=on_ok).pack(side="right", padx=8)
    top.protocol("WM_DELETE_WINDOW", top.destroy)
    top.bind("<Escape>", lambda _e: top.destroy())
    top.bind("<Return>", lambda _e: on_ok())
    top.focus_force()
    top.wait_window()
    return result["values"]


def ask_one_turn_params(parent, default_axis=0):
    """内置单圈测试的参数窗口：轴、速度、方向。"""
    if tk is None:
        return None
    result = {"ok": False, "axis": default_axis, "speed": 0.2, "direction": "+"}
    top = tk.Toplevel(parent)
    top.title("单圈测试")
    top.geometry("840x540")
    top.minsize(780, 500)
    top.resizable(True, True)
    top.transient(parent)
    top.grab_set()
    top.option_add("*Font", "{Microsoft YaHei UI} 13")
    top.columnconfigure(1, weight=1)
    font = ("Microsoft YaHei UI", 13)

    axis_var = tk.StringVar(value=str(default_axis))
    speed_var = tk.StringVar(value="0.200")
    dir_var = tk.StringVar(value="+")
    error_var = tk.StringVar(value="")

    tk.Label(top, text="轴号（0~7）", font=font).grid(
        row=0, column=0, sticky="w", padx=18, pady=12)
    tk.Spinbox(top, from_=0, to=7, textvariable=axis_var, width=10,
               font=font).grid(row=0, column=1, sticky="w", padx=18, pady=12)
    tk.Label(top, text="速度 rad/s", font=font).grid(
        row=1, column=0, sticky="w", padx=18, pady=12)
    tk.Entry(top, textvariable=speed_var, width=12, font=font).grid(
        row=1, column=1, sticky="w", padx=18, pady=12)
    tk.Label(top, text=f"范围 {ONE_TURN_MIN_SPEED:.2f}~{ONE_TURN_MAX_SPEED:.2f}",
             fg="#666666", font=font).grid(row=1, column=2, sticky="w", padx=4)
    tk.Label(top, text="方向", font=font).grid(
        row=2, column=0, sticky="w", padx=18, pady=12)
    tk.Radiobutton(top, text="正方向（+）", variable=dir_var, value="+",
                   font=font).grid(row=2, column=1, sticky="w", padx=18)
    tk.Radiobutton(top, text="反方向（-）", variable=dir_var, value="-",
                   font=font).grid(row=3, column=1, sticky="w", padx=18)
    tk.Label(top, text="测试会自动发送 turns 1 +/-速度，结束时自动失能。",
             fg="#555555", font=font, wraplength=760,
             justify="left").grid(row=4, column=0, columnspan=3, sticky="w",
                                  padx=18, pady=(18, 4))
    tk.Label(top, textvariable=error_var, fg="#b00020", font=font,
             wraplength=760, justify="left").grid(
        row=5, column=0, columnspan=3, sticky="w", padx=18)

    def on_ok(_event=None):
        try:
            axis = int(axis_var.get())
            speed = float(speed_var.get())
        except ValueError:
            error_var.set("轴必须是整数，速度必须是数字")
            return
        if not 0 <= axis <= 7:
            error_var.set("轴必须在0~7")
            return
        if not ONE_TURN_MIN_SPEED <= speed <= ONE_TURN_MAX_SPEED:
            error_var.set(f"速度必须在{ONE_TURN_MIN_SPEED:.2f}~{ONE_TURN_MAX_SPEED:.2f} rad/s")
            return
        result.update(ok=True, axis=axis, speed=speed, direction=dir_var.get())
        top.destroy()

    def on_cancel():
        top.destroy()

    btns = tk.Frame(top)
    btns.grid(row=6, column=0, columnspan=3, sticky="e", padx=14, pady=(4, 10))
    tk.Button(btns, text="取消", width=10, command=on_cancel,
              font=font).pack(side="right")
    tk.Button(btns, text="开始", width=10, command=on_ok,
              font=font).pack(side="right", padx=8)
    top.protocol("WM_DELETE_WINDOW", on_cancel)
    top.bind("<Return>", on_ok)
    top.bind("<Escape>", lambda _e: on_cancel())
    top.focus_force()
    top.wait_window()
    return result if result["ok"] else None


def write_one_turn_csv(rows, axis, signed_speed, direction, port=""):
    """把内置单圈测试采集到的选定轴数据写成可回放的 CSV。"""
    out_dir = os.path.join(os.getcwd(), "one_turn_logs")
    os.makedirs(out_dir, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    tag = "pos" if signed_speed >= 0 else "neg"
    path = os.path.join(
        out_dir, f"one_turn_axis{axis}_{tag}_{abs(signed_speed):.3f}_{stamp}.csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(MULTI_FIELDS)
        writer.writerows(rows)
    meta = path[:-4] + "_meta.txt"
    with open(meta, "w", encoding="utf-8") as f:
        f.write(f"axis={axis}\nspeed_rad_s={signed_speed:+.6f}\n"
                f"direction={direction}\nturns=1\nport={port}\n"
                f"source=monitor_button\n"
                f"finished={datetime.datetime.now().isoformat(timespec='seconds')}\n"
                f"csv_rows={len(rows)}\n")
    return path


def _run_builtin_one_turn(reader, axis, speed, direction):
    """在监测器已占用的串口上执行单圈测试，不另开串口。"""
    signed_speed = abs(float(speed)) * (1.0 if direction == "+" else -1.0)
    reader.clear_job_result()
    reader.begin_capture(axis)
    reader.send_cmd(f"axis {axis}")

    # 监测器通常已经log on；重复一次也无害，确保有TEL2数据。
    reader.send_cmd("log on")
    time.sleep(0.15)
    reader.send_cmd(f"turns 1 {signed_speed:.6f}")

    timeout_s = (2.0 * math.pi / abs(signed_speed)) * 3.0 + 10.0
    deadline = time.monotonic() + timeout_s
    seen_running = False
    next_job = time.monotonic() + 0.5
    try:
        while time.monotonic() < deadline:
            if time.monotonic() >= next_job:
                reader.send_cmd("job")
                next_job = time.monotonic() + 0.35
            if reader.job_running:
                seen_running = True
            elif seen_running:
                break
            time.sleep(0.1)

        time.sleep(0.15)
        rows = reader.end_capture()
        if not seen_running:
            raise RuntimeError("turns 1 未报告运行中（固件可能拒绝/旧版本不支持反向）")
        if reader.job_running:
            reader.send_cmd("disable")
            raise RuntimeError("单圈测试超时，已发送 disable")
        if reader.job_result and "多圈测试完成" not in reader.job_result:
            raise RuntimeError(f"turns 1 中止: {reader.job_result}")
        if not rows:
            raise RuntimeError("未收到选定轴的 TEL2 数据")
        path = write_one_turn_csv(rows, axis, signed_speed, direction, reader.port_name)
        reader.push_log(f"[单圈] 完成 轴{axis} {signed_speed:+.3f} rad/s，"
                        f"{len(rows)}行 -> {os.path.basename(path)}")
        return path
    except Exception as exc:  # noqa: BLE001
        # 保存已经采到的数据，便于排查；然后重新抛出给线程记录错误。
        rows = reader.end_capture()
        if rows:
            try:
                write_one_turn_csv(rows, axis, signed_speed, direction, reader.port_name)
            except Exception:
                pass
        raise exc


def start_builtin_one_turn(reader, plot):
    """按钮回调：弹出参数窗口，在线执行单圈测试。"""
    if plot is None or reader is None:
        return
    if not reader.connected:
        reader.push_log("[单圈] 串口未连接，先连接开发板")
        return
    if getattr(reader, "one_turn_active", False):
        reader.push_log("[单圈] 已有一个单圈测试在进行")
        return
    if reader.job_running:
        reader.push_log("[单圈] 当前有运动任务运行中")
        return
    try:
        parent = plot.fig.canvas.get_tk_widget().winfo_toplevel()
    except Exception:
        parent = None
    params = ask_one_turn_params(parent, default_axis=plot.selected_axis)
    if not params:
        return
    reader.one_turn_active = True

    def worker():
        try:
            _run_builtin_one_turn(reader, params["axis"], params["speed"],
                                  params["direction"])
        except Exception as exc:  # noqa: BLE001
            reader.push_log(f"[单圈] 失败: {exc}")
        finally:
            reader.one_turn_active = False

    threading.Thread(target=worker, daemon=True, name="one-turn-test").start()


def open_arm_debug(plot, reader):
    """打开机械臂台架调试窗口（只创建一个窗口）。"""
    existing = getattr(plot, "arm_debug_window", None)
    if existing is not None and not getattr(existing, "closed", True):
        try:
            existing.top.lift()
            existing.top.focus_force()
        except Exception:
            pass
        return
    try:
        parent = plot.fig.canvas.get_tk_widget().winfo_toplevel()
    except Exception:
        parent = None
    try:
        from arm_debug_window import ArmDebugWindow
        plot.arm_debug_window = ArmDebugWindow(parent, plot, reader)
    except Exception as exc:  # noqa: BLE001
        reader.push_log(f"[机械臂窗口] 打开失败: {exc}")
        if messagebox is not None:
            try:
                messagebox.showerror("机械臂窗口", str(exc))
            except Exception:
                pass


def open_chassis(plot, reader):
    """打开底盘调试窗口（只创建一个窗口；关闭后可重新打开）。"""
    existing = getattr(plot, "chassis_window", None)
    if existing is not None:
        try:
            alive = bool(existing.top.winfo_exists()) and not getattr(existing, "closed", True)
        except Exception:
            alive = False
        if alive:
            try:
                existing.top.lift()
                existing.top.focus_force()
            except Exception:
                pass
            return
        plot.chassis_window = None
    try:
        parent = plot.fig.canvas.get_tk_widget().winfo_toplevel()
    except Exception:
        parent = None
    try:
        from chassis_window import ChassisWindow
        plot.chassis_window = ChassisWindow(parent, plot, reader)
    except Exception as exc:  # noqa: BLE001
        reader.push_log(f"[底盘窗口] 打开失败: {exc}")
        if messagebox is not None:
            try:
                messagebox.showerror("底盘窗口", str(exc),
                                     parent=parent if isinstance(parent, tk.Misc) else None)
            except Exception:
                pass


def open_tools(plot, reader, cmd_history, csv_path):
    existing = getattr(plot, "tools_window", None)
    if existing is not None:
        try:
            alive = bool(existing.top.winfo_exists())
        except Exception:
            alive = False
        if alive and not getattr(existing, "closed", False):
            try:
                existing.top.deiconify()
                existing.top.lift()
                existing.top.focus_force()
            except Exception:
                pass
            return
        # 用户已经关掉旧工具窗口；必须清掉引用，否则永远点不开。
        plot.tools_window = None
    try:
        parent = plot.fig.canvas.get_tk_widget().winfo_toplevel()
    except Exception:
        parent = None
    try:
        from app_tools import ToolsWindow
        plot.tools_window = ToolsWindow(parent, plot, reader, cmd_history, csv_path)
    except Exception as exc:  # noqa: BLE001
        plot.tools_window = None
        reader.push_log(f"[工具窗口] 打开失败: {exc}")
        if messagebox is not None:
            try:
                messagebox.showerror("工具窗口", str(exc),
                                     parent=parent if isinstance(parent, tk.Misc) else None)
            except Exception:
                pass


def fit_matplotlib_window(fig, width=1500, height=930):
    """把 Tk 窗口放进屏幕内，避免底部命令框被屏幕边缘裁掉。

    Windows 高 DPI 下 Tk 自己的 geometry 位置可能和实际物理窗口不一致，
    因此同时用 Win32 MoveWindow 以物理像素定位。
    """
    try:
        win = fig.canvas.get_tk_widget().winfo_toplevel()
        sw = int(win.winfo_screenwidth())
        sh = int(win.winfo_screenheight())
        w = min(width, max(640, sw - 60))
        h = min(height, max(480, sh - 100))
        # 放在左上固定位置；某些高 DPI 环境下 screen metrics 和 Tk 坐标不一致，
        # 用居中计算反而会把窗口放到屏幕外。
        x = 40
        y = 40
        try:
            win.state("normal")
        except Exception:  # noqa: BLE001
            pass
        win.geometry(f"{w}x{h}+{x}+{y}")
        try:
            ps_w = int(ctypes.windll.user32.GetSystemMetrics(0))
            ps_h = int(ctypes.windll.user32.GetSystemMetrics(1))
            pw = min(width, max(640, ps_w - 80))
            ph = min(height, max(480, ps_h - 120))
            px = 40
            py = 40
            # Tk 的 winfo_id 可能是客户区子窗口，向上找到真正带标题栏的顶层窗口。
            hwnd = int(win.winfo_id())
            user32 = ctypes.windll.user32
            desktop = user32.GetDesktopWindow()
            parent = user32.GetParent(hwnd)
            while parent and parent != desktop:
                hwnd = parent
                parent = user32.GetParent(hwnd)
            user32.ShowWindow(hwnd, 9)  # SW_RESTORE：先把窗口从最大化状态还原
            user32.MoveWindow(hwnd, px, py, pw, ph, True)
        except Exception:  # noqa: BLE001
            pass
        # 当前机器 Tk 的逻辑屏幕宽度小于物理屏幕，固定 geometry 会被压小；
        # 默认最大化以保证大字号/多轴状态栏完整显示，用户仍可手动还原窗口。

    except Exception:  # noqa: BLE001
        pass


def choose_history_csv(parent=None):
    """弹出文件选择框，返回选中的历史测试 CSV；取消则返回 None。"""
    if tk is None or filedialog is None:
        print("当前 Python 没有 tkinter，无法弹出历史数据选择框。")
        return None
    root = None
    try:
        if parent is None:
            root = tk.Tk()
            root.withdraw()
            parent = root
        return filedialog.askopenfilename(
            parent=parent,
            title="选择历史测试数据",
            initialdir=os.path.dirname(os.path.abspath(__file__)),
            filetypes=[("遥测 CSV", "telemetry_*.csv"),
                       ("CSV 文件", "*.csv"),
                       ("所有文件", "*.*")],
        )
    except Exception as exc:  # noqa: BLE001
        print(f"打不开历史数据选择框: {exc}")
        return None
    finally:
        if root is not None:
            try:
                root.destroy()
            except Exception:  # noqa: BLE001
                pass


def launch_history_window(csv_path):
    """用独立进程打开历史回放窗口；即使主监测窗口关闭，历史窗口也保持不变。"""
    script = os.path.abspath(__file__)
    pythonw = os.path.join(os.path.dirname(sys.executable), "pythonw.exe")
    exe = pythonw if os.path.exists(pythonw) else sys.executable
    try:
        subprocess.Popen([exe, script, "--csv", csv_path],
                         cwd=os.path.dirname(script),
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return True
    except Exception as exc:  # noqa: BLE001
        print(f"历史数据窗口启动失败: {exc}")
        return False


def load_csv_rows(csv_path, max_points=None):
    """读入历史 CSV，统一返回多轴格式 [axis, t_us, ...]。

    兼容旧单轴 CSV（14 列，无 axis）和新多轴 CSV（15 列，第一列 axis）。
    点太多时按等间隔抽稀，保留整体波形。
    """
    rows = []
    with open(csv_path, "r", encoding="utf-8-sig") as f:
        r = csv.reader(f)
        header = next(r, None)
        multi_axis = bool(header) and len(header) == len(MULTI_FIELDS) and header[0] == "axis"
        expected = len(MULTI_FIELDS) if multi_axis else len(FIELDS)
        for line in r:
            if len(line) != expected:
                continue
            try:
                if multi_axis:
                    row = [float(x) for x in line]
                    row[0] = float(int(row[0]))
                else:
                    row = [0.0] + [float(x) for x in line]
            except ValueError:
                continue
            rows.append(row)
    if max_points and len(rows) > max_points:
        stride = (len(rows) + max_points - 1) // max_points
        sampled = rows[::stride]
        if rows and rows[-1] not in sampled:
            sampled.append(rows[-1])
        rows = sampled
    return rows


class SerialReader(threading.Thread):
    """后台线程: 连接串口、持续读取并解析 TEL2/TEL 行，写入队列和 CSV。

    同时对外提供 send_cmd()，供主线程/命令输入线程把用户在终端里敲的固件命令
    通过同一个已打开的串口发出去，写串口用 write_lock 保护，线程安全。
    """

    def __init__(self, port, baud, csv_path, auto_log_on=False):
        super().__init__(daemon=True)
        self.port_name = port
        self.baud = baud
        self.csv_path = csv_path
        self.auto_log_on = auto_log_on
        self.data_queue = deque()
        self.log_queue = deque(maxlen=200)
        self.recent_lines = deque(maxlen=400)
        self.lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.error_msg = None
        self.connected = False
        self.ser = None
        self.csv_file = None
        self.csv_writer = None

        # 内置单圈测试的采集缓冲；只在测试期间收集选定轴。
        self.capture_lock = threading.Lock()
        self.capture_axis = None
        self.capture_rows = []
        self.job_running = False
        self.job_result = ""
        self.one_turn_active = False

        # 接收质量统计：实测采样率、按固件 t_us 推算的丢帧、重连次数。
        # 曲线好看不代表数据完整，这几个数用于判断观测到的波形是否可信。
        self.reconnects = 0
        self.stat_rows = 0
        self.stat_drops = 0
        self.rate_hz = 0.0
        # 最近一次真正解析到遥测/状态行的时间(monotonic); 底盘窗口用它判状态新鲜,
        # 不依赖 LivePlot 是否在消费数据(曲线冻结时也不会误判固件断线).
        self.last_tel_rx_t = 0.0
        self.last_chs_rx_t = 0.0
        self._stat_win = 0
        self._stat_t0 = time.monotonic()
        self._last_t_us = {}

        # 断线重连：指数退避，首次 base 秒，之后翻倍，封顶 max 秒。
        self.reconnect_cfg = load_reconnect_config()
        self.fail_streak = 0
        self.last_fail_reason = ""

    def begin_capture(self, axis):
        with self.capture_lock:
            self.capture_axis = int(axis)
            self.capture_rows = []

    def end_capture(self):
        with self.capture_lock:
            rows = list(self.capture_rows)
            self.capture_axis = None
            return rows

    def clear_job_result(self):
        self.job_result = ""

    def _open_csv(self):
        new_file = not os.path.exists(self.csv_path)
        self.csv_file = open(self.csv_path, "a", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        if new_file:
            self.csv_writer.writerow(MULTI_FIELDS)
            self.csv_file.flush()

    def run(self):
        while not self.stop_flag.is_set():
            try:
                self.ser = serial.Serial(self.port_name, self.baud, timeout=0.5)
                if self.reconnects or self.stat_rows:
                    self.reconnects += 1
                self.connected = True
                self.error_msg = None
                # 重新连上后固件的 t_us 可能从 0 重新计数，旧值必须清掉，
                # 否则第一次丢帧判断会算出一个巨大的假缺口。
                self._last_t_us = {}
                self._stat_t0 = time.monotonic()
                self._stat_win = 0
                print(f"[串口] 已连接 {self.port_name} @ {self.baud}；"
                      + ("GUI 自动发送 log on" if self.auto_log_on
                         else "遥测默认关闭，在终端输入 log on 开始调试监测"))
                time.sleep(0.2)
                if self.auto_log_on:
                    # 打开串口时板子可能被复位，等启动完成后再发 log on。
                    time.sleep(1.8)
                    self.send_cmd("log on")
                # 连上并进入读取循环，退避计数归零。
                self.fail_streak = 0
                self._read_loop()
            except serial.SerialException as e:
                self.connected = False
                self.error_msg = f"串口错误: {e}"
                delay = self._backoff_delay()
                print(f"[串口] {self.error_msg}，{delay:.1f}秒后重试...")
                time.sleep(delay)
            except Exception as e:  # noqa: BLE001
                self.connected = False
                self.error_msg = f"未知错误: {e}"
                delay = self._backoff_delay()
                print(f"[串口] {self.error_msg}，{delay:.1f}秒后重试...")
                time.sleep(delay)

        self._shutdown()

    def _backoff_delay(self):
        """按连续失败次数计算重连等待：base, 2x, 4x ... 封顶 max。"""
        cfg = self.reconnect_cfg
        self.fail_streak += 1
        try:
            delay = cfg["base"] * (2 ** (self.fail_streak - 1))
        except OverflowError:
            delay = cfg["max"]
        delay = min(cfg["max"], max(cfg["base"], delay))
        self.last_fail_reason = self.error_msg or ""
        self.push_log(f"[重连] 第{self.fail_streak}次失败：{self.last_fail_reason}；"
                      f"{delay:.1f}s 后再试")
        return delay

    def _write_raw(self, data: bytes):
        """实际写串口，调用方需保证 self.ser 可用；本方法本身只负责加锁。"""
        with self.write_lock:
            if self.ser and self.ser.is_open:
                self.ser.write(data)

    def send_cmd(self, text):
        """把用户在终端输入的一行命令发送给固件（自动补 \\n）。线程安全。

        供命令输入线程调用；读串口线程自身发 log on/log off 也走 _write_raw。
        """
        text = text.strip()
        if not text:
            return False
        if not self.connected or not self.ser or not self.ser.is_open:
            print("[命令] 串口未连接，命令未发送:", text)
            return False
        try:
            self._write_raw((text + "\n").encode())
            with self.lock:
                self.log_queue.append(f"[命令] 已发送: {text}")
            print(f"[命令] 已发送: {text}")
            return True
        except serial.SerialException as e:
            print(f"[命令] 发送失败(串口异常): {e}")
            return False
        except Exception as e:  # noqa: BLE001
            print(f"[命令] 发送失败: {e}")
            return False

    def _read_loop(self):
        buf = b""
        while not self.stop_flag.is_set():
            try:
                chunk = self.ser.read(4096)
            except serial.SerialException as e:
                self.connected = False
                self.error_msg = f"读取失败(可能已拔出): {e}"
                print(f"[串口] {self.error_msg}")
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._handle_line(line.decode(errors="replace").strip())

    def _handle_line(self, line):
        if not line:
            return
        if line.startswith("CHS,") or line.startswith("底盘:"):
            self.last_chs_rx_t = time.monotonic()
        row = None
        if line.startswith("TEL2,"):
            parts = line.split(",")[1:]
            if len(parts) != len(MULTI_FIELDS):
                return  # 行被截断/损坏，直接丢弃，不污染数据
            try:
                row = [float(x) for x in parts]
                row[0] = float(int(row[0]))
            except ValueError:
                return
            self.last_tel_rx_t = time.monotonic()
        elif line.startswith("TEL,"):
            # 兼容旧单轴固件：补 axis=0。
            parts = line.split(",")[1:]
            if len(parts) != len(FIELDS):
                return
            try:
                row = [0.0] + [float(x) for x in parts]
            except ValueError:
                return
            self.last_tel_rx_t = time.monotonic()
        elif line.startswith("TELHDR2,") or line.startswith("TELHDR,"):
            pass  # 表头仅供人工核对列顺序，列顺序已固定对应
            return
        else:
            # 固件的普通日志/命令回显，原样打印，不进入曲线数据。
            # 同时跟踪运动任务状态，供内置“单圈测试”按钮判断结束。
            if "运动任务:" in line:
                if "运行中" in line:
                    self.job_running = True
                elif "空闲" in line:
                    self.job_running = False
            elif "最近结果:" in line:
                self.job_result = line.split("最近结果:", 1)[-1].strip()
            with self.lock:
                self.recent_lines.append(line)
                self.log_queue.append(f"[fw] {line}")
            print(f"[fw] {line}")
            return
        if row is None:
            return
        # 接收质量统计：只统计解析成功的遥测行，命令回显/日志不计入。
        self.stat_rows += 1
        self._stat_win += 1
        now_m = time.monotonic()
        span = now_m - self._stat_t0
        if span >= 1.0:
            self.rate_hz = self._stat_win / span
            self._stat_win = 0
            self._stat_t0 = now_m
        try:
            axis_id = int(row[0])
            t_us = float(row[1])
        except (IndexError, TypeError, ValueError):
            axis_id, t_us = None, None
        if t_us is not None and t_us >= 0.0 and axis_id is not None:
            prev = self._last_t_us.get(axis_id)
            if prev is not None and t_us > prev:
                # 固件按 200Hz（5000us）每轴一帧；缺口超过 1.5 帧才算丢帧，
                # 容忍串口抖动和调度抖动带来的轻微间隔变化。
                expected = (t_us - prev) / 5000.0
                if expected > 1.5:
                    self.stat_drops += int(round(expected)) - 1
            self._last_t_us[axis_id] = t_us
        if self.capture_axis is not None and int(row[0]) == self.capture_axis:
            with self.capture_lock:
                self.capture_rows.append(row)
        with self.lock:
            self.data_queue.append(row)
        # 只有真正开始遥测、收到第一帧数据后才创建 CSV，避免空记录。
        if self.csv_writer is None:
            self._open_csv()
        if self.csv_writer:
            self.csv_writer.writerow(row)

    def pop_all(self):
        with self.lock:
            rows = list(self.data_queue)
            self.data_queue.clear()
        return rows

    def pop_logs(self):
        with self.lock:
            logs = list(self.log_queue)
            self.log_queue.clear()
        return logs

    def get_recent_lines(self):
        with self.lock:
            return list(self.recent_lines)

    def push_log(self, text):
        with self.lock:
            self.log_queue.append(str(text))

    def get_stats(self):
        """接收质量快照，供状态栏显示。

        rate  —— 最近一秒的实测行速率（多轴时按行叠加，每轴 200Hz）
        drops —— 按固件 t_us 间隔推算出的丢帧数
        loss  —— 丢帧占“应收到”的比例（%），用于判断曲线是否可信
        """
        rows = self.stat_rows
        drops = self.stat_drops
        total = rows + drops
        loss = (100.0 * drops / total) if total else 0.0
        return {
            "rate": self.rate_hz,
            "rows": rows,
            "drops": drops,
            "loss": loss,
            "reconnects": self.reconnects,
            "connected": self.connected,
        }

    def stop(self):
        self.stop_flag.set()

    def _shutdown(self):
        try:
            if self.ser and self.ser.is_open:
                try:
                    self._write_raw(b"log off\n")
                    time.sleep(0.1)
                except Exception:  # noqa: BLE001
                    pass
                self.ser.close()
        except Exception:  # noqa: BLE001
            pass
        if self.csv_file:
            self.csv_file.close()
            print("[串口] 已关闭，CSV 已保存:", self.csv_path)
        else:
            print("[串口] 已关闭；没有收到遥测数据，未生成 CSV")


class DemoReader(threading.Thread):
    """无主控预览：生成模拟遥测，不打开任何串口。

    subsystem="arm"（机械臂）→ 输出 0~3 共 4 轴模拟数据；
    subsystem="chassis"（底盘）→ 输出 0~7 共 8 轴模拟数据（4 全向轮 + 2 抬升 + 2 小轮，
    与纯底盘固件 CHASSIS_ONLY=1 的轴号一致），保证主界面八轴总览也能看到 8 台电机。
    """

    def __init__(self, csv_path=None, subsystem="arm"):
        super().__init__(daemon=True)
        self.port_name = "DEMO"
        self.subsystem = subsystem if subsystem in ("arm", "chassis") else "arm"
        self.demo_axis_count = 8 if self.subsystem == "chassis" else 4
        self.baud = 115200
        self.csv_path = csv_path or "demo_preview.csv"
        self.auto_log_on = True
        self.data_queue = deque()
        self.log_queue = deque(maxlen=200)
        self.recent_lines = deque(maxlen=400)
        self.lock = threading.Lock()
        self.capture_lock = threading.Lock()
        self.capture_axis = None
        self.capture_rows = []
        self.job_running = False
        self.job_result = ""
        self.one_turn_active = False
        self.connected = True
        self.error_msg = None
        self._stop_event = threading.Event()
        self.stop_flag = self._stop_event
        self._job_end = 0.0
        self._job_kind = ""
        self._t0 = 0.0
        self.csv_file = None

    def stop(self):
        self._stop_event.set()

    def get_stats(self):
        """预览数据由本机生成，不存在串口丢帧；固定按 200Hz/轴报告。"""
        return {"rate": 200.0, "rows": 0, "drops": 0, "loss": 0.0,
                "reconnects": 0, "connected": True}

    def run(self):
        try:
            self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
            self.csv_file.write(",".join(MULTI_FIELDS) + "\n")
        except Exception:
            self.csv_file = None
        self._t0 = time.monotonic()
        next_t = time.monotonic()
        w = 2.0 * math.pi * 0.05
        try:
            while not self._stop_event.is_set():
                now = time.monotonic()
                if self.job_running and now >= self._job_end:
                    self.job_running = False
                    if not self.job_result:
                        self.job_result = ("多圈测试完成（预览模拟）"
                                           if self._job_kind == "turns"
                                           else "机械臂轨迹完成（预览模拟）")
                t = now - self._t0
                for axis in range(self.demo_axis_count):
                    phase = axis * 0.7
                    pos = 0.08 * math.sin(w * t + phase)
                    vel = 0.08 * w * math.cos(w * t + phase)
                    acc = -0.08 * w * w * math.sin(w * t + phase)
                    # 让J·α回归有可辨识的斜率，同时速度保持在静态采样阈值内。
                    # 底盘 8 轴用不同相位/温度模拟 8 台电机，力矩幅度稍小便于同时看清 8 条曲线。
                    if self.subsystem == "chassis":
                        torque = 0.05 * acc + 0.04 * math.sin(pos * 2.0 + phase)
                        t_mos = 38.0 + axis
                        t_rotor = 42.0 + axis
                        kd = 1.5 if axis in (4, 5) else (1.0 if axis >= 6 else 0.0)
                    else:
                        torque = 0.1 * acc + 0.03 * math.sin(pos * 2.0 + phase)
                        t_mos = 40.0 + axis
                        t_rotor = 45.0 + axis
                        kd = 0.5
                    row = [
                        float(axis), float(int(t * 1e6)), pos, vel, torque,
                        t_mos, t_rotor, 1.0, 1.0, 1.0,
                        pos, vel, 0.0, kd, 0.0,
                    ]
                    with self.lock:
                        self.data_queue.append(row)
                    if self.capture_axis is not None and int(row[0]) == self.capture_axis:
                        with self.capture_lock:
                            self.capture_rows.append(row)
                    if self.csv_file:
                        self.csv_file.write(",".join(str(x) for x in row) + "\n")
                if self.csv_file:
                    self.csv_file.flush()
                next_t += 0.005
                delay = next_t - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_t = time.monotonic()
        finally:
            if self.csv_file:
                try:
                    self.csv_file.close()
                except Exception:
                    pass

    def send_cmd(self, text):
        cmd = (text or "").strip()
        if not cmd:
            return True
        self.push_log(f"[预览] 模拟命令: {cmd}")
        low = cmd.lower()
        if low == "arm status":
            lines = [
                "机械臂: 需要4轴，当前4轴；组状态=IDLE；motion=ON；home_valid=yes",
                "  电机映射: M0/M1=主臂闭链双输入，M2=腕部，M3=夹爪（预览）",
                "  注意: 当前4轴是电机空间目标；双电机闭链IK尚未实现",
            ]
            for a in range(4):
                pos = 0.08 * math.sin(2.0 * math.pi * 0.05 *
                                        (time.monotonic() - self._t0) + a * 0.7)
                lines.append(
                    f"  J{a}: soft=[-2.00,2.00] home=0.00 kp=0.00 kd=0.50 "
                    f"tff=0.000 vmax=0.20 amax=0.40 p_m={pos:.3f} pos={pos:.3f} "
                    f"online=yes enabled=yes zero=yes pmax=12.50 timeout=400 "
                    f"ranges=yes fb_err=1 esc=0x{2+a:02X} mst=0x{4+a:02X}")
            with self.lock:
                self.recent_lines.extend(lines)
            return True
        if low == "job":
            with self.lock:
                self.recent_lines.append(
                    "运动任务: " + ("运行中 (demo)" if self.job_running else "空闲"))
                if not self.job_running and self.job_result:
                    self.recent_lines.append("最近结果: " + self.job_result)
            return True
        if low.startswith("turns"):
            self.job_result = ""
            self._job_kind = "turns"
            self.job_running = True
            self._job_end = time.monotonic() + 1.2
            self.push_log("预览: turns任务已模拟启动，1.2秒后完成")
            return True
        if low.startswith("arm move") or low.startswith("arm pose move") or low.startswith("arm home"):
            self.job_result = ""
            self._job_kind = "arm"
            self.job_running = True
            self._job_end = time.monotonic() + 1.0
            return True
        if low == "all enable":
            return True
        if low == "all disable":
            return True
        return True

    def push_log(self, text):
        with self.lock:
            self.log_queue.append(str(text))

    def pop_logs(self):
        with self.lock:
            logs = list(self.log_queue)
            self.log_queue.clear()
        return logs

    def pop_all(self):
        with self.lock:
            rows = list(self.data_queue)
            self.data_queue.clear()
        return rows

    def get_recent_lines(self):
        with self.lock:
            return list(self.recent_lines)

    def begin_capture(self, axis):
        with self.capture_lock:
            self.capture_axis = int(axis)
            self.capture_rows = []

    def end_capture(self):
        with self.capture_lock:
            rows = list(self.capture_rows)
            self.capture_axis = None
            return rows

    def clear_job_result(self):
        self.job_result = ""


class LivePlot:
    def __init__(self, title, max_points=MAX_POINTS, window_title=None, subsystem="arm"):
        # subsystem="chassis" 时主界面监视底盘 8 台电机(八轴力矩总览 + 8 轴自检/状态摘要);
        # subsystem="arm" 时保持原四轴视图(受力 torque + 重力补偿 t_ff 双线).
        self.subsystem = subsystem if subsystem in ("arm", "chassis") else "arm"
        self.fig, self.ax = plt.subplots(figsize=(15.0, 9.3))
        try:
            self.fig.canvas.manager.set_window_title(
                window_title or "T-0008 达妙电机曲线")
        except Exception:
            pass
        self.fig.suptitle(title, fontsize=15, y=0.995)

        self.max_points = max_points
        self.selected_axis = 0
        self.axis_ids = [0]
        self.fault_events = []
        self._last_fb_err = [0.0] * MAX_AXES
        self.inertia_j = load_inertia_values()
        self.axis_data = {}
        for axis in range(MAX_AXES):
            self.axis_data[axis] = {
                key: deque(maxlen=max_points) for key in PLOT_SERIES
            }
            self.axis_data[axis]["accel"] = deque(maxlen=max_points)
            self.axis_data[axis]["jtorque"] = deque(maxlen=max_points)
        self._bind_axis(0)

        # 所有曲线都建在同一张大图上；切换时只显示当前通道。
        (self.l_pos,) = self.ax.plot([], [], label="pos (rad)", linewidth=1.6)
        (self.l_pdes,) = self.ax.plot([], [], "--", label="p_des", linewidth=1.3)
        (self.l_vel,) = self.ax.plot([], [], label="vel (rad/s)", linewidth=1.6)
        (self.l_vdes,) = self.ax.plot([], [], "--", label="v_des", linewidth=1.3)
        (self.l_tor,) = self.ax.plot([], [], label="torque (N·m)", linewidth=1.6)
        (self.l_tmos,) = self.ax.plot([], [], label="t_mos (°C)", linewidth=1.6)
        (self.l_trotor,) = self.ax.plot([], [], label="t_rotor (°C)", linewidth=1.6)
        (self.l_err,) = self.ax.plot([], [], label="fb_err", drawstyle="steps-post", linewidth=1.6)
        (self.l_kp,) = self.ax.plot([], [], label="kp", linewidth=1.6)
        (self.l_kd,) = self.ax.plot([], [], label="kd", linewidth=1.6)
        (self.l_jtorque,) = self.ax.plot([], [], label="J·α (N·m)", linewidth=1.6)

        # 多轴总览（始终后台更新，不依赖当前单选通道）：
        #   - 机械臂模式：4 轴，每轴两条线：实际受力 torque + 重力补偿指令 t_ff
        #     （固件没有重力模型时 t_ff=0；不能把 t_ff 当成已算出的“所需重力”）；
        #   - 底盘模式：8 槽位对应 4 全向轮 + 2 抬升 + 2 小轮，每槽位一条力矩曲线，
        #     槽位 0..7 在运行时映射到实际轴 0..7 或 4..11（见 _monitor_axes()）。
        self.multi_axis_lines = {}
        self._is_chassis_mode = (self.subsystem == "chassis")
        self._multi_slot_count = (CHASSIS_MONITOR_COUNT if self._is_chassis_mode
                                  else MULTI_AXIS_COUNT)
        self._multi_channel_name = ("底盘八轴力矩" if self._is_chassis_mode
                                    else "四轴重力/受力")
        for slot in range(self._multi_slot_count):
            color = MONITOR_COLORS[slot % len(MONITOR_COLORS)]
            if self._is_chassis_mode:
                label = f"{CHASSIS_MONITOR_NAMES[slot]} 力矩"
            else:
                label = f"轴{slot}受力 torque"
            (lt,) = self.ax.plot([], [], label=label, color=color, linewidth=1.4)
            lf = None
            if not self._is_chassis_mode:
                (lf,) = self.ax.plot([], [], "--", label=f"轴{slot}重力补偿 t_ff",
                                     color=color, linewidth=1.1, alpha=0.85)
            self.multi_axis_lines[slot] = (lt, lf)

        self.ax.set_xlabel("time (s)")
        self.ax.grid(True, alpha=0.35)
        self.ax.tick_params(labelsize=13)

        self.status_text = self.fig.text(0.30, 0.955,
                                         "遥测未开启：在终端输入 log on 开始调试监测（关闭窗口时自动保存）",
                                         fontsize=13, va="top", ha="left")
        # 告警横幅：只在有超标项时显示，位置在状态栏上方。
        self.alarm_text = self.fig.text(0.30, 0.985, "", fontsize=12.5,
                                        color="#b00020", va="top", ha="left")
        self.txt_cur = self.ax.text(0.01, 0.96, "", transform=self.ax.transAxes,
                                    fontsize=13, va="top", ha="left",
                                    bbox=dict(boxstyle="round", facecolor="white",
                                              alpha=0.85, edgecolor="none", pad=2))

        self.channels = {
            "位置": {
                "lines": [(self.l_pos, "pos (rad)"), (self.l_pdes, "p_des")],
                "data": ["pos", "p_des"],
                "ylabel": "位置 (rad)",
            },
            "速度": {
                "lines": [(self.l_vel, "vel (rad/s)"), (self.l_vdes, "v_des")],
                "data": ["vel", "v_des"],
                "ylabel": "速度 (rad/s)",
            },
            "力矩": {
                "lines": [(self.l_tor, "torque (N·m)")],
                "data": ["torque"],
                "ylabel": "力矩 (N·m)",
            },
            "温度": {
                "lines": [(self.l_tmos, "t_mos (°C)"), (self.l_trotor, "t_rotor (°C)")],
                "data": ["t_mos", "t_rotor"],
                "ylabel": "温度 (°C)",
            },
            "错误码": {
                "lines": [(self.l_err, "fb_err")],
                "data": ["fb_err"],
                "ylabel": "错误码",
            },
            "增益": {
                "lines": [(self.l_kp, "kp"), (self.l_kd, "kd")],
                "data": ["kp", "kd"],
                "ylabel": "kp / kd",
            },
            "运动惯量": {
                "lines": [(self.l_jtorque, "J·α (N·m)"),
                          (self.l_tor, "torque (N·m)")],
                "data": ["jtorque", "torque"],
                "ylabel": "运动惯量 J·α / 反馈力矩 (N·m)",
            },
            self._multi_channel_name: {
                "lines": (
                    [(self.multi_axis_lines[slot][0],
                      f"{CHASSIS_MONITOR_NAMES[slot]} 力矩")
                     for slot in range(self._multi_slot_count)]
                    if self._is_chassis_mode else
                    [(self.multi_axis_lines[slot][0], f"轴{slot}受力 torque")
                     for slot in range(MULTI_AXIS_COUNT)] +
                    [(self.multi_axis_lines[slot][1], f"轴{slot}重力补偿 t_ff")
                     for slot in range(MULTI_AXIS_COUNT)]
                ),
                "data": [],
                "ylabel": ("底盘八台电机力矩 (N·m)" if self._is_chassis_mode
                           else "力矩 (N·m)  /  重力补偿 t_ff (N·m)"),
                "multi": True,
            },
            "表盘": {
                "lines": [],
                "data": [],
                "ylabel": "位置",
            },
        }
        self.selected = "位置"
        self.auto_y = True
        self.user_frozen = False
        self.cursor_enabled = True
        self.events = []

        self.fig.subplots_adjust(left=0.31, right=0.98, top=0.74, bottom=0.12)
        self.fig.text(0.03, 0.80, "选择曲线", fontsize=13)
        radio_ax = self.fig.add_axes([0.03, 0.45, 0.18, 0.31])
        self.radio = RadioButtons(radio_ax, list(self.channels.keys()))
        for label in self.radio.labels:
            label.set_fontsize(12)
        self.radio.on_clicked(self._on_select)
        if self._is_chassis_mode:
            # 底盘部分默认显示“底盘八轴力矩”总览，打开就能看到 8 台电机力矩
            self.selected = self._multi_channel_name
            try:
                self.radio.set_active(list(self.channels.keys()).index(self.selected))
            except Exception:  # noqa: BLE001
                pass
            try:
                self._apply_selection()
            except Exception:  # noqa: BLE001
                pass

        self.fig.text(0.03, 0.915,
                      "显示电机（点击切换）" if self._is_chassis_mode else "显示轴（点击切换）",
                      fontsize=12)
        axis_ax = self.fig.add_axes([0.03, 0.84, 0.18, 0.05])
        self.axis_btn = Button(axis_ax, "轴0")
        try:
            self.axis_btn.label.set_fontsize(12.5)
        except Exception:
            pass
        self.axis_btn.on_clicked(self._cycle_axis)

        history_ax = self.fig.add_axes([0.03, 0.38, 0.18, 0.065])
        self.history_btn = Button(history_ax, "历史数据")
        try:
            self.history_btn.label.set_fontsize(12.5)
        except Exception:
            pass
        self.history_btn.on_clicked(self._pick_history)

        # 类钟表位置表盘：12 点方向为 0°，顺时针为正。
        self.dial_ax = self.fig.add_axes(
            [0.31, 0.12, 0.52, 0.52], projection="polar", label="position-dial")
        self.dial_ax.set_visible(False)
        self.dial_ax.set_theta_zero_location("N")
        self.dial_ax.set_theta_direction(-1)
        self.dial_ax.set_ylim(0, 1)
        self.dial_ax.set_yticks([])
        self.dial_ax.set_xticks([math.radians(d) for d in range(0, 360, 30)])
        self.dial_ax.set_xticklabels(
            ["0°" if d == 0 else "90°" if d == 90 else "180°" if d == 180
             else "270°" if d == 270 else "" for d in range(0, 360, 30)])
        self.dial_ax.tick_params(labelsize=11)
        self.dial_ax.grid(True, alpha=0.35)
        self.dial_ax.set_facecolor("white")
        (self.dial_needle,) = self.dial_ax.plot(
            [], [], color="#e53935", linewidth=2.8, solid_capstyle="round", zorder=4)
        self.dial_ax.plot([0], [0], "o", color="black", markersize=4, zorder=5)
        self.dial_ax.set_title("位置表盘（12 点 = 0°，顺时针为正）", fontsize=12)

        # 历史回放转盘动画状态：只在历史窗口里启用，不影响实时监测。
        self._history_rows = []
        self._history_by_axis = {}
        self._history_total_s = 0.0
        self._history_t_s = 0.0
        self._history_pos = 0.0
        self._history_idx = 0
        self._history_playing = False
        self._history_started = False
        self._history_start_monotonic = 0.0

        self._apply_selection()
        self.cursor_v = self.ax.axvline(0.0, color="#444444", linewidth=0.8,
                                        linestyle=":", visible=False)
        self.cursor_h = self.ax.axhline(0.0, color="#444444", linewidth=0.8,
                                        linestyle=":", visible=False)
        self.cursor_text = self.ax.text(
            0.015, 0.88, "", transform=self.ax.transAxes, fontsize=11,
            va="top", ha="left", visible=False,
            bbox=dict(boxstyle="round", facecolor="white", alpha=0.82,
                      edgecolor="none", pad=2))
        self.fig.canvas.mpl_connect("motion_notify_event", self._on_cursor_move)
        self.t0 = None

        # 接收质量快照，由 run_live 每帧从 reader.get_stats() 更新。
        self.hw_stats = {"rate": 0.0, "rows": 0, "drops": 0, "loss": 0.0,
                         "reconnects": 0, "connected": False}
        # 阈值告警：纯本地提示，不自动下发任何停机/失能命令。
        self.alarm_cfg = load_alarm_config()
        self.alarm_sink = None
        self._alarm_cache = None
        self._selfcheck_sent = False
        self._selfcheck_t0 = None
        # 主题/字号：构造末尾统一应用，历史回放窗口也按同一设置显示。
        self.theme = "浅色"
        self.font_scale = 1.0
        self._base_fonts = {"title": 15.0, "status": 13.0, "tick": 13.0,
                            "cur": 13.0, "cursor": 11.0, "radio": 12.0,
                            "btn": 12.5, "dial": 12.0}
        display = _load_display_settings()
        self.apply_display(display.get("theme"), display.get("font_scale"))
        fit_matplotlib_window(self.fig)

    def _bind_axis(self, axis):
        """把当前显示轴的 deque 绑定到 self.t/self.pos/... 旧属性。"""
        self.selected_axis = axis
        for key, dq in self.axis_data[axis].items():
            setattr(self, key, dq)

    def apply_display(self, theme=None, scale=None):
        """切换浅色/深色主题与字号档位，并在当前窗口立即生效。

        只改显示层（背景、文字、网格、按钮/单选配色），不动数据、阈值
        和任何固件命令；设置由 app_settings.json 持久化，下次启动沿用。
        """
        if theme in DISPLAY_THEMES:
            self.theme = theme
        try:
            if scale is not None:
                self.font_scale = max(0.8, min(1.8, float(scale)))
        except (TypeError, ValueError):
            pass
        dark = "深" in self.theme
        bg = "#1e1e1e" if dark else "#ffffff"
        ax_bg = "#242424" if dark else "#ffffff"
        fg = "#e8e8e8" if dark else "#1a1a1a"
        grid_color = "#6f6f6f" if dark else "#b0b0b0"
        box_bg = "#2c2c2c" if dark else "#ffffff"
        s = self.font_scale
        base = self._base_fonts

        self.fig.set_facecolor(bg)
        for ax in self.fig.axes:
            ax.set_facecolor(ax_bg)
            for spine in ax.spines.values():
                spine.set_color(fg)
            ax.tick_params(colors=fg, labelsize=base["tick"] * s)
            ax.xaxis.label.set_color(fg)
            ax.yaxis.label.set_color(fg)
            ax.title.set_color(fg)
            ax.title.set_fontsize(base["dial"] * s)
            ax.grid(True, color=grid_color, alpha=0.45 if dark else 0.35)

        title = getattr(self.fig, "_suptitle", None)
        if title is not None:
            title.set_color(fg)
            title.set_fontsize(base["title"] * s)
        for text in self.fig.texts:
            text.set_color(fg)
        self.status_text.set_fontsize(base["status"] * s)
        alarm_text = getattr(self, "alarm_text", None)
        if alarm_text is not None:
            # 上面统一把 fig.texts 刷成前景色，告警横幅要单独保持红色。
            alarm_text.set_color("#ff8a80" if dark else "#b00020")
            alarm_text.set_fontsize(base["status"] * s)
        self.txt_cur.set_fontsize(base["cur"] * s)
        self.cursor_text.set_fontsize(base["cursor"] * s)
        for text in (self.txt_cur, self.cursor_text):
            patch = text.get_bbox_patch()
            if patch is not None:
                patch.set_facecolor(box_bg)

        for label in getattr(self.radio, "labels", []):
            label.set_color(fg)
            label.set_fontsize(base["radio"] * s)
        mode_radio = getattr(self, "mode_radio", None)
        for label in getattr(mode_radio, "labels", []) if mode_radio else []:
            label.set_color(fg)
            label.set_fontsize(base["radio"] * s)
        buttons = [getattr(self, name, None) for name in
                   ("axis_btn", "history_btn", "ai_settings_btn")]
        buttons += list(getattr(self, "group_buttons", []))
        for btn in buttons:
            if btn is None:
                continue
            btn.color = ax_bg
            btn.hovercolor = "#3a3a3a" if dark else "#e6e6e6"
            try:
                btn.label.set_color(fg)
                btn.label.set_fontsize(base["btn"] * s)
            except Exception:  # noqa: BLE001
                pass

        cmd_box = getattr(self, "cmd_box", None)
        if cmd_box is not None:
            try:
                cmd_box.text_disp.set_color(fg)
                cmd_box.text_disp.set_fontsize(base["status"] * s)
            except Exception:  # noqa: BLE001
                pass
        log_text = getattr(self, "log_text", None)
        if log_text is not None:
            try:
                log_text.set_fontsize(base["status"] * s)
            except Exception:  # noqa: BLE001
                pass
        self.cursor_v.set_color(fg)
        self.cursor_h.set_color(fg)
        try:
            self.fig.canvas.draw_idle()
        except Exception:  # noqa: BLE001
            pass


    def _on_cursor_move(self, event):
        if (not self.cursor_enabled or not self.t or
                event.inaxes is not self.ax or self.selected == "表盘"):
            for artist in (self.cursor_v, self.cursor_h, self.cursor_text):
                artist.set_visible(False)
            return
        x = event.xdata
        if x is None:
            return
        t = list(self.t)
        idx = bisect.bisect_left(t, x)
        if idx >= len(t):
            idx = len(t) - 1
        if idx > 0 and abs(t[idx - 1] - x) < abs(t[idx] - x):
            idx -= 1
        tx = t[idx]
        self.cursor_v.set_xdata([tx, tx])
        self.cursor_v.set_visible(True)
        self.cursor_h.set_ydata([event.ydata, event.ydata])
        self.cursor_h.set_visible(True)
        self.cursor_text.set_text(
            f"t={tx:.3f}s  pos={self.pos[idx]:+.4f}  "
            f"vel={self.vel[idx]:+.4f}  torque={self.torque[idx]:+.4f}")
        self.cursor_text.set_visible(True)
        self.fig.canvas.draw_idle()

    def set_frozen(self, frozen):
        self.user_frozen = bool(frozen)
        ani = getattr(self, "ani", None)
        if ani is not None:
            if self.user_frozen:
                ani.event_source.stop()
            else:
                ani.event_source.start()

    def set_cursor_enabled(self, enabled):
        self.cursor_enabled = bool(enabled)
        if not self.cursor_enabled:
            for artist in (self.cursor_v, self.cursor_h, self.cursor_text):
                artist.set_visible(False)
            self.fig.canvas.draw_idle()

    def set_auto_y(self, enabled):
        self.auto_y = bool(enabled)
        if self.auto_y and self.t:
            self._update_ylim()

    def add_event(self, text):
        t = self.t[-1] if self.t else 0.0
        self.events.append((t, str(text)))
        try:
            self.ax.axvline(t, color="#7b1fa2", linestyle=":", linewidth=0.8,
                            alpha=0.5)
            self.fig.canvas.draw_idle()
        except Exception:
            pass

    def set_inertia_values(self, values):
        """更新每轴J，并重算已采样的J·α。"""
        self.inertia_j = [float(v) for v in values[:MAX_AXES]]
        while len(self.inertia_j) < MAX_AXES:
            self.inertia_j.append(0.0)
        for axis in range(MAX_AXES):
            data = self.axis_data[axis]
            data["jtorque"] = deque(
                (self.inertia_j[axis] * a for a in data["accel"]),
                maxlen=self.max_points)
        self._bind_axis(self.selected_axis)
        if self.t:
            self.redraw()

    def _set_history_axis(self):
        self._history_rows = self._history_by_axis.get(self.selected_axis, [])
        self._history_playing = False
        self._history_started = False
        self._history_idx = 0
        self._history_t_s = 0.0
        if self._history_rows:
            self._history_pos = self._history_rows[0][1]
            self._history_total_s = max(
                0.0, (self._history_rows[-1][0] - self._history_rows[0][0]) / 1e6
            )
        else:
            self._history_pos = 0.0
            self._history_total_s = 0.0

    def _cycle_axis(self, _event=None):
        ids = [a for a in range(MAX_AXES) if self.axis_data[a]["t"]]
        if not ids:
            return
        try:
            pos = ids.index(self.selected_axis)
            axis = ids[(pos + 1) % len(ids)]
        except ValueError:
            axis = ids[0]
        self._bind_axis(axis)
        try:
            self.axis_btn.label.set_text(self._axis_display_name(axis))
        except Exception:  # noqa: BLE001
            pass
        if self._history_by_axis:
            self._set_history_axis()
        self._apply_selection()
        if self.selected == "表盘" and self._history_rows:
            self.start_history_playback()
        self.redraw()

    def _on_select(self, label):
        if label == "表盘" and self._history_rows:
            # 每次切到表盘都从历史起点重新播放；这样用户不用赶在加载时立刻点。
            self.start_history_playback()
        self.selected = label
        self._apply_selection()
        self.fig.canvas.draw_idle()

    def _pick_history(self, _event=None):
        parent = None
        try:
            parent = self.fig.canvas.get_tk_widget().winfo_toplevel()
        except Exception:  # noqa: BLE001
            parent = None
        path = choose_history_csv(parent)
        if path:
            launch_history_window(path)

    def _position_dial(self):
        """把表盘放在当前主图区域内，保持圆形。"""
        p = self.ax.get_position()
        side = min(p.width, p.height)
        x = p.x0 + (p.width - side) / 2.0
        y = p.y0 + (p.height - side) / 2.0
        self.dial_ax.set_position([x, y, side, side])

    def _update_dial(self):
        if self._history_rows and self._history_started:
            pos = self._history_pos
        elif self.t:
            pos = self.pos[-1]
        else:
            self.dial_needle.set_data([], [])
            self.dial_ax.set_title("位置表盘（12 点 = 0°，顺时针为正）\n等待数据...",
                                   fontsize=12)
            return
        deg = math.degrees(pos)
        theta = math.radians(deg % 360.0)
        # r 从 0 到 0.9，角度为相对 12 点方向顺时针的角度。
        self.dial_needle.set_data([theta, theta], [0.0, 0.9])
        title = (
            "位置表盘（12 点 = 0°，顺时针为正）\n"
            f"偏离零点 {deg:+.1f}° / {deg / 360.0:+.2f} 圈"
        )
        if self._history_rows and self._history_started:
            title += (f"\n回放 {self._history_t_s:.1f} / "
                      f"{self._history_total_s:.1f} s")
        self.dial_ax.set_title(title, fontsize=12)

    def set_history_rows(self, rows):
        """保存历史回放的时间轴和位置，按轴分组，供表盘动画使用。"""
        self._history_by_axis = {}
        for row in rows:
            if len(row) < 3:
                continue
            try:
                axis = int(row[0])
                t_us = float(row[1])
                pos = float(row[2])
            except (TypeError, ValueError):
                continue
            if 0 <= axis < MAX_AXES:
                self._history_by_axis.setdefault(axis, []).append((t_us, pos))
        self._set_history_axis()

    def start_history_playback(self):
        if len(self._history_rows) < 2:
            return
        self._history_started = True
        self._history_playing = True
        self._history_idx = 0
        self._history_t_s = 0.0
        self._history_pos = self._history_rows[0][1]
        self._history_start_monotonic = time.monotonic()

    def update_history_playback(self, _frame=None):
        if not self._history_playing or self.selected != "表盘":
            return []
        elapsed = time.monotonic() - self._history_start_monotonic
        if elapsed >= self._history_total_s:
            self._history_t_s = self._history_total_s
            self._history_pos = self._history_rows[-1][1]
            self._history_playing = False
        else:
            target_us = self._history_rows[0][0] + elapsed * 1e6
            while (self._history_idx + 1 < len(self._history_rows) and
                   self._history_rows[self._history_idx + 1][0] <= target_us):
                self._history_idx += 1
            i = self._history_idx
            if i + 1 < len(self._history_rows):
                t0, p0 = self._history_rows[i]
                t1, p1 = self._history_rows[i + 1]
                frac = 0.0 if t1 <= t0 else (target_us - t0) / (t1 - t0)
                frac = max(0.0, min(1.0, frac))
                self._history_pos = p0 + (p1 - p0) * frac
            else:
                self._history_pos = self._history_rows[-1][1]
            self._history_t_s = elapsed
        self._update_dial()
        self.fig.canvas.draw_idle()
        return []

    def _apply_selection(self):
        if self.selected == "表盘":
            self.ax.set_visible(False)
            self.dial_ax.set_visible(True)
            self._position_dial()
            self._update_dial()
            self.fig.canvas.draw_idle()
            return

        self.ax.set_visible(True)
        self.dial_ax.set_visible(False)
        ch = self.channels[self.selected]
        chosen = {line for line, _label in ch["lines"]}
        for cfg in self.channels.values():
            for line, _label in cfg["lines"]:
                line.set_visible(line in chosen)
        self.ax.set_ylabel(ch["ylabel"])
        is_chassis_multi = bool(ch.get("multi")) and self._is_chassis_mode
        legend_size = 9.5 if is_chassis_multi else (11 if ch.get("multi") else 13)
        legend_lines = [line for line, _label in ch["lines"]]
        # 用每条线的实际 label：底盘的槽位标签会随实际轴号(0~7 / 4~11)动态更新
        legend_labels = [line.get_label() for line in legend_lines]
        self.ax.legend(legend_lines, legend_labels,
                       loc="upper right", fontsize=legend_size,
                       ncol=2 if ch.get("multi") else 1)
        self._update_current_text()
        self._update_ylim()

    def _monitor_axes(self):
        """返回多轴总览当前要显示的物理轴号列表(与 multi_axis_lines 的槽位一一对应)。

        机械臂：固定轴 0..3（四轴）。
        底盘：槽位 0..7 = [左前全向, 右前全向, 左后全向, 右后全向, 前抬升, 后抬升, 左后小轮, 右后小轮]；
              如果最近 TEL2 里有 8~11 轴数据 → 混合布局 axis_base=4，返回 [4..11]；
              否则返回 [0..7]（纯底盘固件 CHASSIS_ONLY=1）。
        """
        if not self._is_chassis_mode:
            return list(range(MULTI_AXIS_COUNT))
        # 只认最近 0.5s 内的新鲜数据: 混合布局 4~11 有新鲜数据 → 4~11; 否则 0~7.
        # 避免上次连接残留的 8~11 轴旧数据把纯底盘/混合布局标签认错.
        tmax = 0.0
        for d in self.axis_data.values():
            try:
                tq = d.get("t")
                if tq:
                    tmax = max(tmax, float(tq[-1]))
            except Exception:
                continue

        def fresh(a):
            try:
                tq = self.axis_data[a].get("t")
                return bool(tq and tmax > 0.0 and float(tq[-1]) >= tmax - 0.5)
            except Exception:
                return False

        if any(fresh(a) for a in range(8, 12)):
            return list(range(4, 12))
        return list(range(8))

    def _axis_display_name(self, axis):
        """左侧“显示轴/电机”按钮的显示名：底盘按安装位置命名，机械臂保持 轴N。"""
        if self._is_chassis_mode:
            axes = self._monitor_axes()
            if axis in axes:
                return CHASSIS_MONITOR_NAMES[axes.index(axis)]
            return f"电机{axis}"
        return f"轴{axis}"

    def _sync_multi_labels(self):
        """同步底盘八轴总览的图例标签(实际轴号可能从 0~7 切到 4~11)。"""
        if not self._is_chassis_mode:
            return False
        axes = self._monitor_axes()
        old = getattr(self, "_monitor_axes_cache", None)
        new_lines = []
        for slot, axis in enumerate(axes):
            name = CHASSIS_MONITOR_NAMES[slot]
            label = f"{name} 力矩"
            lt = self.multi_axis_lines[slot][0]
            lt.set_label(label)
            new_lines.append((lt, label))
        self.channels[self._multi_channel_name]["lines"] = new_lines
        self._monitor_axes_cache = tuple(axes)
        return old != tuple(axes)

    def _update_current_text(self):
        if self.selected == "表盘":
            return
        if self.selected == self._multi_channel_name:
            parts = []
            if self._is_chassis_mode:
                # 底盘八轴逐台列出：力矩/在线/使能/故障码/速度/温度，一屏看全 8 台电机
                for slot, axis in enumerate(self._monitor_axes()):
                    data = self.axis_data[axis]
                    if not data["t"]:
                        continue
                    parts.append(
                        f"{CHASSIS_MONITOR_NAMES[slot]}: 力矩 {data['torque'][-1]:+.3f} N·m | "
                        f"{'在线' if data['online'][-1] else '离线'}/"
                        f"{'使能' if data['enabled'][-1] else '失能'}/e{int(data['fb_err'][-1])} | "
                        f"速度 {data['vel'][-1]:+.2f} rad/s | "
                        f"温度 {data['t_mos'][-1]:.0f}/{data['t_rotor'][-1]:.0f}°C"
                    )
                try:
                    self.txt_cur.set_fontsize(10)
                except Exception:  # noqa: BLE001
                    pass
                self.txt_cur.set_text("\n".join(parts) if parts else "等待底盘 8 轴数据...")
                return
            for axis in range(MULTI_AXIS_COUNT):
                data = self.axis_data[axis]
                if not data["t"]:
                    continue
                parts.append(
                    f"轴{axis}: 受力 {data['torque'][-1]:+.3f} N·m | "
                    f"重力补偿 t_ff {data['t_ff'][-1]:+.3f} N·m"
                )
            self.txt_cur.set_text("\n".join(parts) if parts else "等待四轴数据...")
            return
        try:
            self.txt_cur.set_fontsize(13)
        except Exception:  # noqa: BLE001
            pass
        if not self.t:
            self.txt_cur.set_text("等待数据...")
            return
        pos = self.pos[-1]
        vel = self.vel[-1]
        torque = self.torque[-1]
        tmos = self.t_mos[-1]
        trotor = self.t_rotor[-1]
        err = self.fb_err[-1]
        pdes = self.p_des[-1]
        vdes = self.v_des[-1]
        online = self.online[-1]
        enabled = self.enabled[-1]
        if self.selected == "位置":
            self.txt_cur.set_text(f"pos {pos:+.4f}   p_des {pdes:+.4f} rad   误差 {pdes-pos:+.4f}")
        elif self.selected == "速度":
            self.txt_cur.set_text(f"vel {vel:+.4f}   v_des {vdes:+.4f} rad/s")
        elif self.selected == "力矩":
            self.txt_cur.set_text(f"torque {torque:+.4f} N·m")
        elif self.selected == "温度":
            self.txt_cur.set_text(f"MOS {tmos:.0f} / Rotor {trotor:.0f} °C")
        elif self.selected == "增益":
            self.txt_cur.set_text(
                f"kp {self.kp[-1]:.3f}   kd {self.kd[-1]:.3f}   "
                f"t_ff {self.t_ff[-1]:.3f} N·m")
        elif self.selected == "运动惯量":
            J = self.inertia_j[self.selected_axis]
            self.txt_cur.set_text(
                f"J {J:.6f} kg·m²   α {self.accel[-1]:+.3f} rad/s²\n"
                f"J·α {self.jtorque[-1]:+.4f} N·m   "
                f"torque {torque:+.4f} N·m")
        else:
            self.txt_cur.set_text(
                f"fb_err {err:.0f} | online {'Y' if online else 'N'} | "
                f"enabled {'Y' if enabled else 'N'}"
            )

    def _update_ylim(self):
        if not self.auto_y:
            return
        if self.selected == self._multi_channel_name:
            vals = []
            for axis in self._monitor_axes():
                data = self.axis_data[axis]
                if not data["t"]:
                    continue
                vals.extend(list(data["torque"]))
                if not self._is_chassis_mode:
                    vals.extend(list(data["t_ff"]))
        else:
            if not self.t:
                return
            cfg = self.channels[self.selected]
            vals = []
            for key in cfg["data"]:
                vals.extend(list(self.axis_data[self.selected_axis][key]))
        if not vals:
            return
        lo = min(vals)
        hi = max(vals)
        span = hi - lo
        if span < 1e-9:
            pad = max(abs(hi) * 0.02, 0.01)
        else:
            pad = span * 0.08
        self.ax.set_ylim(lo - pad, hi + pad)

    def append_rows(self, rows):
        for row in rows:
            if len(row) != len(MULTI_FIELDS):
                continue
            d = dict(zip(MULTI_FIELDS, row))
            try:
                axis = int(d["axis"])
            except (TypeError, ValueError):
                continue
            if axis < 0 or axis >= MAX_AXES:
                continue
            if self.t0 is None:
                self.t0 = d["t_us"]
            tsec = (d["t_us"] - self.t0) / 1e6
            data = self.axis_data[axis]
            if axis not in self.axis_ids:
                self.axis_ids.append(axis)
                self.axis_ids.sort()
            data["t"].append(tsec)
            for key in PLOT_SERIES[1:]:
                data[key].append(d[key])
            # 角加速度：速度差分 + 一阶低通。J·α由当前J实时算出。
            alpha = 0.0
            if len(data["t"]) >= 2:
                dt = data["t"][-1] - data["t"][-2]
                if 0.0005 <= dt <= 0.2:
                    raw_alpha = (data["vel"][-1] - data["vel"][-2]) / dt
                    prev_alpha = data["accel"][-2] if len(data["accel"]) >= 2 else 0.0
                    alpha = prev_alpha + (raw_alpha - prev_alpha) * (
                        dt / (ALPHA_FILTER_TAU_S + dt))
            data["accel"].append(alpha)
            data["jtorque"].append(self.inertia_j[axis] * alpha)
            if d["fb_err"] >= 5:
                print(f"[警告] 轴{axis} 反馈故障码 fb_err={d['fb_err']:.0f} @ t={tsec:.2f}s")
            code = d["fb_err"]
            if code >= 8.0 and code != self._last_fb_err[axis]:
                self.fault_events.append((tsec, axis, code))
                try:
                    self.ax.axvline(tsec, color="#d62728", linestyle=":",
                                    linewidth=0.9, alpha=0.4)
                except Exception:
                    pass
            self._last_fb_err[axis] = code

    def _check_alarms(self):
        """按阈值检查当前最新值，更新告警横幅；新出现的告警回调 alarm_sink 一次。"""
        cfg = self.alarm_cfg
        items = []
        for axis in self.axis_ids:
            d = self.axis_data[axis]
            if not d["t"]:
                continue
            if d["t_mos"][-1] >= cfg["t_mos"]:
                items.append(f"轴{axis} MOSFET {d['t_mos'][-1]:.0f}°C≥{cfg['t_mos']:.0f}")
            if d["t_rotor"][-1] >= cfg["t_rotor"]:
                items.append(f"轴{axis} 转子 {d['t_rotor'][-1]:.0f}°C≥{cfg['t_rotor']:.0f}")
            code = d["fb_err"][-1]
            if code >= cfg["fb_err"]:
                items.append(f"轴{axis} 故障码 {code:.0f}")
            # 速度模式/底盘速度伺服轴不使用驱动器位置环(p_des=0, kp=0), 持续转动时
            # pos 会一直增大, 用 |p_des-pos| 当跟随误差会误报; 只对机械臂 MIT 位置轴检查.
            if not self._is_chassis_mode:
                ferr = abs(d["p_des"][-1] - d["pos"][-1])
                if d["enabled"][-1] and ferr >= cfg["follow_err"]:
                    items.append(f"轴{axis} 跟随误差 {ferr:.2f}rad≥{cfg['follow_err']:.2f}")
        st = self.hw_stats
        if st.get("rows", 0) >= 2000 and st.get("loss", 0.0) >= cfg["loss"]:
            items.append(f"丢包 {st['loss']:.1f}%≥{cfg['loss']:.0f}%")
        if not st.get("connected", False):
            items.append("串口已断开")

        text = ("⚠ " + " | ".join(items)) if items else ""
        if text != self._alarm_cache:
            self._alarm_cache = text
            try:
                self.alarm_text.set_text(text)
            except Exception:  # noqa: BLE001
                pass
            if items and self.alarm_sink is not None:
                try:
                    self.alarm_sink(text)
                except Exception:  # noqa: BLE001
                    pass

    def selfcheck(self):
        """首帧数据后跑一次环境自检，返回一行结论；返回 None 表示还没到时机。"""
        if self._selfcheck_sent:
            return None
        axes = [a for a in self.axis_ids if self.axis_data[a]["t"]]
        if not axes:
            return None
        if self._selfcheck_t0 is None:
            self._selfcheck_t0 = time.monotonic()
            return None
        # 等 2.5 秒，让在线状态/错误码稳定后再报结论。
        if time.monotonic() - self._selfcheck_t0 < 2.5:
            return None
        self._selfcheck_sent = True
        online = [a for a in axes if self.axis_data[a]["online"][-1]]
        errs = [(a, self.axis_data[a]["fb_err"][-1]) for a in axes
                if self.axis_data[a]["fb_err"][-1] >= self.alarm_cfg["fb_err"]]
        st = self.hw_stats
        parts = [f"[自检] 轴{min(axes)}~{max(axes)} 共{len(axes)}个，在线{len(online)}个"]
        offline = [a for a in axes if a not in online]
        if offline:
            parts.append("离线: " + ",".join(str(a) for a in offline))
        if errs:
            parts.append("故障码: " + ",".join(f"轴{a}=e{int(c)}" for a, c in errs))
        parts.append(f"速率 {st.get('rate', 0.0):.0f}Hz")
        parts.append(f"丢包 {st.get('loss', 0.0):.1f}%")
        if st.get("reconnects"):
            parts.append(f"重连 {int(st['reconnects'])} 次")
        return " | ".join(parts)

    def redraw(self):
        # 多轴总览(底盘 8 轴 / 机械臂 4 轴)只要收到任一轴数据就要刷新;
        # 如果当前显示轴(默认轴0)还没数据(例如混合布局底盘轴是 4~11)，自动绑到第一条有数据的轴。
        available = [a for a in self.axis_ids if self.axis_data[a]["t"]]
        if not available:
            return
        if not self.t:
            first_axis = available[0]
            self._bind_axis(first_axis)
            try:
                self.axis_btn.label.set_text(self._axis_display_name(first_axis))
            except Exception:  # noqa: BLE001
                pass
        t = list(self.t)
        self.l_pos.set_data(t, list(self.pos))
        self.l_pdes.set_data(t, list(self.p_des))
        self.l_vel.set_data(t, list(self.vel))
        self.l_vdes.set_data(t, list(self.v_des))
        self.l_tor.set_data(t, list(self.torque))
        self.l_tmos.set_data(t, list(self.t_mos))
        self.l_trotor.set_data(t, list(self.t_rotor))
        self.l_err.set_data(t, list(self.fb_err))
        self.l_kp.set_data(t, list(self.kp))
        self.l_kd.set_data(t, list(self.kd))
        self.l_jtorque.set_data(t, list(self.jtorque))

        # 多轴总览始终更新，不依赖当前选择的单轴通道：
        #   机械臂 4 轴(力矩 + t_ff)；底盘 8 轴(4 全向轮 + 2 抬升 + 2 小轮，只画力矩)。
        axes_changed = self._sync_multi_labels()
        monitor_axes = self._monitor_axes()
        for slot, axis in enumerate(monitor_axes):
            data = self.axis_data[axis]
            ta = list(data["t"])
            lt, lf = self.multi_axis_lines[slot]
            lt.set_data(ta, list(data["torque"]))
            if lf is not None:
                lf.set_data(ta, list(data["t_ff"]))
        if (self._is_chassis_mode and axes_changed and
                self.selected == self._multi_channel_name):
            # 轴布局(0~7 ↔ 4~11)随首批 TEL2 数据变化时，同步刷新图例/坐标文本
            try:
                self._apply_selection()
            except Exception:  # noqa: BLE001
                pass

        pos = self.pos[-1]
        vel = self.vel[-1]
        torque = self.torque[-1]
        tmos = self.t_mos[-1]
        trotor = self.t_rotor[-1]
        err = self.fb_err[-1]
        pdes = self.p_des[-1]
        vdes = self.v_des[-1]
        online = self.online[-1]
        enabled = self.enabled[-1]

        axis_parts = []
        if self._is_chassis_mode:
            # 底盘按安装位置命名：左前全向轮:在/使/e0 | ...，一行显示 8 台电机状态
            for slot, axis in enumerate(monitor_axes):
                data = self.axis_data[axis]
                if not data["t"]:
                    continue
                axis_parts.append(
                    f"{CHASSIS_MONITOR_NAMES[slot]}:{'在' if data['online'][-1] else '离'}/"
                    f"{'使' if data['enabled'][-1] else '失'}/e{int(data['fb_err'][-1])}"
                )
        else:
            for axis in range(MAX_AXES):
                data = self.axis_data[axis]
                if not data["t"]:
                    continue
                axis_parts.append(
                    f"轴{axis}:{'在' if data['online'][-1] else '离'}/"
                    f"{'使' if data['enabled'][-1] else '失'}/"
                    f"e{int(data['fb_err'][-1])}"
                )
        axis_prefix = "底盘8台电机: " if self._is_chassis_mode else "多轴: "
        axis_summary = axis_prefix + (" | ".join(axis_parts) if axis_parts else "等待数据")
        force_parts = []
        for slot, axis in enumerate(monitor_axes):
            data = self.axis_data[axis]
            if not data["t"]:
                continue
            if self._is_chassis_mode:
                force_parts.append(
                    f"{CHASSIS_MONITOR_NAMES[slot]} {data['torque'][-1]:+.2f}"
                )
            else:
                force_parts.append(
                    f"轴{axis} 受{data['torque'][-1]:+.2f} "
                    f"补{data['t_ff'][-1]:+.2f}"
                )
        if force_parts:
            if self._is_chassis_mode:
                # 8 台分两行：前 4 个(全向轮)一行，后 4 个(抬升+小轮)一行
                force_summary = "底盘8台电机力矩: " + " | ".join(force_parts[:4])
                if len(force_parts) > 4:
                    force_summary += "\n                " + " | ".join(force_parts[4:8])
            else:
                force_summary = "四轴受力/补偿: " + " | ".join(force_parts[:2])
                if len(force_parts) > 2:
                    force_summary += "\n              " + " | ".join(force_parts[2:])
        else:
            force_summary = (("底盘8台电机力矩: " if self._is_chassis_mode
                              else "四轴受力/补偿: ") + "等待数据")
        cur_axis_label = (f"当前电机 {self._axis_display_name(self.selected_axis)}"
                          if self._is_chassis_mode else f"当前轴{self.selected_axis}")
        status_text = (
            f"{axis_summary}\n"
            f"{force_summary}\n"
            f"{cur_axis_label} | 在线 {'YES' if online else 'NO'} | "
            f"使能 {'YES' if enabled else 'NO'} | fb_err {err:.0f} | "
            f"温度 {tmos:.0f}/{trotor:.0f}°C | "
            f"kp {self.kp[-1]:.2f} kd {self.kd[-1]:.2f} tff {self.t_ff[-1]:.2f}\n"
            f"位置 {pos:+.4f} | 目标 {pdes:+.4f} | 误差 {pdes-pos:+.4f}\n"
            f"速度 {vel:+.4f} | 目标 {vdes:+.4f} | 力矩 {torque:+.4f} N·m\n"
            f"接收 {self.hw_stats.get('rate', 0.0):.0f}Hz | "
            f"丢包 {self.hw_stats.get('loss', 0.0):.1f}%"
            f"（{int(self.hw_stats.get('drops', 0))}帧） | "
            f"重连 {int(self.hw_stats.get('reconnects', 0))}"
        )
        if getattr(self, "_last_status_text", None) != status_text:
            self._last_status_text = status_text
            self.status_text.set_text(status_text)
        self._update_current_text()
        self._update_dial()
        self._update_ylim()
        self.ax.set_xlim(max(0.0, t[0]), max(t[-1], t[0] + 0.1))
        self._check_alarms()


def _stdin_cmd_loop(reader):
    """在启动程序的同一个终端里读取用户输入的命令行，发送给固件。

    运行在独立的后台线程中，只在实时模式下启动；绘图窗口关闭 /
    reader.stop_flag 置位后，本函数在下一次 input() 返回时自行退出。
    """
    while not reader.stop_flag.is_set():
        try:
            line = sys.stdin.readline()
        except Exception:  # noqa: BLE001
            return
        if line == "":
            # stdin 被关闭（例如终端被关闭/EOF），避免空转占用 CPU
            return
        if reader.stop_flag.is_set():
            return
        reader.send_cmd(line)


def choose_subsystem_gui():
    """启动时的部分选择：机械臂 / 底盘。返回 'arm'、'chassis' 或 None（取消）。"""
    if tk is None:
        return "arm"
    result = {"part": None}
    try:
        root = tk.Tk()
    except Exception:
        return "arm"
    root.title("T-0008 调试工具 - 选择部分")
    root.resizable(False, False)
    root.configure(bg="#f5f5f5")
    w, h = 640, 380
    try:
        screenw = root.winfo_screenwidth()
        screenh = root.winfo_screenheight()
        x = max(0, (screenw - w) // 2)
        y = max(0, (screenh - h) // 2 - 30)
        root.geometry(f"{w}x{h}+{x}+{y}")
    except Exception:
        root.geometry(f"{w}x{h}")
    tk.Label(root, text="T-0008 调试工具", font=("Microsoft YaHei UI", 18, "bold"),
             bg="#f5f5f5").pack(pady=(22, 4))
    tk.Label(root, text="请选择要打开的部分（键盘 1 / 2 也可选择，Esc 取消）",
             font=("Microsoft YaHei UI", 11), bg="#f5f5f5", fg="#555555").pack()
    row = tk.Frame(root, bg="#f5f5f5")
    row.pack(expand=True, fill="x", padx=26)

    def pick(part):
        result["part"] = part
        try:
            root.destroy()
        except Exception:
            pass

    cards = [
        ("arm", "机械臂", "四轴 MIT 机械臂\n实时曲线 · 单圈测试 · 惯量 · 机械臂调试窗口", "#1565c0"),
        ("chassis", "底盘", "全向轮 · 抬升示教 · 后置台阶小轮\n底盘总览 · 一键上台阶流程", "#2e7d32"),
    ]
    for part, title, desc, color in cards:
        card = tk.Frame(row, bg="white", highlightbackground="#cccccc", highlightthickness=1)
        card.pack(side="left", expand=True, fill="both", padx=10, pady=10)
        tk.Label(card, text=title, font=("Microsoft YaHei UI", 22, "bold"), bg="white",
                 fg=color).pack(pady=(24, 6))
        tk.Label(card, text=desc, font=("Microsoft YaHei UI", 11), bg="white",
                 fg="#444444", justify="center").pack(padx=12)
        tk.Button(card, text=f"进入{title}", font=("Microsoft YaHei UI", 13, "bold"),
                  fg="white", bg=color, activebackground=color, activeforeground="white",
                  width=14, height=2, command=lambda p=part: pick(p)).pack(pady=(20, 22))
    root.protocol("WM_DELETE_WINDOW", lambda: pick(None))
    root.bind("<Escape>", lambda _e: pick(None))
    root.bind("1", lambda _e: pick("arm"))
    root.bind("2", lambda _e: pick("chassis"))
    root.mainloop()
    return result["part"]


def run_live(port, baud, csv_path, gui_mode=False, demo=False, default_axis=0,
             subsystem="arm"):
    if subsystem not in ("arm", "chassis"):
        subsystem = "arm"
    sub_title = "机械臂" if subsystem == "arm" else "底盘"
    if demo:
        reader = DemoReader(csv_path, subsystem=subsystem)
        print(f"预览模式: 不连接主控（{sub_title}）；模拟遥测，命令只做模拟。")
    else:
        reader = SerialReader(port, baud, csv_path, auto_log_on=gui_mode)
    reader.start()

    if gui_mode:
        print("提示: GUI 模式；连接后会自动发送 log on；也可在曲线窗口底部输入固件命令。")
    else:
        print("提示: 默认不开启遥测；调试时在本终端输入 log on 开始，"
              "结束时输入 log off 或直接关闭窗口（CSV 会保留）。")
        print("提示: 曲线窗口打开期间，可直接在本终端输入固件命令并回车发送，"
              "例如 enable / spin 0.2 / pos 0.5 / safespin 等。")
        print("提示: 曲线窗口还提供“历史数据”按钮，可直接选择 CSV 用线图回放；"
              "终端窗口请保持打开，只关闭曲线窗口即可退出。")

    if not gui_mode:
        cmd_thread = threading.Thread(target=_stdin_cmd_loop, args=(reader,), daemon=True)
        cmd_thread.start()

    user_closed = False
    cmd_history = []
    ai_results = queue.Queue()
    try:
        while not user_closed:
            plot = LivePlot(f"T-0008 {sub_title}调试监测 (CSV: {csv_path})",
                            subsystem=subsystem)
            plot.subsystem = subsystem
            try:
                if 0 <= int(default_axis) < MAX_AXES:
                    plot._bind_axis(int(default_axis))
                    plot.axis_btn.label.set_text(plot._axis_display_name(int(default_axis)))
            except Exception:
                pass
            if demo:
                plot.fig.suptitle(f"T-0008 {sub_title} · 预览模式（模拟数据）",
                                  fontsize=15, y=0.995)

            if gui_mode:
                # 给底部命令区和日志区留出空间。
                plot.status_text.set_text(
                    "正在自动开启遥测，等待数据...（关闭窗口时自动保存）")
                # GUI 模式保留命令框所需的下方空间。
                plot.fig.set_size_inches(15.0, 9.3, forward=True)
                plot.fig.subplots_adjust(bottom=0.36)
                cmd_ax = plot.fig.add_axes([0.31, 0.06, 0.55, 0.05])
                cmd_box = TextBox(cmd_ax, "输入", initial="")
                try:
                    cmd_box.text_disp.set_fontsize(13)
                except Exception:
                    pass
                plot.cmd_box = cmd_box
                last_cmd_key = [0.0]

                def on_cmd_text_change(_text):
                    last_cmd_key[0] = time.monotonic()

                try:
                    cmd_box.on_text_change(on_cmd_text_change)
                except Exception:  # noqa: BLE001
                    pass
                plot.log_text = plot.fig.text(
                    0.31, 0.135, "", fontsize=12, va="bottom", ha="left")

                # 发送目标：串口 / OpenAI 兼容 API 中转站 / 本机 DSH。
                plot.fig.text(0.03, 0.292, "发送到", fontsize=12)
                mode_ax = plot.fig.add_axes([0.03, 0.095, 0.18, 0.17])
                plot.send_mode = "串口"
                mode_radio = RadioButtons(mode_ax, ["串口", "API 中转站", "本机 DSH"])
                for label in mode_radio.labels:
                    label.set_fontsize(12)
                plot.mode_radio = mode_radio

                def on_mode(label, plot=plot, reader=reader):
                    plot.send_mode = label
                    reader.push_log(f"发送目标已切换: {label}")

                mode_radio.on_clicked(on_mode)

                ai_btn_ax = plot.fig.add_axes([0.03, 0.31, 0.18, 0.055])
                ai_btn = Button(ai_btn_ax, "API 设置")
                try:
                    ai_btn.label.set_fontsize(12.5)
                except Exception:
                    pass
                plot.ai_settings_btn = ai_btn

                def on_ai_settings(_event, plot=plot, reader=reader):
                    try:
                        parent = plot.fig.canvas.get_tk_widget().winfo_toplevel()
                        ai_bridge.open_settings(parent)
                    except Exception as exc:  # noqa: BLE001
                        reader.push_log(f"[AI设置] {exc}")

                ai_btn.on_clicked(on_ai_settings)

                def on_inertia_settings(_event, plot=plot, reader=reader):
                    try:
                        parent = plot.fig.canvas.get_tk_widget().winfo_toplevel()
                        values = ask_inertia_values(parent, plot.inertia_j,
                                                    plot.selected_axis)
                    except Exception as exc:  # noqa: BLE001
                        reader.push_log(f"[惯量设置] {exc}")
                        return
                    if values is None:
                        return
                    try:
                        plot.set_inertia_values(values)
                        save_inertia_values(values)
                        reader.push_log(
                            "[惯量] J已保存: "
                            + ", ".join(f"轴{i}={v:.6f}" for i, v in enumerate(values)
                                        if v > 0.0))
                    except Exception as exc:  # noqa: BLE001
                        reader.push_log(f"[惯量设置失败] {exc}")

                def on_submit(text, reader=reader, box=cmd_box, plot=plot):
                    if not text.strip():
                        return
                    mode = getattr(plot, "send_mode", "串口")
                    if mode == "串口":
                        reader.send_cmd(text)
                        cmd_history.append(text)
                        plot.add_event(text)
                    elif mode == "API 中转站":
                        reader.push_log("正在请求 API 中转站...")

                        def worker(prompt=text):
                            try:
                                reply = ai_bridge.ask_deepseek(prompt)
                            except Exception as exc:  # noqa: BLE001
                                reply = f"[AI错误] {exc}"
                            ai_results.put((prompt, reply))

                        threading.Thread(target=worker, daemon=True).start()
                    else:
                        try:
                            parent = plot.fig.canvas.get_tk_widget().winfo_toplevel()
                            msg = ai_bridge.send_to_dsh(text, parent=parent)
                            reader.push_log(msg)
                        except Exception as exc:  # noqa: BLE001
                            reader.push_log(f"[DSH发送失败] {exc}")
                    box.set_val("")

                cmd_box.on_submit(on_submit)

                # 多电机总控快捷按钮：只发串口命令，不绕过固件的使能/急停校验。
                if subsystem == "chassis":
                    group_buttons = [
                        ("底盘窗口", "__chassis__"),
                        ("底盘停止", "chassis stop"),
                        ("底盘失能", "chassis disable"),
                        ("急停", "estop"),
                        ("工具", "__tools__"),
                    ]
                else:
                    group_buttons = [
                        ("全部使能", "all enable"),
                        ("全部失能", "all disable"),
                        ("全部停止", "all stop"),
                        ("急停", "estop"),
                        ("惯量设置", "__inertia__"),
                        ("单圈测试", "__one_turn__"),
                        ("机械臂", "__arm__"),
                        ("工具", "__tools__"),
                    ]
                plot.group_buttons = []
                btn_step = 0.074 if len(group_buttons) > 8 else 0.083
                btn_w = 0.068 if len(group_buttons) > 8 else 0.075
                for idx, (label, command) in enumerate(group_buttons):
                    btn_ax = plot.fig.add_axes([0.31 + idx * btn_step, 0.012, btn_w, 0.038])
                    btn = Button(btn_ax, label)
                    try:
                        btn.label.set_fontsize(11.5 if len(group_buttons) <= 8 else 10.5)
                    except Exception:  # noqa: BLE001
                        pass
                    if command == "__one_turn__":
                        btn.on_clicked(
                            lambda _event, reader=reader, plot=plot:
                            start_builtin_one_turn(reader, plot))
                    elif command == "__inertia__":
                        btn.on_clicked(on_inertia_settings)
                    elif command == "__arm__":
                        btn.on_clicked(
                            lambda _event, reader=reader, plot=plot:
                            open_arm_debug(plot, reader))
                    elif command == "__chassis__":
                        btn.on_clicked(
                            lambda _event, reader=reader, plot=plot:
                            open_chassis(plot, reader))
                    elif command == "__tools__":
                        btn.on_clicked(
                            lambda _event, reader=reader, plot=plot,
                            cmd_history=cmd_history, csv_path=csv_path:
                            open_tools(plot, reader, cmd_history, csv_path))
                    else:
                        def on_group(_event, command=command, reader=reader):
                            if command == "all enable":
                                if messagebox is not None:
                                    try:
                                        if not messagebox.askyesno(
                                                "全部使能",
                                                "确认全部电机使能？\n"
                                                "请确认机械臂周围安全、急停可用。",
                                                parent=plot.fig.canvas.get_tk_widget().winfo_toplevel()):
                                            return
                                    except Exception:
                                        pass
                            reader.send_cmd(command)
                        btn.on_clicked(on_group)
                    plot.group_buttons.append(btn)

                # 命令框、发送方式、底部按钮是在窗口构造之后才加的，
                # 这里按当前主题/字号再刷一次，避免深色时这些控件仍是白底黑字。
                try:
                    plot.apply_display(plot.theme, plot.font_scale)
                except Exception:  # noqa: BLE001
                    pass
                fit_matplotlib_window(plot.fig)
                if subsystem == "chassis":
                    # 底盘部分：曲线窗口留在后台负责连接/CSV/日志，自动弹出底盘窗口。
                    try:
                        plot.fig.canvas.get_tk_widget().after(
                            500, lambda p=plot, r=reader: open_chassis(p, r))
                    except Exception:
                        pass

            def update(_frame):
                try:
                    plot.hw_stats = reader.get_stats()
                    if plot.alarm_sink is None:
                        def on_alarm(text, reader=reader, plot=plot):
                            reader.push_log(text)
                            # 首次告警弹一次窗；之后只走横幅+日志，避免刷屏。
                            if getattr(plot, "_alarm_popup_done", False):
                                return
                            plot._alarm_popup_done = True
                            if messagebox is None:
                                return
                            try:
                                root = plot.fig.canvas.get_tk_widget().winfo_toplevel()
                                root.after(10, lambda: messagebox.showwarning(
                                    "阈值告警", text + "\n\n（仅提示，未发送任何停机命令）",
                                    parent=root))
                            except Exception:  # noqa: BLE001
                                pass
                        plot.alarm_sink = on_alarm
                    msg = plot.selfcheck()
                    if msg:
                        reader.push_log(msg)
                    title_size = plot._base_fonts["title"] * plot.font_scale
                    title_color = plot.status_text.get_color()
                    if reader.error_msg:
                        plot.fig.suptitle(
                            f"[连接异常] {reader.error_msg}（自动重试中...）",
                            color=title_color, fontsize=title_size)
                        plot._conn_error = True
                    elif getattr(plot, "_conn_error", False):
                        # 重连成功后把标题恢复，避免一直停在“连接异常”。
                        plot.fig.suptitle(
                            "T-0008 预览模式（模拟数据）" if demo
                            else f"T-0008 调试监测 (CSV: {csv_path})",
                            color=title_color, fontsize=title_size)
                        plot._conn_error = False
                    rows = reader.pop_all()
                    if rows:
                        plot.append_rows(rows)
                        plot.redraw()
                    if subsystem != "chassis":
                        try:
                            write_pose_feed(plot)
                        except Exception:  # noqa: BLE001
                            pass
                    if gui_mode:
                        logs = reader.pop_logs()
                        while True:
                            try:
                                prompt, reply = ai_results.get_nowait()
                            except queue.Empty:
                                break
                            try:
                                parent = plot.fig.canvas.get_tk_widget().winfo_toplevel()
                                ai_bridge.show_response(parent, prompt, reply)
                                first_line = reply.strip().splitlines()[0] if reply.strip() else ""
                                reader.push_log(
                                    "[AI] 回复已显示在独立窗口"
                                    + (f"：{first_line[:80]}" if first_line else ""))
                                reader.push_log(f"[AI] 已保存: {ai_bridge.LAST_RESPONSE_PATH}")
                            except Exception as exc:  # noqa: BLE001
                                reader.push_log(f"[AI回复窗口] {exc}")
                        if logs and getattr(plot, "log_text", None) is not None:
                            plot.log_text.set_text("\n".join(logs[-4:]))
                            plot.fig.canvas.draw_idle()
                except Exception:  # noqa: BLE001
                    # 单帧刷新出错不应该让整个监视器退出；打印到终端并继续运行。
                    print("[监视器] 曲线刷新异常（窗口保持打开）:")
                    traceback.print_exc()
                return []

            # 底盘八轴 + 弹出底盘窗口时主图重绘更重，刷新间隔放宽到 300ms 降负载；
            # 机械臂仍保持 200ms。
            ani = animation.FuncAnimation(
                plot.fig, update, interval=(300 if subsystem == "chassis" else 200),
                cache_frame_data=False)
            # 保存引用，避免 FuncAnimation 被提前回收。
            plot.ani = ani

            def on_close(_evt):
                nonlocal user_closed
                user_closed = True
                reader.stop()

            plot.fig.canvas.mpl_connect("close_event", on_close)

            if gui_mode:
                root_window = plot.fig.canvas.get_tk_widget().winfo_toplevel()

                paused_by_input = [False]

                def watch_input():
                    if user_closed:
                        return
                    try:
                        capturing = bool(getattr(cmd_box, "capturekeystrokes", False))
                        # TextBox 在 Enter 后仍可能保持capturekeystrokes=True；
                        # 只在“正在打字”的短窗口内暂停，空闲后恢复曲线刷新。
                        active_typing = (capturing and
                                         time.monotonic() - last_cmd_key[0] < 0.6)
                        if active_typing or plot.user_frozen:
                            if not paused_by_input[0]:
                                ani.event_source.stop()
                                paused_by_input[0] = True
                        else:
                            # 只在确实由本watcher暂停过时启动一次；反复start会重置
                            # TimerBase定时器，严重时导致曲线永远不刷新。
                            if paused_by_input[0]:
                                ani.event_source.start()
                                paused_by_input[0] = False
                    except Exception:  # noqa: BLE001
                        pass
                    try:
                        root_window.after(100, watch_input)
                    except Exception:  # noqa: BLE001
                        pass

                root_window.after(100, watch_input)

            try:
                plt.show(block=True)
            except KeyboardInterrupt:
                user_closed = True
                break
            if user_closed:
                break
            # 正常情况下 plt.show 不会返回；如果窗口被非正常情况下销毁，
            # 保留串口/遥测线程并自动重开，只有用户关闭窗口才真正退出。
            print("[提示] 曲线窗口意外关闭，正在自动重开；"
                  "如需退出请手动关闭窗口。")
            plt.close(plot.fig)
    finally:
        reader.stop()
        reader.join(timeout=2)
        print("[提示] 绘图窗口已关闭，终端命令输入已停止（如仍卡在 input，请按一次回车退出）。")


def run_csv_replay(csv_path):
    plot = LivePlot(f"T-0008 回放: {os.path.basename(csv_path)}",
                    max_points=MAX_HISTORY_POINTS,
                    window_title=f"T-0008 历史回放 - {os.path.basename(csv_path)}")
    rows = load_csv_rows(csv_path, max_points=MAX_HISTORY_POINTS)
    plot.append_rows(rows)
    plot.set_history_rows(rows)
    plot.redraw()
    ani = animation.FuncAnimation(
        plot.fig, plot.update_history_playback, interval=50, cache_frame_data=False)
    plot.ani = ani
    print(f"历史回放: {csv_path}，显示 {len(rows)} 个点；"
          "选择左侧“表盘”后按 CSV 时间轴播放动画")
    plt.show()


def run_compare(path1, path2, axis=0):
    """两个CSV同图对比：位置和力矩两个子图。"""
    try:
        rows1 = load_csv_rows(path1, max_points=MAX_HISTORY_POINTS)
        rows2 = load_csv_rows(path2, max_points=MAX_HISTORY_POINTS)
    except Exception as exc:  # noqa: BLE001
        print(f"读取CSV失败: {exc}")
        return

    def extract(rows):
        out = [r for r in rows if int(r[0]) == int(axis)]
        if not out:
            return [], []
        t0 = out[0][1]
        return [(r[1] - t0) / 1e6 for r in out], out

    t1, r1 = extract(rows1)
    t2, r2 = extract(rows2)
    if not t1 and not t2:
        print(f"两个CSV都没有轴{axis}的数据")
        return
    fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
    if t1:
        axes[0].plot(t1, [r[2] for r in r1], label=os.path.basename(path1))
        axes[1].plot(t1, [r[4] for r in r1], label=os.path.basename(path1))
    if t2:
        axes[0].plot(t2, [r[2] for r in r2], label=os.path.basename(path2))
        axes[1].plot(t2, [r[4] for r in r2], label=os.path.basename(path2))
    axes[0].set_ylabel("位置 (rad)")
    axes[1].set_ylabel("力矩 (N·m)")
    axes[1].set_xlabel("time (s)")
    axes[0].grid(True, alpha=0.35)
    axes[1].grid(True, alpha=0.35)
    axes[0].legend()
    fig.suptitle(f"CSV对比 - 轴{axis}", fontsize=14)
    fig.tight_layout()
    plt.show(block=True)


def main():
    ap = argparse.ArgumentParser(description="T-0008 达妙电机 200Hz 遥测曲线显示工具")
    ap.add_argument("--port", default=None, help="串口名，如 COM5；不指定则自动搜索")
    ap.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    ap.add_argument("--out", default=None, help="记录保存的 CSV 路径，默认按时间戳命名")
    ap.add_argument("--csv", default=None, help="只回放已有 CSV 文件画图，不连接串口")
    ap.add_argument("--history", action="store_true",
                    help="弹出历史 CSV 选择框并回放，不连接串口")
    ap.add_argument("--gui", action="store_true",
                    help="无终端 GUI 模式：命令输入和日志显示在曲线窗口内")
    ap.add_argument("--demo", action="store_true",
                    help="无主控预览：使用4轴模拟遥测，不打开串口")
    ap.add_argument("--part", choices=["arm", "chassis"], default=None,
                    help="直接指定调试部分（arm=机械臂，chassis=底盘）；不指定时在GUI启动时弹窗选择")
    ap.add_argument("--compare", nargs=2, default=None,
                    help="两个CSV同图对比")
    ap.add_argument("--compare-axis", type=int, default=0,
                    help="对比哪个轴，默认0")
    args = ap.parse_args()

    if args.compare:
        run_compare(args.compare[0], args.compare[1], args.compare_axis)
        return

    if args.history:
        csv_path = choose_history_csv(None)
        if not csv_path:
            return
        run_csv_replay(csv_path)
        return

    if args.csv:
        if not os.path.exists(args.csv):
            print(f"文件不存在: {args.csv}")
            sys.exit(1)
        run_csv_replay(args.csv)
        return

    settings = {}
    try:
        from app_tools import load_app_settings
        settings = load_app_settings()
    except Exception:
        pass

    # 选择调试部分：机械臂 / 底盘。GUI 实时模式启动时弹窗选择；命令行/终端模式默认机械臂。
    part = args.part
    if part is None:
        if args.gui:
            part = choose_subsystem_gui()
            if not part:
                print("已取消启动。")
                return
        else:
            part = "arm"

    demo = args.demo
    configured_port = str(settings.get("port", "")).strip()
    port = args.port or None
    if not port and not demo and configured_port:
        try:
            if any(p.device == configured_port
                   for p in serial.tools.list_ports.comports()):
                port = configured_port
        except Exception:
            pass
    port = port or find_serial_port()
    if not demo and not port and args.gui and args.port is None:
        port = choose_serial_port_gui()
    if port == "__demo__":
        demo = True
        port = "DEMO"
    if not port and not demo:
        msg = ("未能确定串口。请连接控制板后重启监测；"
               "如果仍有多个串口，请在启动脚本里把 PORT 改成设备管理器中的 COM 号，"
               "或用命令行 --port COMx 指定；想无主控预览可运行 --demo。")
        if args.gui and tk is not None and messagebox is not None:
            try:
                root = tk.Tk()
                root.withdraw()
                messagebox.showerror("串口未选择", msg)
                root.destroy()
            except Exception:  # noqa: BLE001
                print(msg)
        else:
            print(msg)
        sys.exit(1)

    csv_path = args.out or datetime.datetime.now().strftime("telemetry_%Y%m%d_%H%M%S.csv")
    out_dir = str(settings.get("out_dir", "")).strip()
    if not args.out and out_dir:
        try:
            os.makedirs(out_dir, exist_ok=True)
            csv_path = os.path.join(out_dir, csv_path)
        except Exception:
            pass
    try:
        default_axis = int(settings.get("default_axis", 0))
    except Exception:
        default_axis = 0
    if part == "chassis" and not (4 <= default_axis <= 11):
        default_axis = 4
    if part == "arm" and not (0 <= default_axis <= 3):
        default_axis = 0
    print(f"[{ '机械臂' if part == 'arm' else '底盘' }] {'预览模式' if demo else '串口'}: "
          f"{port} @ {args.baud}，CSV: {csv_path}")
    if demo:
        print("提示: 预览模式不连接主控；曲线/预检/按钮用于查看功能，不会驱动真实电机。")
    else:
        print("提示: 默认不开启遥测；调试时先在终端输入 log on，记录会写入 CSV。")
        print("提示: 阶跃测试做法 -> 曲线窗口打开期间直接在本终端输入固件命令，"
              "依次执行 log on、enable，然后 pos <目标弧度> (或 spin <目标速度>) 作为阶跃输入；"
              "p_des/v_des 曲线的跳变时刻即阶跃起点，对比 pos/vel 曲线即为阶跃响应。")
    run_live(port, args.baud, csv_path, gui_mode=args.gui, demo=demo,
             default_axis=default_axis, subsystem=part)


if __name__ == "__main__":
    main()

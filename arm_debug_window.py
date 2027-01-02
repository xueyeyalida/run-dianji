#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""机械臂台架调试窗口：状态/预检、小步点动、重力采样、基座同步、故障、示教、J估计。"""
from __future__ import annotations

import datetime
import json
import math
import os
import re
import subprocess
import sys
import threading
import time

import tkinter as tk
from tkinter import ttk, messagebox

from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

ARM_AXES = 4
TRAJ_MAX_S = 120.0
TRAJ_MAX_POINTS = 6000
TRAJ_INTERVAL_MS = 20
FAULT_NAMES = {
    0: "失能",
    1: "使能",
    8: "过压",
    9: "欠压",
    10: "过流",
    11: "MOS过温",
    12: "电机线圈过温",
    13: "通讯丢失",
    14: "过载",
}


def decode_fb_err(code):
    code = int(code)
    return FAULT_NAMES.get(code, f"未知错误码{code}")


def parse_arm_status(lines):
    """解析固件 arm status 输出；找不到返回None。"""
    header_re = re.compile(
        r"机械臂: 需要(\d+)轴，当前(\d+)轴；组状态=([^；]+)；"
        r"motion=(ON|OFF)；home_valid=(yes|no)")
    full_re = re.compile(
        r"J(\d+): soft=\[([-+]?[\d.]+),([-+]?[\d.]+)\] home=([-+]?[\d.]+) "
        r"kp=([-+]?[\d.]+) kd=([-+]?[\d.]+) tff=([-+]?[\d.]+) "
        r"vmax=([-+]?[\d.]+) amax=([-+]?[\d.]+) p_m=([-+]?[\d.]+) "
        r"pos=([-+]?[\d.]+) online=(yes|no) enabled=(yes|no) "
        r"zero=(yes|no) pmax=([-+]?[\d.]+) timeout=(\d+) "
        r"ranges=(yes|no) fb_err=(\d+) "
        r"esc=0x([0-9A-Fa-f]+) mst=0x([0-9A-Fa-f]+)")
    old_re = re.compile(
        r"J(\d+): soft=\[([-+]?[\d.]+),([-+]?[\d.]+)\] home=([-+]?[\d.]+) "
        r"kp=([-+]?[\d.]+) kd=([-+]?[\d.]+) tff=([-+]?[\d.]+) "
        r"vmax=([-+]?[\d.]+) amax=([-+]?[\d.]+) p_m=([-+]?[\d.]+) "
        r"pos=([-+]?[\d.]+) online=(yes|no) enabled=(yes|no) "
        r"zero=(yes|no) pmax=([-+]?[\d.]+) timeout=(\d+)")
    for idx in range(len(lines) - 1, -1, -1):
        if not lines[idx].startswith("机械臂:"):
            continue
        hm = header_re.search(lines[idx])
        if not hm:
            continue
        axes = {}
        for line in lines[idx + 1:]:
            if line.startswith("机械臂:"):
                break
            m = full_re.search(line)
            old = False
            if not m:
                m = old_re.search(line)
                old = True
            if not m:
                continue
            g = m.groups()
            axis = int(g[0])
            axes[axis] = {
                "soft_min": float(g[1]), "soft_max": float(g[2]),
                "home": float(g[3]), "kp": float(g[4]), "kd": float(g[5]),
                "tff": float(g[6]), "vmax": float(g[7]), "amax": float(g[8]),
                "p_m": float(g[9]), "pos": float(g[10]),
                "online": g[11] == "yes", "enabled": g[12] == "yes",
                "zero": g[13] == "yes", "pmax": float(g[14]),
                "timeout": int(g[15]),
                "ranges": None if old else (g[16] == "yes"),
                "fb_err": None if old else int(g[17]),
                "esc": None if old else int(g[18], 16),
                "mst": None if old else int(g[19], 16),
            }
        if len(axes) >= ARM_AXES:
            return {
                "need_axes": int(hm.group(1)), "current_axes": int(hm.group(2)),
                "group_state": hm.group(3), "motion": hm.group(4) == "ON",
                "home_valid": hm.group(5) == "yes", "axes": axes,
            }
    return None


def _save_inertia(values):
    values = [float(v) for v in values[:8]]
    with open(os.path.join(os.getcwd(), "inertia_config.json"), "w", encoding="utf-8") as f:
        json.dump({"unit": "kg*m^2", "axis": "J", "J": values}, f,
                  ensure_ascii=False, indent=2)


class ArmDebugWindow:
    def __init__(self, parent, plot, reader):
        self.parent = parent
        self.plot = plot
        self.reader = reader
        self.arm_status = None
        self.ready = False
        self.closed = False
        self.playback_running = False
        self.playback_stop = False
        self._thread_note = None
        self.preview = getattr(reader, "port_name", "") == "DEMO"
        self.step = tk.DoubleVar(value=0.02)
        self.est_j = tk.DoubleVar(value=0.0)
        self.traj_rows = []
        self.traj_path = ""
        self.traj_rec_on = False
        self.traj_rec = []
        self.traj_rec_t0 = 0.0
        self.traj_playing = False
        self.traj_stop = False
        self.traj_prog = None
        self.traj_dirty = False
        self.traj_files = []

        self.top = tk.Toplevel(parent)
        self.top.title("机械臂调试 - T-0008")
        self.top.geometry("1100x1000")
        self.top.minsize(1000, 920)
        self.top.resizable(True, True)
        self.top.option_add("*Font", "{Microsoft YaHei UI} 13")
        self.font = ("Microsoft YaHei UI", 13)
        self.font_b = ("Microsoft YaHei UI", 13, "bold")
        self.mono = ("Consolas", 11)
        try:
            ttk.Style(self.top).configure("TNotebook.Tab",
                                          font=("Microsoft YaHei UI", 12))
        except Exception:
            pass
        self._build()
        self.top.protocol("WM_DELETE_WINDOW", self.close)
        self.top.after(100, self.refresh_status)
        self.top.after(150, self.traj_refresh)
        self.top.after(1000, self.periodic)

    # ---------- UI ----------
    def _build(self):
        top = self.top
        self.preflight_label = tk.Label(
            top, text="等待 arm status ...", font=("Microsoft YaHei UI", 14),
            justify="left", anchor="w", fg="#333333")
        self.preflight_label.pack(fill="x", padx=12, pady=(10, 4))

        nb = ttk.Notebook(top)
        nb.pack(fill="both", expand=True, padx=10, pady=6)
        self.nb = nb

        # --- 状态/点动 ---
        tab = ttk.Frame(nb)
        nb.add(tab, text="状态 / 小步点动")
        self.status_text = tk.Text(tab, height=8, font=self.mono, state="disabled")
        self.status_text.pack(fill="x", padx=8, pady=(8, 4))
        tk.Label(tab, text="小步点动（正向/负向都需先通过预检；每步自动读取当前4轴位置）",
                 font=self.font).pack(anchor="w", padx=8, pady=(8, 2))
        step_row = tk.Frame(tab)
        step_row.pack(anchor="w", padx=8)
        tk.Label(step_row, text="步长 rad:", font=self.font).pack(side="left")
        for v in (0.02, 0.05):
            tk.Radiobutton(step_row, text=f"{v:.2f}", variable=self.step,
                           value=v, font=self.font).pack(side="left", padx=6)

        grid = tk.Frame(tab)
        grid.pack(fill="x", padx=8, pady=8)
        for axis in range(ARM_AXES):
            tk.Label(grid, text=f"轴{axis}", font=self.font, width=5).grid(
                row=axis, column=0, padx=4, pady=3)
            tk.Button(grid, text="-", width=6, font=self.font,
                      command=lambda a=axis: self.jog(a, -1)).grid(
                row=axis, column=1, padx=4, pady=3)
            tk.Button(grid, text="+", width=6, font=self.font,
                      command=lambda a=axis: self.jog(a, 1)).grid(
                row=axis, column=2, padx=4, pady=3)
        action_row = tk.Frame(tab)
        action_row.pack(anchor="w", padx=8, pady=(2, 8))
        tk.Button(action_row, text="保持当前位置", font=self.font,
                  command=self.hold_current).pack(side="left", padx=4)
        tk.Button(action_row, text="回Home", font=self.font,
                  command=self.go_home).pack(side="left", padx=4)
        tk.Button(action_row, text="全部使能", font=self.font,
                  command=self.enable_all).pack(side="left", padx=4)
        tk.Button(action_row, text="全部失能", font=self.font,
                  command=lambda: self.reader.send_cmd("all disable")).pack(
            side="left", padx=4)
        tk.Button(action_row, text="刷新状态", font=self.font,
                  command=self.request_status).pack(side="left", padx=4)

        # --- 重力/基座/故障 ---
        tab2 = ttk.Frame(nb)
        nb.add(tab2, text="重力采样 / 基座同步 / 故障")
        row = tk.Frame(tab2)
        row.pack(fill="x", padx=8, pady=8)
        tk.Button(row, text="静态重力保持力矩采样", font=self.font,
                  command=self.capture_gravity).pack(side="left")
        self.gravity_label = tk.Label(row, text="未采样", font=self.font)
        self.gravity_label.pack(side="left", padx=12)
        tk.Label(tab2, text="基座 M0/M1 同步与负载", font=self.font).pack(
            anchor="w", padx=8, pady=(8, 2))
        self.base_label = tk.Label(tab2, text="等待数据", font=self.mono,
                                   justify="left", anchor="w")
        self.base_label.pack(fill="x", padx=8)
        tk.Label(tab2, text="故障事件（fb_err >= 8）", font=self.font).pack(
            anchor="w", padx=8, pady=(12, 2))
        self.fault_text = tk.Text(tab2, height=8, font=self.mono, state="disabled")
        self.fault_text.pack(fill="both", expand=True, padx=8, pady=4)

        # --- 示教/J ---
        tab3 = ttk.Frame(nb)
        nb.add(tab3, text="姿态示教 / J估计")
        tk.Label(tab3, text="姿态示教：使用固件 arm pose 槽0~7；这是离散点示教，不是连续轨迹。",
                 font=self.font, wraplength=1000, justify="left").pack(
            anchor="w", padx=8, pady=(10, 4))
        row3 = tk.Frame(tab3)
        row3.pack(anchor="w", padx=8, pady=6)
        tk.Label(row3, text="姿态ID:", font=self.font).pack(side="left")
        self.pose_id = tk.StringVar(value="0")
        tk.Spinbox(row3, from_=0, to=7, textvariable=self.pose_id,
                   width=5, font=self.font).pack(side="left", padx=6)
        tk.Button(row3, text="保存当前姿态", font=self.font,
                  command=self.save_pose).pack(side="left", padx=4)
        tk.Button(row3, text="移动到该姿态", font=self.font,
                  command=self.move_pose).pack(side="left", padx=4)
        row3b = tk.Frame(tab3)
        row3b.pack(anchor="w", padx=8, pady=6)
        tk.Label(row3b, text="回放:", font=self.font).pack(side="left")
        self.pose_from = tk.StringVar(value="0")
        self.pose_to = tk.StringVar(value="3")
        tk.Spinbox(row3b, from_=0, to=7, textvariable=self.pose_from,
                   width=4, font=self.font).pack(side="left", padx=4)
        tk.Label(row3b, text="→", font=self.font).pack(side="left")
        tk.Spinbox(row3b, from_=0, to=7, textvariable=self.pose_to,
                   width=4, font=self.font).pack(side="left", padx=4)
        tk.Button(row3b, text="顺序回放", font=self.font,
                  command=self.play_poses).pack(side="left", padx=6)
        tk.Button(row3b, text="停止回放", font=self.font,
                  command=self.stop_playback).pack(side="left", padx=4)

        tk.Label(tab3, text="单轴表观J估计（仅空载/水平轴/低摩擦时参考；不是R1整臂J(q)）",
                 font=self.font, wraplength=1000, justify="left").pack(
            anchor="w", padx=8, pady=(18, 4))
        row4 = tk.Frame(tab3)
        row4.pack(anchor="w", padx=8, pady=6)
        tk.Button(row4, text="估计当前轴 J", font=self.font,
                  command=self.estimate_j).pack(side="left")
        tk.Label(row4, text="估计值:", font=self.font).pack(side="left", padx=(14, 4))
        tk.Label(row4, textvariable=self.est_j, font=self.mono).pack(side="left")
        tk.Button(row4, text="应用到当前轴", font=self.font,
                  command=self.apply_j).pack(side="left", padx=8)

        # --- 连续轨迹 ---
        tab4 = ttk.Frame(nb)
        nb.add(tab4, text="连续轨迹（录制/回放）")
        tk.Label(tab4, text="录制按 50Hz 采样 M0~M3 的 p_m（最长 120 s）；回放把轨迹按段长切成航点，"
                 "逐段下发固件 arm move（quintic 插值），段时长按固件 vmax/amax 自动拉长，"
                 "所以录制时动作越快，回放越会被限速拉伸。",
                 font=self.font, wraplength=1000, justify="left").pack(
            anchor="w", padx=8, pady=(8, 4))
        trow = tk.Frame(tab4)
        trow.pack(fill="x", padx=8, pady=4)
        tk.Button(trow, text="开始录制", font=self.font,
                  command=self.traj_record_start).pack(side="left")
        tk.Button(trow, text="停止并保存", font=self.font,
                  command=self.traj_record_stop).pack(side="left", padx=4)
        tk.Button(trow, text="放弃本次", font=self.font,
                  command=self.traj_record_discard).pack(side="left", padx=4)
        self.traj_rec_label = tk.Label(trow, text="未录制", font=self.mono)
        self.traj_rec_label.pack(side="left", padx=10)

        lrow = tk.Frame(tab4)
        lrow.pack(fill="x", padx=8, pady=4)
        tk.Button(lrow, text="刷新列表", font=self.font,
                  command=self.traj_refresh).pack(side="left")
        tk.Button(lrow, text="加载选中", font=self.font,
                  command=self.traj_load_selected).pack(side="left", padx=4)
        tk.Button(lrow, text="删除选中", font=self.font,
                  command=self.traj_delete_selected).pack(side="left", padx=4)
        self.traj_list = tk.Listbox(lrow, height=3, font=self.mono)
        self.traj_list.pack(side="left", fill="x", expand=True, padx=8)

        rrow = tk.Frame(tab4)
        rrow.pack(fill="x", padx=8, pady=4)
        tk.Label(rrow, text="倍率:", font=self.font).pack(side="left")
        self.traj_speed = tk.DoubleVar(value=1.0)
        for v in (0.5, 1.0, 2.0):
            tk.Radiobutton(rrow, text=f"{v:g}x", variable=self.traj_speed,
                           value=v, font=self.font).pack(side="left", padx=4)
        tk.Label(rrow, text="段长ms:", font=self.font).pack(side="left", padx=(12, 4))
        self.traj_seg = tk.StringVar(value="250")
        tk.Spinbox(rrow, from_=200, to=2000, increment=50, width=6,
                   textvariable=self.traj_seg, font=self.font).pack(side="left")
        tk.Button(rrow, text="开始回放", font=self.font,
                  command=self.traj_play_start).pack(side="left", padx=(12, 4))
        tk.Button(rrow, text="停止回放", font=self.font,
                  command=self.traj_play_stop).pack(side="left", padx=4)

        self.traj_fig = Figure(figsize=(9.2, 2.6), dpi=100)
        self.traj_ax = self.traj_fig.add_subplot(111)
        self.traj_canvas = FigureCanvasTkAgg(self.traj_fig, master=tab4)
        self.traj_canvas.get_tk_widget().pack(fill="both", expand=True,
                                              padx=8, pady=(4, 8))
        self.traj_draw()

        # 3D 模型（原在工具窗口，已移到机械臂窗口）
        tab5 = ttk.Frame(nb)
        nb.add(tab5, text="3D 模型")
        self.tab_3d = tab5
        tk.Label(tab5, text="机械臂 3D 模型（三串臂装配）", font=self.font_b,
                 anchor="w").pack(fill="x", padx=10, pady=(12, 4))
        tk.Label(tab5, text=("3D 骨架示意：三段示意骨架 + 电机角度；\n"
                             "3D 真实模型（三串臂装配）：读 arm_model_mesh.npz 实体网格，可跟随实机角度；\n"
                             "3D 真实模型（OpenGL 流畅）：独立进程 pyqtgraph/OpenGL 渲染，需额外安装依赖。"),
                 font=self.font, fg="#555555", anchor="w", justify="left").pack(
            fill="x", padx=10, pady=(0, 8))
        btn_row = tk.Frame(tab5)
        btn_row.pack(fill="x", padx=10, pady=4)
        tk.Button(btn_row, text="3D骨架示意", font=self.font_b, width=18, height=2,
                  command=self.open_skeleton).pack(side="left", padx=4)
        tk.Button(btn_row, text="3D真实模型（三串臂装配）", font=self.font_b, width=24,
                  height=2, command=self.open_model).pack(side="left", padx=4)
        tk.Button(btn_row, text="3D真实模型（OpenGL 流畅）", font=self.font_b, width=24,
                  height=2, command=self.open_model_gl).pack(side="left", padx=4)
        tk.Label(tab5, text=("骨架臂长可在「工具 → 设置」里改（默认 393/198/200/100 mm，"
                             "来自三串臂装配 STEP 实测）。"),
                 font=self.font, fg="#555555", anchor="w").pack(fill="x", padx=10, pady=8)

        self.skeleton = None
        self.model = None
        self._gl_proc = None

        self.note = tk.StringVar(value="")
        tk.Label(top, textvariable=self.note, font=self.font,
                 fg="#b00020", anchor="w", justify="left").pack(
            fill="x", padx=12, pady=(4, 8))

    # ---------- status ----------
    def request_status(self):
        if self.closed:
            return
        if self.reader.connected:
            self.reader.send_cmd("arm status")

    def refresh_status(self):
        if self.closed:
            return
        self.request_status()
        self.top.after(220, self.parse_status)

    def periodic(self):
        if self.closed:
            return
        if self._thread_note:
            self.note.set(self._thread_note)
            self._thread_note = None
        if self.traj_dirty:
            self.traj_dirty = False
            self.traj_draw(self.traj_prog)
        self.refresh_status()
        self.refresh_live()
        self.top.after(1000, self.periodic)

    def parse_status(self):
        if self.closed:
            return
        lines = self.reader.get_recent_lines()
        st = parse_arm_status(lines)
        prefix = "[预览/模拟] " if self.preview else ""
        if st is None:
            self.preflight_label.configure(
                text=prefix + "等待 arm status（需要新版固件，且4轴在线）", fg="#b00020")
            return
        self.arm_status = st
        reasons = []
        if st["current_axes"] != ARM_AXES:
            reasons.append(f"当前轴数={st['current_axes']}，需要4轴")
        if not st["motion"]:
            reasons.append("arm motion准入未打开")
        for a in range(ARM_AXES):
            ax = st["axes"].get(a)
            if ax is None:
                reasons.append(f"J{a}缺失")
                continue
            if not ax["online"]:
                reasons.append(f"J{a}离线")
            if ax["ranges"] is not True:
                reasons.append(f"J{a}量程未确认")
            if not ax["enabled"]:
                reasons.append(f"J{a}失能")
            if not ax["zero"]:
                reasons.append(f"J{a}零位未自检")
            if ax["fb_err"] != 1:
                reasons.append(f"J{a}{decode_fb_err(ax['fb_err'])}")
            if not (100 <= ax["timeout"] <= 5000):
                reasons.append(f"J{a}TIMEOUT={ax['timeout']}")
            if ax["pmax"] + 1e-6 < max(abs(ax["soft_min"]),
                                       abs(ax["soft_max"])) + 0.05:
                reasons.append(f"J{a}PMAX不足")
        self.ready = not reasons
        if self.ready:
            self.preflight_label.configure(
                text=prefix + f"预检 PASS | 4轴在线/使能/量程/零位/ID使能 | "
                     f"motion=ON | home_valid={'yes' if st['home_valid'] else 'no'}",
                fg="#1b5e20")
        else:
            self.preflight_label.configure(
                text=prefix + "预检 FAIL | " + "；".join(reasons[:6]) +
                     (" ..." if len(reasons) > 6 else ""),
                fg="#b00020")

        rows = ["轴 online ranges enab zero fb_err            pmax timeout p_m      torque   esc/mst"]
        for a in range(ARM_AXES):
            ax = st["axes"].get(a)
            if not ax:
                rows.append(f"{a}  未配置")
                continue
            d = self.plot.axis_data.get(a, {})
            torque = d.get("torque", [])
            tq = torque[-1] if torque else float("nan")
            err_txt = (decode_fb_err(ax["fb_err"])
                       if ax["fb_err"] is not None else "?")
            ids = (f"0x{ax['esc']:02X}/0x{ax['mst']:02X}"
                   if ax["esc"] is not None and ax["mst"] is not None else "?")
            rows.append(
                f"{a}  {'Y' if ax['online'] else 'N':>5} "
                f"{'Y' if ax['ranges'] else ('?' if ax['ranges'] is None else 'N'):>5} "
                f"{'Y' if ax['enabled'] else 'N':>4} "
                f"{'Y' if ax['zero'] else 'N':>4} "
                f"{str(ax['fb_err']) if ax['fb_err'] is not None else '?':>5}"
                f"({err_txt:<8}) "
                f"{ax['pmax']:>6.2f} {ax['timeout']:>7d} "
                f"{ax['p_m']:>+8.3f} {tq:>+8.3f} {ids}")
        self._set_text(self.status_text, "\n".join(rows))

    def refresh_live(self):
        if self.closed:
            return
        d0 = self.plot.axis_data.get(0, {})
        d1 = self.plot.axis_data.get(1, {})
        if d0.get("t") and d1.get("t"):
            p0 = d0["pos"][-1]
            p1 = d1["pos"][-1]
            v0 = d0["vel"][-1]
            v1 = d1["vel"][-1]
            t0 = d0["torque"][-1]
            t1 = d1["torque"][-1]
            self.base_label.configure(
                text=f"pos M0={p0:+.4f}  M1={p1:+.4f}  Δ={p0-p1:+.4f} rad\n"
                     f"vel  M0={v0:+.4f}  M1={v1:+.4f}  Δ={v0-v1:+.4f} rad/s\n"
                     f"torque M0={t0:+.4f}  M1={t1:+.4f}  sum={t0+t1:+.4f} N·m")
        else:
            self.base_label.configure(text="等待M0/M1数据")
        # 故障事件
        lines = []
        for t, a, code in self.plot.fault_events[-20:]:
            lines.append(f"t={t:6.2f}s  轴{a}  fb_err={int(code)}  {decode_fb_err(code)}")
        self._set_text(self.fault_text, "\n".join(lines) if lines else "无")

    @staticmethod
    def _set_text(widget, text):
        widget.configure(state="normal")
        widget.delete("1.0", tk.END)
        widget.insert("1.0", text)
        widget.configure(state="disabled")

    # ---------- motion ----------
    def _current_targets(self):
        vals = []
        for a in range(ARM_AXES):
            d = self.plot.axis_data.get(a, {})
            if not d.get("t"):
                self.note.set(f"轴{a}没有遥测数据")
                return None
            vals.append(float(d["pos"][-1]))
        return vals

    def jog(self, axis, direction):
        if not self.ready:
            self.note.set("预检未通过，拒绝点动")
            return
        cur = self._current_targets()
        if cur is None:
            return
        step = float(self.step.get())
        target = list(cur)
        target[axis] += direction * step
        ax = self.arm_status["axes"].get(axis) if self.arm_status else None
        if ax is None:
            self.note.set("缺少arm status，拒绝点动")
            return
        if target[axis] < ax["soft_min"] or target[axis] > ax["soft_max"]:
            self.note.set(f"轴{axis}目标超出软限位 [{ax['soft_min']},{ax['soft_max']}]")
            return
        duration = 800 if step <= 0.02 else 1200
        self.reader.send_cmd(
            "arm move " + " ".join(f"{v:.5f}" for v in target) + f" {duration}")
        self.note.set(f"点动轴{axis} {'+' if direction > 0 else '-'}{step:.2f} rad，"
                      f"{duration}ms")

    def hold_current(self):
        if not self.ready:
            self.note.set("预检未通过，拒绝保持")
            return
        cur = self._current_targets()
        if cur is None:
            return
        self.reader.send_cmd("arm hold " + " ".join(f"{v:.5f}" for v in cur))
        self.note.set("已发送保持当前位置")

    def enable_all(self):
        if not self.preview:
            try:
                if not messagebox.askyesno(
                        "全部使能",
                        "确认全部电机使能？\n请确认机械臂周围安全、急停可用。",
                        parent=self.top):
                    return
            except Exception:
                pass
        self.reader.send_cmd("all enable")

    def go_home(self):
        if not self.ready:
            self.note.set("预检未通过，拒绝回Home")
            return
        if not self.arm_status or not self.arm_status["home_valid"]:
            self.note.set("home_valid=no，先执行 arm sethome")
            return
        try:
            if not messagebox.askyesno("回Home", "确认执行回Home？", parent=self.top):
                return
        except Exception:
            pass
        self.reader.send_cmd("arm home 2000")
        self.note.set("已发送回Home")

    # ---------- gravity / base ----------
    def capture_gravity(self):
        if not self.ready:
            self.note.set("预检未通过，拒绝采样")
            return
        samples = []
        for a in range(ARM_AXES):
            d = self.plot.axis_data.get(a, {})
            n = min(100, len(d.get("t", [])))
            if n < 50:
                self.note.set(f"轴{a}数据不足，无法采样")
                return
            vals = list(d["vel"])[-n:]
            if max(abs(v) for v in vals) > 0.03:
                self.note.set(f"轴{a}仍在运动，静止后采样")
                return
            pos = sum(list(d["pos"])[-n:]) / n
            tq = sum(list(d["torque"])[-n:]) / n
            samples.append({"axis": a, "pos": pos, "torque": tq})
        path = os.path.join(os.getcwd(), "gravity_samples.json")
        try:
            data = []
            if os.path.exists(path):
                with open(path, "r", encoding="utf-8") as f:
                    data = json.load(f)
            if not isinstance(data, list):
                data = []
        except Exception:
            data = []
        rec = {"time": datetime.datetime.now().isoformat(timespec="seconds"),
               "samples": samples, "note": "static holding torque; axis0..3"}
        data.append(rec)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        self.gravity_label.configure(
            text=f"已采样 {len(data)} 次；本次 " +
                 " | ".join(f"轴{s['axis']}:{s['torque']:+.3f}N·m" for s in samples))
        self.note.set("重力样本已保存 gravity_samples.json（未写入t_ff）")

    # ---------- teach / j ----------
    def _pose_id(self, var, name):
        try:
            v = int(var.get())
        except ValueError:
            self.note.set(f"{name}必须是整数")
            return None
        if v < 0 or v > 7:
            self.note.set(f"{name}必须在0~7")
            return None
        return v

    def save_pose(self):
        pid = self._pose_id(self.pose_id, "姿态ID")
        if pid is None:
            return
        self.reader.send_cmd(f"arm pose save {pid}")
        self.note.set(f"发送 arm pose save {pid}")

    def move_pose(self):
        if not self.ready:
            self.note.set("预检未通过，拒绝姿态移动")
            return
        pid = self._pose_id(self.pose_id, "姿态ID")
        if pid is None:
            return
        self.reader.send_cmd(f"arm pose move {pid}")
        self.note.set(f"发送 arm pose move {pid}（自动时长）")

    def play_poses(self):
        if not self.ready:
            self.note.set("预检未通过，拒绝回放")
            return
        if self.playback_running:
            self.note.set("回放已在进行")
            return
        if not self.preview:
            try:
                if not messagebox.askyesno(
                        "姿态回放",
                        "确认按顺序回放姿态槽？\n请确认机械臂周围安全。",
                        parent=self.top):
                    return
            except Exception:
                pass
        a = self._pose_id(self.pose_from, "起始姿态")
        b = self._pose_id(self.pose_to, "结束姿态")
        if a is None or b is None or b < a:
            if a is not None and b is not None:
                self.note.set("结束姿态必须>=起始姿态")
            return
        self.playback_running = True
        self.playback_stop = False

        def worker():
            try:
                for pid in range(a, b + 1):
                    if self.playback_stop or self.closed:
                        break
                    self.reader.clear_job_result()
                    self.reader.send_cmd(f"arm pose move {pid}")
                    started = False
                    deadline = time.monotonic() + 2.5
                    next_job = time.monotonic() + 0.4
                    while time.monotonic() < deadline:
                        if time.monotonic() >= next_job:
                            self.reader.send_cmd("job")
                            next_job = time.monotonic() + 0.3
                        if self.reader.job_running:
                            started = True
                        elif started:
                            break
                        time.sleep(0.1)
                    if not started:
                        raise RuntimeError(f"姿态{pid}未启动（未保存/参数拒绝）")
                    while self.reader.job_running:
                        if self.playback_stop or self.closed:
                            raise RuntimeError("回放被停止/窗口关闭")
                        time.sleep(0.1)
                    if self.reader.job_result and "完成" not in self.reader.job_result:
                        raise RuntimeError(f"姿态{pid}: {self.reader.job_result}")
                    time.sleep(0.2)
            except Exception as exc:  # noqa: BLE001
                self._thread_note = f"回放中止: {exc}"
            finally:
                self.playback_running = False

        threading.Thread(target=worker, daemon=True, name="arm-pose-play").start()
        self.note.set(f"开始回放姿态 {a}→{b}，每段自动时长")

    def stop_playback(self):
        self.playback_stop = True
        self.reader.send_cmd("all stop")
        self.note.set("已请求停止回放（all stop）")

    def estimate_j(self):
        axis = self.plot.selected_axis
        d = self.plot.axis_data.get(axis, {})
        n = min(400, len(d.get("t", [])))
        if n < 50:
            self.note.set("样本不足（<50）")
            return
        alphas = list(d["accel"])[-n:]
        torques = list(d["torque"])[-n:]
        mean_a = sum(alphas) / n
        mean_t = sum(torques) / n
        var = sum((x - mean_a) ** 2 for x in alphas)
        cov = sum((x - mean_a) * (y - mean_t) for x, y in zip(alphas, torques))
        if var < 1e-7:
            self.note.set("加速变化太小，无法估计J")
            return
        j = cov / var
        if not math.isfinite(j) or j <= 0:
            self.note.set(f"表观J={j:+.5f}，结果无效/模型不符")
            return
        self.est_j.set(float(j))
        self.note.set(f"轴{axis} 表观J≈{j:.6f} kg·m²（空载/水平参考，非整臂J(q)）")

    def apply_j(self):
        axis = self.plot.selected_axis
        try:
            j = float(self.est_j.get())
        except ValueError:
            self.note.set("没有有效J")
            return
        if j <= 0:
            self.note.set("J必须>0")
            return
        values = list(self.plot.inertia_j)
        while len(values) < 8:
            values.append(0.0)
        values[axis] = j
        self.plot.set_inertia_values(values)
        try:
            _save_inertia(values)
        except Exception as exc:  # noqa: BLE001
            self.note.set(f"J应用但保存失败: {exc}")
            return
        self.note.set(f"轴{axis} J={j:.6f} 已应用并保存")

    # ---------- 连续轨迹 ----------
    def _traj_dir(self):
        d = os.path.join(os.getcwd(), "traces")
        try:
            os.makedirs(d, exist_ok=True)
        except Exception as exc:  # noqa: BLE001
            self.note.set(f"创建轨迹目录失败: {exc}")
        return d

    def traj_record_start(self):
        if self.traj_rec_on:
            self.note.set("已在录制")
            return
        self.traj_rec = []
        self.traj_rec_t0 = time.monotonic()
        self.traj_rec_on = True
        self.traj_rec_label.configure(text="录制中 00.0 s | 0 点")
        self.note.set("开始录制（50Hz 采样 M0~M3 的 p_m）")
        self.top.after(TRAJ_INTERVAL_MS, self.traj_record_tick)

    def traj_record_tick(self):
        if not self.traj_rec_on or self.closed:
            return
        now = time.monotonic()
        t = now - self.traj_rec_t0
        row = [t]
        for a in range(ARM_AXES):
            d = self.plot.axis_data.get(a, {})
            pos = d.get("pos") if d else None
            if not pos:
                self.traj_rec_on = False
                self.traj_rec_label.configure(text="录制中止：缺遥测数据")
                self.note.set(f"轴{a}没有数据，录制取消（先开 log on / 连主控）")
                return
            row.append(float(pos[-1]))
        self.traj_rec.append(row)
        self.traj_rec_label.configure(
            text=f"录制中 {t:4.1f} s | {len(self.traj_rec)} 点")
        if t >= TRAJ_MAX_S or len(self.traj_rec) >= TRAJ_MAX_POINTS:
            self.note.set("达到录制上限，自动停止并保存")
            self.traj_record_stop()
            return
        self.top.after(TRAJ_INTERVAL_MS, self.traj_record_tick)

    def traj_record_discard(self):
        if not self.traj_rec_on:
            self.note.set("当前没有在录制")
            return
        self.traj_rec_on = False
        self.traj_rec = []
        self.traj_rec_label.configure(text="已放弃本次录制")
        self.note.set("已放弃本次录制")

    def traj_record_stop(self):
        if not self.traj_rec_on:
            self.note.set("当前没有在录制")
            return
        self.traj_rec_on = False
        rows = list(self.traj_rec)
        if len(rows) < 10:
            self.traj_rec_label.configure(text="点太少，未保存")
            self.note.set("录制点少于 10，未保存")
            return
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(self._traj_dir(), f"traj_{stamp}.csv")
        src = "preview" if self.preview else str(getattr(self.reader, "port_name", ""))
        try:
            with open(path, "w", encoding="utf-8", newline="") as f:
                f.write("# T-0008 arm trajectory (M0~M3 p_m, rad)\n")
                f.write("# created=" + datetime.datetime.now().isoformat(
                    timespec="seconds") + "\n")
                f.write("# source=" + src + "\n")
                f.write("# fields=t,q0,q1,q2,q3\n")
                for r in rows:
                    f.write("{:.5f},{:.6f},{:.6f},{:.6f},{:.6f}\n".format(*r))
        except Exception as exc:  # noqa: BLE001
            self.note.set(f"保存轨迹失败: {exc}")
            return
        self.traj_rows = rows
        self.traj_path = path
        self.traj_rec_label.configure(
            text=f"已保存 {len(rows)} 点 / {rows[-1][0]:.1f} s")
        self.note.set(f"轨迹已保存: {os.path.basename(path)}")
        self.traj_refresh(select=path)
        self.traj_draw()

    def traj_refresh(self, select=None):
        d = self._traj_dir()
        try:
            names = sorted((n for n in os.listdir(d) if n.lower().endswith(".csv")),
                           reverse=True)
        except Exception as exc:  # noqa: BLE001
            self.note.set(f"读取轨迹目录失败: {exc}")
            return
        self.traj_files = [os.path.join(d, n) for n in names]
        self.traj_list.delete(0, tk.END)
        for n in names:
            self.traj_list.insert(tk.END, n)
        if select:
            try:
                idx = self.traj_files.index(select)
                self.traj_list.selection_clear(0, tk.END)
                self.traj_list.selection_set(idx)
                self.traj_list.see(idx)
            except ValueError:
                pass

    def _traj_selected_path(self):
        sel = self.traj_list.curselection()
        if not sel:
            self.note.set("先在列表里选一条轨迹")
            return None
        idx = int(sel[0])
        if idx < 0 or idx >= len(self.traj_files):
            return None
        return self.traj_files[idx]

    def traj_load_selected(self):
        path = self._traj_selected_path()
        if not path:
            return
        rows = []
        try:
            with open(path, "r", encoding="utf-8") as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith("#"):
                        continue
                    parts = line.split(",")
                    if len(parts) != 1 + ARM_AXES:
                        continue
                    rows.append([float(x) for x in parts])
        except Exception as exc:  # noqa: BLE001
            self.note.set(f"加载失败: {exc}")
            return
        if len(rows) < 10:
            self.note.set("文件有效点少于 10，拒绝加载")
            return
        rows.sort(key=lambda r: r[0])
        self.traj_rows = rows
        self.traj_path = path
        self.traj_prog = None
        self.traj_draw()
        self.note.set(f"已加载 {os.path.basename(path)}：{len(rows)} 点 / "
                      f"{rows[-1][0]:.1f} s")

    def traj_delete_selected(self):
        path = self._traj_selected_path()
        if not path:
            return
        try:
            if not messagebox.askyesno("删除轨迹",
                                       f"删除 {os.path.basename(path)}？",
                                       parent=self.top):
                return
            os.remove(path)
        except Exception as exc:  # noqa: BLE001
            self.note.set(f"删除失败: {exc}")
            return
        if os.path.abspath(path) == os.path.abspath(self.traj_path or ""):
            self.traj_rows = []
            self.traj_path = ""
            self.traj_prog = None
            self.traj_draw()
        self.traj_refresh()
        self.note.set("已删除")

    def traj_draw(self, prog=None):
        if self.closed:
            return
        ax = self.traj_ax
        ax.clear()
        rows = self.traj_rows
        self.traj_prog = prog
        if not rows:
            ax.set_title("没有轨迹：先录制，或在列表里加载", fontsize=10)
            ax.set_xlabel("时间 (s)")
            ax.set_ylabel("p_m (rad)")
        else:
            t = [r[0] for r in rows]
            for a in range(ARM_AXES):
                ax.plot(t, [r[1 + a] for r in rows], lw=1.2, label=f"J{a}")
            if prog is not None:
                ax.axvline(prog, color="#c62828", lw=1.2)
            ax.set_xlabel("时间 (s)")
            ax.set_ylabel("p_m (rad)")
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right", fontsize=8, ncol=ARM_AXES)
            name = os.path.basename(self.traj_path) if self.traj_path else "未命名"
            ax.set_title(f"{name}    {len(rows)} 点 / {rows[-1][0]:.1f} s",
                         fontsize=9)
        try:
            self.traj_fig.tight_layout()
        except Exception:
            pass
        self.traj_canvas.draw_idle()

    def _traj_clamp(self, targets):
        st = self.arm_status or {}
        out = []
        for i in range(ARM_AXES):
            v = float(targets[i])
            ax = st.get("axes", {}).get(i)
            if ax:
                v = min(max(v, ax["soft_min"]), ax["soft_max"])
            out.append(v)
        return out

    def _traj_required_ms(self, start, target):
        """按固件 vmax/amax 与 quintic 峰值系数估算该段最短时长。"""
        st = self.arm_status or {}
        req = 0.0
        for i in range(ARM_AXES):
            ax = st.get("axes", {}).get(i) or {}
            vmax = abs(float(ax.get("vmax", 0.0))) or 0.2
            amax = abs(float(ax.get("amax", 0.0))) or 0.4
            d = abs(float(target[i]) - float(start[i]))
            if d <= 0.0:
                continue
            req = max(req, d * 1.875 / vmax, math.sqrt(d * 5.7735 / amax))
        return int(req * 1100.0) + 20

    def traj_play_start(self):
        if self.traj_playing:
            self.note.set("回放已在进行")
            return
        if not self.traj_rows:
            self.note.set("没有轨迹可回放（先录制或加载）")
            return
        if not self.ready:
            self.note.set("预检未通过，拒绝轨迹回放")
            return
        if not self.preview and not self.reader.connected:
            self.note.set("串口未连接，无法下发轨迹")
            return
        try:
            speed = float(self.traj_speed.get())
            seg = int(float(self.traj_seg.get()))
        except (TypeError, ValueError):
            self.note.set("倍率/段长参数非法")
            return
        if speed <= 0:
            self.note.set("倍率必须大于 0")
            return
        if seg < 200 or seg > 2000:
            self.note.set("段长必须在 200~2000 ms")
            return
        rows = self.traj_rows
        dur = rows[-1][0]
        n_wp = int(max(1.0, dur / max(0.05, seg / 1000.0 * speed))) + 1
        if n_wp > 600:
            self.note.set(f"航点过多（{n_wp} 段）：把段长调大或倍率调高再试")
            return
        if not self.preview:
            try:
                if not messagebox.askyesno(
                        "轨迹回放",
                        f"确认回放 {len(rows)} 点 / {dur:.1f}s 的轨迹（{speed:g}x）？\n"
                        "固件 arm move 每段都会到位并保持，属于分段到位式回放；\n"
                        "请确认机械臂周围安全、急停可用。",
                        parent=self.top):
                    return
            except Exception:
                pass
        self.traj_playing = True
        self.traj_stop = False
        self.traj_prog = 0.0
        threading.Thread(target=self._traj_worker, args=(rows, speed, seg),
                         daemon=True, name="arm-traj-play").start()
        self.note.set(f"开始回放 {len(rows)} 点，倍率 {speed:g}x，段长 {seg} ms")

    def _traj_worker(self, rows, speed, seg):
        step = max(0.05, seg / 1000.0 * speed)
        t_end = rows[-1][0]
        wps = []
        i = 0
        tt = 0.0
        while tt < t_end - 1e-9:
            while i + 1 < len(rows) and rows[i + 1][0] < tt:
                i += 1
            wps.append(rows[i][1:])
            tt += step
        wps.append(rows[-1][1:])
        sent = 0
        prev = [float(v) for v in rows[0][1:]]
        try:
            for k, q in enumerate(wps):
                if self.traj_stop or self.closed:
                    raise RuntimeError("回放被停止")
                target = self._traj_clamp(q)
                need = self._traj_required_ms(prev, target)
                dur_ms = max(seg, need)
                if dur_ms > 60000:
                    raise RuntimeError(f"航点{k}需要 {dur_ms} ms，超过固件上限")
                self.reader.clear_job_result()
                self.reader.send_cmd("arm move " +
                                     " ".join(f"{v:.5f}" for v in target) +
                                     f" {dur_ms}")
                deadline = time.monotonic() + dur_ms / 1000.0 + 4.5
                next_poll = time.monotonic()
                while time.monotonic() < deadline:
                    if self.traj_stop or self.closed:
                        raise RuntimeError("回放被停止")
                    if self.reader.job_result:
                        break
                    if time.monotonic() >= next_poll:
                        self.reader.send_cmd("job")
                        next_poll = time.monotonic() + 0.25
                    time.sleep(0.05)
                res = self.reader.job_result or ""
                if not res:
                    raise RuntimeError(f"航点{k}没有收到 job 结果（可能被拒绝或超时）")
                if "预览模拟" not in res and "到位并保持" not in res:
                    raise RuntimeError(f"航点{k}: {res}")
                sent += 1
                prev = target
                self.traj_prog = min(t_end, k * step)
                self.traj_dirty = True
        except Exception as exc:  # noqa: BLE001
            self._thread_note = f"轨迹回放中止（已发 {sent} 段）: {exc}"
            try:
                self.reader.send_cmd("all stop")
            except Exception:
                pass
        else:
            self._thread_note = f"轨迹回放完成：{sent} 段"
            self.traj_prog = t_end
            self.traj_dirty = True
        finally:
            self.traj_playing = False
            self.traj_dirty = True

    def traj_play_stop(self):
        self.traj_stop = True
        try:
            self.reader.send_cmd("all stop")
        except Exception:
            pass
        self.note.set("已请求停止轨迹回放（all stop）")

    def open_skeleton(self):
        existing = getattr(self, "skeleton", None)
        if existing is not None and not getattr(existing, "closed", True):
            try:
                existing.top.lift()
                existing.top.focus_force()
            except Exception:
                pass
            return
        try:
            from skeleton_window import SkeletonWindow
            self.skeleton = SkeletonWindow(self.top, self.plot)
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("3D骨架", str(exc), parent=self.top)

    def open_model(self):
        existing = getattr(self, "model", None)
        if existing is not None and not getattr(existing, "closed", True):
            try:
                existing.top.lift()
                existing.top.focus_force()
            except Exception:
                pass
            return
        try:
            from arm_model_window import ArmModelWindow
            self.model = ArmModelWindow(self.top, self.plot)
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("3D真实模型", str(exc), parent=self.top)

    def open_model_gl(self):
        """用独立进程启动 pyqtgraph/OpenGL 查看器，GPU 渲染不卡主界面。"""
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "arm_gl_view.py")
        if not os.path.exists(script):
            messagebox.showerror("3D OpenGL", "缺少 arm_gl_view.py", parent=self.top)
            return
        missing = []
        for mod in ("PyQt5", "pyqtgraph", "OpenGL"):
            try:
                __import__(mod)
            except Exception:  # noqa: BLE001
                missing.append(mod)
        if missing:
            exe = sys.executable or "python"
            pip_exe = exe
            con = os.path.join(os.path.dirname(exe), "python.exe")
            if os.path.exists(con):
                pip_exe = con
            req = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "requirements-gl.txt")
            cmd = '"%s" -m pip install -r "%s"' % (pip_exe, req)
            msg = ("当前运行监视器的 Python：\n%s\n\n缺少：%s\n\n"
                   "在这个解释器里执行：\n%s\n\n"
                   "注意：如果用别的 Python（py -3 / 另一个 venv / Microsoft Store 的 python）装的，"
                   "监视器这个 Python 仍然看不到，必须装到上面这个。\n\n"
                   "要现在自动安装吗？（会开一个命令行窗口显示下载进度，装好后重新点本按钮即可）"
                   % (pip_exe, "、".join(missing), cmd))
            if not messagebox.askyesno("3D OpenGL", msg, parent=self.top):
                messagebox.showinfo(
                    "3D OpenGL",
                    "也可以继续用“3D真实模型（三串臂装配）”（matplotlib 版，"
                    "慢一些但只依赖 matplotlib）。",
                    parent=self.top)
                return
            try:
                if os.path.exists(req):
                    args = [pip_exe, "-m", "pip", "install", "-r", req]
                else:
                    args = [pip_exe, "-m", "pip", "install",
                            "pyqtgraph", "PyQt5", "PyOpenGL"]
                subprocess.Popen(args, cwd=os.getcwd(),
                                 creationflags=getattr(subprocess,
                                                       "CREATE_NEW_CONSOLE", 0))
            except Exception as exc:  # noqa: BLE001
                messagebox.showerror(
                    "3D OpenGL",
                    "自动安装启动失败：%s\n请手动执行：\n%s" % (exc, cmd),
                    parent=self.top)
            return
        exe = sys.executable or "python"
        pyw = os.path.join(os.path.dirname(exe), "pythonw.exe")
        if os.path.exists(pyw):
            exe = pyw
        feed = os.path.abspath("arm_pose_feed.json")
        try:
            proc = subprocess.Popen([exe, script, "--feed", feed],
                                    cwd=os.getcwd(), close_fds=True)
            self._gl_proc = proc
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("3D OpenGL", str(exc), parent=self.top)

    def close(self):
        self.closed = True
        self.playback_stop = True
        self.traj_stop = True
        self.traj_rec_on = False
        try:
            self.top.destroy()
        except Exception:
            pass

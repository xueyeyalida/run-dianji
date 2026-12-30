#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""机械臂台架调试窗口：状态/预检、小步点动、重力采样、基座同步、故障、示教、J估计。"""
from __future__ import annotations

import datetime
import json
import math
import os
import re
import threading
import time

import tkinter as tk
from tkinter import ttk, messagebox

ARM_AXES = 4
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

        self.top = tk.Toplevel(parent)
        self.top.title("机械臂调试 - T-0008")
        self.top.geometry("1100x1000")
        self.top.minsize(1000, 920)
        self.top.resizable(True, True)
        self.top.option_add("*Font", "{Microsoft YaHei UI} 13")
        self.font = ("Microsoft YaHei UI", 13)
        self.mono = ("Consolas", 11)
        try:
            ttk.Style(self.top).configure("TNotebook.Tab",
                                          font=("Microsoft YaHei UI", 12))
        except Exception:
            pass
        self._build()
        self.top.protocol("WM_DELETE_WINDOW", self.close)
        self.top.after(100, self.refresh_status)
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

    def close(self):
        self.closed = True
        self.playback_stop = True
        try:
            self.top.destroy()
        except Exception:
            pass

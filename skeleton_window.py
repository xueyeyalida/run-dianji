#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D电机空间骨架示意窗口（不是R1闭链正解，仅用于观察4轴位置变化）。"""
from __future__ import annotations

import json
import math
import os

import tkinter as tk
from tkinter import ttk

import matplotlib
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

# 三串臂.STEP 实测：铝方臂T 421.9x80x10、小臂板 230x111x10、垫块-末端/夹爪约120。
DEFAULT_GEOMETRY = {"arm1": 0.422, "arm2": 0.230, "arm3": 0.120, "jaw": 0.100,
                    "source": "三串臂.STEP 实测"}


def _settings_path():
    return os.path.join(os.getcwd(), "app_settings.json")


def load_geometry():
    """读取 app_settings.json 的 arm_geometry；缺省用三串臂实测尺寸。"""
    geom = dict(DEFAULT_GEOMETRY)
    try:
        with open(_settings_path(), "r", encoding="utf-8") as f:
            data = json.load(f)
        user = data.get("arm_geometry")
        if isinstance(user, dict):
            for k in ("arm1", "arm2", "arm3", "jaw"):
                try:
                    v = float(user.get(k, geom[k]))
                except (TypeError, ValueError):
                    continue
                if 0.01 <= v <= 3.0:
                    geom[k] = v
            if isinstance(user.get("source"), str) and user["source"].strip():
                geom["source"] = user["source"].strip()
    except Exception:
        pass
    return geom


class SkeletonWindow:
    def __init__(self, parent, plot):
        self.plot = plot
        self.geometry = load_geometry()
        self.top = tk.Toplevel(parent)
        self.top.title("3D骨架示意 - 电机空间")
        self.top.geometry("860x760")
        self.top.option_add("*Font", "{Microsoft YaHei UI} 11")
        self.top.resizable(True, True)
        g = self.geometry
        self.note_label = tk.Label(
            self.top,
            text="3D骨架示意（按M0/M1/M2/M3角度串联绘制；不是R1闭链运动学正解）。"
                 "臂长 {:d}/{:.0f}/{:d}mm（{}）".format(
                     int(round(g["arm1"] * 1000)), g["arm2"] * 1000,
                     int(round(g["arm3"] * 1000)), g.get("source", "")),
            fg="#b00020", font=("Microsoft YaHei UI", 11))
        self.note_label.pack(fill="x", padx=10, pady=8)
        self.fig = Figure(figsize=(7.5, 6.2), dpi=100)
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.top)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=8, pady=4)
        self.value_label = tk.Label(self.top, text="", font=("Consolas", 11))
        self.value_label.pack(fill="x", padx=10, pady=4)
        self.closed = False
        self.top.protocol("WM_DELETE_WINDOW", self.close)
        self.update_view()
        self.top.after(200, self.periodic)

    def current_angles(self):
        vals = []
        for a in range(4):
            d = self.plot.axis_data.get(a, {})
            vals.append(float(d["pos"][-1]) if d.get("t") else 0.0)
        return vals

    def set_geometry(self, geom):
        """外部（工具窗设置页）改臂长后即时生效。"""
        try:
            for k in ("arm1", "arm2", "arm3", "jaw"):
                v = float(geom.get(k, self.geometry[k]))
                if 0.01 <= v <= 3.0:
                    self.geometry[k] = v
            if geom.get("source"):
                self.geometry["source"] = str(geom["source"])
            g = self.geometry
            self.note_label.configure(
                text="3D骨架示意（按M0/M1/M2/M3角度串联绘制；不是R1闭链运动学正解）。"
                     "臂长 {:d}/{:.0f}/{:d}mm（{}）".format(
                         int(round(g["arm1"] * 1000)), g["arm2"] * 1000,
                         int(round(g["arm3"] * 1000)), g.get("source", "")))
            self.update_view()
        except Exception:
            pass

    def chain(self, q):
        # 三段串联示意：长臂(肩-肘) / 小臂(肘-腕) / 末端(腕-夹爪)，尺寸来自三串臂实测。
        g = self.geometry
        lengths = (g["arm1"], g["arm2"], g["arm3"])
        pts = [(0.0, 0.0, 0.0)]
        ang = 0.0
        for i, length in enumerate(lengths):
            ang += q[i]
            x, y, z = pts[-1]
            pts.append((x + length * math.sin(ang), y,
                        z + length * math.cos(ang)))
        return pts

    def update_view(self):
        if self.closed:
            return
        q = self.current_angles()
        pts = self.chain(q)
        self.ax.clear()
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        zs = [p[2] for p in pts]
        self.ax.plot(xs, ys, zs, "-o", linewidth=3, markersize=7,
                     color="#1565c0")
        # 关节标注（肩/肘/腕）。
        for idx, lbl in ((1, "肩"), (2, "肘"), (3, "腕")):
            self.ax.text(xs[idx], ys[idx], zs[idx], " " + lbl,
                         color="#1565c0", fontsize=9)
        # 夹爪用两段短线示意，长度按实测夹爪件。
        end = pts[-1]
        jaw = self.geometry["jaw"]
        ang = q[0] + q[1] + q[2]
        open_angle = 0.12 + 0.15 * abs(q[3])
        for sign in (-1, 1):
            self.ax.plot(
                [end[0], end[0] + jaw * math.sin(ang + sign * open_angle)],
                [end[1], end[1]],
                [end[2], end[2] + jaw * math.cos(ang + sign * open_angle)],
                linewidth=2, color="#ef6c00")
        span = max(self.geometry["arm1"] + self.geometry["arm2"]
                   + self.geometry["arm3"], 0.3) * 1.25
        self.ax.set_xlim(-span, span)
        self.ax.set_ylim(-span * 0.5, span * 0.5)
        self.ax.set_zlim(0.0, span)
        self.ax.set_xlabel("X")
        self.ax.set_ylabel("Y")
        self.ax.set_zlabel("Z")
        self.ax.set_title("电机空间示意骨架", fontsize=11)
        self.ax.grid(True, alpha=0.3)
        self.value_label.configure(
            text="M0={:+.3f}  M1={:+.3f}  M2={:+.3f}  M3={:+.3f} rad".format(*q))
        self.canvas.draw_idle()

    def periodic(self):
        if self.closed:
            return
        self.update_view()
        try:
            self.top.after(200, self.periodic)
        except Exception:
            pass

    def close(self):
        self.closed = True
        try:
            self.top.destroy()
        except Exception:
            pass

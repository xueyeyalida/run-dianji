#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D电机空间骨架示意窗口（不是R1闭链正解，仅用于观察4轴位置变化）。"""
from __future__ import annotations

import math

import tkinter as tk
from tkinter import ttk

import matplotlib
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


class SkeletonWindow:
    def __init__(self, parent, plot):
        self.plot = plot
        self.top = tk.Toplevel(parent)
        self.top.title("3D骨架示意 - 电机空间")
        self.top.geometry("860x760")
        self.top.option_add("*Font", "{Microsoft YaHei UI} 11")
        self.top.resizable(True, True)
        tk.Label(
            self.top,
            text="3D骨架示意（按M0/M1/M2/M3角度串联绘制；不是R1闭链运动学正解）",
            fg="#b00020", font=("Microsoft YaHei UI", 11)).pack(
            fill="x", padx=10, pady=8)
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

    @staticmethod
    def chain(q):
        # 通用三段示意骨架，长度不是R1实测尺寸。
        lengths = (0.45, 0.35, 0.18)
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
        # 夹爪用两段短线示意。
        end = pts[-1]
        ang = q[0] + q[1] + q[2]
        open_angle = 0.12 + 0.15 * abs(q[3])
        for sign in (-1, 1):
            self.ax.plot(
                [end[0], end[0] + 0.10 * math.sin(ang + sign * open_angle)],
                [end[1], end[1]],
                [end[2], end[2] + 0.10 * math.cos(ang + sign * open_angle)],
                linewidth=2, color="#ef6c00")
        self.ax.set_xlim(-1.0, 1.0)
        self.ax.set_ylim(-0.5, 0.5)
        self.ax.set_zlim(0.0, 1.2)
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

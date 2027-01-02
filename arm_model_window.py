#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""真实尺寸 3D 模型窗口（三串臂装配，逐件 STL 实体网格，按关节分组可动）。

数据：arm_model_mesh.npz + arm_model_mesh.json（62 个零件实例、约 4 万个三角面，
世界坐标 mm，每组顶点存的是"相对本组关节"的坐标）。
关节链：底座固定 -> 大臂绕肩 -> 小臂绕肘 -> 绳驱夹子绕腕 -> 夹爪绕腕后跟部。
上色按实物分件（深灰铝件、白色打印件、黑色电机、黄色齿轮、浅灰吸盘、钢色轴承），
腕部按实物补建齿轮组。默认按 10 mm 聚类抽稀渲染（流畅模式），可勾选“精细模型”回到全网格。
没有网格缓存时退回 arm_model_cache.json 的线框模型。
"""
from __future__ import annotations

import json
import math
import os

import tkinter as tk
from tkinter import ttk

try:
    import numpy as np
except Exception:  # noqa: BLE001
    np = None

import matplotlib
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection

MESH_NPZ = "arm_model_mesh.npz"
MESH_JSON = "arm_model_mesh.json"
# 高质量 LOD（逐零件抽稀，不会跨零件粘连；默认给 matplotlib 流畅模式用）
LOD_NPZ = "arm_model_mesh_lod.npz"
LOD_JSON = "arm_model_mesh_lod.json"
LINE_JSON = "arm_model_cache.json"
GROUP_COLORS = ["#607d8b", "#90a4ae", "#b0bec5", "#8d6e63", "#ef6c00"]
# 旧版是运行时按 10mm 全局聚类抽稀（会把相邻零件粘成大三角片、细零件消失），已废弃；
# 现在 >0 只表示“使用预生成的逐零件 LOD 缓存”，不匹配具体毫米数。
DECIMATE_CELL = 1.0
JOINT_NAMES = ("肩", "肘", "腕", "夹爪")

COL_ALUM = "#717880"
COL_PRINT = "#ddd9d1"
COL_MOTOR = "#1b1c1e"
COL_GEAR = "#eec42c"
COL_SUCK = "#eae7de"
COL_BEARING = "#a7aeb5"
COL_BASE = "#5b6268"

PART_COLOR_RULES = (
    (("海绵吸盘", "吸盘安装"), COL_SUCK),
    (("轴承", "axk", "AXK", "MF148", "61805"), COL_BEARING),
    (("达妙", "6248p", "6248P"), COL_MOTOR),
    (("4310-夹爪电机安装板", "4310电机安装板"), COL_BASE),
    (("法兰", "垫块", "连轴板", "大臂下半", "小臂板", "夹爪"), COL_PRINT),
    (("电机座", "固定座", "大臂座", "安装板", "电机套"), COL_BASE),
    (("铝方臂", "铝方梁", "铝管", "长杆"), COL_ALUM),
    (("4310", "4340"), COL_MOTOR),
)
GEAR_GROUP = 3
GEAR_SPEC = ((30, 30.0, -58.0), (24, 24.0, -14.0), (18, 18.0, 22.0))
GEAR_Y = (100.0, -100.0)
GEAR_ANCHOR_X = 12.0
GROUP_JOINT = [0, 0, 1, 2, 3]


def here(name):
    d = os.path.dirname(os.path.abspath(__file__))
    cand = os.path.join(d, name)
    return cand if os.path.exists(cand) else os.path.join(os.getcwd(), name)


def rgb(hex_color):
    h = hex_color.lstrip("#")
    return np.asarray([int(h[i:i + 2], 16) for i in (0, 2, 4)], dtype=float) / 255.0


def part_color(name, fallback):
    for keys, col in PART_COLOR_RULES:
        if any(k in name for k in keys):
            return col
    return fallback


def gear_mesh(teeth, radius, thick, cx, cy, cz, phase=0.0):
    """沿 Y 轴挤出的一枚直齿轮（方齿近似），返回 (V, F)。"""
    n = teeth * 4
    ang = np.arange(n) * (2.0 * math.pi / n) + phase
    prof = np.where((np.arange(n) % 4) < 2, radius, radius * 0.86)
    ay, by = cy - thick / 2.0, cy + thick / 2.0
    xz = np.stack([cx + prof * np.cos(ang), cz + prof * np.sin(ang)], axis=1)
    front = np.column_stack([xz[:, 0], np.full(n, ay), xz[:, 1]])
    back = np.column_stack([xz[:, 0], np.full(n, by), xz[:, 1]])
    V = np.vstack([front, back,
                   np.asarray([[cx, ay, cz]]), np.asarray([[cx, by, cz]])])
    F = []
    for k in range(n):
        k2 = (k + 1) % n
        F.append((k, k2, n + k2))
        F.append((k, n + k2, n + k))
        F.append((2 * n, k2, k))
        F.append((2 * n + 1, n + k, n + k2))
    return V, np.asarray(F, dtype=int)


def rot_y(v, ang):
    c, s = math.cos(ang), math.sin(ang)
    out = np.empty_like(v)
    out[:, 0] = c * v[:, 0] + s * v[:, 2]
    out[:, 1] = v[:, 1]
    out[:, 2] = -s * v[:, 0] + c * v[:, 2]
    return out


class ArmModelWindow:
    def __init__(self, parent, plot=None, mesh=None):
        if np is None:
            raise RuntimeError("缺少 numpy，无法渲染真实模型")
        self.plot = plot
        self.mesh_arg = mesh
        self.cell = DECIMATE_CELL
        self.load_data(mesh, self.cell)
        self.zero_off = [0.0, 0.0, 0.0, 0.0]
        self.last_q = None
        self.closed = False
        self._drawn = False
        self._pend = None

        self.top = tk.Toplevel(parent)
        self.top.title("3D 真实模型 - 三串臂装配")
        self.top.geometry("1040x860")
        self.top.option_add("*Font", "{Microsoft YaHei UI} 11")
        self.top.resizable(True, True)

        mode = "实体网格" if self.is_mesh else "线框（找不到网格缓存）"
        tk.Label(
            self.top,
            text="三串臂真实尺寸模型（{}）：{} 个零件实例、{:,} 个{}；按实物分件上色"
                 "（深灰铝件 / 白色打印件 / 黑色电机 / 黄色齿轮组 / 浅灰吸盘 / 钢色轴承），"
                 "装配折叠态为零位。底座固定，大臂绕肩、小臂绕肘、绳驱夹子绕腕、夹爪绕腕后跟部。".format(
                     mode, len(self.parts), self.n_el,
                     "三角面" if self.is_mesh else "轮廓段"),
            fg="#37474f", font=("Microsoft YaHei UI", 10), wraplength=990,
            justify="left").pack(fill="x", padx=10, pady=(8, 2))

        self.fig = Figure(figsize=(9.0, 6.4), dpi=100)
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.top)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=8, pady=4)

        bar = tk.Frame(self.top)
        bar.pack(fill="x", padx=10, pady=2)
        self.follow_var = tk.BooleanVar(value=plot is not None)
        tk.Checkbutton(bar, text="跟随实机角度", variable=self.follow_var,
                       command=self.on_follow_toggle,
                       font=("Microsoft YaHei UI", 11)).pack(side="left")
        tk.Button(bar, text="以当前为零位", command=self.capture_zero).pack(side="left", padx=6)
        tk.Button(bar, text="复位装配姿态", command=self.reset_pose).pack(side="left", padx=6)
        for t, (e, a) in (("正视", (8, -90)), ("侧视", (6, 0)), ("俯视", (86, -90)),
                          ("底座", (16, 148)), ("腕部", (-8, -46))):
            tk.Button(bar, text="视角" + t,
                      command=lambda x=e, y=a: self.set_view(x, y)).pack(side="left", padx=2)
        self.detail_var = tk.BooleanVar(value=False)
        tk.Checkbutton(bar, text="精细模型（慢）", variable=self.detail_var,
                       command=self.on_detail_toggle,
                       font=("Microsoft YaHei UI", 10)).pack(side="left", padx=10)

        sl = tk.Frame(self.top)
        sl.pack(fill="x", padx=10, pady=(2, 2))
        self.sliders = []
        for i, name in enumerate(("肩 M0", "肘 M1", "腕 M2", "夹爪 M3")):
            tk.Label(sl, text=name, width=6, anchor="w",
                     font=("Microsoft YaHei UI", 10)).grid(row=i, column=0, sticky="w")
            var = tk.DoubleVar(value=0.0)
            ttk.Scale(sl, from_=-120.0, to=120.0, variable=var, length=700,
                      command=lambda _v: self.queue_update()).grid(
                row=i, column=1, sticky="we", padx=6, pady=1)
            lab = tk.Label(sl, text="0°", width=7, font=("Consolas", 10))
            lab.grid(row=i, column=2, sticky="w")
            self.sliders.append((var, lab))

        self.info = tk.Label(self.top, text="", font=("Consolas", 10), anchor="w",
                             justify="left", wraplength=990)
        self.info.pack(fill="x", padx=10, pady=(0, 4))

        self.top.protocol("WM_DELETE_WINDOW", self.close)
        self.capture_zero()
        self.top.after(250, self.periodic)

    def load_data(self, mesh_path, cell=0.0):
        default_piv = np.asarray([(0, -10, 1026), (-385, -60, 1090),
                                  (-369, -81, 894), (-435, -45, 637)], dtype=float)
        npz, meta = None, None
        using_lod = False
        self._using_lod = False
        if mesh_path and os.path.exists(mesh_path):
            npz, meta = mesh_path, mesh_path.replace(".npz", ".json")
        elif (cell > 0 and os.path.exists(here(LOD_NPZ))
              and os.path.exists(here(LOD_JSON))):
            npz, meta = here(LOD_NPZ), here(LOD_JSON)
            using_lod = True
        elif os.path.exists(here(MESH_NPZ)) and os.path.exists(here(MESH_JSON)):
            npz, meta = here(MESH_NPZ), here(MESH_JSON)
        if npz:
            z = np.load(npz)
            self.V = z["v"].astype(float)
            self.F = z["f"].astype(int)
            m = json.load(open(meta, "r", encoding="utf-8"))
            self.parts = m["parts"]
            self.groups = m["groups"]
            piv = m.get("pivots") or []
            self.PIVOTS = np.asarray(piv, float) if len(piv) == 4 else default_piv
            self.is_mesh = True
            self._using_lod = using_lod
        else:
            m = json.load(open(here(LINE_JSON), "r", encoding="utf-8"))
            self.parts = m["parts"]
            self.groups = m["groups"]
            pts, segs = [], []
            for part in self.parts:
                for line in part["lines"]:
                    s = len(pts)
                    pts.extend(line)
                    for k in range(s, len(pts) - 1):
                        segs.append((k, k + 1))
            self.V = np.asarray(pts, float)
            self.F = np.asarray(segs, int)
            self.PIVOTS = default_piv
            self.is_mesh = False
        pre_gear_faces = len(self.F)
        if self.is_mesh:
            self._add_gears()
        gear_faces = len(self.F) - pre_gear_faces
        self.n_el = len(self.F)
        self.G = np.zeros(len(self.V), dtype=np.int32)
        for p in self.parts:
            self.G[p["v0"]:p["v1"]] = p["g"]
        self.PIV_REL = [self.PIVOTS[0]]
        for i in range(1, 4):
            self.PIV_REL.append(self.PIVOTS[i] - self.PIVOTS[i - 1])
        self.GPIV_IDX = [0, 0, 1, 2, 3]
        col = [rgb(c) for c in GROUP_COLORS]
        fg = np.zeros(len(self.F), dtype=np.int32)
        fc = np.zeros((len(self.F), 3))
        for p in self.parts:
            fg[p["f0"]:p["f1"]] = p["g"]
            fc[p["f0"]:p["f1"]] = rgb(part_color(p["name"], GROUP_COLORS[p["g"]]))
        self.FG = fg
        self.FCOLOR = fc if self.is_mesh else np.asarray([col[g] for g in fg])
        self.jaw_span = 0.0
        jaw = [p for p in self.parts if "夹爪" in p["name"]]
        if jaw:
            idx = np.concatenate([np.arange(p["v0"], p["v1"]) for p in jaw])
            ys = self.V[idx, 1]
            self.jaw_span = float(ys.max() - ys.min())
        # 全量面数（用于底部“面数 当前/全量”显示）
        self.n_full = len(self.F)
        if self.is_mesh and getattr(self, "_using_lod", False):
            try:
                zf = np.load(here(MESH_NPZ))
                self.n_full = int(len(zf["f"])) + gear_faces
            except Exception:  # noqa: BLE001
                pass
        # 旧运行时全局抽稀会把相邻零件粘成大三角片并让细零件消失；
        # 现在默认使用逐零件预生成的 LOD 缓存，不再运行时 _decimate。
        # （仅当外部显式传入 mesh_path 且 cell>0 时才保留旧兜底，默认路径不触发。）
        if self.is_mesh and cell > 0.0 and mesh_path and not getattr(self, "_using_lod", False):
            try:
                self._decimate(cell)
            except Exception:  # noqa: BLE001
                self.cell = 0.0
                self.load_data(mesh_path, 0.0)
                return
        self.n_el = len(self.F)
        self.VG = [np.where(self.G == g)[0] for g in range(len(self.groups))]
        self.NLOCAL = np.zeros((0, 3))
        self.FGROUPS = []
        if self.is_mesh:
            try:
                tri = self.V[self.F]
                n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                ln = np.linalg.norm(n, axis=1)
                ln[ln == 0] = 1.0
                self.NLOCAL = n / ln[:, None]
            except Exception:  # noqa: BLE001
                self.NLOCAL = np.zeros((0, 3))
            self.FGROUPS = [np.where(self.FG == g)[0]
                            for g in range(len(self.groups))]

    def _decimate(self, cell):
        """按 cell(mm) 顶点聚类抽稀：面数降到原来的零头，轮廓基本不变。"""
        key = np.floor(self.V / cell).astype(np.int64)
        res = np.unique(key, axis=0, return_index=True, return_inverse=True)
        rep, inv = res[1], res[2]
        n = len(res[0])
        if n < 100 or n >= len(self.V):
            return 0
        acc = np.zeros((n, 3))
        np.add.at(acc, inv, self.V)
        cnt = np.bincount(inv, minlength=n)
        cnt[cnt == 0] = 1
        NV = acc / cnt[:, None]
        NG = self.G[rep]
        nf = inv[self.F]
        ok = (nf[:, 0] != nf[:, 1]) & (nf[:, 1] != nf[:, 2]) & \
             (nf[:, 0] != nf[:, 2])
        nf = nf[ok]
        srt = np.sort(nf, axis=1)
        _, first = np.unique(srt, axis=0, return_index=True)
        keep = np.sort(first)
        self.V = NV
        self.G = NG
        self.F = nf[keep]
        self.FCOLOR = self.FCOLOR[ok][keep]
        self.FG = self.FG[ok][keep]
        return len(self.F)

    def _add_gears(self):
        """按实物在腕部两侧补建黄色齿轮组（转轴沿 Y，随腕一起摆动）。"""
        vs, fs, parts = [], [], []
        nv = 0
        nf = 0
        vbase = len(self.V)
        fbase = len(self.F)
        for cy in GEAR_Y:
            for i, (teeth, radius, cz) in enumerate(GEAR_SPEC):
                v, f = gear_mesh(teeth, radius, 7.0, GEAR_ANCHOR_X, cy, cz,
                                 phase=(0.0, 0.17, 0.33)[i % 3])
                vs.append(v)
                fs.append(f + nv)
                parts.append({"name": "齿轮{}T".format(teeth), "g": GEAR_GROUP,
                              "v0": vbase + nv, "v1": vbase + nv + len(v),
                              "f0": fbase + nf, "f1": fbase + nf + len(f)})
                nv += len(v)
                nf += len(f)
        self.V = np.vstack([self.V] + vs)
        self.F = np.vstack([self.F] + fs)
        self.parts = list(self.parts) + parts

    def slider_angles(self):
        return [math.radians(v.get()) for v, _l in self.sliders]

    def motor_angles(self):
        q = []
        for a in range(4):
            d = getattr(self.plot, "axis_data", {}).get(a, {}) if self.plot else {}
            try:
                q.append(float(d["pos"][-1]) if d.get("t") else 0.0)
            except Exception:  # noqa: BLE001
                q.append(0.0)
        return q

    def current_angles(self):
        if self.follow_var.get() and self.plot is not None:
            return self.motor_angles()
        return self.slider_angles()

    def on_follow_toggle(self):
        if self.follow_var.get():
            self.capture_zero()
        else:
            for var, lab in self.sliders:
                var.set(0.0)
                lab.configure(text="0°")
            self.last_q = None
            self.update_view()

    def capture_zero(self):
        self.zero_off = list(self.current_angles())
        if not self.follow_var.get():
            for var, lab in self.sliders:
                var.set(0.0)
                lab.configure(text="0°")
        self.last_q = None
        self.update_view()

    def reset_pose(self):
        self.capture_zero()

    def set_view(self, elev, azim):
        self.ax.view_init(elev=elev, azim=azim)
        self.canvas.draw_idle()

    def pose(self, q):
        rel = [q[i] - self.zero_off[i] for i in range(4)]
        cum = [0.0, rel[0], rel[0] + rel[1], rel[0] + rel[1] + rel[2], sum(rel)]
        piv = [self.PIVOTS[0]]
        for i in range(3):
            piv.append(piv[-1] + rot_y(self.PIV_REL[i + 1].reshape(1, 3), cum[i + 1])[0])
        gpiv = [piv[0], piv[0], piv[1], piv[2], piv[3]]
        world = np.empty_like(self.V)
        for g in range(len(self.groups)):
            idx = self.VG[g]
            if idx.size == 0:
                continue
            world[idx] = rot_y(self.V[idx], cum[g]) + np.asarray(gpiv[g], float)
        return piv, world, cum

    def face_colors(self, cum):
        if self.NLOCAL.shape[0] != len(self.F):
            return self.FCOLOR
        n = np.empty_like(self.NLOCAL)
        for g, idx in enumerate(self.FGROUPS):
            if idx.size:
                n[idx] = rot_y(self.NLOCAL[idx], cum[g])
        light = np.asarray([0.35, 0.45, 0.82])
        light /= np.linalg.norm(light)
        k = 0.42 + 0.58 * np.abs(n @ light)
        return np.clip(self.FCOLOR * k[:, None], 0, 1)

    def queue_update(self):
        """滑块拖动时合并刷新，避免每移动一像素就整图重绘。"""
        if self._pend is not None or self.closed:
            return
        self._pend = self.top.after(70, self._flush_update)

    def _flush_update(self):
        self._pend = None
        if not self.closed:
            self.update_view()

    def on_detail_toggle(self):
        cell = 0.0 if self.detail_var.get() else DECIMATE_CELL
        if abs(cell - self.cell) < 1e-9:
            return
        self.cell = cell
        self.load_data(self.mesh_arg, cell)
        self._drawn = False
        self.last_q = None
        self.update_view()

    def update_view(self):
        if self.closed:
            return
        q = self.current_angles()
        if self.last_q is not None and self._drawn:
            if max(abs(q[i] - self.last_q[i]) for i in range(4)) < math.radians(0.3):
                return
        self.last_q = list(q)
        if self.follow_var.get():
            for i, (_var, lab) in enumerate(self.sliders):
                deg = math.degrees(q[i])
                lab.configure(text=("%+.0f°" % deg) if abs(deg) < 180 else "—")
        piv, world, cum = self.pose(q)
        if self.is_mesh:
            faces = world[self.F]
            colors = self.face_colors(cum)
        else:
            segs = np.empty((len(self.F), 2, 3))
            segs[:, 0] = world[self.F[:, 0]]
            segs[:, 1] = world[self.F[:, 1]]
        if not self._drawn:
            self.ax.clear()
            if self.is_mesh:
                self.coll = Poly3DCollection(faces, facecolors=colors,
                                             edgecolors="none", alpha=1.0,
                                             antialiased=False)
            else:
                self.coll = Line3DCollection(
                    segs, linewidths=0.9,
                    colors=[GROUP_COLORS[g] for g in self.FG])
            self.ax.add_collection3d(self.coll)
            self.ax.set_xlabel("X (mm)")
            self.ax.set_ylabel("Y (mm)")
            self.ax.set_zlabel("Z (mm)")
            self.ax.set_box_aspect((1.0, 0.75, 0.9))
            lo, hi = world.min(axis=0) - 90, world.max(axis=0) + 90
            self.ax.set_xlim(lo[0], hi[0])
            self.ax.set_ylim(lo[1], hi[1])
            self.ax.set_zlim(lo[2], hi[2])
            self.ax.grid(True, alpha=0.22)
            self.ax.set_title("三串臂 真实模型（STL 实体）" if self.is_mesh
                              else "三串臂 线框模型", fontsize=11)
            self.ax.view_init(elev=8, azim=-90)
            self.jmark = self.ax.plot([p[0] for p in piv], [p[1] for p in piv],
                                      [p[2] for p in piv], "o", color="#1565c0",
                                      markersize=5)[0]
            self.jtext = [self.ax.text(piv[i][0], piv[i][1], piv[i][2],
                                       " " + JOINT_NAMES[i], color="#1565c0",
                                       fontsize=9) for i in range(4)]
            self._drawn = True
        else:
            try:
                if self.is_mesh:
                    self.coll.set_verts(faces)
                    self.coll.set_facecolor(colors)
                else:
                    self.coll.set_segments(segs)
            except Exception:  # noqa: BLE001
                self._drawn = False
                self.update_view()
                return
            self.jmark.set_data_3d([p[0] for p in piv], [p[1] for p in piv],
                                   [p[2] for p in piv])
            for i in range(4):
                try:
                    self.jtext[i].set_position((piv[i][0], piv[i][1], piv[i][2]))
                except Exception:  # noqa: BLE001
                    try:
                        self.jtext[i].remove()
                    except Exception:  # noqa: BLE001
                        pass
                    self.jtext[i] = self.ax.text(
                        piv[i][0], piv[i][1], piv[i][2], " " + JOINT_NAMES[i],
                        color="#1565c0", fontsize=9)
        deg = [math.degrees(c) for c in cum]
        self.info.configure(
            text="相对零位  肩 %+.1f°  肘 %+.1f°  腕 %+.1f°  夹爪 %+.1f°  |  "
                 "腕高 %.0f mm  夹爪高 %.0f mm  前伸 %.0f mm  两指间距 %.0f mm"
                 "  面数 %d/%d" % (
                     deg[0], deg[1], deg[2], deg[3],
                     piv[2][2], piv[3][2], -piv[3][0], self.jaw_span,
                     len(self.F), getattr(self, "n_full", len(self.F))))
        self.canvas.draw_idle()

    def periodic(self):
        if self.closed:
            return
        try:
            if self.follow_var.get():
                self.update_view()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.top.after(250, self.periodic)
        except Exception:  # noqa: BLE001
            pass

    def close(self):
        self.closed = True
        try:
            self.top.destroy()
        except Exception:  # noqa: BLE001
            pass


def main():
    root = tk.Tk()
    root.withdraw()
    ArmModelWindow(root)
    root.mainloop()


if __name__ == "__main__":
    main()

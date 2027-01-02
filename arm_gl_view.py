#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三串臂装配 OpenGL 查看器（独立进程，GPU 渲染，不卡主界面）。

用法:
    python -m pip install pyqtgraph PyQt5 PyOpenGL
    python arm_gl_view.py                          # 手动拖 4 根滑杆
    python arm_gl_view.py --feed arm_pose_feed.json  # 跟随监视器实测角度

说明:
    - 直接画 arm_model_mesh.npz 的三角面（约 4 万面），不再逐面排序，
      鼠标左键拖动=旋转，滚轮=缩放，中键拖动=平移；
    - 上色与 matplotlib 版一致（分件配色 + 固定光照烘焙到顶点色），腕部齿轮组同几何；
    - “跟随实机”每 200 ms 读一次 arm_pose_feed.json（telemetry_plot.py 写的四个电机
      实测角），以勾选那一刻为零位显示相对摆动；
    - 缺少依赖或没有 OpenGL 驱动时弹中文提示并退出，主程序可改回 matplotlib 版。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

from arm_model_window import (GEAR_ANCHOR_X, GEAR_GROUP, GEAR_SPEC, GEAR_Y,
                              GROUP_COLORS, MESH_JSON, MESH_NPZ, gear_mesh,
                              part_color, rgb)

DEFAULT_PIVOTS = np.asarray([(0.0, -10.0, 1026.0), (-385.0, -60.0, 1090.0),
                             (-369.0, -81.0, 894.0), (-435.0, -45.0, 637.0)])
LIGHT = np.asarray([0.35, 0.45, 0.82], float)
LIGHT = LIGHT / np.linalg.norm(LIGHT)
GPIV_IDX = (0, 0, 1, 2, 3)
FEED_STALE_S = 2.0

try:
    from PyQt5 import QtCore, QtGui, QtWidgets
    import pyqtgraph.opengl as gl
    from pyqtgraph import Vector
except Exception as _exc:  # noqa: BLE001
    QtCore = QtGui = QtWidgets = gl = Vector = None
    _IMPORT_ERROR = _exc
else:
    _IMPORT_ERROR = None

_SHADER = None


def _get_shader():
    """自定义着色器：两盏方向光 + 环境光 + 高光（顶点色 alpha = 材质高光系数）。"""
    global _SHADER
    if _SHADER is not None:
        return _SHADER
    if gl is None:
        return None
    try:
        from pyqtgraph.opengl.shaders import (ShaderProgram, VertexShader,
                                              FragmentShader)
        vs = """
            uniform mat4 u_mvp;
            uniform mat3 u_normal;
            attribute vec4 a_position;
            attribute vec3 a_normal;
            attribute vec4 a_color;
            varying vec4 v_color;
            varying vec3 v_normal;
            void main() {
                v_normal = normalize(u_normal * a_normal);
                v_color = a_color;
                gl_Position = u_mvp * a_position;
            }
        """
        fs = """
            #ifdef GL_ES
            precision mediump float;
            #endif
            varying vec4 v_color;
            varying vec3 v_normal;
            void main() {
                vec3 n = normalize(v_normal);
                if (!gl_FrontFacing) n = -n;
                vec3 l1 = normalize(vec3(0.35, 0.55, 0.75));
                vec3 l2 = normalize(vec3(-0.55, -0.25, 0.55));
                float d1 = max(dot(n, l1), 0.0);
                float d2 = max(dot(n, l2), 0.0);
                float diff = 0.28 + 0.62 * d1 + 0.22 * d2;
                // 高光：视线方向近似 (0,0,1)，alpha 通道当材质高光强度
                vec3 viewDir = vec3(0.0, 0.0, 1.0);
                vec3 h1 = normalize(l1 + viewDir);
                vec3 h2 = normalize(l2 + viewDir);
                float spec = (pow(max(dot(n, h1), 0.0), 46.0)
                            + 0.4 * pow(max(dot(n, h2), 0.0), 24.0)) * v_color.a;
                vec3 rgb = v_color.rgb * diff + vec3(1.0, 0.98, 0.94) * spec;
                gl_FragColor = vec4(min(rgb, vec3(1.0)), 1.0);
            }
        """
        _SHADER = ShaderProgram("arm_metal2", [VertexShader(vs), FragmentShader(fs)])
    except Exception:  # noqa: BLE001
        _SHADER = "shaded"   # 退回 pyqtgraph 内置光照
    return _SHADER


def here(name):
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), name)


def rot_y(v, angle):
    c, s = math.cos(angle), math.sin(angle)
    out = np.empty_like(v)
    out[:, 0] = c * v[:, 0] + s * v[:, 2]
    out[:, 1] = v[:, 1]
    out[:, 2] = -s * v[:, 0] + c * v[:, 2]
    return out


def _fatal(msg):
    """无控制台（pythonw）时也能看到错误。"""
    sys.stderr.write(msg + "\n")
    try:
        import tkinter as tk
        from tkinter import messagebox
        root = tk.Tk()
        root.withdraw()
        messagebox.showerror("3D OpenGL", msg)
        root.destroy()
    except Exception:  # noqa: BLE001
        pass


def _is_curved_part(name):
    """曲面件用平滑法线；平板/打印板/夹爪等保持硬边平面着色。"""
    if name in ("4310",):
        return True
    keys = ("轴承", "axk", "AXK", "61805", "MF148", "海绵吸盘", "达妙",
            "6248", "电机输出轴")
    return any(k in name for k in keys)


def _part_spec(name):
    """高光强度（写入顶点色 alpha，供自定义着色器当材质高光系数）。"""
    if any(k in name for k in ("轴承", "axk", "AXK", "61805", "MF148")):
        return 0.85
    if name == "4310" or any(k in name for k in ("达妙", "6248", "电机")):
        return 0.60
    if "吸盘" in name:
        return 0.15
    if any(k in name for k in ("铝方", "铝管", "铝方梁", "长杆")):
        return 0.50
    if "齿轮" in name:
        return 0.55
    if any(k in name for k in ("打印", "垫块", "大臂", "小臂", "夹爪", "法兰")):
        return 0.25
    return 0.35


def _feature_edges(V, F, gv_mask, angle_deg=38.0):
    """提取组内特征边（相邻面夹角大于阈值或边界边），返回 (M,2,3) 局部坐标。"""
    if len(F) == 0:
        return np.zeros((0, 2, 3), float)
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1)
    ln[ln < 1e-12] = 1.0
    n = n / ln[:, None]
    edge_map = {}
    for fi in range(len(F)):
        a, b, c = int(F[fi, 0]), int(F[fi, 1]), int(F[fi, 2])
        for u, v in ((a, b), (b, c), (c, a)):
            if u > v:
                u, v = v, u
            key = u * 1000003 + v
            rec = edge_map.get(key)
            if rec is None:
                edge_map[key] = [u, v, n[fi], True]
            else:
                cosang = float(np.dot(rec[2], n[fi]))
                rec[3] = (rec[3] and cosang > math.cos(math.radians(angle_deg)))
    cos_thr = math.cos(math.radians(angle_deg))
    out = []
    for u, v, nf, smooth in edge_map.values():
        if not smooth:
            if u in gv_mask and v in gv_mask:
                out.append((V[u], V[v]))
    # 边界边（只被一个面引用）也画出来：用计数补一遍更简单
    count = {}
    for fi in range(len(F)):
        a, b, c = int(F[fi, 0]), int(F[fi, 1]), int(F[fi, 2])
        for u, v in ((a, b), (b, c), (c, a)):
            if u > v:
                u, v = v, u
            count[(u, v)] = count.get((u, v), 0) + 1
    for (u, v), cnt in count.items():
        if cnt == 1 and u in gv_mask and v in gv_mask:
            out.append((V[u], V[v]))
    if not out:
        return np.zeros((0, 2, 3), float)
    return np.asarray(out, float)


def load_mesh():
    """读 npz 网格 + 补建腕部齿轮，返回分组渲染数据（平面/曲面分开 + 材质 + 特征边）。"""
    npz, meta = here(MESH_NPZ), here(MESH_JSON)
    if not (os.path.exists(npz) and os.path.exists(meta)):
        return None
    z = np.load(npz)
    V = z["v"].astype(float)
    F = z["f"].astype(int)
    m = json.load(open(meta, "r", encoding="utf-8"))
    parts = list(m["parts"])
    groups = list(m["groups"])
    piv = m.get("pivots") or []
    pivots = np.asarray(piv, float) if len(piv) == 4 else DEFAULT_PIVOTS.copy()

    vs, fs = [], []
    basev, basef = len(V), len(F)
    nv = nf = 0
    for cy in GEAR_Y:
        for i, (teeth, radius, cz) in enumerate(GEAR_SPEC):
            v, f = gear_mesh(teeth, radius, 7.0, GEAR_ANCHOR_X, cy, cz,
                             phase=(0.0, 0.17, 0.33)[i % 3])
            vs.append(v)
            fs.append(f + nv)
            parts.append({"name": "齿轮%dT" % teeth, "g": GEAR_GROUP,
                          "v0": basev + nv, "v1": basev + nv + len(v),
                          "f0": basef + nf, "f1": basef + nf + len(f)})
            nv += len(v)
            nf += len(f)
    if vs:
        V = np.vstack([V] + vs)
        F = np.vstack([F] + fs)

    # 顶点基础色 + alpha=材质高光系数；不再把固定光照烘进颜色（交给着色器实时算）
    rgba = np.zeros((len(V), 4), np.uint8)
    gv = np.zeros(len(V), np.int64)       # 关节组
    sv = np.zeros(len(V), bool)           # 是否曲面平滑
    for p in parts:
        c = rgb(part_color(p["name"], GROUP_COLORS[p["g"]]))
        spec = _part_spec(p["name"])
        a, b = p["v0"], p["v1"]
        rgba[a:b, 0] = int(c[0] * 255)
        rgba[a:b, 1] = int(c[1] * 255)
        rgba[a:b, 2] = int(c[2] * 255)
        rgba[a:b, 3] = max(8, min(255, int(spec * 255)))
        gv[a:b] = p["g"]
        sv[a:b] = _is_curved_part(p["name"])

    grp = []
    for g in range(len(groups)):
        # 组内拆成 平面(硬边)/曲面(平滑) 两个子网格，各自用自己的法线
        for smooth_flag in (False, True):
            mask = (gv == g) & (sv == smooth_flag)
            vi = np.where(mask)[0]
            if len(vi) == 0:
                continue
            remap = -np.ones(len(V), np.int64)
            remap[vi] = np.arange(len(vi))
            fi = np.where(mask[F[:, 0]])[0] if len(F) else np.zeros(0, int)
            if len(fi) == 0:
                continue
            grp.append({"g": g, "smooth": smooth_flag,
                        "verts": V[vi], "faces": remap[F[fi]], "colors": rgba[vi]})
    # 特征边（只给平面/薄板件画深色轮廓，让孔和板厚更清楚）
    feats = []
    for g in range(len(groups)):
        vi = np.where(gv == g)[0]
        if len(vi) == 0:
            feats.append(np.zeros((0, 2, 3), float))
            continue
        remap = -np.ones(len(V), np.int64)
        remap[vi] = np.arange(len(vi))
        fi = np.where(gv[F[:, 0]] == g)[0]
        # 平面件顶点集合（mask 用局部索引）
        flat_mask = {i for i in range(len(vi)) if not sv[vi[i]]}
        feats.append(_feature_edges(V[vi], remap[F[fi]], flat_mask, 38.0))

    piv_rel = [pivots[0]]
    for i in range(1, 4):
        piv_rel.append(pivots[i] - pivots[i - 1])
    gpiv0 = [pivots[GPIV_IDX[g]] for g in range(len(groups))]
    world0 = np.empty_like(V)
    for g in range(len(groups)):
        world0[gv == g] = V[gv == g] + np.asarray(gpiv0[g], float)
    return {"groups": grp, "pivots": pivots, "piv_rel": piv_rel,
            "names": groups, "feature_edges": feats,
            "n_faces": len(F), "n_parts": len(parts),
            "bb_min": world0.min(axis=0), "bb_max": world0.max(axis=0)}


def pivot_positions(model, cum):
    piv = [model["pivots"][0]]
    for i in range(3):
        piv.append(piv[-1] + rot_y(model["piv_rel"][i + 1].reshape(1, 3), cum[i + 1])[0])
    return np.asarray(piv, float)


def viewer_class():
    """Qt/pyqtgraph 都可用时才在运行时构造窗口类。"""
    class GLModelViewer(QtWidgets.QWidget):
        def __init__(self, model, feed_path=None):
            super().__init__()
            self.model = model
            self.feed_path = feed_path
            self.follow = False
            self.zero = np.zeros(4)
            self.q = np.zeros(4)
            self._last_follow_q = None
            self.setWindowTitle("三串臂 3D 模型（OpenGL）")
            self.resize(1060, 800)
            self._build_ui()
            self._build_scene()
            self.last_view = (20, 45)
            self.apply_view(20, 45, reset=False)
            self.update_pose(np.zeros(4))
            if self.feed_path:
                self.timer = QtCore.QTimer(self)
                self.timer.timeout.connect(self.poll_feed)
                self.timer.start(200)
            else:
                self.timer = None

        def _build_ui(self):
            box = QtWidgets.QVBoxLayout(self)
            box.setContentsMargins(6, 6, 6, 6)
            bar = QtWidgets.QHBoxLayout()
            box.addLayout(bar)
            self.follow_cb = QtWidgets.QCheckBox("跟随实机角度")
            self.follow_cb.setChecked(False)
            self.follow_cb.stateChanged.connect(self.on_follow)
            bar.addWidget(self.follow_cb)
            btn_zero = QtWidgets.QPushButton("以当前为零位")
            btn_zero.clicked.connect(self.capture_zero)
            bar.addWidget(btn_zero)
            btn_reset = QtWidgets.QPushButton("复位装配姿态")
            btn_reset.clicked.connect(self.reset_pose)
            bar.addWidget(btn_reset)
            for text, elev, azim in (("正视", 8, 90), ("侧视", 6, 0), ("俯视", 86, 90),
                                     ("底座", 16, 148), ("腕部", -8, -46)):
                b = QtWidgets.QPushButton(text)
                b.clicked.connect(lambda _c=False, e=elev, a=azim: self.apply_view(e, a))
                bar.addWidget(b)
            bar.addStretch(1)

            grid = QtWidgets.QGridLayout()
            box.addLayout(grid)
            self.sliders, self.vals = [], []
            for i, name in enumerate(("肩 M0", "肘 M1", "腕 M2", "夹爪 M3")):
                lab = QtWidgets.QLabel(name)
                grid.addWidget(lab, i, 0)
                s = QtWidgets.QSlider(QtCore.Qt.Horizontal)
                s.setMinimum(-1200)          # 0.1° 分辨率
                s.setMaximum(1200)
                s.setValue(0)
                s.valueChanged.connect(self.on_slider)
                grid.addWidget(s, i, 1)
                v = QtWidgets.QLabel("0°")
                v.setMinimumWidth(64)
                v.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                grid.addWidget(v, i, 2)
                self.sliders.append(s)
                self.vals.append(v)

            self.view = gl.GLViewWidget()
            self.view.setBackgroundColor(QtGui.QColor(24, 26, 29))
            self.view.setMinimumSize(640, 480)
            box.addWidget(self.view, 1)

            self.info = QtWidgets.QLabel(
                "零件 %d · 三角面 %d · 鼠标左键旋转 / 滚轮缩放 / 中键平移"
                % (self.model["n_parts"], self.model["n_faces"]))
            box.addWidget(self.info)

        def _build_scene(self):
            self.meshes = []
            shader = _get_shader()
            for grp in self.model["groups"]:
                md = gl.MeshData(vertexes=grp["verts"], faces=grp["faces"],
                                 vertexColors=grp["colors"])
                item = gl.GLMeshItem(meshdata=md, smooth=bool(grp.get("smooth")),
                                     drawEdges=False, computeNormals=True,
                                     glOptions="opaque", shader=shader)
                self.view.addItem(item)
                self.meshes.append(item)
            # 特征边：薄板/孔的轮廓线（让结构和镂空更清楚）
            self.edge_items = []
            for g, edges in enumerate(self.model.get("feature_edges", [])):
                if edges is None or len(edges) == 0:
                    continue
                item = gl.GLLinePlotItem(pos=edges.reshape(-1, 3),
                                         color=(0.06, 0.06, 0.07, 0.55),
                                         width=1.0, mode="lines", antialias=True,
                                         glOptions="translucent")
                self.view.addItem(item)
                self.edge_items.append((g, item, edges))
            # 地面网格 + 参考阴影平面
            lo = self.model["bb_min"]
            hi = self.model["bb_max"]
            self.center = (lo + hi) / 2.0
            self.distance = float(np.linalg.norm(hi - lo)) * 1.35
            try:
                grid = gl.GLGridItem()
                grid.setSize(x=1400, y=1400)
                grid.setSpacing(x=100, y=100)
                grid.setColor((115, 122, 130, 70))
                grid.translate(float(self.center[0]), float(self.center[1]),
                               float(lo[2]) - 12.0)
                self.view.addItem(grid)
            except Exception:  # noqa: BLE001
                pass
            try:
                floor = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=np.array([
                    [lo[0] - 250, lo[1] - 250, lo[2] - 14],
                    [hi[0] + 250, lo[1] - 250, lo[2] - 14],
                    [hi[0] + 250, hi[1] + 250, lo[2] - 14],
                    [lo[0] - 250, hi[1] + 250, lo[2] - 14]], float),
                    faces=np.array([[0, 1, 2], [0, 2, 3]], int)),
                    color=(10, 12, 15, 110), smooth=False, drawEdges=False,
                    glOptions="translucent")
                self.view.addItem(floor)
            except Exception:  # noqa: BLE001
                pass
            self.marker = gl.GLScatterPlotItem(
                pos=np.zeros((4, 3)), color=(0.08, 0.4, 0.9, 1.0),
                size=10, pxMode=True)
            self.view.addItem(self.marker)

        def apply_view(self, elev, azim, reset=True):
            self.last_view = (elev, azim)
            self.view.setCameraPosition(pos=Vector(*[float(c) for c in self.center]),
                                        distance=self.distance,
                                        elevation=float(elev), azimuth=float(azim))
            if reset:
                self.view.update()

        def slider_angles(self):
            return [math.radians(s.value() / 10.0) for s in self.sliders]

        def on_slider(self, _v=None):
            if self.follow:
                return
            self.update_pose(self.slider_angles())

        def _read_feed(self):
            """返回最新的 4 轴实测角；文件不存在/过期/损坏返回 None。"""
            if not self.feed_path:
                return None
            try:
                with open(self.feed_path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                q = [float(x) for x in data["q"][:4]]
                t = float(data.get("t") or 0.0)
            except Exception:  # noqa: BLE001
                return None
            if len(q) < 4 or time.time() - t > FEED_STALE_S:
                return None
            return np.asarray(q, float)

        def on_follow(self, state):
            self.follow = bool(state)
            if self.follow:
                q = self._read_feed()
                if q is None:
                    q = self._last_follow_q
                if q is None:
                    q = np.zeros(4)
                self.zero = np.asarray(q, float).copy()
                if self.feed_path:
                    self.poll_feed()
            else:
                for s in self.sliders:
                    s.blockSignals(True)
                    s.setValue(0)
                    s.blockSignals(False)
                for v in self.vals:
                    v.setText("0°")
                self.zero = np.zeros(4)
                self.update_pose(np.zeros(4))

        def capture_zero(self):
            if self.follow:
                q = self._read_feed()
                if q is None:
                    q = self._last_follow_q
                if q is None:
                    self.info.setText("还没有实测角度可归零（等主程序写 arm_pose_feed.json）")
                    return
                self.zero = np.asarray(q, float).copy()
                self.info.setText("已按当前实机角度归零")
                self.update_pose(self.q)
            else:
                self.zero = np.zeros(4)
                for s in self.sliders:
                    s.blockSignals(True)
                    s.setValue(0)
                    s.blockSignals(False)
                for v in self.vals:
                    v.setText("0°")
                self.update_pose(np.zeros(4))

        def reset_pose(self):
            self.capture_zero()

        def update_pose(self, q):
            q = np.asarray(q, float).reshape(4)
            self.q = q.copy()
            rel = [q[i] - self.zero[i] for i in range(4)]
            cum = [0.0, rel[0], rel[0] + rel[1], rel[0] + rel[1] + rel[2],
                   rel[0] + rel[1] + rel[2] + rel[3]]
            piv = pivot_positions(self.model, cum)
            for item, grp in zip(self.meshes, self.model["groups"]):
                if grp["verts"].size == 0:
                    continue
                g = grp["g"]
                world = rot_y(grp["verts"], cum[g]) + piv[GPIV_IDX[g]]
                md = gl.MeshData(vertexes=world, faces=grp["faces"],
                                 vertexColors=grp["colors"])
                item.setMeshData(meshdata=md)
            for g, item, edges in getattr(self, "edge_items", []):
                w = rot_y(edges.reshape(-1, 3), cum[g]).reshape(-1, 2, 3) \
                    + piv[GPIV_IDX[g]]
                item.setData(pos=w.reshape(-1, 3))
            self.marker.setData(pos=piv, color=(0.08, 0.4, 0.9, 1.0), size=10,
                                pxMode=True)
            if self.follow:
                for i, v in enumerate(self.vals):
                    v.setText("%+.0f°" % math.degrees(rel[i]))
            self.view.update()

        def poll_feed(self):
            if not self.follow or not self.feed_path:
                return
            q = self._read_feed()
            if q is None:
                self.info.setText("等待 arm_pose_feed.json 实测角度（主程序写文件后自动跟上；"
                                  "超过 %.0f s 未更新即视为断开）" % FEED_STALE_S)
                return
            self._last_follow_q = q
            self.info.setText(
                "实测角 " + " / ".join("%.1f°" % math.degrees(x) for x in q)
                + " · 零件 %d · 三角面 %d" % (self.model["n_parts"],
                                             self.model["n_faces"]))
            self.update_pose(q)

        def closeEvent(self, ev):
            if self.timer is not None:
                self.timer.stop()
            super().closeEvent(ev)

    return GLModelViewer


def main(argv=None):
    ap = argparse.ArgumentParser(description="三串臂装配 OpenGL 查看器")
    ap.add_argument("--feed", default=None,
                    help="arm_pose_feed.json 路径（跟随实机角度）")
    args = ap.parse_args(argv)

    if QtWidgets is None:
        _fatal("缺少 OpenGL 依赖（%s）。\n当前 Python：%s\n\n请在这个 Python 里运行:\n"
               "    \"%s\" -m pip install -r requirements-gl.txt\n\n"
               "装好后重试；也可以继续用 matplotlib 版“3D真实模型”。"
               % (_IMPORT_ERROR, sys.executable, sys.executable))
        return 1

    model = load_mesh()
    if model is None:
        _fatal("缺少 %s / %s，OpenGL 版需要实体网格。\n可继续使用 matplotlib 版“3D真实模型”。"
               % (MESH_NPZ, MESH_JSON))
        return 2

    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_UseDesktopOpenGL, True)
    try:
        # 4x MSAA 抗锯齿
        fmt = QtGui.QSurfaceFormat()
        fmt.setSamples(4)
        QtGui.QSurfaceFormat.setDefaultFormat(fmt)
    except Exception:  # noqa: BLE001
        pass
    app = QtWidgets.QApplication(sys.argv[:1])
    try:
        win = viewer_class()(model, args.feed)
    except Exception as exc:  # noqa: BLE001
        _fatal("OpenGL 初始化失败：%s\n可能是显卡驱动/远程桌面不支持 OpenGL，"
               "可继续用 matplotlib 版。" % exc)
        return 3
    win.show()
    win.raise_()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""3D骨架示意窗口（已改为使用重建后的三串臂实测网格，不再画粗糙的三段棍子）。

保留 SkeletonWindow 这个类名与 DEFAULT_GEOMETRY/load_geometry，兼容 arm_debug_window.py
和 app_tools.py 的调用。
"""
from __future__ import annotations

import json
import os

from arm_model_window import ArmModelWindow

# 兼容旧设置页读取：骨架臂长默认值（来自三串臂实测；真实模型现在直接读网格缓存）
DEFAULT_GEOMETRY = {"arm1": 0.422, "arm2": 0.230, "arm3": 0.120, "jaw": 0.100,
                    "source": "三串臂.STEP 实测"}


def _settings_path():
    return os.path.join(os.getcwd(), "app_settings.json")


def load_geometry():
    """读取 app_settings.json 的 arm_geometry（保留给设置页/旧调用）。"""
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


class SkeletonWindow(ArmModelWindow):
    """原“3D骨架示意”窗口，直接复用真实网格窗口（LOD 流畅模式），
    这样也能跟随 M0~M3 实测角度，但不再缺失/粗糙。"""

    def __init__(self, parent, plot=None, mesh=None):
        super().__init__(parent, plot, mesh)
        try:
            self.top.title("3D骨架示意 - 三串臂实测网格")
        except Exception:
            pass

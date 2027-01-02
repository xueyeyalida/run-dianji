#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""APP工具窗口：图表工具、历史文件、命令历史/快捷命令、设置、报告。"""
from __future__ import annotations

import csv
import glob
import json
import os
import subprocess
import sys
import time

import tkinter as tk
from tkinter import ttk, filedialog, messagebox, simpledialog

_VENDOR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vendor")
if os.path.isdir(_VENDOR) and _VENDOR not in sys.path:
    sys.path.insert(0, _VENDOR)
try:
    from tkinterdnd2 import TkinterDnD, DND_FILES
except Exception:  # noqa: BLE001
    TkinterDnD = None
    DND_FILES = None


def _settings_path():
    return os.path.join(os.getcwd(), "app_settings.json")


def load_app_settings():
    try:
        with open(_settings_path(), "r", encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def save_app_settings(data):
    with open(_settings_path(), "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


def _history_meta_path():
    return os.path.join(os.getcwd(), "history_meta.json")


def load_history_meta():
    try:
        with open(_history_meta_path(), "r", encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def save_history_meta(data):
    with open(_history_meta_path(), "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)


class ToolsWindow:
    def __init__(self, parent, plot, reader, cmd_history, csv_path):
        self.plot = plot
        self.reader = reader
        self.cmd_history = cmd_history
        self.csv_path = csv_path
        self._extra_history_paths = []
        self._last_cmd_count = -1
        self.font = ("Microsoft YaHei UI", 12)
        self.closed = False
        self._log_after_id = None
        self.top = tk.Toplevel(parent)
        self.top.title("T-0008 工具")
        self.top.geometry("980x760")
        self.top.minsize(900, 700)
        self.top.option_add("*Font", "{Microsoft YaHei UI} 12")
        self.top.resizable(True, True)
        self.top.protocol("WM_DELETE_WINDOW", self.close)
        self.top.bind("<Destroy>", self._on_destroy, add="+")
        self._build()
        self._setup_dnd()
        self._log_after_id = self.top.after(600, self.refresh_logs)

    def _on_destroy(self, event=None):
        # 无论窗口是怎么被销毁的，都清掉主窗口的引用，保证“工具”按钮能再次打开。
        if event is not None and getattr(event, "widget", None) is not self.top:
            return
        self.closed = True
        try:
            if getattr(self.plot, "tools_window", None) is self:
                self.plot.tools_window = None
        except Exception:
            pass

    def close(self):
        if self.closed:
            try:
                self.top.destroy()
            except Exception:
                pass
            return
        self.closed = True
        try:
            if self._log_after_id is not None:
                self.top.after_cancel(self._log_after_id)
                self._log_after_id = None
        except Exception:
            pass
        self._on_destroy()
        try:
            self.top.destroy()
        except Exception:
            pass

    def refresh_logs(self):
        if getattr(self, "closed", False):
            return
        try:
            if not self.top.winfo_exists():
                return
        except Exception:
            return
        query = self.log_filter_var.get().strip().lower()
        lines = self.reader.get_recent_lines()
        if query:
            lines = [x for x in lines if query in x.lower()]
        if len(self.cmd_history) != self._last_cmd_count:
            self._last_cmd_count = len(self.cmd_history)
            self.refresh_commands()
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", tk.END)
        self.log_text.insert("1.0", "\n".join(lines[-300:]))
        self.log_text.configure(state="disabled")
        if not self.closed:
            try:
                self._log_after_id = self.top.after(700, self.refresh_logs)
            except Exception:
                pass

    def _setup_dnd(self):
        if TkinterDnD is None:
            return
        try:
            TkinterDnD.require(self.top)
            self.history_list.drop_target_register(DND_FILES)
            self.history_list.dnd_bind("<<Drop>>", self.on_history_drop)
        except Exception:
            pass

    def on_history_drop(self, event):
        try:
            paths = list(self.top.tk.splitlist(event.data))
        except Exception:
            return None
        existing = {os.path.abspath(p) for p in glob.glob("*.csv")}
        existing.update(os.path.abspath(p) for p in self._extra_history_paths)
        for path in paths:
            if not path.lower().endswith(".csv"):
                continue
            ap = os.path.abspath(path)
            if ap in existing:
                continue
            self._extra_history_paths.append(path)
            existing.add(ap)
            self.history_list.insert(tk.END, path)
        return "COPY"

    def _build(self):
        nb = ttk.Notebook(self.top)
        nb.pack(fill="both", expand=True, padx=8, pady=8)
        self.nb = nb

        # 图表
        tab = ttk.Frame(nb)
        nb.add(tab, text="图表")
        tk.Label(tab, text="缩放/平移用窗口底部Matplotlib工具栏；以下为快捷操作。",
                 font=self.font).pack(anchor="w", padx=10, pady=(10, 6))
        box = tk.Frame(tab)
        box.pack(fill="x", padx=10, pady=4)
        self.freeze_btn = tk.Button(box, text="冻结曲线", font=self.font,
                                    command=self.toggle_freeze)
        self.freeze_btn.pack(side="left", padx=4, pady=4)
        self.cursor_btn = tk.Button(box, text="十字光标 开", font=self.font,
                                    command=self.toggle_cursor)
        self.cursor_btn.pack(side="left", padx=4, pady=4)
        self.auto_y_btn = tk.Button(box, text="自动Y轴 开", font=self.font,
                                    command=self.toggle_auto_y)
        self.auto_y_btn.pack(side="left", padx=4, pady=4)
        tk.Button(tab, text="导出当前时间范围CSV", font=self.font,
                  command=self.export_range).pack(anchor="w", padx=10, pady=6)
        tk.Button(tab, text="保存当前截图", font=self.font,
                  command=self.save_screenshot).pack(anchor="w", padx=10, pady=6)
        tk.Label(tab, text="3D 骨架/真实模型已移到「机械臂」窗口的「3D 模型」页。",
                 font=self.font, fg="#555555").pack(anchor="w", padx=10, pady=(10, 6))

        # 历史
        tab2 = ttk.Frame(nb)
        nb.add(tab2, text="历史数据")
        row = tk.Frame(tab2)
        row.pack(fill="x", padx=8, pady=8)
        tk.Label(row, text="搜索:", font=self.font).pack(side="left")
        self.search_var = tk.StringVar()
        tk.Entry(row, textvariable=self.search_var, width=30,
                 font=self.font).pack(side="left", padx=6)
        tk.Button(row, text="刷新", font=self.font,
                  command=self.refresh_history).pack(side="left", padx=4)
        self.history_list = tk.Listbox(tab2, selectmode="extended",
                                       font=("Consolas", 11))
        self.history_list.pack(fill="both", expand=True, padx=8, pady=4)
        self.history_list.bind("<Double-Button-1>", lambda _e: self.open_history())
        self.history_info = tk.Label(tab2, text="", font=self.font,
                                     anchor="w", fg="#555555")
        self.history_info.pack(fill="x", padx=8)
        buttons = tk.Frame(tab2)
        buttons.pack(fill="x", padx=8, pady=8)
        tk.Button(buttons, text="打开选中", font=self.font,
                  command=self.open_history).pack(side="left", padx=2)
        tk.Button(buttons, text="打开两个对比", font=self.font,
                  command=self.open_two_history).pack(side="left", padx=2)
        tk.Button(buttons, text="删除", font=self.font,
                  command=self.delete_history).pack(side="left", padx=2)
        tk.Button(buttons, text="重命名", font=self.font,
                  command=self.rename_history).pack(side="left", padx=2)
        tagrow = tk.Frame(tab2)
        tagrow.pack(fill="x", padx=8, pady=(0, 6))
        tk.Label(tagrow, text="标签/备注:", font=self.font).pack(side="left")
        self.tag_var = tk.StringVar()
        tk.Entry(tagrow, textvariable=self.tag_var, font=self.font).pack(
            side="left", fill="x", expand=True, padx=6)
        tk.Button(tagrow, text="保存标签", font=self.font,
                  command=self.save_tag).pack(side="left")
        self.history_meta = load_history_meta()
        self.history_list.bind("<<ListboxSelect>>", self._on_history_select)

        # 命令
        tab3 = ttk.Frame(nb)
        nb.add(tab3, text="命令")
        tk.Label(tab3, text="最近提交过的命令（双击发送）", font=self.font).pack(
            anchor="w", padx=8, pady=(8, 2))
        self.cmd_list = tk.Listbox(tab3, height=10, font=("Consolas", 11))
        self.cmd_list.pack(fill="both", expand=True, padx=8, pady=4)
        self.cmd_list.bind("<Double-Button-1>", lambda _e: self.send_selected_cmd())
        quick = tk.Frame(tab3)
        quick.pack(fill="x", padx=8, pady=4)
        for t in ("log on", "status", "arm status", "job", "all disable", "estop"):
            tk.Button(quick, text=t, font=self.font,
                      command=lambda x=t: self.reader.send_cmd(x)).pack(
                side="left", padx=2)
        row3 = tk.Frame(tab3)
        row3.pack(fill="x", padx=8, pady=8)
        self.cmd_var = tk.StringVar()
        self.cmd_combo = ttk.Combobox(
            row3, textvariable=self.cmd_var, font=("Consolas", 12),
            values=["log on", "log off", "status", "arm status", "job",
                    "all enable", "all disable", "all stop", "estop",
                    "turns 1 0.2", "turns 1 -0.2", "arm pose show 0"])
        self.cmd_combo.pack(side="left", fill="x", expand=True)
        tk.Button(row3, text="发送", font=self.font,
                  command=self.send_cmd).pack(side="left", padx=4)
        tk.Button(row3, text="发送选中", font=self.font,
                  command=self.send_selected_cmd).pack(side="left", padx=4)

        filter_row = tk.Frame(tab3)
        filter_row.pack(fill="x", padx=8, pady=(8, 2))
        tk.Label(filter_row, text="日志过滤:", font=self.font).pack(side="left")
        self.log_filter_var = tk.StringVar()
        tk.Entry(filter_row, textvariable=self.log_filter_var, font=self.font).pack(
            side="left", fill="x", expand=True, padx=6)
        tk.Button(filter_row, text="刷新日志", font=self.font,
                  command=self.refresh_logs).pack(side="left")
        self.log_text = tk.Text(tab3, height=9, font=("Consolas", 11),
                                state="disabled")
        self.log_text.pack(fill="both", expand=True, padx=8, pady=4)

        # 设置
        tab4 = ttk.Frame(nb)
        nb.add(tab4, text="设置")
        self.settings = load_app_settings()
        self.port_var = tk.StringVar(value=self.settings.get("port", ""))
        self.out_var = tk.StringVar(value=self.settings.get("out_dir", ""))
        self.axis_var = tk.StringVar(value=str(self.settings.get("default_axis", 0)))
        theme = self.settings.get("theme", "浅色")
        self.theme_var = tk.StringVar(value=theme if theme in ("浅色", "深色") else "浅色")
        try:
            scale_now = float(self.settings.get("font_scale", 1.0))
        except (TypeError, ValueError):
            scale_now = 1.0
        self.scale_var = tk.StringVar(value=f"{scale_now:g}")
        tk.Label(tab4, text="默认串口（留空自动）", font=self.font).grid(
            row=0, column=0, sticky="w", padx=10, pady=6)
        tk.Entry(tab4, textvariable=self.port_var, width=20,
                 font=self.font).grid(row=0, column=1, sticky="w", padx=10, pady=6)
        tk.Label(tab4, text="默认输出目录（留空当前目录）", font=self.font).grid(
            row=1, column=0, sticky="w", padx=10, pady=6)
        tk.Entry(tab4, textvariable=self.out_var, width=60,
                 font=self.font).grid(row=1, column=1, sticky="w", padx=10, pady=6)
        tk.Label(tab4, text="默认轴号", font=self.font).grid(
            row=2, column=0, sticky="w", padx=10, pady=6)
        tk.Spinbox(tab4, from_=0, to=7, textvariable=self.axis_var,
                   width=6, font=self.font).grid(row=2, column=1, sticky="w",
                                                 padx=10, pady=6)
        tk.Label(tab4, text="主题", font=self.font).grid(
            row=3, column=0, sticky="w", padx=10, pady=6)
        ttk.Combobox(tab4, textvariable=self.theme_var, values=["浅色", "深色"],
                     state="readonly", width=8).grid(row=3, column=1, sticky="w",
                                                    padx=10, pady=6)
        tk.Label(tab4, text="字号档位", font=self.font).grid(
            row=4, column=0, sticky="w", padx=10, pady=6)
        ttk.Combobox(tab4, textvariable=self.scale_var,
                     values=["1", "1.15", "1.3"], state="readonly", width=8).grid(
            row=4, column=1, sticky="w", padx=10, pady=6)
        geom = self.settings.get("arm_geometry") or {}
        try:
            from skeleton_window import DEFAULT_GEOMETRY
            base = dict(DEFAULT_GEOMETRY)
        except Exception:  # noqa: BLE001
            base = {"arm1": 0.422, "arm2": 0.230, "arm3": 0.120, "jaw": 0.100}
        self.arm_vars = {}
        arm_row = tk.Frame(tab4)
        arm_row.grid(row=5, column=0, columnspan=2, sticky="w", padx=10, pady=6)
        tk.Label(arm_row, text="骨架臂长(mm) 肩-肘 / 肘-腕 / 腕-末端 / 夹爪:",
                 font=self.font).pack(side="left")
        for key in ("arm1", "arm2", "arm3", "jaw"):
            try:
                val = float(geom.get(key, base.get(key, 0.1)))
            except (TypeError, ValueError):
                val = float(base.get(key, 0.1))
            var = tk.StringVar(value=f"{val * 1000:.0f}")
            self.arm_vars[key] = var
            tk.Entry(arm_row, textvariable=var, width=6,
                     font=self.font).pack(side="left", padx=4)
        alarms = self.settings.get("alarms") or {}
        recon = self.settings.get("reconnect") or {}
        try:
            from telemetry_plot import ALARM_DEFAULTS, RECONNECT_DEFAULTS
            alarm_base = dict(ALARM_DEFAULTS)
            recon_base = dict(RECONNECT_DEFAULTS)
        except Exception:  # noqa: BLE001
            alarm_base = {"t_mos": 85.0, "t_rotor": 110.0, "follow_err": 0.35, "loss": 5.0}
            recon_base = {"base": 3.0, "max": 30.0}
        self.alarm_vars = {}
        self.recon_vars = {}
        limit_row = tk.Frame(tab4)
        limit_row.grid(row=6, column=0, columnspan=2, sticky="w", padx=10, pady=6)
        tk.Label(limit_row, text="告警阈值 MOS°C / 转子°C / 跟随误差rad / 丢包%:",
                 font=self.font).pack(side="left")
        for key in ("t_mos", "t_rotor", "follow_err", "loss"):
            try:
                val = float(alarms.get(key, alarm_base.get(key, 0.0)))
            except (TypeError, ValueError):
                val = float(alarm_base.get(key, 0.0))
            var = tk.StringVar(value=f"{val:g}")
            self.alarm_vars[key] = var
            tk.Entry(limit_row, textvariable=var, width=7,
                     font=self.font).pack(side="left", padx=3)
        recon_row = tk.Frame(tab4)
        recon_row.grid(row=7, column=0, columnspan=2, sticky="w", padx=10, pady=6)
        tk.Label(recon_row, text="断线重连 起始s / 最大s:",
                 font=self.font).pack(side="left")
        for key in ("base", "max"):
            try:
                val = float(recon.get(key, recon_base.get(key, 3.0)))
            except (TypeError, ValueError):
                val = float(recon_base.get(key, 3.0))
            var = tk.StringVar(value=f"{val:g}")
            self.recon_vars[key] = var
            tk.Entry(recon_row, textvariable=var, width=7,
                     font=self.font).pack(side="left", padx=3)
        tk.Button(tab4, text="应用并保存（主题/字号立即生效）", font=self.font,
                  command=self.save_settings).grid(row=8, column=0, columnspan=2,
                                                   sticky="w", padx=10, pady=10)
        tk.Label(tab4, text="默认串口/输出目录/默认轴下次启动生效；"
                            "主题与字号保存后立即作用于曲线窗口，历史回放窗口按同一设置显示；"
                            "骨架臂长默认取三串臂STEP实测值，改完对已打开的3D骨架立即生效；"
                            "告警阈值与重连间隔下次启动生效。",
                 fg="#555555", font=self.font).grid(row=9, column=0, columnspan=2,
                                                    sticky="w", padx=10)

        # 报告
        tab5 = ttk.Frame(nb)
        nb.add(tab5, text="报告")
        tk.Label(tab5, text="从当前实时CSV生成HTML测试报告", font=self.font).pack(
            anchor="w", padx=10, pady=10)
        tk.Button(tab5, text="生成当前CSV报告", font=self.font,
                  command=self.make_report).pack(anchor="w", padx=10, pady=6)

        self.refresh_history()
        self.refresh_commands()

    # 图表
    def toggle_freeze(self):
        self.plot.set_frozen(not self.plot.user_frozen)
        self.freeze_btn.configure(text="继续曲线" if self.plot.user_frozen else "冻结曲线")

    def toggle_cursor(self):
        self.plot.set_cursor_enabled(not self.plot.cursor_enabled)
        self.cursor_btn.configure(
            text="十字光标 开" if self.plot.cursor_enabled else "十字光标 关")

    def toggle_auto_y(self):
        self.plot.set_auto_y(not self.plot.auto_y)
        self.auto_y_btn.configure(
            text="自动Y轴 开" if self.plot.auto_y else "自动Y轴 关")

    def export_range(self):
        path = filedialog.asksaveasfilename(
            parent=self.top, defaultextension=".csv",
            filetypes=[("CSV", "*.csv")], title="导出当前时间范围")
        if not path:
            return
        x0, x1 = self.plot.ax.get_xlim()
        from telemetry_plot import MULTI_FIELDS
        n = 0
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(MULTI_FIELDS)
            for axis in sorted(self.plot.axis_data):
                d = self.plot.axis_data[axis]
                for i, tsec in enumerate(d["t"]):
                    if not (x0 <= tsec <= x1):
                        continue
                    row = [axis, tsec * 1e6, d["pos"][i], d["vel"][i],
                           d["torque"][i], d["t_mos"][i], d["t_rotor"][i],
                           d["fb_err"][i], d["online"][i], d["enabled"][i],
                           d["p_des"][i], d["v_des"][i], d["kp"][i],
                           d["kd"][i], d["t_ff"][i]]
                    w.writerow(row)
                    n += 1
        messagebox.showinfo("导出完成", f"已写入 {n} 行:\n{path}", parent=self.top)

    def save_screenshot(self):
        path = filedialog.asksaveasfilename(
            parent=self.top, defaultextension=".png",
            filetypes=[("PNG", "*.png")], title="保存当前截图")
        if not path:
            return
        self.plot.fig.savefig(path, dpi=150)
        messagebox.showinfo("截图", f"已保存:\n{path}", parent=self.top)

    # 历史
    def refresh_history(self):
        query = self.search_var.get().strip().lower()
        self._extra_history_paths = [p for p in self._extra_history_paths
                                     if os.path.exists(p)]
        paths = list(dict.fromkeys(glob.glob("*.csv") +
                                   self._extra_history_paths))
        self._history_files = []
        for p in paths:
            if query:
                hay = (p + " " + str(self.history_meta.get(p, ""))).lower()
                if query not in hay:
                    continue
            try:
                self._history_files.append((os.path.getmtime(p), p))
            except OSError:
                pass
        self._history_files.sort(reverse=True)
        self.history_list.delete(0, tk.END)
        for _, p in self._history_files:
            self.history_list.insert(tk.END, p)

    def _on_history_select(self, _event=None):
        sel = self.history_list.curselection()
        if not sel:
            return
        p = self.history_list.get(sel[0])
        try:
            st = os.stat(p)
            tags = str(self.history_meta.get(p, ""))
            self.tag_var.set(tags)
            self.history_info.configure(
                text=f"{p} | {st.st_size/1024:.0f}KB | "
                     f"{time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(st.st_mtime))}"
                     + (f" | 标签: {tags}" if tags else ""))
        except OSError:
            pass

    def save_tag(self):
        sel = self.history_list.curselection()
        if not sel:
            return
        p = self.history_list.get(sel[0])
        self.history_meta[p] = self.tag_var.get().strip()
        save_history_meta(self.history_meta)
        self.refresh_history()
        self.history_info.configure(text=f"{p} | 标签已保存: {self.history_meta[p]}")

    def open_history(self):
        for p in self.history_list.curselection():
            self._open_csv(self.history_list.get(p))

    def open_two_history(self):
        sel = self.history_list.curselection()
        if len(sel) != 2:
            messagebox.showinfo("对比", "请选择恰好两个CSV", parent=self.top)
            return
        p1 = self.history_list.get(sel[0])
        p2 = self.history_list.get(sel[1])
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "telemetry_plot.py")
        subprocess.Popen([sys.executable, script, "--compare", p1, p2,
                          "--compare-axis", str(self.plot.selected_axis)])

    def _open_csv(self, path):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "telemetry_plot.py")
        subprocess.Popen([sys.executable, script, "--csv", path])

    def delete_history(self):
        sel = self.history_list.curselection()
        if not sel:
            return
        if not messagebox.askyesno("删除", f"删除选中的 {len(sel)} 个CSV？",
                                   parent=self.top):
            return
        paths = [self.history_list.get(i) for i in sel]
        for p in paths:
            try:
                os.remove(p)
                self.history_meta.pop(p, None)
            except OSError as exc:
                messagebox.showerror("删除失败", str(exc), parent=self.top)
        save_history_meta(self.history_meta)
        self.refresh_history()

    def rename_history(self):
        sel = self.history_list.curselection()
        if len(sel) != 1:
            return
        old = self.history_list.get(sel[0])
        new = simpledialog.askstring("重命名", "新文件名:", initialvalue=old,
                                     parent=self.top)
        if new and new != old:
            try:
                os.rename(old, new)
                if old in self.history_meta:
                    self.history_meta[new] = self.history_meta.pop(old)
                    save_history_meta(self.history_meta)
                if old in self._extra_history_paths:
                    self._extra_history_paths = [
                        new if p == old else p for p in self._extra_history_paths]
            except OSError as exc:
                messagebox.showerror("重命名失败", str(exc), parent=self.top)
            self.refresh_history()

    # 命令
    def refresh_commands(self):
        self.cmd_list.delete(0, tk.END)
        for c in reversed(self.cmd_history[-50:]):
            self.cmd_list.insert(tk.END, c)

    def send_cmd(self):
        t = self.cmd_var.get().strip()
        if not t:
            return
        self.reader.send_cmd(t)
        self.cmd_history.append(t)
        self.cmd_var.set("")
        self.refresh_commands()

    def send_selected_cmd(self):
        sel = self.cmd_list.curselection()
        if sel:
            self.reader.send_cmd(self.cmd_list.get(sel[0]))

    # 设置
    def save_settings(self):
        data = load_app_settings()
        data["port"] = self.port_var.get().strip()
        data["out_dir"] = self.out_var.get().strip()
        try:
            data["default_axis"] = int(self.axis_var.get())
        except ValueError:
            data["default_axis"] = 0
        data["theme"] = self.theme_var.get()
        try:
            data["font_scale"] = float(self.scale_var.get())
        except ValueError:
            data["font_scale"] = 1.0
        geom = {}
        for key, var in getattr(self, "arm_vars", {}).items():
            try:
                mm = float(var.get())
            except ValueError:
                continue
            if 10.0 <= mm <= 3000.0:
                geom[key] = mm / 1000.0
        if geom:
            geom["source"] = "三串臂.STEP 实测/手改"
            data["arm_geometry"] = geom
        alarms = {}
        for key, var in getattr(self, "alarm_vars", {}).items():
            try:
                val = float(var.get())
            except ValueError:
                continue
            if val > 0.0:
                alarms[key] = val
        if alarms:
            data["alarms"] = alarms
        recon = {}
        for key, var in getattr(self, "recon_vars", {}).items():
            try:
                val = float(var.get())
            except ValueError:
                continue
            if 0.2 <= val <= 120.0:
                recon[key] = val
        if recon:
            if "max" in recon and "base" in recon:
                recon["max"] = max(recon["max"], recon["base"])
            data["reconnect"] = recon
        save_app_settings(data)
        # 主题/字号立即作用到当前曲线窗口；保存失败不影响数据采集。
        applied = False
        try:
            self.plot.apply_display(data["theme"], data["font_scale"])
            applied = True
        except Exception:  # noqa: BLE001
            applied = False
        skel = getattr(self, "skeleton", None)
        if skel is not None and not getattr(skel, "closed", True) and geom:
            try:
                skel.set_geometry(geom)
            except Exception:  # noqa: BLE001
                pass
        messagebox.showinfo(
            "设置",
            "已保存。主题/字号已立即应用。" if applied
            else "已保存。主题/字号将在下次启动时生效。",
            parent=self.top)

    # 报告
    def make_report(self):
        try:
            with open(self.csv_path, "r", encoding="utf-8", errors="replace") as f:
                rows = max(0, sum(1 for _ in f) - 1)
        except OSError as exc:
            messagebox.showerror("报告", str(exc), parent=self.top)
            return
        out = os.path.join(os.getcwd(), "reports")
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, f"report_{time.strftime('%Y%m%d_%H%M%S')}.html")
        fault_rows = "".join(
            f"<tr><td>{t:.2f}</td><td>轴{a}</td><td>{int(c)}</td></tr>"
            for t, a, c in getattr(self.plot, "fault_events", []))
        j = ", ".join(f"{v:.6f}" for v in getattr(self.plot, "inertia_j", []))
        html = f"""<!doctype html><meta charset="utf-8">
<h1>T-0008 测试报告</h1>
<p>时间: {time.strftime('%Y-%m-%d %H:%M:%S')}</p>
<p>CSV: {os.path.abspath(self.csv_path)}</p>
<p>数据行数: {rows}</p>
<p>J: {j}</p>
<h2>故障事件</h2>
<table border="1"><tr><th>t(s)</th><th>轴</th><th>fb_err</th></tr>
{fault_rows or '<tr><td colspan="3">无</td></tr>'}</table>
<h2>事件</h2>
<ul>{''.join(f'<li>{t:.2f}s {e}</li>' for t, e in getattr(self.plot, 'events', []))}</ul>
"""
        with open(path, "w", encoding="utf-8") as f:
            f.write(html)
        messagebox.showinfo("报告", f"已生成:\n{path}", parent=self.top)

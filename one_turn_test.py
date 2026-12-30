#!/usr/bin/env python3
"""单圈测试脚本：选择轴/速度/方向，自动记录这一圈并保存CSV。

固件需要支持 signed turns：
    turns 1 -0.2    # 反方向一圈
    turns 1  0.2    # 正方向一圈
"""
from __future__ import annotations

import argparse
import csv
import datetime
import os
import re
import sys
import time

import serial
import serial.tools.list_ports

try:
    import tkinter as tk
    from tkinter import ttk, messagebox
except Exception:  # noqa: BLE001
    tk = None
    ttk = None
    messagebox = None

# 与 telemetry_plot.py / telemetry.c 的 TEL2 格式保持一致。
FIELDS = ["axis", "t_us", "pos", "vel", "torque", "t_mos", "t_rotor",
          "fb_err", "online", "enabled", "p_des", "v_des", "kp", "kd", "t_ff"]
DEFAULT_SPEED = 0.20
MIN_SPEED = 0.05
MAX_SPEED = 0.50


def _is_esp(port) -> bool:
    desc = (port.description or "").upper()
    return (getattr(port, "vid", None) == 0x303A or "ESP32" in desc
            or "JTAG" in desc or "USB 串行设备" in desc
            or "USB SERIAL" in desc)


def _ports():
    return list(serial.tools.list_ports.comports())


def find_port():
    ports = _ports()
    esp = [p for p in ports if _is_esp(p)]
    if len(esp) == 1:
        return esp[0].device
    if len(esp) > 1:
        return None
    usb = [p for p in ports if "USB" in (p.description or "").upper()]
    if len(usb) == 1:
        return usb[0].device
    return None


def ask_params(default_axis=0, default_speed=DEFAULT_SPEED, direction="+",
               default_port=None):
    """一个窗口选择串口、轴、速度、方向；可刷新串口。"""
    if tk is None:
        raise RuntimeError("没有 tkinter，请用命令行参数 --port/--axis/--speed/--direction")
    root = tk.Tk()
    root.title("达妙电机 单圈测试")
    root.geometry("920x620")
    root.minsize(840, 560)
    root.resizable(True, True)
    root.option_add("*Font", "{Microsoft YaHei UI} 13")
    style = ttk.Style(root)
    font = ("Microsoft YaHei UI", 13)
    style.configure("TLabel", font=font)
    style.configure("TButton", font=font)
    style.configure("TRadiobutton", font=font)
    style.configure("TEntry", font=font)
    style.configure("TSpinbox", font=font)
    style.configure("TCombobox", font=font)

    ports_now = _ports()
    preferred = default_port or find_port()
    port_var = tk.StringVar()
    axis_var = tk.StringVar(value=str(default_axis))
    speed_var = tk.StringVar(value=f"{default_speed:.3f}")
    dir_var = tk.StringVar(value=direction)

    frame = ttk.Frame(root, padding=20)
    frame.pack(fill="both", expand=True)
    ttk.Label(frame, text="串口:").grid(row=0, column=0, sticky="w", pady=8)
    port_box = ttk.Combobox(frame, textvariable=port_var, width=60,
                            values=[f"{p.device}  {p.description}" for p in ports_now],
                            state="normal")
    port_box.grid(row=0, column=1, columnspan=2, sticky="ew", pady=8)
    if preferred:
        port_var.set(preferred)
    elif ports_now:
        port_var.set(f"{ports_now[0].device}  {ports_now[0].description}")

    ttk.Label(frame, text="电机轴:").grid(row=1, column=0, sticky="w", pady=8)
    ttk.Spinbox(frame, from_=0, to=7, textvariable=axis_var, width=10).grid(
        row=1, column=1, sticky="w", pady=8)
    ttk.Label(frame, text="速度 rad/s:").grid(row=2, column=0, sticky="w", pady=8)
    ttk.Entry(frame, textvariable=speed_var, width=14).grid(
        row=2, column=1, sticky="w", pady=8)
    ttk.Label(frame, text=f"范围 {MIN_SPEED:.2f}~{MAX_SPEED:.2f}").grid(
        row=2, column=2, sticky="w", pady=8)

    ttk.Label(frame, text="方向:").grid(row=3, column=0, sticky="w", pady=8)
    ttk.Radiobutton(frame, text="正方向（+）", variable=dir_var, value="+").grid(
        row=3, column=1, sticky="w", pady=8)
    ttk.Radiobutton(frame, text="反方向（-）", variable=dir_var, value="-").grid(
        row=3, column=2, sticky="w", pady=8)

    note = ttk.Label(frame, text="测试开始后自动发送 turns 1 +/-速度，结束时失能。\n"
                                  "请先关闭已经占用该串口的监测软件。",
                     foreground="#555555", justify="left", wraplength=800)
    note.grid(row=4, column=0, columnspan=3, sticky="w", pady=(18, 8))
    status = ttk.Label(frame, text="", foreground="#b00020")
    status.grid(row=5, column=0, columnspan=3, sticky="w")
    result = {"ok": False, "port": None, "axis": 0, "speed": 0.0, "direction": "+"}

    def refresh_ports():
        vals = [f"{p.device}  {p.description}" for p in _ports()]
        port_box.configure(values=vals)
        if not port_var.get().strip() and vals:
            port_var.set(vals[0])

    def on_ok():
        try:
            axis = int(axis_var.get())
            speed = float(speed_var.get())
        except ValueError:
            status.configure(text="轴必须是整数，速度必须是数字")
            return
        if axis < 0 or axis > 7:
            status.configure(text="轴必须在0~7")
            return
        if speed < MIN_SPEED or speed > MAX_SPEED:
            status.configure(text=f"速度必须在{MIN_SPEED:.2f}~{MAX_SPEED:.2f} rad/s")
            return
        port_text = port_var.get().strip()
        if not port_text:
            status.configure(text="请选择串口")
            return
        port = re.split(r"\s+", port_text, maxsplit=1)[0]
        if not port:
            status.configure(text="串口格式非法")
            return
        result.update(ok=True, port=port, axis=axis, speed=speed,
                      direction=dir_var.get())
        root.destroy()

    buttons = ttk.Frame(frame)
    buttons.grid(row=6, column=0, columnspan=3, sticky="ew", pady=(22, 0))
    ttk.Button(buttons, text="刷新串口", command=refresh_ports).pack(side="left")
    ttk.Button(buttons, text="取消", command=root.destroy).pack(side="right")
    ttk.Button(buttons, text="开始", command=on_ok).pack(side="right", padx=6)
    root.bind("<Return>", lambda _e: on_ok())
    root.protocol("WM_DELETE_WINDOW", root.destroy)
    frame.columnconfigure(1, weight=1)
    root.wait_window()
    return result if result["ok"] else None


def _send(ser: serial.Serial, command: str):
    ser.write((command + "\n").encode("ascii"))
    ser.flush()


def _read_lines(ser: serial.Serial, deadline: float, on_line):
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode(errors="replace").strip()
        if line:
            on_line(line)


def run_test(port: str, axis: int, speed: float, direction: str, out_dir: str):
    """执行一次 turns 1 ±speed，记录选定轴的 TEL2 数据。"""
    signed_speed = abs(float(speed)) * (1.0 if direction == "+" else -1.0)
    expected_ms = int(2.0 * 3.141592653589793 / abs(signed_speed) * 1000.0 * 3.0 + 10000.0)

    ser = serial.Serial(port, 115200, timeout=0.1)
    try:
        # 打开串口可能导致板子复位，等启动完成。
        time.sleep(1.8)
        ser.reset_input_buffer()

        # 查询轴数量并选择。
        _send(ser, "axis")
        axis_count = None
        t0 = time.monotonic()
        while time.monotonic() < t0 + 1.2 and axis_count is None:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode(errors="replace").strip()
            m = re.search(r"运行轴数量\s*=\s*(\d+)", line)
            if m:
                axis_count = int(m.group(1))
        if axis_count is None:
            raise RuntimeError("无法读取运行轴数量（固件未返回 axis 输出）")
        if axis >= axis_count:
            raise RuntimeError(f"轴{axis}不存在，当前运行轴数量={axis_count}")
        _send(ser, f"axis {axis}")

        # 打开遥测；先让 log on 生效。
        _send(ser, "log on")
        time.sleep(0.35)

        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        tag = "pos" if signed_speed >= 0 else "neg"
        csv_path = os.path.join(
            out_dir, f"one_turn_axis{axis}_{tag}_{abs(signed_speed):.3f}_{stamp}.csv")
        meta_path = csv_path[:-4] + "_meta.txt"
        with open(meta_path, "w", encoding="utf-8") as f:
            f.write(f"axis={axis}\nspeed_rad_s={signed_speed:+.6f}\n"
                    f"direction={direction}\nturns=1\nport={port}\n"
                    f"started={datetime.datetime.now().isoformat(timespec='seconds')}\n")

        rows = 0
        job_seen_running = False
        job_idle_after_run = False
        job_idle_at = 0.0
        job_result_seen = False
        job_result_ok = False
        next_job = time.monotonic() + 0.6
        deadline = time.monotonic() + expected_ms / 1000.0
        start_time = time.monotonic()

        def on_line(line: str):
            nonlocal rows, job_seen_running, job_idle_after_run
            nonlocal job_idle_at, job_result_seen, job_result_ok
            if line.startswith("TEL2,"):
                parts = line.split(",")[1:]
                if len(parts) != len(FIELDS):
                    return
                try:
                    row = [float(x) for x in parts]
                    row[0] = int(row[0])
                except ValueError:
                    return
                if row[0] == axis:
                    writer.writerow(row)
                    rows += 1
            elif "运动任务:" in line:
                if "运行中" in line:
                    job_seen_running = True
                elif "空闲" in line and job_seen_running:
                    job_idle_after_run = True
                    if job_idle_at == 0.0:
                        job_idle_at = time.monotonic()
            elif "最近结果:" in line:
                job_result_seen = True
                job_result_ok = "多圈测试完成" in line
                if "多圈测试已中止" in line:
                    job_result_ok = False
            elif line and not line.startswith("TELHDR"):
                print(f"[fw] {line}")

        with open(csv_path, "w", newline="", encoding="utf-8") as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(FIELDS)
            _send(ser, f"turns 1 {signed_speed:.6f}")
            print(f"单圈测试: 轴{axis} 速度 {signed_speed:+.3f} rad/s；"
                  f"记录 -> {csv_path}")
            last_job = 0.0
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_job and not job_idle_after_run:
                    _send(ser, "job")
                    next_job = now + 0.35
                raw = ser.readline()
                if raw:
                    on_line(raw.decode(errors="replace").strip())
                if job_idle_after_run:
                    if job_result_seen or (time.monotonic() - job_idle_at) >= 0.35:
                        break
                if now - last_job > 5.0:
                    last_job = now
                    print(f"  已记录 {rows} 行，已运行 {now - start_time:.1f}s")

        _send(ser, "log off")
        _send(ser, "disable")
        time.sleep(0.25)
        with open(meta_path, "a", encoding="utf-8") as f:
            f.write(f"finished={datetime.datetime.now().isoformat(timespec='seconds')}\n"
                    f"csv_rows={rows}\n")
        if rows == 0:
            raise RuntimeError("没有收到选定轴的 TEL2 数据")
        if not job_idle_after_run:
            raise RuntimeError("未确认 turns 1 任务结束（可能超时/中止）")
        if job_result_seen and not job_result_ok:
            raise RuntimeError("turns 1 任务报告中止，请查看CSV/串口输出")
        print(f"完成: {rows} 行，CSV={csv_path}")
        print(f"元数据: {meta_path}")
        return csv_path
    except Exception:
        # 异常路径先尝试停止当前轴；不要静默留下运动任务。
        try:
            _send(ser, "disable")
            _send(ser, "log off")
        except Exception:
            pass
        raise
    finally:
        try:
            if ser.is_open:
                ser.close()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser(description="达妙电机单圈测试 + 自动CSV记录")
    ap.add_argument("--port", default=None, help="串口，如 COM7；不填则自动/弹窗")
    ap.add_argument("--axis", type=int, default=None, help="电机轴号 0..7")
    ap.add_argument("--speed", type=float, default=None, help="速度绝对值 rad/s")
    ap.add_argument("--direction", choices=["+", "-"], default=None,
                    help="+ 正方向，- 反方向")
    ap.add_argument("--out-dir", default="one_turn_logs", help="CSV输出目录")
    args = ap.parse_args()

    port = args.port or find_port()
    if args.axis is None or args.speed is None or args.direction is None:
        if tk is None:
            ap.error("GUI不可用；请提供 --port --axis --speed --direction")
        params = ask_params(
            default_axis=args.axis if args.axis is not None else 0,
            default_speed=args.speed if args.speed is not None else DEFAULT_SPEED,
            direction=args.direction or "+",
            default_port=port,
        )
        if not params:
            return 1
        port, axis, speed, direction = (params["port"], params["axis"],
                                        params["speed"], params["direction"])
    else:
        axis, speed, direction = args.axis, args.speed, args.direction
        if port is None:
            if tk is None:
                ap.error("未找到串口；请用 --port 指定")
            from tkinter import simpledialog
            port = simpledialog.askstring("串口", "请输入COM口（如 COM7）：")
            if not port:
                return 1

    if speed < MIN_SPEED or speed > MAX_SPEED:
        print(f"拒绝: 速度必须在 {MIN_SPEED:.2f}~{MAX_SPEED:.2f} rad/s")
        return 1
    if axis < 0 or axis > 7:
        print("拒绝: 轴必须在0~7")
        return 1

    try:
        run_test(port, axis, speed, direction, args.out_dir)
    except Exception as exc:  # noqa: BLE001
        print(f"失败: {exc}", file=sys.stderr)
        if tk is not None and messagebox is not None:
            try:
                root = tk.Tk()
                root.withdraw()
                messagebox.showerror("单圈测试失败", str(exc))
                root.destroy()
            except Exception:
                pass
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

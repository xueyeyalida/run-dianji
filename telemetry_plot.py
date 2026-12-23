#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
T-0008 达妙电机 200Hz 遥测曲线显示工具。

用法:
    pip install pyserial matplotlib
    python telemetry_plot.py                     # 自动搜索串口，115200
    python telemetry_plot.py --port COM5          # 指定串口
    python telemetry_plot.py --port COM5 --baud 115200 --out my_run.csv
    python telemetry_plot.py --csv telemetry_20261223_120000.csv   # 只回放画图，不连串口

行为:
    - 连接后自动向固件发送 "log on\\n"，开始 200Hz 遥测；
    - 把收到的 "TEL,..." 行解析、追加写入 CSV，并实时刷新曲线；
    - 其它行（"TELHDR,..."、固件的 ESP_LOGx 输出、命令回显等）会被忽略/原样打印到终端，
      不会污染曲线数据；
    - 关闭绘图窗口或 Ctrl+C 退出时，自动发送 "log off\\n" 并关闭串口；
    - 串口断开/读取异常时会打印清晰错误信息并尝试重连，不会静默卡死；
    - 实时模式下（非 --csv 回放），本程序启动所在的终端本身就是命令输入终端：
      直接在终端里输入固件命令（如 enable、spin 0.2、pos 0.5、safespin、log off 等）
      回车即可通过当前已打开的串口发送给固件，无需再开一个终端占用同一串口。

曲线窗口:
    - 五个子图：位置(pos vs p_des)、速度(vel vs v_des)、力矩(torque)、
      温度(t_mos/t_rotor)、错误码(fb_err)；
    - 左侧复选框可勾选显示/隐藏: 位置/速度/力矩/温度/错误码，以及目标值对比开关；
    - fb_err 非零时终端会打印醒目警告（阈值可按需调整）。
"""

import argparse
import csv
import datetime
import os
import sys
import threading
import time
from collections import deque

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("缺少依赖 pyserial，请先运行: pip install pyserial")
    sys.exit(1)

try:
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.widgets import CheckButtons
    import matplotlib.animation as animation
except ImportError:
    print("缺少依赖 matplotlib，请先运行: pip install matplotlib")
    sys.exit(1)

# Windows 自带的中文字体；避免窗口标题/坐标轴中文显示成方块和字体缺失警告。
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False


FIELDS = ["t_us", "pos", "vel", "torque", "t_mos", "t_rotor",
          "fb_err", "online", "enabled", "p_des", "v_des", "kp", "kd", "t_ff"]

MAX_POINTS = 2000  # 实时窗口里最多保留的点数（约10秒@200Hz），CSV里不受此限制


def find_serial_port():
    """自动搜索一个看起来像 ESP32 USB Serial/JTAG 的端口；找不到/有多个就返回 None。"""
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None
    candidates = [p for p in ports if "USB" in (p.description or "").upper()
                  or "JTAG" in (p.description or "").upper()
                  or "CDC" in (p.description or "").upper()]
    pool = candidates if candidates else ports
    if len(pool) == 1:
        return pool[0].device
    print("检测到多个串口，请用 --port 明确指定其中一个:")
    for p in pool:
        print(f"  {p.device}  {p.description}")
    return None


class SerialReader(threading.Thread):
    """后台线程: 连接串口、发送 log on、持续读取并解析 TEL, 行，写入队列和 CSV。

    同时对外提供 send_cmd()，供主线程/命令输入线程把用户在终端里敲的固件命令
    通过同一个已打开的串口发出去，写串口用 write_lock 保护，线程安全。
    """

    def __init__(self, port, baud, csv_path):
        super().__init__(daemon=True)
        self.port_name = port
        self.baud = baud
        self.csv_path = csv_path
        self.data_queue = deque()
        self.lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.error_msg = None
        self.connected = False
        self.ser = None
        self.csv_file = None
        self.csv_writer = None

    def _open_csv(self):
        new_file = not os.path.exists(self.csv_path)
        self.csv_file = open(self.csv_path, "a", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        if new_file:
            self.csv_writer.writerow(FIELDS)
            self.csv_file.flush()

    def run(self):
        self._open_csv()
        while not self.stop_flag.is_set():
            try:
                self.ser = serial.Serial(self.port_name, self.baud, timeout=0.5)
                self.connected = True
                self.error_msg = None
                print(f"[串口] 已连接 {self.port_name} @ {self.baud}，发送 'log on'")
                time.sleep(0.2)
                self._write_raw(b"log on\n")
                self._read_loop()
            except serial.SerialException as e:
                self.connected = False
                self.error_msg = f"串口错误: {e}"
                print(f"[串口] {self.error_msg}，3秒后重试...")
                time.sleep(3)
            except Exception as e:  # noqa: BLE001
                self.connected = False
                self.error_msg = f"未知错误: {e}"
                print(f"[串口] {self.error_msg}，3秒后重试...")
                time.sleep(3)

        self._shutdown()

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
        if line.startswith("TEL,"):
            parts = line.split(",")[1:]
            if len(parts) != len(FIELDS):
                return  # 行被截断/损坏，直接丢弃，不污染数据
            try:
                row = [float(x) for x in parts]
            except ValueError:
                return
            with self.lock:
                self.data_queue.append(row)
            if self.csv_writer:
                self.csv_writer.writerow(parts)
        elif line.startswith("TELHDR,"):
            pass  # 表头仅供人工核对列顺序，列顺序已在 FIELDS 里固定对应
        else:
            # 固件的普通日志/命令回显，原样打印，不进入曲线数据
            print(f"[fw] {line}")

    def pop_all(self):
        with self.lock:
            rows = list(self.data_queue)
            self.data_queue.clear()
        return rows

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


class LivePlot:
    def __init__(self, title):
        self.fig, self.axes = plt.subplots(5, 1, sharex=True, figsize=(10, 8.0))
        try:
            self.fig.canvas.manager.set_window_title("T-0008 达妙电机曲线")
        except Exception:
            pass
        self.fig.suptitle(title, fontsize=10, y=0.995)
        (self.ax_pos, self.ax_vel, self.ax_tor,
         self.ax_temp, self.ax_err) = self.axes

        self.t = deque(maxlen=MAX_POINTS)
        self.pos = deque(maxlen=MAX_POINTS)
        self.vel = deque(maxlen=MAX_POINTS)
        self.torque = deque(maxlen=MAX_POINTS)
        self.t_mos = deque(maxlen=MAX_POINTS)
        self.t_rotor = deque(maxlen=MAX_POINTS)
        self.fb_err = deque(maxlen=MAX_POINTS)
        self.p_des = deque(maxlen=MAX_POINTS)
        self.v_des = deque(maxlen=MAX_POINTS)
        self.online = deque(maxlen=MAX_POINTS)
        self.enabled = deque(maxlen=MAX_POINTS)
        self.kp = deque(maxlen=MAX_POINTS)
        self.kd = deque(maxlen=MAX_POINTS)
        self.t_ff = deque(maxlen=MAX_POINTS)

        (self.l_pos,) = self.ax_pos.plot([], [], label="pos (rad)", linewidth=1.5)
        (self.l_pdes,) = self.ax_pos.plot([], [], "--", label="p_des", linewidth=1.2)
        (self.l_vel,) = self.ax_vel.plot([], [], label="vel (rad/s)", linewidth=1.5)
        (self.l_vdes,) = self.ax_vel.plot([], [], "--", label="v_des", linewidth=1.2)
        (self.l_tor,) = self.ax_tor.plot([], [], label="torque (N*m)", linewidth=1.5)
        (self.l_tmos,) = self.ax_temp.plot([], [], label="t_mos (C)", linewidth=1.5)
        (self.l_trotor,) = self.ax_temp.plot([], [], label="t_rotor (C)", linewidth=1.5)
        (self.l_err,) = self.ax_err.plot([], [], label="fb_err", drawstyle="steps-post", linewidth=1.5)

        self.ax_pos.set_ylabel("位置 (rad)")
        self.ax_vel.set_ylabel("速度 (rad/s)")
        self.ax_tor.set_ylabel("力矩 (N·m)")
        self.ax_temp.set_ylabel("温度 (°C)")
        self.ax_err.set_ylabel("错误码")
        self.ax_err.set_xlabel("time (s)")

        # 每个子图左上角放当前数值，方便不靠刻度猜数值。
        def _val_text(ax):
            return ax.text(0.01, 0.95, "", transform=ax.transAxes, fontsize=8,
                           va="top", ha="left",
                           bbox=dict(boxstyle="round", facecolor="white",
                                     alpha=0.8, edgecolor="none", pad=1.5))
        self.txt_pos = _val_text(self.ax_pos)
        self.txt_vel = _val_text(self.ax_vel)
        self.txt_tor = _val_text(self.ax_tor)
        self.txt_temp = _val_text(self.ax_temp)
        self.txt_err = _val_text(self.ax_err)

        # 顶部的大号实时数值条：在线/使能/错误/温度 + 位置/速度/力矩。
        self.status_text = self.fig.text(0.27, 0.945, "", fontsize=9.5,
                                         va="top", ha="left")

        for ax in self.axes:
            ax.legend(loc="upper right", fontsize=9)
            ax.grid(True, alpha=0.35)
            ax.tick_params(labelsize=9)

        # 复选框：位置/速度/力矩/温度/错误码/目标值对比，全部默认勾选显示
        self.fig.subplots_adjust(left=0.26, right=0.98, top=0.86, bottom=0.08, hspace=0.35)
        check_ax = self.fig.add_axes([0.02, 0.35, 0.18, 0.3])
        self.labels = ["位置 pos", "速度 vel", "力矩 torque",
                        "温度 t_mos/t_rotor", "错误码 fb_err", "目标值对比"]
        self.visible = {l: True for l in self.labels}
        self.check = CheckButtons(check_ax, self.labels, [True] * len(self.labels))
        self.check.on_clicked(self._on_check)

        self.t0 = None

    def _on_check(self, label):
        self.visible[label] = not self.visible[label]
        self.ax_pos.set_visible(self.visible["位置 pos"])
        self.ax_vel.set_visible(self.visible["速度 vel"])
        self.ax_tor.set_visible(self.visible["力矩 torque"])
        self.ax_temp.set_visible(self.visible["温度 t_mos/t_rotor"])
        self.ax_err.set_visible(self.visible["错误码 fb_err"])
        self.l_pdes.set_visible(self.visible["目标值对比"])
        self.l_vdes.set_visible(self.visible["目标值对比"])
        self.fig.canvas.draw_idle()

    def append_rows(self, rows):
        for row in rows:
            d = dict(zip(FIELDS, row))
            if self.t0 is None:
                self.t0 = d["t_us"]
            tsec = (d["t_us"] - self.t0) / 1e6
            self.t.append(tsec)
            self.pos.append(d["pos"])
            self.vel.append(d["vel"])
            self.torque.append(d["torque"])
            self.t_mos.append(d["t_mos"])
            self.t_rotor.append(d["t_rotor"])
            self.fb_err.append(d["fb_err"])
            self.p_des.append(d["p_des"])
            self.v_des.append(d["v_des"])
            self.online.append(d["online"])
            self.enabled.append(d["enabled"])
            self.kp.append(d["kp"])
            self.kd.append(d["kd"])
            self.t_ff.append(d["t_ff"])
            if d["fb_err"] >= 5:
                print(f"[警告] 反馈故障码 fb_err={d['fb_err']:.0f} @ t={tsec:.2f}s")

    def redraw(self):
        if not self.t:
            return
        t = list(self.t)
        self.l_pos.set_data(t, list(self.pos))
        self.l_pdes.set_data(t, list(self.p_des))
        self.l_vel.set_data(t, list(self.vel))
        self.l_vdes.set_data(t, list(self.v_des))
        self.l_tor.set_data(t, list(self.torque))
        self.l_tmos.set_data(t, list(self.t_mos))
        self.l_trotor.set_data(t, list(self.t_rotor))
        self.l_err.set_data(t, list(self.fb_err))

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

        self.txt_pos.set_text(f"pos {pos:+.3f}   p_des {pdes:+.3f} rad")
        self.txt_vel.set_text(f"vel {vel:+.3f}   v_des {vdes:+.3f} rad/s")
        self.txt_tor.set_text(f"torque {torque:+.4f} N·m")
        self.txt_temp.set_text(f"MOS {tmos:.0f} / Rotor {trotor:.0f} °C")
        self.txt_err.set_text(
            f"fb_err {err:.0f} | online {'Y' if online else 'N'} | "
            f"enabled {'Y' if enabled else 'N'}"
        )
        self.status_text.set_text(
            f"在线 {'YES' if online else 'NO'} | 使能 {'YES' if enabled else 'NO'} | "
            f"fb_err {err:.0f} | 温度 {tmos:.0f}/{trotor:.0f}°C | "
            f"kp {self.kp[-1]:.2f} kd {self.kd[-1]:.2f} tff {self.t_ff[-1]:.2f}\n"
            f"位置 {pos:+.4f} (目标 {pdes:+.4f}, 误差 {pdes-pos:+.4f}) | "
            f"速度 {vel:+.4f} (目标 {vdes:+.4f}) | 力矩 {torque:+.4f} N·m"
        )

        for ax in self.axes:
            ax.relim()
            ax.autoscale_view()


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


def run_live(port, baud, csv_path):
    reader = SerialReader(port, baud, csv_path)
    reader.start()

    print("提示: 曲线窗口打开期间，可直接在本终端输入固件命令并回车发送，"
          "例如 enable / spin 0.2 / pos 0.5 / safespin / log off 等。")

    cmd_thread = threading.Thread(target=_stdin_cmd_loop, args=(reader,), daemon=True)
    cmd_thread.start()

    plot = LivePlot(f"T-0008 实时遥测 (CSV: {csv_path})")

    def update(_frame):
        if reader.error_msg:
            plot.fig.suptitle(f"[连接异常] {reader.error_msg}（自动重试中...）")
        rows = reader.pop_all()
        if rows:
            plot.append_rows(rows)
            plot.redraw()
        return []

    ani = animation.FuncAnimation(plot.fig, update, interval=100, cache_frame_data=False)

    def on_close(_evt):
        reader.stop()

    plot.fig.canvas.mpl_connect("close_event", on_close)

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        reader.stop()
        reader.join(timeout=2)
        print("[提示] 绘图窗口已关闭，终端命令输入已停止（如仍卡在 input，请按一次回车退出）。")


def run_csv_replay(csv_path):
    plot = LivePlot(f"T-0008 回放: {csv_path}")
    rows = []
    with open(csv_path, "r", encoding="utf-8") as f:
        r = csv.reader(f)
        header = next(r, None)
        for line in r:
            if len(line) != len(FIELDS):
                continue
            try:
                rows.append([float(x) for x in line])
            except ValueError:
                continue
    plot.append_rows(rows)
    plot.redraw()
    plt.show()


def main():
    ap = argparse.ArgumentParser(description="T-0008 达妙电机 200Hz 遥测曲线显示工具")
    ap.add_argument("--port", default=None, help="串口名，如 COM5；不指定则自动搜索")
    ap.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    ap.add_argument("--out", default=None, help="记录保存的 CSV 路径，默认按时间戳命名")
    ap.add_argument("--csv", default=None, help="只回放已有 CSV 文件画图，不连接串口")
    args = ap.parse_args()

    if args.csv:
        if not os.path.exists(args.csv):
            print(f"文件不存在: {args.csv}")
            sys.exit(1)
        run_csv_replay(args.csv)
        return

    port = args.port or find_serial_port()
    if not port:
        print("未能确定串口，请用 --port 指定，例如: python telemetry_plot.py --port COM5")
        sys.exit(1)

    csv_path = args.out or datetime.datetime.now().strftime("telemetry_%Y%m%d_%H%M%S.csv")
    print(f"串口: {port} @ {args.baud}，CSV: {csv_path}")
    print("提示: 阶跃测试做法 -> 先在图上观察, 曲线窗口打开期间直接在本终端输入固件命令，"
          "依次执行 enable，然后 pos <目标弧度> (或 spin <目标速度>) 作为阶跃输入；"
          "p_des/v_des 曲线的跳变时刻即阶跃起点，对比 pos/vel 曲线即为阶跃响应。")
    run_live(port, args.baud, csv_path)


if __name__ == "__main__":
    main()

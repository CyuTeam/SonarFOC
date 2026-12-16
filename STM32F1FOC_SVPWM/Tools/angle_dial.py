#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
编码器角度圆盘上位机(肉眼看转速用)

读 USART1 25Hz CSV 遥测(8列: Uq,Iq_raw,count,spd,iqcmd,Ia,Ib,Ic,
3750Hz主环150分频, 2026-12-15由12.5Hz上调), 取第3列 count(AS5600 单圈
0~4095)画在一个圆里:
  - 指针   = 当前角位置
  - 蓝色弧 = 本轮已走过的角度(从本轮起点扫到当前)
  - 印记   = 每个上传样本一道持久刻痕(相邻连线)——刻痕疏密即快慢,
             密集成实带=慢/dwell, 稀疏=快; 满圈清零重打
  - 满一圈 = 整环蓝闪一下 + 圈计数±1, 弧与印记清零重扫
  - 中心大字 = 遥测 spd(rpm), 下方 = 视觉圈率(最近两圈间隔换算)

协议混流处理与 Docs/USART1_串口协议.md 一致:
  0xA5..0x5A = 调试帧(丢弃), 其余按 \\n 切行做 8 列 CSV 校验,
  非法行丢弃(ack 劈坏 CSV 行是固件既定行为)。

用法:
  python Tools/angle_dial.py COM7            # 真串口, 115200-8-N-1
  python Tools/angle_dial.py --demo          # 无硬件模拟 10rpm, 先看效果
依赖: pip install pyserial matplotlib
"""
import math
import sys
import time
import threading
import queue

import matplotlib
import matplotlib.pyplot as plt
from matplotlib.patches import Wedge, Circle
from matplotlib.collections import LineCollection
from matplotlib.animation import FuncAnimation

# ---- 配色(dataviz 参考调色板, 单实体单hue) ----
C_SURFACE   = "#fcfcfb"   # 表盘面
C_INK       = "#0b0b0b"   # 指针 / hero 数字
C_INK2      = "#52514e"   # 次级文字
C_MUTED     = "#898781"   # 刻度标注
C_BASELINE  = "#c3c2b7"   # 表盘边 / 刻度线
C_SERIES    = "#2a78d6"   # 走过弧 / 尾迹 (blue, 白底对比~4.6:1)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

COUNT_MAX = 4096          # AS5600 单圈
DEG = 360.0 / COUNT_MAX
WILD_D = 1024             # 野值门: 相邻帧 |Δcount| 超此视为劈坏样本, 丢弃
FLASH_S = 0.6             # 满圈闪烁衰减时长


# ---------------- 串口协议解析(状态机, 见协议文档 §1.2) ----------------
class LineParser:
    """0xA5..0x5A 调试帧 与 裸CSV行(\\n结尾) 分流。
    返回 ("csv", 行) / ("dbg", 帧文本) / None。"""

    def __init__(self):
        self.in_frame = False
        self.buf = bytearray()

    def feed(self, b: int):
        if self.in_frame:
            if b == 0x5A:
                self.in_frame = False
                text = self.buf.decode("ascii", "ignore").strip()
                self.buf.clear()
                return ("dbg", text) if text else None
            else:
                self.buf.append(b)          # 帧内ASCII(含\n), 不会出现A5/5A
        elif b == 0xA5:
            self.in_frame = True
            self.buf.clear()
        elif b == 0x0A:                     # \n -> 候选CSV行
            line = self.buf.decode("ascii", "ignore").strip()
            self.buf.clear()
            return ("csv", line) if line else None
        else:
            self.buf.append(b)
        return None


def parse_csv(line: str):
    """8列数值校验, 返回 (count, spd_rpm) 或 None"""
    parts = line.split(",")
    if len(parts) != 8:
        return None
    try:
        vals = [float(x) for x in parts]
    except ValueError:
        return None
    count = int(vals[2])
    if not (0 <= count < COUNT_MAX):
        return None
    return count, vals[3]


def serial_reader(port: str, baud: int, q: "queue.Queue", q_dbg: "queue.Queue",
                  ser_ref: dict):
    """后台线程: 读串口 -> 解析 -> CSV样本入q, 调试帧文本入q_dbg; ser暴露给发送端"""
    import serial
    try:
        ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=1)
    except serial.SerialException as e:
        print(f"打开 {port} 失败: {e}")
        sys.exit(1)
    ser_ref["ser"] = ser          # pyserial 读写跨线程安全, 主线程据此发命令
    print(f"listening {port} @ {baud}, Ctrl-C 退出")
    p = LineParser()
    try:
        while True:
            data = ser.read(256)
            if not data:
                continue
            for b in data:
                r = p.feed(b)
                if r is None:
                    continue
                if r[0] == "csv":
                    parsed = parse_csv(r[1])
                    if parsed is not None:
                        q.put((time.monotonic(), parsed[0], parsed[1]))
                else:                       # ("dbg", text) 调试/ack帧
                    q_dbg.put(r[1])
    except serial.SerialException as e:
        print(f"串口断开: {e}")
        sys.exit(1)


# ---------------- 角度状态(回绕展开 + 满圈重置) ----------------
class AngleTracker:
    def __init__(self):
        self.prev = None            # 上一帧 count
        self.acc = 0                # 本轮累计 count(带符号, |acc|<4096)
        self.disp = None            # 连续显示角(度, 顶部=0, count增=逆时针)
        self.lap_start = None       # 本轮起点的显示角
        self.laps = 0               # 累计圈数(带符号)
        self.flash_t = None         # 满圈闪烁起始时刻
        self.lap_times = []         # 最近各圈完成时刻
        self.marks = []             # 本轮印记(各样本显示角, 满圈清零重打)

    def update(self, t: float, count: int):
        if self.prev is None:       # 首帧只定锚不画弧
            self.prev = count
            self.disp = count * DEG
            self.lap_start = self.disp
            self.marks = [self.disp]
            return
        d = (count - self.prev + COUNT_MAX // 2) % COUNT_MAX - COUNT_MAX // 2
        self.prev = count
        if abs(d) > WILD_D:         # 劈坏/野值样本, 本帧丢弃(不动任何状态)
            return
        self.acc += d
        self.disp += d * DEG
        self.marks.append(self.disp)
        while abs(self.acc) >= COUNT_MAX:          # 满圈(可能一帧跨多圈)
            step = 1 if self.acc > 0 else -1
            self.acc -= step * COUNT_MAX
            self.laps += step
            self.lap_start = self.disp - self.acc * DEG
            self.flash_t = t
            self.lap_times.append(t)
            if len(self.lap_times) > 4:
                del self.lap_times[0]
            self.marks = [self.lap_start]          # 印记清零, 新轮从起点重打

    @property
    def phase_deg(self):            # 本轮已走角度(绝对值)
        return abs(self.acc) * DEG

    @property
    def lap_rpm(self):              # 视觉圈率: 最近两圈完成间隔换算
        if len(self.lap_times) >= 2:
            dt = self.lap_times[-1] - self.lap_times[-2]
            if dt > 0.05:
                return 60.0 / dt * (1 if self.laps >= 0 else -1)
        return None


# ---------------- 画布 ----------------
def _dial_xy(disp_deg, r):
    """显示角(顶部=0, 逆时针为正=机械count增方向) -> 屏幕坐标"""
    a = math.radians(90 - disp_deg)
    return r * math.cos(a), r * math.sin(a)


def build_fig():
    fig, ax = plt.subplots(figsize=(6.2, 7.7))
    fig.subplots_adjust(left=0.03, right=0.97, top=0.94, bottom=0.11)
    fig.patch.set_facecolor(C_SURFACE)
    ax.set_facecolor(C_SURFACE)
    ax.set_aspect("equal")
    ax.set_xlim(-1.42, 1.42)
    ax.set_ylim(-1.62, 1.32)
    ax.axis("off")

    # 表盘: 外圈 + 30°刻度 + 主向标注
    ax.add_patch(Circle((0, 0), 1.0, fill=False, lw=1.6, ec=C_BASELINE))
    for deg in range(0, 360, 30):
        major = deg % 90 == 0
        r0 = 0.93 if major else 0.965
        x0, y0 = _dial_xy(deg, r0)
        x1, y1 = _dial_xy(deg, 1.0)
        ax.plot([x0, x1], [y0, y1], color=C_BASELINE, lw=1.6 if major else 0.8,
                solid_capstyle="round", zorder=2)
        if major:
            lx, ly = _dial_xy(deg, 1.11)
            ax.text(lx, ly, f"{deg}°", ha="center", va="center", fontsize=9, color=C_MUTED)
    ax.text(0, 1.26, "count增 = 逆时针(+)", ha="center", fontsize=9, color=C_MUTED)

    # 动态 artist: 指针/印记/当前点每帧改, 弧与闪环整块重建
    needle, = ax.plot([], [], color=C_INK, lw=2.2, solid_capstyle="round", zorder=6)
    ax.add_patch(Circle((0, 0), 0.035, fc=C_INK, ec="none", zorder=7))
    marks = LineCollection([], colors=C_SERIES, linewidths=2.4, alpha=0.55,
                           capstyle="round")
    marks.set_zorder(5)
    ax.add_collection(marks)
    trail_dot, = ax.plot([], [], ls="none", marker="o", ms=6, color=C_SERIES,
                         markeredgecolor="none", zorder=6)

    txt_rpm = ax.text(0, -0.14, "--", ha="center", va="top", fontsize=30,
                      color=C_INK, fontweight="bold")
    ax.text(0, -0.38, "遥测转速 rpm", ha="center", va="top", fontsize=9, color=C_MUTED)
    txt_sub = ax.text(0, -1.20, "", ha="center", va="top", fontsize=10.5, color=C_INK2,
                      linespacing=1.7)
    txt_lap = ax.text(0, -1.52, "", ha="center", va="top", fontsize=11, color=C_SERIES,
                      fontweight="bold")
    art = dict(needle=needle, marks=marks, trail_dot=trail_dot, txt_rpm=txt_rpm,
               txt_sub=txt_sub, txt_lap=txt_lap)
    return fig, ax, art


class DialApp:
    """状态 + 每帧重绘(数据源无关: 串口/demo/自检皆可喂)"""

    def __init__(self, title, ser_ref=None):
        self.fig, self.ax, self.art = build_fig()
        self.trk = AngleTracker()
        self.spd = None
        self.t_spd = None
        self.title = title
        self.ser_ref = ser_ref if ser_ref is not None else {}
        self.last_tx = ""           # 最近发送的命令(本地回显)
        self.last_dbg = ""          # 最近收到的调试帧文本(ack/打印)

        # ---- 命令栏: TextBox(任意命令, 回车发) + V0急停 + V10 ----
        from matplotlib.widgets import TextBox, Button
        ax_tb = self.fig.add_axes([0.10, 0.020, 0.55, 0.048])
        self.tb_cmd = TextBox(ax_tb, "", initial="V10", color=C_SURFACE,
                              hovercolor="#ffffff", label_pad=0)
        self.tb_cmd.on_submit(self.send_cmd)
        ax_stop = self.fig.add_axes([0.675, 0.020, 0.10, 0.048])
        b_stop = Button(ax_stop, "V0 停", color="#d03b3b", hovercolor="#b83232")
        b_stop.label.set_color("#ffffff")
        b_stop.label.set_fontsize(9)
        b_stop.on_clicked(lambda _e: self.send_cmd("V0"))
        ax_v10 = self.fig.add_axes([0.795, 0.020, 0.10, 0.048])
        b_v10 = Button(ax_v10, "V10", color=C_SURFACE, hovercolor="#ffffff")
        b_v10.label.set_fontsize(9)
        b_v10.on_clicked(lambda _e: self.send_cmd("V10"))
        # 发送/ack 回显行(命令栏上方, 最近一条)
        self.txt_io = self.fig.text(0.5, 0.095, "", ha="center", va="top",
                                    fontsize=8, color=C_INK2)

    def send_cmd(self, cmd: str):
        """下行命令(协议文档§2): 文本+\\n; demo模式仅本地回显"""
        cmd = cmd.strip()
        if not cmd:
            return
        ser = self.ser_ref.get("ser")
        if ser is not None:
            ser.write((cmd + "\n").encode("ascii"))
            self.last_tx = "> " + cmd
        else:
            self.last_tx = "> [demo] " + cmd

    def on_sample(self, t, count, spd):
        self.trk.update(t, count)
        self.spd, self.t_spd = spd, t

    def draw(self, now):
        trk, ax, art = self.trk, self.ax, self.art
        for key in ("sweep", "flash"):
            old = getattr(ax, f"_{key}", None)
            if old is not None:
                old.remove()
            setattr(ax, f"_{key}", None)

        if trk.disp is not None:
            x, y = _dial_xy(trk.disp, 0.76)
            art["needle"].set_data([0, x], [0, y])
            # 本轮印记: 每个上传样本一道持久刻痕(相邻连线), 满圈由tracker清零
            m = trk.marks
            segs = [[_dial_xy(m[i - 1], 0.99), _dial_xy(m[i], 0.99)]
                    for i in range(1, len(m))]
            art["marks"].set_segments(segs)
            if m:
                dx, dy = _dial_xy(m[-1], 0.99)
                art["trail_dot"].set_data([dx], [dy])
        # 本轮走过弧
        if trk.lap_start is not None and trk.phase_deg > 1.0:
            th0, th1 = 90 - trk.lap_start, 90 - trk.disp
            if th1 < th0:
                th0, th1 = th1, th0
            ax._sweep = Wedge((0, 0), 0.90, th0, th1, width=0.115, fc=C_SERIES,
                              ec="none", zorder=4)
            ax.add_patch(ax._sweep)
        # 满圈闪环
        if trk.flash_t is not None:
            k = (now - trk.flash_t) / FLASH_S
            if k < 1.0:
                ax._flash = Wedge((0, 0), 1.0, 0, 360, width=0.24, fc=C_SERIES, ec="none",
                                  alpha=0.75 * (1 - k), zorder=8)
                ax.add_patch(ax._flash)
            else:
                trk.flash_t = None

        # 文字
        if self.t_spd is not None and now - self.t_spd > 2.0:
            art["txt_rpm"].set_text("无数据")
        elif self.spd is not None:
            art["txt_rpm"].set_text(f"{self.spd:+.1f}")
        sub = []
        if trk.prev is not None:
            sub.append(f"count = {trk.prev}")
            sub.append(f"本轮已走 {trk.phase_deg:5.1f}°")
        lr = trk.lap_rpm
        if lr is not None:
            sub.append(f"视觉圈率 {lr:+.1f} rpm")
        art["txt_sub"].set_text("\n".join(sub))
        art["txt_lap"].set_text(f"累计 {trk.laps:+d} 圈" if trk.laps else "等待转动…")
        io = "  |  ".join(x for x in (self.last_tx, self.last_dbg) if x)
        self.txt_io.set_text(io if len(io) <= 110 else io[:107] + "…")
        self.fig.suptitle(self.title, fontsize=11, color=C_INK2)


# ---------------- 数据源 ----------------
def feed_serial(port, baud, q, q_dbg, ser_ref):
    threading.Thread(target=serial_reader, args=(port, baud, q, q_dbg, ser_ref),
                     daemon=True).start()


def feed_demo(port, baud, q, q_dbg=None, ser_ref=None):
    """模拟 10rpm 带轻微波动, 25Hz(多余参数忽略, 同 feed_serial 签名)"""
    def gen():
        t0 = time.monotonic()
        while True:
            t = time.monotonic() - t0
            rpm = 10 + 1.2 * math.sin(t * 0.7)
            count = int(rpm / 60.0 * 360.0 * t / DEG) % COUNT_MAX
            q.put((time.monotonic(), count, rpm))
            time.sleep(0.04)
    threading.Thread(target=gen, daemon=True).start()


def main():
    args = sys.argv[1:]
    demo = "--demo" in args
    port, baud = None, 115200
    for a in args:
        if a.startswith("--baud="):
            baud = int(a.split("=")[1])
        elif a != "--demo":
            port = a
    if not demo and port is None:
        print(__doc__)
        sys.exit(2)

    q = queue.Queue()
    q_dbg = queue.Queue()
    ser_ref = {}
    (feed_demo if demo else feed_serial)(port, baud, q, q_dbg, ser_ref)
    app = DialApp("编码器角度圆盘 — demo 10rpm" if demo
                  else f"编码器角度圆盘 — {port} @ {baud}", ser_ref=ser_ref)

    def update(_):
        while True:
            try:
                app.on_sample(*q.get_nowait())
            except queue.Empty:
                break
        while True:                     # 最近一条调试帧(ack/打印)进回显行
            try:
                app.last_dbg = q_dbg.get_nowait()
            except queue.Empty:
                break
        app.draw(time.monotonic())
        return []

    ani = FuncAnimation(app.fig, update, interval=40, cache_frame_data=False)  # noqa: F841
    plt.show()


if __name__ == "__main__":
    main()

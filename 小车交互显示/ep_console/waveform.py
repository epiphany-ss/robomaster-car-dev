"""Rolling plots of commands and feedback on the desktop clock."""
from collections import defaultdict
import math
import time
import tkinter as tk
from tkinter import ttk


CHANNELS = [
    ("attitude", (0,), "底盘偏航 Yaw", "角度 (°)"),
    ("attitude", (1,), "底盘俯仰 Pitch", "角度 (°)"),
    ("attitude", (2,), "底盘横滚 Roll", "角度 (°)"),
    ("position", (0,), "底盘位置 X", "距离 (m)"),
    ("position", (1,), "底盘位置 Y", "距离 (m)"),
    ("position", (2,), "底盘累计转角", "角度 (°)"),
    ("drive_x", (), "下发速度 X", "速度 (m/s)"),
    ("velocity", (3,), "车身速度 X", "速度 (m/s)"),
    ("velocity", (4,), "车身速度 Y", "速度 (m/s)"),
    ("battery", (), "电池电量", "电量 (%)"),
    ("gimbal", (0,), "云台俯仰", "角度 (°)"),
    ("gimbal", (1,), "云台偏航", "角度 (°)"),
]
CHANNELS += [("imu", (i,), "IMU 加速度 " + axis, "加速度 (SDK 值)") for i, axis in enumerate("XYZ")]
CHANNELS += [("imu", (i + 3,), "IMU 角速度 " + axis, "角速度 (SDK 值)") for i, axis in enumerate("XYZ")]
CHANNELS += [("esc", (0, i), "电机 {} 转速".format(i + 1), "电机转速 (rpm)") for i in range(4)]
CHANNELS += [("distance", (i,), "测距 {}".format(i + 1), "测距 (mm)") for i in range(4)]
CHANNELS += [("servo", (2, i), "舵机 {} 角度".format(i + 1), "舵机角度 (SDK 值)") for i in range(4)]
CHANNELS += [("adapter", (1, i), "转接板 ADC {}".format(i + 1), "ADC (SDK 值)") for i in range(12)]
PALETTE = ("#5fded3", "#ffc475", "#b9aaff", "#f69ab8", "#8dccff", "#d2e887", "#ffa790", "#d4cdff")
INK = "#c7d9ea"
GRID = "#2b455d"
BACKGROUND = "#14283a"


def channel_points(channel, samples, begin, end):
    key, indexes, _, _ = channel
    result = []
    for stamp, data in samples:
        if not begin <= stamp <= end:
            continue
        try:
            if key == "servo" and not data[0][indexes[-1]]:
                continue
            for index in indexes:
                data = data[index]
            if data is None or isinstance(data, bool):
                continue
            value = float(data)
        except (IndexError, KeyError, TypeError, ValueError):
            continue
        if math.isfinite(value) and (key != "distance" or value > 0):
            result.append((stamp, value))
    return result


class WaveformPanel(ttk.Frame):
    def __init__(self, parent, controller, subscribe):
        super().__init__(parent)
        self.controller = controller
        self.subscribe = subscribe
        self.frozen = None
        self.cursor_data = None
        self.range_seconds = tk.StringVar(value="10")
        self.info = tk.StringVar(value="等待小车回传数据")
        self.cursor_text = tk.StringVar()

        toolbar = ttk.Frame(self)
        toolbar.pack(fill="x", pady=(0, 12))
        ttk.Label(toolbar, text="时间窗（秒）").pack(side="left", padx=(0, 8))
        ttk.Combobox(toolbar, textvariable=self.range_seconds, values=("5", "10", "30", "60"),
                     width=5, state="readonly").pack(side="left", padx=(0, 12))
        self.pause = ttk.Button(toolbar, text="暂停曲线", command=self.toggle_pause)
        self.pause.pack(side="left", padx=(0, 10))
        self.subscribe_button = ttk.Button(toolbar, text="订阅所选数据源", command=self.subscribe_selected, state="disabled")
        self.subscribe_button.pack(side="left")

        main = ttk.Frame(self)
        main.pack(fill="x")
        sidebar = ttk.Frame(main, width=200)
        sidebar.pack(side="left", fill="y", padx=(0, 12))
        ttk.Label(sidebar, text="参数通道 · Ctrl 多选（最多 8 条）").pack(anchor="w", pady=(0, 5))
        selection = ttk.Frame(sidebar)
        selection.pack(fill="both")
        scroll = ttk.Scrollbar(selection, orient="vertical")
        self.channels = tk.Listbox(selection, selectmode="extended", exportselection=False,
                                   width=22, height=15, bg="white", fg="#16354b",
                                   selectbackground="#1878ba", selectforeground="white",
                                   activestyle="none", highlightthickness=0,
                                   yscrollcommand=scroll.set)
        scroll.configure(command=self.channels.yview)
        scroll.pack(side="right", fill="y")
        self.channels.pack(side="left", fill="both", expand=True)
        for _, _, label, _ in CHANNELS:
            self.channels.insert("end", label)
        self.channels.selection_set(0, 2)
        self.channels.bind("<<ListboxSelect>>", self.selection_changed)

        plot = ttk.Frame(main)
        plot.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(plot, bg=BACKGROUND, height=330, width=1, highlightthickness=0)
        self.canvas.pack(fill="x")
        self.legend = tk.Frame(plot, bg=BACKGROUND, padx=12, pady=6)
        self.legend.pack(fill="x")
        for column in range(2):
            self.legend.columnconfigure(column, weight=1, uniform="channel")
        self.legend_labels = []
        for index, color in enumerate(PALETTE):
            label = tk.Label(self.legend, bg=BACKGROUND, fg=color, anchor="w")
            label.grid(row=index // 2, column=index % 2, sticky="ew", padx=3)
            self.legend_labels.append(label)
        self.canvas.bind("<Motion>", self.move_cursor)
        self.canvas.bind("<Leave>", self.hide_cursor)
        ttk.Label(self, textvariable=self.cursor_text).pack(anchor="w", pady=(8, 0))
        ttk.Label(self, textvariable=self.info, foreground="#536b81", wraplength=830).pack(anchor="w", pady=(5, 0))

    def selection_changed(self, _event):
        for index in self.channels.curselection()[len(PALETTE):]:
            self.channels.selection_clear(index)

    def select_straight_speed(self):
        self.channels.selection_clear(0, "end")
        for index, (key, indexes, _, _) in enumerate(CHANNELS):
            if key == "drive_x" or (key == "velocity" and indexes == (3,)):
                self.channels.selection_set(index)
        self.range_seconds.set("10")
        if self.frozen is not None:
            self.toggle_pause()

    def subscribe_selected(self):
        keys = dict.fromkeys(CHANNELS[index][0] for index in self.channels.curselection())
        _, states = self.controller.snapshot()
        for key in keys:
            if key != "drive_x" and states.get(key) != "等待数据":
                self.subscribe(key)

    def set_connected(self, connected):
        self.subscribe_button.configure(state="normal" if connected else "disabled")
        if not connected:
            self.frozen = None
            self.pause.configure(text="暂停曲线")

    def toggle_pause(self):
        if self.frozen is None:
            samples, states = self.controller.wave_snapshot()
            self.frozen = (time.monotonic(), samples, states)
            self.pause.configure(text="恢复实时")
        else:
            self.frozen = None
            self.pause.configure(text="暂停曲线")
        self.render()

    def render(self):
        canvas = self.canvas
        width = canvas.winfo_width()
        if width < 120:
            return
        canvas.delete("all")
        self.cursor_data = None
        selected = self.channels.curselection()[:len(PALETTE)]
        if self.frozen is None:
            samples, states = self.controller.wave_snapshot()
            end = time.monotonic()
        else:
            end, samples, states = self.frozen
        seconds = int(self.range_seconds.get())
        begin = end - seconds
        groups = defaultdict(list)
        for index, label in enumerate(self.legend_labels):
            if index >= len(selected):
                label.grid_remove()
                continue
            channel = CHANNELS[selected[index]]
            key, _, name, unit = channel
            points = channel_points(channel, samples.get(key, ()), begin, end)
            groups[unit].append((points, PALETTE[index], name))
            if points:
                value = "{:.4g}".format(points[-1][1])
                if end - points[-1][0] > 3:
                    value += " · 已过期"
            else:
                value = "等待驾驶" if key == "drive_x" else states.get(key, "未订阅")
            label.configure(text="●  {}   {}".format(name, value))
            label.grid()
        if not groups:
            canvas.configure(height=330)
            canvas.create_text(width / 2, 165, text="选择左侧参数通道", fill=INK)
            self.info.set("")
            self.cursor_text.set("")
            return

        row_height = 290 if len(groups) == 1 else 172
        height = row_height * len(groups) + 36
        canvas.configure(height=height)
        left, right = 68, width - 22
        for row, (unit, series) in enumerate(groups.items()):
            self.draw_group(row, unit, series, row_height, left, right, begin, end)
        for index in range(6):
            ratio = index / 5
            canvas.create_text(left + (right - left) * ratio, height - 17,
                               text="{:g} s".format((ratio - 1) * seconds), fill=INK)
        self.cursor_data = (left, right, height - 34, begin, end, groups)
        prefix = "已暂停 · " if self.frozen else ""
        self.info.set(prefix + "按电脑下发指令和收到反馈的时间绘制。不同单位各用一组纵轴。")
        if getattr(self, "cursor_x", None) is not None:
            self.draw_cursor(self.cursor_x)

    def draw_group(self, row, unit, series, row_height, left, right, begin, end):
        canvas = self.canvas
        top, bottom = row * row_height + 32, (row + 1) * row_height - 10
        canvas.create_text(left, top - 17, text=unit, anchor="w", fill=INK)
        values = [value for points, _, _ in series for _, value in points]
        low, high = (min(values), max(values)) if values else (-1, 1)
        padding = (high - low) * 0.1 or max(0.05, abs(low) * 0.035)
        low, high = low - padding, high + padding
        for index in range(6):
            x = left + (right - left) * index / 5
            canvas.create_line(x, top, x, bottom, fill=GRID)
        for index in range(5):
            fraction = index / 4
            y = bottom - (bottom - top) * fraction
            canvas.create_line(left, y, right, y, fill=GRID)
            canvas.create_text(left - 7, y, text="{:.3g}".format(low + (high - low) * fraction), anchor="e", fill=INK)
        if not values:
            canvas.create_text((left + right) / 2, (top + bottom) / 2, text="等待有效数据", fill=INK)
        for points, color, _ in series:
            segment = []
            previous = None
            for stamp, value in points:
                if previous is not None and stamp - previous > 0.8:
                    self.draw_segment(segment, color)
                    segment = []
                x = left + (right - left) * (stamp - begin) / (end - begin)
                y = bottom - (bottom - top) * (value - low) / (high - low)
                segment.extend((x, y))
                previous = stamp
            self.draw_segment(segment, color)

    def draw_segment(self, coordinates, color):
        if len(coordinates) > 2:
            self.canvas.create_line(*coordinates, fill=color, width=2)
        elif coordinates:
            x, y = coordinates
            self.canvas.create_oval(x - 2, y - 2, x + 2, y + 2, fill=color, outline="")

    def move_cursor(self, event):
        self.cursor_x = event.x
        self.draw_cursor(event.x)

    def hide_cursor(self, _event):
        self.cursor_x = None
        self.canvas.delete("cursor")
        self.cursor_text.set("")

    def draw_cursor(self, x):
        self.canvas.delete("cursor")
        if self.cursor_data is None:
            self.cursor_text.set("")
            return
        left, right, bottom, begin, end, groups = self.cursor_data
        if not left <= x <= right:
            self.cursor_text.set("")
            return
        stamp = begin + (end - begin) * (x - left) / (right - left)
        self.canvas.create_line(x, 32, x, bottom, fill="#90b0ca", dash=(3, 3), tags="cursor")
        readout = ["{:.2f} s".format(stamp - end)]
        for group in groups.values():
            for points, _, name in group:
                if points:
                    sample = min(points, key=lambda point: abs(point[0] - stamp))
                    if abs(sample[0] - stamp) <= 0.35:
                        readout.append("{} {:.4g}".format(name, sample[1]))
        self.cursor_text.set("   ·   ".join(readout))

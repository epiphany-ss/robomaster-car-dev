"""Chinese desktop dashboard. All widget access occurs on Tk's main thread."""
import csv
import ipaddress
import json
import logging
import os
import queue
import subprocess
import sys
import time
import tkinter as tk
from tkinter import ttk, messagebox

import cv2
from PIL import Image, ImageDraw, ImageTk

from .backend import ConsoleController, TELEMETRY, number
from .catalog import APP_ROOT, EXAMPLES, OUTPUT, PROJECT, audit_features, sdk_version
from .video_metrics import FrameRate
from .waveform import WaveformPanel

BG = "#eef2f6"
NAVY = "#112b41"
INK = "#18354b"
MUTED = "#64798a"
BLUE = "#1675be"
GREEN = "#18806c"
RED = "#c33b49"
ROBOT_MODE_LABELS = {"free": "自由模式", "chassis_lead": "云台跟随车头", "gimbal_lead": "底盘跟随云台"}

TOPICS = {
    "battery": ("电量", "电量 %"),
    "position": ("底盘位置", "x / y（m），z（°），上电坐标系"),
    "attitude": ("底盘姿态", "yaw / pitch / roll（°）"),
    "imu": ("IMU", "加速度 x/y/z / 陀螺仪 x/y/z（SDK 回传值）"),
    "esc": ("四轮电机", "速度 rpm / 角度 / 时间戳 / 状态"),
    "velocity": ("底盘速度", "全局 x/y/z / 机体 x/y/z（m/s）"),
    "gimbal": ("云台角度", "机体 pitch/yaw / 上电 pitch/yaw（°）"),
    "distance": ("TOF 测距", "1–4 号距离（mm，0 不代表已安装）"),
    "adapter": ("传感器转接板", "12 路 IO / 12 路 ADC 原始值"),
    "servo": ("舵机", "在线标记 / 速度原始值 / 角度原始值"),
    "armor": ("装甲受击", "装甲编号 / 受击类型"),
    "infrared": ("红外受击", "累计次数"),
}


def compact(value):
    if isinstance(value, float):
        return "{:.3f}".format(value)
    if isinstance(value, (tuple, list)):
        return "[" + ", ".join(compact(v) for v in value) + "]"
    if isinstance(value, dict):
        return "  ".join("{}: {}".format(k, compact(v)) for k, v in value.items())
    return str(value)


class ScrollPage(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent)
        canvas = tk.Canvas(self, bg=BG, highlightthickness=0)
        bar = ttk.Scrollbar(self, orient="vertical", command=canvas.yview)
        bar.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        self.body = ttk.Frame(canvas, padding=20)
        window = canvas.create_window((0, 0), window=self.body, anchor="nw")
        canvas.configure(yscrollcommand=bar.set)
        self.body.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(window, width=e.width))
        self.canvas = canvas


class ConsoleWindow:
    def __init__(self, root, controller=None, demo=False):
        self.root = root
        self.controller = controller or ConsoleController()
        self.demo = demo
        self.connected = False
        self.busy = False
        self.closing = False
        self.held = False
        self.current_page = "驾驶总览"
        self.hardware_buttons = []
        self.record_buttons = []
        self.pages = {}
        self.nav_buttons = {}
        self.vars = {}
        self.topic_vars = {}
        self.last_stamp = 0
        self.last_render = 0
        self.preview_frames = FrameRate()
        self.photo = None
        self.qr_photo = None
        self.pair_process = None
        self.event_rows = []
        self.audit = audit_features()
        self._build()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind_all("<ButtonRelease-1>", self.release, add="+")
        root.bind_all("<Escape>", self.stop, add="+")
        root.bind_all("<space>", self._space, add="+")
        root.bind("<FocusOut>", self._lost_focus, add="+")
        root.bind_all("<MouseWheel>", self._scroll, add="+")
        root.after(80, self.poll)
        root.after(33, self.poll_video)

    def var(self, key, default=""):
        value = tk.StringVar(value=str(default))
        self.vars[key] = value
        return value

    def _build(self):
        root = self.root
        root.title("RoboMaster EP · 综合控制台" + (" · 离线演示" if self.demo else ""))
        width = min(1440, root.winfo_screenwidth() - 70)
        height = min(940, root.winfo_screenheight() - 90)
        root.geometry("{}x{}+25+25".format(max(1100, width), max(720, height)))
        root.minsize(1050, 700)
        root.configure(bg=BG)
        root.option_add("*Font", ("Microsoft YaHei UI", 10))
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background=BG)
        style.configure("TLabel", background=BG, foreground=INK)
        style.configure("TButton", padding=(12, 8), background="#dfe8ef", foreground=INK)
        style.map("TButton", background=[("active", "#c9dbe8")])
        style.configure("Accent.TButton", background=BLUE, foreground="white")
        style.map("Accent.TButton", background=[("active", "#0c5c9b"), ("disabled", "#95afc3")])
        style.configure("TLabelframe", background=BG, bordercolor="#cfdae4")
        style.configure("TLabelframe.Label", background=BG, foreground=INK, font=("Microsoft YaHei UI", 11, "bold"))
        style.configure("Treeview", rowheight=34, font=("Microsoft YaHei UI", 10), background="white", fieldbackground="white")
        style.configure("Treeview.Heading", font=("Microsoft YaHei UI", 10, "bold"), padding=8)

        header = tk.Frame(root, bg=NAVY, padx=24, pady=17)
        header.pack(fill="x")
        brand = tk.Frame(header, bg=NAVY)
        brand.pack(side="left")
        tk.Label(brand, text="ROBOMASTER  /  EP", bg=NAVY, fg="#83b7d7", font=("Segoe UI", 10, "bold")).pack(anchor="w")
        tk.Label(brand, text="小车综合控制台", bg=NAVY, fg="white", font=("Microsoft YaHei UI", 23, "bold")).pack(anchor="w")
        tk.Button(header, text="■  停止运动   Esc", command=self.stop, bg=RED, fg="white", activebackground="#a52d3c", activeforeground="white", relief="flat", padx=20, pady=12, font=("Microsoft YaHei UI", 13, "bold")).pack(side="right")
        text = "离线演示 · 全部数据为模拟" if self.demo else "本地运行  ·  SDK " + sdk_version()
        tk.Label(header, text=text, bg=NAVY, fg="#bdd2e0", padx=20).pack(side="right")

        main = ttk.Frame(root)
        main.pack(fill="both", expand=True)
        sidebar = tk.Frame(main, bg=NAVY, width=180)
        sidebar.pack(side="left", fill="y")
        sidebar.pack_propagate(False)
        tk.Label(sidebar, text="工作空间", bg=NAVY, fg="#7e9db3", pady=14).pack(anchor="w", padx=20)
        for title in ("驾驶总览", "连接与配网", "底盘与云台", "相机与视觉", "实时数据", "参数曲线", "灯光与发射器", "舵机与传感器", "功能核验", "事件与文件"):
            button = tk.Button(sidebar, text=title, command=lambda t=title: self.show(t), anchor="w", bg=NAVY, fg="#bdd0dd", activebackground="#244b66", activeforeground="white", relief="flat", padx=22, pady=10)
            button.pack(fill="x", pady=1)
            self.nav_buttons[title] = button
        tk.Label(sidebar, text="松开按钮即停止\n空格 / Esc 停止运动", bg=NAVY, fg="#8ca8ba", justify="left").pack(side="bottom", padx=18, pady=12)

        right = ttk.Frame(main)
        right.pack(side="left", fill="both", expand=True)
        connection_bar = ttk.Frame(right, padding=(20, 10))
        connection_bar.pack(fill="x")
        self.status = self.var("status", "未连接 · 选择连接方式后连接小车")
        self.status_label = ttk.Label(connection_bar, textvariable=self.status, foreground=MUTED)
        self.status_label.pack(side="left", fill="x", expand=True)
        self.connect_button = ttk.Button(connection_bar, text="连接小车", style="Accent.TButton", command=self.toggle_connection)
        self.connect_button.pack(side="right")
        self.mode = self.var("mode", "组网 STA")
        self.mode_box = ttk.Combobox(connection_bar, textvariable=self.mode, values=("组网 STA", "直连 AP", "USB RNDIS"), state="readonly", width=14)
        self.mode_box.pack(side="right", padx=10)
        self.recording_indicator = ttk.Label(connection_bar, foreground=RED)
        self.recording_indicator.pack(side="right", padx=8)
        ttk.Separator(right).pack(fill="x")
        self.content = ttk.Frame(right)
        self.content.pack(fill="both", expand=True)
        self._overview()
        self._connection()
        self._motion()
        self._camera()
        self._telemetry()
        self._waveform()
        self._lights()
        self._sensors()
        self._inventory()
        self._events()
        footer = ttk.Frame(right, padding=(20, 7))
        footer.pack(fill="x")
        self.notice = self.var("notice", "就绪 · 打开界面不会自动连接或运动")
        ttk.Label(footer, textvariable=self.notice, foreground=MUTED).pack(anchor="w")
        self.show("驾驶总览", stop=False)

    def page(self, title, subtitle):
        page = ScrollPage(self.content)
        self.pages[title] = page
        ttk.Label(page.body, text=title, font=("Microsoft YaHei UI", 22, "bold")).pack(anchor="w")
        ttk.Label(page.body, text=subtitle, foreground=MUTED, wraplength=950).pack(anchor="w", pady=(5, 18))
        return page.body

    def box(self, parent, title):
        frame = ttk.LabelFrame(parent, text=title, padding=15)
        frame.pack(fill="x", pady=(0, 14))
        return frame

    def field(self, parent, label, key, default="", width=12):
        frame = ttk.Frame(parent)
        frame.pack(side="left", padx=(0, 14), pady=5)
        ttk.Label(frame, text=label).pack(anchor="w", pady=(0, 4))
        entry = ttk.Entry(frame, textvariable=self.var(key, default), width=width)
        entry.pack(anchor="w")
        return entry

    def combo(self, parent, label, key, values, width=19):
        frame = ttk.Frame(parent)
        frame.pack(side="left", padx=(0, 14), pady=5)
        ttk.Label(frame, text=label).pack(anchor="w", pady=(0, 4))
        box = ttk.Combobox(frame, textvariable=self.var(key, values[0]), values=values, state="readonly", width=width)
        box.pack(anchor="w")
        return box

    def button(self, parent, label, command, hardware=True, side="left", accent=False):
        button = ttk.Button(parent, text=label, command=command, style="Accent.TButton" if accent else "TButton")
        button.pack(side=side, padx=(0, 10), pady=6)
        if hardware:
            button.configure(state="disabled")
            self.hardware_buttons.append(button)
        return button

    def row(self, parent):
        frame = ttk.Frame(parent)
        frame.pack(fill="x", pady=2)
        return frame

    def send(self, operation, **params):
        try:
            if self.controller.submit(operation, **params):
                self.notice.set("操作已提交，等待设备回复")
        except Exception as exc:
            self.log("错误", str(exc))

    def values(self, *keys):
        return {key: self.vars[key].get().strip() for key in keys}

    def _overview(self):
        body = self.page("驾驶总览", "视频、关键状态与手动驾驶集中显示。按住按钮运动，松开、移出按钮或切换窗口时停止。")
        cards = self.row(body)
        for key, label in (("battery_card", "电池电量"), ("pose_card", "底盘姿态（偏航 / 俯仰 / 横滚）"), ("link_card", "通信状态")):
            card = tk.Frame(cards, bg="white", padx=18, pady=14, highlightbackground="#dce4eb", highlightthickness=1)
            card.pack(side="left", fill="both", expand=True, padx=(0, 12))
            tk.Label(card, text=label, bg="white", fg=MUTED).pack(anchor="w")
            tk.Label(card, textvariable=self.var(key, "—"), bg="white", fg=INK, font=("Microsoft YaHei UI", 19, "bold")).pack(anchor="w", pady=(5, 0))
        panels = self.row(body)
        panels.columnconfigure(0, weight=3)
        panels.columnconfigure(1, weight=2)
        video = ttk.LabelFrame(panels, text="实时画面", padding=10)
        video.grid(row=0, column=0, sticky="nsew", padx=(0, 14), pady=12)
        self.video_surface = tk.Frame(video, bg="#152c3d", height=300)
        self.video_surface.pack(fill="both", expand=True)
        self.video_surface.pack_propagate(False)
        self.video_label = tk.Label(self.video_surface, text="CAMERA  /  待开启\n\n连接小车后，点击下方“开启视频”", bg="#152c3d", fg="#94b1c6")
        self.video_label.pack(fill="both", expand=True)
        self.video_state = self.var("video_state", "视频未开启")
        self.video_metrics = self.var("video_metrics", "收帧 — fps · 预览 — fps · 最大间隔 — ms")
        self.recording_state = self.var("recording_state", "未录制")
        ttk.Label(video, textvariable=self.video_state, foreground=MUTED).pack(anchor="w", pady=(6, 0))
        ttk.Label(video, textvariable=self.video_metrics, foreground=MUTED).pack(anchor="w")
        actions = self.row(video)
        self.button(actions, "开启视频", self.start_video)
        self.button(actions, "关闭", lambda: self.send("video_stop"))
        self.button(actions, "保存图像", self.capture)
        self.recording_controls(video)
        driver = ttk.LabelFrame(panels, text="手动驾驶", padding=12)
        driver.grid(row=0, column=1, sticky="nsew", pady=12)
        self.field(self.row(driver), "平移速度 m/s（0.05–0.4）", "drive_speed", "0.35", 20)
        self.field(self.row(driver), "转向速度 °/s（10–60）", "turn_speed", "30", 20)
        self.chassis_feedback = self.var("chassis_feedback", "车身速度回传 · 未连接")
        ttk.Label(driver, textvariable=self.chassis_feedback, foreground=MUTED, wraplength=360).pack(anchor="w", pady=(3, 0))
        grid = ttk.Frame(driver)
        grid.pack(fill="both", expand=True, pady=10)
        for i in range(3):
            grid.columnconfigure(i, weight=1, uniform="drive")
            grid.rowconfigure(i, weight=1)
        directions = (("↶ 左转", "turn_left", 0, 0), ("↑ 前进", "forward", 0, 1), ("右转 ↷", "turn_right", 0, 2), ("← 左移", "left", 1, 0), ("右移 →", "right", 1, 2), ("↓ 后退", "back", 2, 1))
        for text, direction, r, c in directions:
            button = tk.Button(grid, text=text, bg="#dbe9f3", fg=INK, relief="flat", padx=7, pady=14, state="disabled")
            button.grid(row=r, column=c, padx=3, pady=3, sticky="nsew")
            button.bind("<ButtonPress-1>", lambda e, d=direction: self.drive(d))
            button.bind("<Leave>", self.release)
            self.hardware_buttons.append(button)
        tk.Button(grid, text="■ 停止", command=self.stop, bg=RED, fg="white", relief="flat").grid(row=1, column=1, sticky="nsew", padx=3, pady=3)
        ttk.Label(driver, text="方向以车头为准\n本页仅鼠标按住控制", foreground=MUTED, justify="center").pack(pady=4)
        self.motion_status = self.var("motion_status", "运动待命")
        ttk.Label(body, textvariable=self.motion_status, foreground=BLUE, font=("Microsoft YaHei UI", 11, "bold")).pack(anchor="w", pady=8)
        links = self.row(body)
        self.button(links, "查看底盘、IMU 与传感器数据 →", lambda: self.show("实时数据"), hardware=False)
        self.button(links, "查看直线起步曲线", self.show_straight_speed, hardware=False)

    def _connection(self):
        body = self.page("连接与配网", "组网 STA、热点直连 AP 和 USB RNDIS 均使用当前 SDK。一次只运行一个连接小车的程序。")
        box = self.box(body, "连接参数")
        row = self.row(box)
        self.field(row, "电脑网卡 IPv4（留空自动）", "local_ip", "", 24)
        self.field(row, "小车 SN（留空自动发现）", "serial", "", 24)
        self.combo(row, "协议", "protocol", ("udp", "tcp"), 9)
        ttk.Label(box, text="STA：电脑与小车连接同一 Wi-Fi。AP：电脑连接小车热点。USB：先安装并启用 RNDIS 网络驱动。", foreground=MUTED, wraplength=900).pack(anchor="w", pady=10)
        self.button(self.row(box), "查询固件 / SN / 当前模式", lambda: self.send("query"))
        self.robot_info = self.var("robot_info", "SDK 版本：{}（无需连接）\n机器人信息：连接后查询".format(sdk_version()))
        ttk.Label(box, textvariable=self.robot_info, justify="left", wraplength=900).pack(anchor="w", pady=10)
        mode = self.box(body, "整机运动模式")
        row = self.row(mode)
        self.combo(row, "模式", "robot_mode", tuple("{} {}".format(label, key) for key, label in ROBOT_MODE_LABELS.items()), 36)
        self.button(row, "应用模式", lambda: self.send("robot_mode", mode=self.vars["robot_mode"].get().split()[-1]))
        self.robot_mode_status = self.var("robot_mode_status", "整机模式：等待查询")
        ttk.Label(mode, textvariable=self.robot_mode_status, foreground=BLUE).pack(anchor="w", pady=(5, 0))
        ttk.Label(mode, text="跟随模式会联动车身和云台。切换前先停止运动。", foreground=MUTED).pack(anchor="w", pady=8)
        pairing = self.box(body, "扫码配网")
        ttk.Label(pairing, text="电脑先连接目标 Wi-Fi，输入名称和密码，再让小车扫描二维码。配网窗口关闭后临时二维码自动删除。", foreground=MUTED, wraplength=900).pack(anchor="w")
        self.pair_button = self.button(self.row(pairing), "打开扫码配网窗口", self.open_pairing, hardware=False)
        ttk.Label(pairing, text="配网完成后，在顶部选择“组网 STA”，点击“连接小车”。", foreground=MUTED).pack(anchor="w", pady=8)

    def _motion(self):
        body = self.page("底盘与云台", "底盘定位动作一次执行；轮速与云台转速按住才运行。动作进度及异常显示在底部和事件日志。")
        box = self.box(body, "底盘定距 / 转角")
        row = self.row(box)
        self.field(row, "前后 x / m（±1）", "move_x", "0.2")
        self.field(row, "左右 y / m（±1）", "move_y", "0")
        self.field(row, "旋转 z / °（±180）", "move_z", "0")
        self.field(row, "平移速度上限 m/s（0.5–1）", "move_speed", "0.5")
        self.button(self.row(box), "执行一次定位动作", lambda: self.send("move", x=self.vars["move_x"].get(), y=self.vars["move_y"].get(), z=self.vars["move_z"].get(), speed=self.vars["move_speed"].get()), accent=True)
        ttk.Label(box, textvariable=self.chassis_feedback, foreground=BLUE).pack(anchor="w", pady=(3, 0))
        ttk.Label(box, text="SDK 限速参数最低可填 0.5 m/s。短距离动作可能在达到该值前就减速。低速调试可用「驾驶总览」的速度控制。y 正值为右移，z 正值为左转。", foreground=MUTED, wraplength=900).pack(anchor="w", pady=5)
        wheels = self.box(body, "四轮独立速度 · rpm（±100）")
        row = self.row(wheels)
        for key, label in (("w1", "右前轮"), ("w2", "左前轮"), ("w3", "左后轮"), ("w4", "右后轮")):
            self.field(row, label, key, "0")
        self.hold_button(self.row(wheels), "按住应用四轮速度", lambda: ("wheels", [float(self.vars[k].get()) for k in ("w1", "w2", "w3", "w4")]))
        gimbal = self.box(body, "云台角度 / 状态")
        row = self.row(gimbal)
        self.field(row, "俯仰 pitch / °", "gimbal_pitch", "0")
        self.field(row, "偏航 yaw / °", "gimbal_yaw", "0")
        self.field(row, "速度 °/s（5–60）", "gimbal_speed", "20")
        self.combo(row, "坐标方式", "gimbal_relative", ("绝对角度", "相对角度"), 12)
        row = self.row(gimbal)
        self.button(row, "转到角度", lambda: self.send("gimbal_move", pitch=self.vars["gimbal_pitch"].get(), yaw=self.vars["gimbal_yaw"].get(), speed=self.vars["gimbal_speed"].get(), relative=self.vars["gimbal_relative"].get() == "相对角度"))
        self.button(row, "回中", lambda: self.send("gimbal_center"))
        self.button(row, "休眠", lambda: self.send("gimbal_suspend"))
        self.button(row, "恢复", lambda: self.send("gimbal_resume"))
        ttk.Label(gimbal, text="绝对角度：pitch −20～30°、yaw ±180°。相对角度：pitch ±30°、yaw ±90°。", foreground=MUTED).pack(anchor="w", pady=5)
        row = self.row(gimbal)
        self.field(row, "俯仰转速 °/s（±60）", "gimbal_vp", "10", 20)
        self.field(row, "偏航转速 °/s（±60）", "gimbal_vy", "0", 20)
        self.hold_button(self.row(gimbal), "按住以指定转速运行云台", lambda: ("gimbal", [float(self.vars[k].get()) for k in ("gimbal_vp", "gimbal_vy")]))

    def _camera(self):
        body = self.page("相机与视觉", "实时画面在驾驶总览。截图、录像和录音保存在“运行输出”。")
        box = self.box(body, "视频与取帧")
        row = self.row(box)
        self.combo(row, "分辨率（开启前选择）", "resolution", ("360p", "540p", "720p"), 18)
        strategy = self.combo(row, "取帧策略", "strategy", ("pipeline", "newest"), 18)
        strategy.bind("<<ComboboxSelected>>", lambda e: self.send("video_strategy", strategy=self.vars["strategy"].get()) if self.connected else None)
        row = self.row(box)
        self.button(row, "开启视频", self.start_video)
        self.button(row, "关闭视频", lambda: self.send("video_stop"))
        self.button(row, "保存当前帧 PNG", self.capture)
        self.button(row, "回到实时画面", lambda: self.show("驾驶总览"), hardware=False)
        ttk.Label(box, textvariable=self.video_metrics, foreground=BLUE).pack(anchor="w", pady=(6, 0))
        ttk.Label(box, text="帧率和最大间隔统计最近 2 秒。默认按顺序收帧，预览始终显示最新画面。选择 newest 时，SDK 可能跳过积压的帧。", foreground=MUTED, wraplength=900).pack(anchor="w", pady=8)
        recording = self.box(body, "视频录制 · MP4")
        self.recording_controls(recording, folder=True)
        ttk.Label(recording, text="开启视频后即可录制。结束录制后可继续预览。MP4 保存相机画面，音频可在下方单独录制。", foreground=MUTED, wraplength=900).pack(anchor="w", pady=(3, 5))
        audio = self.box(body, "录音 · WAV / 48 kHz / 单声道")
        row = self.row(audio)
        self.field(row, "录音秒数（1–60）", "audio_seconds", "5", 18)
        self.button(row, "开始录音", lambda: self.send("audio_start", seconds=self.vars["audio_seconds"].get()))
        self.button(row, "停止录音", lambda: self.send("audio_stop"))
        ttk.Label(audio, textvariable=self.var("audio_state", "未录音"), foreground=MUTED).pack(anchor="w", pady=8)
        vision = self.box(body, "机器人视觉识别")
        row = self.row(vision)
        self.combo(row, "识别目标", "vision_type", ("标签 marker", "线条 line", "行人 person", "手势 gesture"), 20)
        self.combo(row, "线条 / 标签颜色", "vision_color", ("blue", "red", "green"), 18)
        row = self.row(vision)
        self.button(row, "开始识别", lambda: self.send("vision_start", name=self.vars["vision_type"].get().split()[-1], color=self.vars["vision_color"].get()))
        self.button(row, "停止识别", lambda: self.send("vision_stop"))
        row = self.row(vision)
        self.button(row, "云台跟随车头", lambda: self.send("robot_mode", mode="chassis_lead"))
        self.button(row, "恢复自由模式", lambda: self.send("robot_mode", mode="free"))
        ttk.Label(row, textvariable=self.robot_mode_status, foreground=BLUE).pack(side="left", padx=5)
        ttk.Label(vision, textvariable=self.var("vision_state", "识别未开启"), foreground=BLUE).pack(anchor="w", pady=8)
        self.vision_result = tk.Text(vision, height=8, wrap="word", bg="white", fg=INK, relief="flat", padx=12, pady=10, state="disabled")
        self.vision_result.pack(fill="x")
        ttk.Label(vision, text="一次选择一种识别类型。开启视频后可观察识别框或线条点；没有检测到目标时列表为空。识别结果超过 1 秒不再叠加到画面。", foreground=MUTED, wraplength=900).pack(anchor="w", pady=8)

    def _telemetry(self):
        body = self.page("实时数据", "默认订阅车身速度（20 Hz）以及电量、位置、姿态、IMU 和四轮电机（5 Hz）。其他模块按需订阅；未回传数据不会显示为 0。")
        row = self.row(body)
        self.combo(row, "选择数据源", "topic", tuple(label for label, _ in TOPICS.values()), 22)
        self.button(row, "订阅 / 重试", lambda: self.topic_action(True))
        self.button(row, "取消订阅", lambda: self.topic_action(False))
        self.button(row, "导出当前数据 CSV", self.export_csv, hardware=False)
        self.button(row, "查看参数曲线", lambda: self.show("参数曲线"), hardware=False)
        columns = ("title", "value", "state", "age")
        self.data_tree = ttk.Treeview(body, columns=columns, show="headings", height=12)
        for key, label, width in (("title", "数据源", 120), ("value", "最新数据", 460), ("state", "状态", 120), ("age", "距更新", 90)):
            self.data_tree.heading(key, text=label)
            self.data_tree.column(key, width=width, stretch=key == "value")
        self.data_tree.pack(fill="x", pady=16)
        for key, (label, _) in TOPICS.items():
            self.data_tree.insert("", "end", iid=key, values=(label, "—", "未订阅", "—"))
        self.data_tree.bind("<<TreeviewSelect>>", self.topic_selected)
        details = self.box(body, "数据说明 / 选中一行查看完整值")
        ttk.Label(details, textvariable=self.var("data_details", "位置采用上电坐标系。IMU 与舵机订阅展示 SDK 回传值；舵机角度可在舵机页单独查询。"), wraplength=920, justify="left").pack(anchor="w")
        ttk.Label(body, text="受击事件是离散事件，长时间没有事件属正常；连续数据超过 3 秒未更新会标记“数据过期”。", foreground=MUTED, wraplength=900).pack(anchor="w", pady=8)

    def _waveform(self):
        body = self.page("参数曲线", "选择要观察的参数。云台、测距、舵机或 ADC 需要先订阅对应的数据源。")
        self.waveform = WaveformPanel(body, self.controller, lambda key: self.send("subscribe", key=key, enabled=True))
        self.waveform.pack(fill="x")

    def recording_controls(self, parent, folder=False):
        row = self.row(parent)
        start = self.button(row, "开始录制", lambda: self.send("recording_start"), hardware=False)
        stop = self.button(row, "结束录制", lambda: self.send("recording_stop"), hardware=False)
        start.state(["disabled"])
        stop.state(["disabled"])
        self.record_buttons.append((start, stop))
        if folder:
            self.button(row, "打开录像文件夹", lambda: self.open_folder(OUTPUT / "视频"), hardware=False)
        ttk.Label(parent, textvariable=self.recording_state, foreground=BLUE, wraplength=400).pack(anchor="w", pady=(0, 5))

    def update_recording_buttons(self):
        thread = self.controller.recording_thread
        recording = thread is not None and thread.is_alive()
        ready = self.connected and not self.busy
        indicator = ("正在保存录像" if self.controller.recording_stop.is_set() else "● 录像中") if recording else ""
        self.recording_indicator.configure(text=indicator)
        can_start = ready and self.controller.video_running and not self.controller.video_stop.is_set() and not recording
        can_stop = ready and recording and not self.controller.recording_stop.is_set()
        for start, stop in self.record_buttons:
            start.state(["!disabled" if can_start else "disabled"])
            stop.state(["!disabled" if can_stop else "disabled"])

    def _lights(self):
        body = self.page("灯光与发射器", "控制装甲灯与发射器灯，手动单次红外发射。发射需要在本页勾选启用；离开本页或断开时自动取消勾选。")
        led = self.box(body, "装甲灯")
        row = self.row(led)
        self.combo(row, "灯组", "led_comp", ("全部 all", "上装甲 top_all", "下装甲 bottom_all", "左上 top_left", "右上 top_right", "前 bottom_front", "后 bottom_back", "左 bottom_left", "右 bottom_right"), 25)
        self.combo(row, "效果", "led_effect", ("常亮 on", "关闭 off", "呼吸 breath", "闪烁 flash"), 18)
        row = self.row(led)
        for key, label, default in (("led_r", "R（0–255）", "0"), ("led_g", "G（0–255）", "120"), ("led_b", "B（0–255）", "255")):
            self.field(row, label, key, default)
        self.button(self.row(led), "应用装甲灯", lambda: self.send("led", comp=self.vars["led_comp"].get().split()[-1], effect=self.vars["led_effect"].get().split()[-1], r=self.vars["led_r"].get(), g=self.vars["led_g"].get(), b=self.vars["led_b"].get()), accent=True)
        bead = self.box(body, "云台灯珠独立控制 · 使用上方 RGB 颜色")
        row = self.row(bead)
        self.combo(row, "灯组", "bead_comp", ("两侧 top_all", "左侧 top_left", "右侧 top_right"), 22)
        self.combo(row, "效果", "bead_effect", ("点亮 on", "关闭 off"), 16)
        row = self.row(bead)
        self.led_bits = []
        for index in range(8):
            value = tk.BooleanVar(value=index % 2 == 0)
            self.led_bits.append(value)
            ttk.Checkbutton(row, text=str(index), variable=value).pack(side="left", padx=9, pady=6)
        self.button(self.row(bead), "应用选中灯珠", lambda: self.send("gimbal_led", comp=self.vars["bead_comp"].get().split()[-1], effect=self.vars["bead_effect"].get().split()[-1], leds=[i for i, v in enumerate(self.led_bits) if v.get()], r=self.vars["led_r"].get(), g=self.vars["led_g"].get(), b=self.vars["led_b"].get()))
        bl = self.box(body, "发射器灯")
        row = self.row(bl)
        self.field(row, "亮度（0–255）", "blaster_brightness", "80")
        self.combo(row, "效果", "blaster_effect", ("常亮 on", "关闭 off", "闪烁 flash", "呼吸 breath"), 18)
        self.button(row, "应用发射器灯", lambda: self.send("blaster_led", brightness=self.vars["blaster_brightness"].get(), effect=self.vars["blaster_effect"].get().split()[-1]))
        fire = self.box(body, "单次发射")
        self.armed = tk.BooleanVar(value=False)
        ttk.Checkbutton(fire, text="启用本页发射按钮（每次只发射一次）", variable=self.armed).pack(anchor="w", pady=8)
        row = self.row(fire)
        self.button(row, "发射 1 次红外", lambda: self.fire("ir"))
        ttk.Label(fire, text="需要安装对应发射器，并确认发射方向。停止运动按钮会取消排队指令，已发出的单次发射无法撤回。", foreground=MUTED, wraplength=900).pack(anchor="w", pady=8)

    def _sensors(self):
        body = self.page("舵机与传感器", "这些接口在 SDK 中齐全。实际读数取决于小车是否连接了对应舵机、测距模块与传感器转接板。")
        box = self.box(body, "舵机角度")
        row = self.row(box)
        self.combo(row, "舵机编号", "servo_index", ("1", "2", "3"), 12)
        self.field(row, "目标角度 °（±180）", "servo_angle", "0", 20)
        row = self.row(box)
        self.button(row, "设置角度", lambda: self.send("servo_move", index=self.vars["servo_index"].get(), angle=self.vars["servo_angle"].get()))
        self.button(row, "查询角度", lambda: self.send("servo_query", index=self.vars["servo_index"].get()))
        self.button(row, "订阅舵机数据", lambda: self.send("subscribe", key="servo", enabled=True))
        ttk.Label(box, textvariable=self.var("servo_result", "等待查询或订阅"), wraplength=900).pack(anchor="w", pady=10)
        sensor = self.box(body, "传感器转接板")
        row = self.row(sensor)
        self.field(row, "转接板编号（1–8）", "sensor_id", "1", 20)
        self.combo(row, "端口", "sensor_port", ("1", "2"), 12)
        self.button(row, "读取 ADC / IO / 脉宽", lambda: self.send("sensor_query", id=self.vars["sensor_id"].get(), port=self.vars["sensor_port"].get()))
        self.button(self.row(sensor), "订阅转接板连续数据", lambda: self.send("subscribe", key="adapter", enabled=True))
        ttk.Label(sensor, textvariable=self.var("sensor_result", "等待查询或订阅"), wraplength=900).pack(anchor="w", pady=10)
        tof = self.box(body, "TOF 测距")
        self.button(self.row(tof), "订阅 1–4 路距离", lambda: self.send("subscribe", key="distance", enabled=True))
        ttk.Label(tof, textvariable=self.var("distance_result", "等待测距数据（mm）"), wraplength=900).pack(anchor="w", pady=8)
        self.button(self.row(body), "打开实时数据查看全部状态 →", lambda: self.show("实时数据"), hardware=False)

    def _inventory(self):
        body = self.page("功能核验", "分别检查本机示例文件与已安装 SDK 的接口。此处“齐全”表示软件具备，设备实际可用性以连接后的回传为准。")
        tree = ttk.Treeview(body, columns=("folder", "title", "count", "status"), show="headings", height=12)
        for key, label, width in (("folder", "示例目录", 155), ("title", "功能", 290), ("count", "脚本数", 75), ("status", "文件 / 接口核验", 280)):
            tree.heading(key, text=label)
            tree.column(key, width=width, stretch=key in ("title", "status"))
        tree.pack(fill="x", pady=5)
        for item in self.audit:
            tree.insert("", "end", values=tuple(item[k] for k in ("folder", "title", "count", "status")))
        ttk.Label(body, text="说明：09_armor 对应装甲受击与红外事件，电量来自 08_battery。机械臂、机械爪、无人机与多机控制未纳入控制台，原始示例保留。", foreground=MUTED, wraplength=900).pack(anchor="w", pady=16)
        self.button(self.row(body), "打开官方示例目录", lambda: self.open_folder(EXAMPLES), hardware=False)

    def _events(self):
        body = self.page("事件与文件", "记录连接、操作结果和模块错误；视频截图、WAV 录音与导出的数据保存在本地。")
        row = self.row(body)
        self.button(row, "打开运行输出", lambda: self.open_folder(OUTPUT), hardware=False)
        self.button(row, "导出当前数据 CSV", self.export_csv, hardware=False)
        self.button(row, "导出事件日志", self.export_events, hardware=False)
        self.log_text = tk.Text(body, height=24, wrap="word", bg="white", fg=INK, relief="flat", padx=14, pady=12, state="disabled")
        self.log_text.pack(fill="both", expand=True, pady=12)

    def show_straight_speed(self):
        self.show("参数曲线")
        self.waveform.select_straight_speed()

    def show(self, title, stop=True):
        if stop and (self.held or self.controller.actions):
            self.stop()
        else:
            self.release()
        if hasattr(self, "armed"):
            self.armed.set(False)
        for name, page in self.pages.items():
            page.pack_forget()
            self.nav_buttons[name].configure(bg="#244b66" if name == title else NAVY, fg="white" if name == title else "#bdd0dd")
        self.pages[title].pack(fill="both", expand=True)
        self.current_page = title

    def toggle_connection(self):
        if self.busy or self.closing:
            return
        if self.connected:
            self.stop()
            self.controller.disconnect()
            self.set_connected(False, True)
            self.status.set("正在断开并清理资源……")
            return
        if self.pair_process and self.pair_process.poll() is None:
            self.notice.set("请先完成或关闭扫码配网窗口")
            return
        address = self.vars["local_ip"].get().strip()
        try:
            if address:
                ipaddress.IPv4Address(address)
        except ValueError:
            self.notice.set("电脑 IPv4 格式不正确，也可留空")
            self.show("连接与配网")
            return
        mode = {"组网 STA": "sta", "直连 AP": "ap", "USB RNDIS": "rndis"}[self.mode.get()]
        self.set_connected(False, True)
        self.status.set("正在连接……")
        if not self.controller.submit("connect", mode=mode, local_ip=address, sn=self.vars["serial"].get().strip(), protocol=self.vars["protocol"].get()):
            self.set_connected(False)

    def set_connected(self, connected, busy=False):
        self.connected, self.busy = connected, busy
        self.waveform.set_connected(connected and not busy)
        self.update_recording_buttons()
        for button in self.hardware_buttons:
            button.configure(state="normal" if connected and not busy else "disabled")
        self.connect_button.configure(text="断开连接" if connected else "连接小车", state="disabled" if busy else "normal")
        self.mode_box.configure(state="disabled" if connected or busy else "readonly")
        self.pair_button.configure(state="disabled" if connected or busy else "normal")
        if not connected:
            self.armed.set(False)
            self.release()
            self.vars["battery_card"].set("—")
            self.vars["pose_card"].set("—")
            self.chassis_feedback.set("车身速度回传 · 未连接")
            self.vars["link_card"].set("未连接")
            self.vars["robot_info"].set("SDK 版本：{}\n机器人信息：未连接".format(sdk_version()))
            self.robot_mode_status.set("整机模式：等待查询")

    def update_robot_mode(self, mode):
        label = ROBOT_MODE_LABELS.get(mode)
        self.robot_mode_status.set("整机模式：" + (label or "未确认"))
        if label is not None:
            self.vars["robot_mode"].set("{} {}".format(label, mode))

    def drive(self, direction):
        try:
            if direction in ("turn_left", "turn_right"):
                turn = number(self.vars["turn_speed"].get(), 10, 60, "转向速度（°/s）")
                left = direction == "turn_left"
                request = "左转" if left else "右转"
                self.begin_hold("chassis", (0, 0, -turn if left else turn),
                                "已请求{} {:g} °/s · 松开停止".format(request, turn))
                return
            speed = number(self.vars["drive_speed"].get(), 0.05, 0.4, "平移速度（m/s）")
            values = {"forward": (speed, 0, 0), "back": (-speed, 0, 0),
                      "left": (0, -speed, 0), "right": (0, speed, 0)}
            self.begin_hold("chassis", values[direction])
        except ValueError as exc:
            self.log("错误", str(exc))

    def hold_button(self, parent, label, values):
        button = tk.Button(parent, text=label, bg="#dbe9f3", fg=INK, relief="flat", padx=20, pady=12, state="disabled")
        button.pack(side="left", pady=6)
        self.hardware_buttons.append(button)
        def press(event):
            try:
                self.begin_hold(*values())
            except (ValueError, TypeError) as exc:
                self.log("错误", "参数无效：" + str(exc))
        button.bind("<ButtonPress-1>", press)
        button.bind("<Leave>", self.release)

    def begin_hold(self, kind, values, status="运动中 · 松开按钮停止"):
        if self.connected and self.controller.hold(kind, values):
            self.held = True
            self.motion_status.set(status)

    def release(self, event=None):
        self.held = False
        self.controller.release()
        if hasattr(self, "motion_status"):
            self.motion_status.set("运动待命 · 连续运动指令已释放")

    def stop(self, event=None):
        self.release()
        self.controller.emergency_stop()
        if hasattr(self, "armed"):
            self.armed.set(False)
        self.motion_status.set("停止请求已提交 · 查看实时速度确认")
        if hasattr(self, "notice"):
            self.notice.set("已取消排队操作并请求停止车身、云台和已操作舵机")
        if event:
            return "break"

    def _space(self, event):
        if not isinstance(event.widget, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text)):
            return self.stop(event)

    def _lost_focus(self, event):
        def check():
            if not self.closing and not self.root.tk.call("focus", "-displayof", self.root._w):
                if self.held or self.controller.actions:
                    self.stop()
        self.root.after_idle(check)

    def _scroll(self, event):
        if self.current_page in self.pages and not isinstance(event.widget, (ttk.Combobox, tk.Text, ttk.Treeview)):
            self.pages[self.current_page].canvas.yview_scroll(int(-event.delta / 120), "units")

    def start_video(self):
        self.send("video_start", resolution=self.vars["resolution"].get(), strategy=self.vars["strategy"].get())

    def fire(self, kind):
        if not self.armed.get():
            self.notice.set("请先勾选启用本页发射按钮")
            return
        self.armed.set(False)  # each click requires a fresh explicit enable
        self.send("fire", type=kind)

    def topic_action(self, enabled):
        name = self.vars["topic"].get()
        key = next(k for k, (label, _) in TOPICS.items() if label == name)
        self.send("subscribe", key=key, enabled=enabled)

    def topic_selected(self, event=None):
        selection = self.data_tree.selection()
        if selection:
            key = selection[0]
            self.vars["topic"].set(TOPICS[key][0])
            data, _ = self.controller.snapshot()
            self.vars["data_details"].set(TOPICS[key][1] + "\n" + compact(data.get(key, (0, "尚未收到数据"))[1]))

    def open_folder(self, path):
        path.mkdir(parents=True, exist_ok=True)
        os.startfile(str(path))

    def capture(self):
        frame, stamp = self.controller.get_frame()
        if frame is None or time.monotonic() - stamp > 2:
            self.log("错误", "没有新鲜的视频帧，请先开启视频")
            return
        OUTPUT.mkdir(parents=True, exist_ok=True)
        path = OUTPUT / ("图像_" + time.strftime("%Y%m%d_%H%M%S") + "_{}.png".format(time.time_ns() % 1000000))
        Image.fromarray(frame[:, :, ::-1]).save(path)
        self.log("文件", str(path))

    def export_csv(self):
        data, states = self.controller.snapshot()
        OUTPUT.mkdir(parents=True, exist_ok=True)
        path = OUTPUT / ("数据_" + time.strftime("%Y%m%d_%H%M%S") + ".csv")
        with path.open("w", encoding="utf-8-sig", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["导出时间", "数据来源", "数据源", "说明", "状态", "距更新秒", "数据 JSON"])
            for key, (label, units) in TOPICS.items():
                stamp, value = data.get(key, (0, None))
                state = self.data_state(key, data, states)
                writer.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), "离线模拟" if self.demo else "小车", label, units, state, round(time.monotonic() - stamp, 2) if stamp else "", json.dumps(value, ensure_ascii=False)])
        self.log("文件", str(path))

    def export_events(self):
        OUTPUT.mkdir(parents=True, exist_ok=True)
        path = OUTPUT / ("事件_" + time.strftime("%Y%m%d_%H%M%S") + ".txt")
        path.write_text("\n".join(self.event_rows), encoding="utf-8")
        self.log("文件", str(path))

    def open_pairing(self):
        if self.connected or self.busy:
            self.notice.set("请先断开小车再配网")
            return
        if self.demo:
            self.notice.set("离线演示中不执行真实配网")
            return
        if self.pair_process and self.pair_process.poll() is None:
            self.notice.set("配网窗口已经打开")
            return
        self.pair_process = subprocess.Popen([sys.executable, "-X", "utf8", str(APP_ROOT / "04_ep_console.py"), "--pair"], creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))

    def log(self, kind, value):
        line = "{}  [{}]  {}".format(time.strftime("%H:%M:%S"), kind, value)
        self.event_rows.append(line)
        self.event_rows = self.event_rows[-500:]
        if hasattr(self, "log_text"):
            self.log_text.configure(state="normal")
            self.log_text.insert("end", line + "\n")
            if int(self.log_text.index("end-1c").split(".")[0]) > 510:
                self.log_text.delete("1.0", "11.0")
            self.log_text.see("end")
            self.log_text.configure(state="disabled")
        self.notice.set(str(value).replace("\n", " ")[:130])

    def data_state(self, key, data, states):
        if not self.connected:
            return "未连接"
        if states.get(key) not in ("等待数据", None):
            return states.get(key, "未订阅")
        if key in data:
            if key in ("armor", "infrared"):
                return "已收到事件"
            return "实时" if time.monotonic() - data[key][0] < 3 else "数据过期"
        return states.get(key, "未订阅")

    def update_data(self):
        data, states = self.controller.snapshot()
        now = time.monotonic()
        for key, (label, _) in TOPICS.items():
            stamp, value = data.get(key, (0, None))
            self.data_tree.item(key, values=(label, compact(value) if stamp else "—", self.data_state(key, data, states), "{:.1f} s".format(now - stamp) if stamp else "—"))
        self.vars["battery_card"].set(("{} %".format(data["battery"][1]) if now - data["battery"][0] < 3 else "数据过期") if "battery" in data else "—")
        self.vars["pose_card"].set(("{:.1f}° / {:.1f}° / {:.1f}°".format(*data["attitude"][1]) if now - data["attitude"][0] < 3 else "数据过期") if "attitude" in data else "—")
        velocity_state = self.data_state("velocity", data, states)
        if velocity_state == "实时":
            _, velocity = data["velocity"]
            velocity_state = "前后 {:+.2f} · 横向 {:+.2f} m/s".format(velocity[3], velocity[4])
        self.chassis_feedback.set("车身速度回传 · " + velocity_state)
        self.vars["link_card"].set(data.get("link", (0, "已连接" if self.connected else "未连接"))[1])
        for target, key, fallback in (("servo_result", "servo_query", "等待查询或订阅"), ("sensor_result", "sensor_query", "等待查询或订阅"), ("distance_result", "distance", "等待测距数据（mm）")):
            if key in data:
                self.vars[target].set(compact(data[key][1]) + "    {:.1f} 秒前".format(now - data[key][0]))
            else:
                self.vars[target].set(fallback)
        if "servo" in data and "servo_query" not in data:
            self.vars["servo_result"].set("订阅原始数据：" + compact(data["servo"][1]))
        if "adapter" in data and "sensor_query" not in data:
            self.vars["sensor_result"].set("IO / ADC：" + compact(data["adapter"][1]))
        vision = data.get("vision")
        text = "识别未开启" if not self.controller.vision_name else "已开启，等待识别结果"
        if vision:
            text = "距回传 {:.1f} s\n{}".format(now - vision[0], json.dumps(vision[1], ensure_ascii=False, indent=2))
            if now - vision[0] > 3:
                text = "识别数据过期\n" + text
        self.vision_result.configure(state="normal")
        self.vision_result.delete("1.0", "end")
        self.vision_result.insert("end", text)
        self.vision_result.configure(state="disabled")
        self.topic_selected()

    def render_video(self):
        frame, stamp = self.controller.get_frame()
        if frame is None or time.monotonic() - stamp > 2:
            text = "CAMERA  /  " + ("画面已过期，请检查图传" if frame is not None else "等待视频画面")
            if self.video_label["text"] != text:
                self.video_label.configure(image="", text=text)
            self.photo = None
            return
        if stamp == self.last_stamp or self.current_page != "驾驶总览":
            return
        self.last_stamp = stamp
        height, width = frame.shape[:2]
        scale = min(1, max(300, self.video_label.winfo_width()) / width, 300 / height)
        if scale < 1:
            frame = cv2.resize(frame, (max(1, round(width * scale)), max(1, round(height * scale))), interpolation=cv2.INTER_AREA)
        image = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        detection = self.controller.snapshot()[0].get("vision") if self.controller.vision_name else None
        if detection and time.monotonic() - detection[0] < 1:
            draw = ImageDraw.Draw(image)
            w, h = image.size
            results = detection[1]
            if self.controller.vision_name == "line":
                for item in results[1:]:
                    if isinstance(item, (list, tuple)) and len(item) >= 2:
                        x, y = item[0] * w, item[1] * h
                        draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill="#3af4b4")
            else:
                for item in results:
                    if not isinstance(item, (list, tuple)) or len(item) < 4:
                        continue
                    x, y, bw, bh = item[:4]
                    rect = ((x - bw / 2) * w, (y - bh / 2) * h, (x + bw / 2) * w, (y + bh / 2) * h)
                    draw.rectangle(rect, outline="#3af4b4", width=3)
                    draw.text((rect[0] + 3, rect[1] + 3), str(item[4]) if len(item) > 4 else str(self.controller.vision_name), fill="#3af4b4")
        self.photo = ImageTk.PhotoImage(image)
        self.video_label.configure(image=self.photo, text="")
        self.preview_frames.append(time.monotonic())

    def poll_video(self):
        if self.closing:
            return
        if self.current_page == "驾驶总览":
            try:
                self.render_video()
            except Exception:
                logging.exception("Video preview rendering failed")
        self.root.after(33, self.poll_video)

    def update_video_metrics(self):
        now = time.monotonic()
        receiving, gap = self.controller.get_video_metrics(now) if self.controller.video_running else (None, None)
        preview = self.preview_frames.measure(now)[0] if self.controller.video_running else None
        receiving_text = "{:.1f}".format(receiving) if receiving is not None else "—"
        preview_text = "{:.1f} fps".format(preview) if preview is not None else "— fps"
        if self.current_page != "驾驶总览":
            preview_text = "已暂停"
        gap_text = "{:.0f}".format(gap * 1000) if gap is not None else "—"
        self.video_metrics.set("收帧 {} fps · 预览 {} · 最大间隔 {} ms".format(receiving_text, preview_text, gap_text))

    def poll(self):
        if self.closing:
            if self.controller.done.is_set():
                self.root.destroy()
            else:
                self.root.after(80, self.poll)
            return
        for _ in range(80):
            try:
                kind, value = self.controller.events.get_nowait()
            except queue.Empty:
                break
            if kind == "connecting":
                self.status.set(value)
            elif kind == "connected":
                self.set_connected(True)
                self.status.set("已连接 · {} · 固件 {}".format(value["mode"].upper(), value["version"]))
                self.status_label.configure(foreground=GREEN)
                self.vars["robot_info"].set("SDK 版本：{}\n固件版本：{}\nSN / 模式：点击查询".format(sdk_version(), value["version"]))
                self.log("连接", "已连接小车" if not self.demo else "已连接模拟设备（无硬件指令）")
            elif kind == "disconnected":
                self.set_connected(False)
                self.status.set(value)
                self.status_label.configure(foreground=MUTED)
                self.log("连接", value)
            elif kind == "info":
                self.vars["robot_info"].set("SDK 版本：{}\n{}".format(sdk_version(), "\n".join("{}：{}".format(k, v if v is not None and v is not False else "未收到回复") for k, v in value.items())))
                self.update_robot_mode(value["当前模式"])
            elif kind == "robot_mode":
                self.update_robot_mode(value)
                self.log("模式", self.robot_mode_status.get())
            elif kind == "video":
                self.video_state.set(value)
                self.preview_frames = FrameRate()
                self.log("视频", value)
            elif kind == "recording":
                self.recording_state.set(value)
            elif kind in ("audio", "vision"):
                self.vars[kind + "_state"].set(value)
                self.log("状态", value)
            elif kind == "action":
                self.motion_status.set(value)
                self.log("动作", value)
            elif kind != "command_done":
                self.log({"error": "错误", "file": "文件", "log": "信息"}.get(kind, kind), value)
        if self.held and self.connected and not self.controller.lease.renew():
            self.held = False
            self.motion_status.set("连续指令超时，已停止续发 · 请重新按住")
            logging.warning("Manual drive lease expired while the button was held")
        try:
            self.update_recording_buttons()
            if time.monotonic() - self.last_render > 0.3:
                self.update_video_metrics()
                self.update_data()
                if self.current_page == "参数曲线":
                    self.waveform.render()
                self.last_render = time.monotonic()
        except Exception:
            logging.exception("UI rendering failed")
        self.root.after(80, self.poll)

    def close(self):
        if self.closing:
            return
        self.stop()
        self.closing = True
        self.set_connected(False, True)
        self.status.set("正在停止并关闭连接……")
        self.controller.quit()

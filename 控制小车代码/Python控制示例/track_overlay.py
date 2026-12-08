"""以独立开关显示各阶段识别结果。"""

from time import perf_counter
import tkinter as tk
from tkinter import ttk

import cv2
import numpy as np
from PIL import Image, ImageTk


LAYERS = (
    ("equalized", "均衡亮度", False),
    ("hsv", "HSV 候选", False),
    ("filtered", "中值滤波", False),
    ("connected", "保留连通域", True),
    ("left", "左黄边", True),
    ("right", "右黄边", True),
    ("center", "中线", True),
    ("target", "瞄准点", True),
    ("route", "地图指引", True),
    ("status", "运行数据", True),
)


def render_overlay(result, enabled):
    canvas = (result.equalized if "equalized" in enabled else result.image).copy()
    for key, mask, color in (
        ("hsv", result.hsv_mask, (0, 130, 255)),
        ("filtered", result.filtered_mask, (255, 196, 23)),
        ("connected", result.connected_mask, (215, 74, 230)),
    ):
        if key in enabled:
            selected = mask != 0
            canvas[selected] = np.rint(canvas[selected] * 0.55 + np.array(color) * 0.45).astype(np.uint8)

    height, width = canvas.shape[:2]

    def pixel(point):
        x, y = point
        return round(x * width), round(y * (height - 1))

    pairs = result.lane.pairs
    if pairs:
        for key, points, color in (
            ("left", [(l, y) for l, _, y in pairs], (0, 216, 255)),
            ("right", [(r, y) for _, r, y in pairs], (255, 195, 54)),
            ("center", result.lane.centerline, (97, 255, 102)),
        ):
            if key in enabled:
                contour = np.int32([pixel(point) for point in points])
                cv2.polylines(canvas, [contour], False, (25, 28, 30), 4, cv2.LINE_AA)
                cv2.polylines(canvas, [contour], False, color, 2, cv2.LINE_AA)
        if "target" in enabled:
            point = pixel(result.lane.target)
            cv2.circle(canvas, point, 7, (31, 28, 22), -1, cv2.LINE_AA)
            cv2.circle(canvas, point, 4, (255, 255, 255), -1, cv2.LINE_AA)
    if "route" in enabled and result.guidance and result.guidance.hint is not None:
        nx = result.guidance.hint
        x, y = pixel((nx, 0.51))
        cv2.drawMarker(canvas, (x, y), (0, 165, 255), cv2.MARKER_DIAMOND, 14, 2, cv2.LINE_AA)
    return canvas


def render_comparison(result, enabled):
    """Pair the camera image and its recognition overlay in one video frame."""
    return cv2.hconcat((result.image, render_overlay(result, enabled)))


class OverlayWindow:
    def __init__(self, title, on_close=None):
        self.on_close = on_close
        self.root = tk.Tk()
        self.root.title(title)
        self.root.minsize(650, 400)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind("<Escape>", self.close)
        self.root.bind("<space>", self.close)
        self.closed = False
        self.error = None
        self.photo = None
        self.last_result = None
        self.last_enabled = None
        self.last_size = None

        body = ttk.Frame(self.root, padding=12)
        body.pack(fill="both", expand=True)
        controls = ttk.LabelFrame(body, text="右侧显示图层", padding=(8, 4))
        controls.pack(fill="x", pady=(0, 8))
        self.layers = {}
        for index, (key, label, default) in enumerate(LAYERS):
            variable = tk.BooleanVar(value=default)
            self.layers[key] = variable
            ttk.Checkbutton(controls, text=label, variable=variable, takefocus=False).grid(
                row=index // 4, column=index % 4, padx=(4, 18), pady=2, sticky="w",
            )
        labels = ttk.Frame(body)
        labels.pack(fill="x", pady=(0, 4))
        for column, title in enumerate(("相机原始视频", "HSV 识别结果")):
            labels.columnconfigure(column, weight=1, uniform="video")
            ttk.Label(labels, text=title, anchor="center").grid(row=0, column=column, sticky="ew")
        self.preview = tk.Label(body, bg="#192936", fg="#e6f1f9", text="等待实时视频")
        self.preview.pack(fill="both", expand=True)
        self.status = tk.StringVar()
        ttk.Label(body, textvariable=self.status, padding=(0, 6)).pack(fill="x")
        help_text = "空格 / Esc 停车并退出" if on_close else "空格 / Esc 退出"
        ttk.Label(body, text=help_text).pack(anchor="w")
        self.root.geometry("1060x440")

    def show(self, snapshot, describe, done=lambda: False):
        def refresh():
            try:
                result, fps = snapshot()
                enabled = {key for key, variable in self.layers.items() if variable.get()}
                if "status" in enabled:
                    self.status.set(describe(result, fps))
                else:
                    self.status.set("")
                width = max(1, self.preview.winfo_width() - 4)
                height = max(1, self.preview.winfo_height() - 4)
                size = (width, height)
                if result is not None and (result is not self.last_result
                                           or enabled != self.last_enabled or size != self.last_size):
                    canvas = render_comparison(result, enabled)
                    scale = min(width / canvas.shape[1], height / canvas.shape[0])
                    canvas = cv2.resize(canvas, (max(1, round(scale * canvas.shape[1])),
                                                 max(1, round(scale * canvas.shape[0]))))
                    image = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
                    self.photo = ImageTk.PhotoImage(image)
                    self.preview.configure(image=self.photo, text="")
                    self.last_result = result
                    self.last_enabled = enabled
                    self.last_size = size
                if done():
                    self.close()
                else:
                    self.root.after(30, refresh)
            except Exception as error:
                self.error = error
                self.close()

        self.root.after(0, refresh)
        try:
            self.root.mainloop()
        finally:
            self.close()
        if self.error is not None:
            raise self.error

    def close(self, _event=None):
        if self.closed:
            return
        self.closed = True
        if self.on_close:
            self.on_close()
        self.root.destroy()


def vision_status(result, fps):
    if result is None:
        return "等待第一帧"
    age = perf_counter() - result.lane.received_at
    if age > 1.0:
        state = "图传暂停，当前显示最后一帧"
    elif age > 0.18:
        state = "画面已过期"
    elif not result.lane.pairs:
        state = "未确认双黄边"
    elif result.lane.near_only:
        state = "仅确认近处双黄边"
    else:
        state = "双黄边已确认"
    status = "处理 {:.1f} fps   画龄 {:.0f} ms   {} · {} 组".format(fps, age * 1000, state, len(result.lane.pairs))
    if result.guidance:
        status += "\n" + result.guidance.status
        if result.lane.route_fault:
            status += " · " + result.lane.route_fault
    return status

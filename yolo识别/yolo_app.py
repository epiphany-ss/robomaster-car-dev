"""A local desktop viewer for YOLOv8 images, videos and an explicit webcam."""
import argparse
import ctypes
import json
import logging
import os
from pathlib import Path
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, ttk

from detector import ROOT, OUTPUTS, load_model, predict, read_image, save_result, select_device


class YoloWindow:
    def __init__(self, root):
        self.root = root
        self.events = queue.Queue()
        self.frames = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.worker = None
        self.latest = None
        self.photo = None
        self.model = None
        self.closing = False
        root.title("YOLOv8 · 本地目标识别")
        root.geometry("1150x780")
        root.minsize(1000, 700)
        root.tk.call("tk", "scaling", 1.25)
        root.option_add("*Font", ("Microsoft YaHei UI", 11))
        root.configure(bg="#edf2f7")
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background="#edf2f7")
        style.configure("TLabel", background="#edf2f7", foreground="#16354b")
        style.configure("TButton", padding=(14, 9))
        header = tk.Frame(root, bg="#112b41", padx=24, pady=20)
        header.pack(fill="x")
        tk.Label(header, text="YOLOv8 / 目标识别", bg="#112b41", fg="white", font=("Microsoft YaHei UI", 23, "bold")).pack(anchor="w")
        tk.Label(header, text="本地模型 · 图片 / 视频 / 摄像头 · 自动选择 GPU 或 CPU", bg="#112b41", fg="#a9c8db").pack(anchor="w", pady=(6, 0))
        settings = ttk.Frame(root, padding=16)
        settings.pack(fill="x")
        self.kind = tk.StringVar(value="图片")
        self.source = tk.StringVar(value=str(ROOT / "samples/bus.jpg"))
        self.device = tk.StringVar(value="auto")
        self.conf = tk.StringVar(value="0.35")
        ttk.Label(settings, text="输入类型").grid(row=0, column=0, sticky="w")
        kinds = ttk.Combobox(settings, textvariable=self.kind, values=("图片", "视频", "摄像头"), width=10, state="readonly")
        kinds.grid(row=1, column=0, padx=(0, 10), pady=6)
        kinds.bind("<<ComboboxSelected>>", self.select_kind)
        ttk.Label(settings, text="图片 / 视频路径，或摄像头编号").grid(row=0, column=1, sticky="w")
        ttk.Entry(settings, textvariable=self.source).grid(row=1, column=1, sticky="ew", padx=(0, 10))
        ttk.Button(settings, text="选择文件", command=self.choose_file).grid(row=1, column=2, padx=(0, 12))
        ttk.Label(settings, text="设备").grid(row=0, column=3, sticky="w")
        ttk.Combobox(settings, textvariable=self.device, values=("auto", "0", "cpu"), width=7, state="readonly").grid(row=1, column=3, padx=(0, 12))
        ttk.Label(settings, text="置信度").grid(row=0, column=4, sticky="w")
        ttk.Entry(settings, textvariable=self.conf, width=7).grid(row=1, column=4)
        settings.columnconfigure(1, weight=1)
        buttons = ttk.Frame(root, padding=(16, 0, 16, 12))
        buttons.pack(fill="x")
        self.start_button = ttk.Button(buttons, text="开始识别", command=self.start)
        self.start_button.pack(side="left", padx=(0, 10))
        ttk.Button(buttons, text="停止", command=self.stop_event.set).pack(side="left", padx=(0, 10))
        ttk.Button(buttons, text="加载示例图片", command=self.sample).pack(side="left", padx=(0, 10))
        ttk.Button(buttons, text="保存当前结果", command=self.save).pack(side="left", padx=(0, 10))
        ttk.Button(buttons, text="打开结果文件夹", command=self.open_output).pack(side="left")
        main = ttk.Frame(root, padding=(16, 0, 16, 10))
        main.pack(fill="both", expand=True)
        main.columnconfigure(0, weight=4)
        main.columnconfigure(1, weight=2)
        main.rowconfigure(0, weight=1)
        surface = tk.Frame(main, bg="#152c3d", width=600, height=400)
        surface.grid(row=0, column=0, sticky="nsew", padx=(0, 14))
        surface.pack_propagate(False)
        self.picture = tk.Label(surface, text="选择输入源，点击开始识别\n\n默认模型：yolov8n.pt", bg="#152c3d", fg="#abc5d6")
        self.picture.pack(fill="both", expand=True)
        self.results = ttk.Treeview(main, columns=("name", "confidence"), show="headings", height=12)
        self.results.heading("name", text="目标类别")
        self.results.heading("confidence", text="置信度")
        self.results.column("name", width=160)
        self.results.column("confidence", width=90)
        self.results.grid(row=0, column=1, sticky="nsew")
        self.status = tk.StringVar(value="就绪 · 开始前不会打开摄像头，不控制小车")
        ttk.Label(root, textvariable=self.status, padding=(16, 10), wraplength=1100).pack(fill="x")
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<Escape>", lambda event: self.stop_event.set())
        root.after(80, self.poll)

    def select_kind(self, event=None):
        if self.kind.get() == "摄像头":
            self.source.set("0")
        elif self.kind.get() == "图片":
            self.sample()
        else:
            self.source.set("")

    def sample(self):
        self.kind.set("图片")
        self.source.set(str(ROOT / "samples/bus.jpg"))

    def choose_file(self):
        initial = ROOT.parent / "小车交互显示/运行输出"
        path = filedialog.askopenfilename(initialdir=str(initial if initial.exists() else ROOT / "samples"), filetypes=[("图片或视频", "*.jpg *.jpeg *.png *.bmp *.webp *.mp4 *.avi *.mov *.mkv"), ("全部文件", "*.*")])
        if path:
            self.source.set(path)
            self.kind.set("图片" if path.lower().endswith((".jpg", ".jpeg", ".png", ".bmp", ".webp")) else "视频")

    def start(self):
        if self.worker and self.worker.is_alive():
            return
        try:
            confidence = float(self.conf.get())
            if not 0 < confidence <= 1:
                raise ValueError("置信度须大于 0 且不超过 1")
            source = self.source.get().strip()
            if not source:
                raise ValueError("请选择文件或输入摄像头编号")
            kind, device = self.kind.get(), self.device.get()
            if kind == "摄像头":
                if not source.isdigit():
                    raise ValueError("摄像头编号须为非负整数")
                source = int(source)
        except ValueError as error:
            self.status.set(str(error))
            return
        self.stop_event.clear()
        self.start_button.configure(state="disabled")
        self.status.set("正在加载模型和初始化设备，首次 GPU 推理可能需要数秒……")
        self.worker = threading.Thread(target=self.run, args=(kind, source, confidence, device), daemon=True)
        self.worker.start()

    def run(self, kind, source, confidence, device):
        capture = None
        try:
            import cv2
            device = select_device(device)
            if self.model is None:
                self.model = load_model()
            if self.stop_event.is_set():
                return
            if kind == "图片":
                self.publish(predict(self.model, read_image(source), confidence, device), source, device)
            else:
                capture = cv2.VideoCapture(source, cv2.CAP_DSHOW) if kind == "摄像头" else cv2.VideoCapture(source)
                if not capture.isOpened():
                    raise RuntimeError("无法打开输入源")
                count = 0
                while not self.stop_event.is_set():
                    ok, frame = capture.read()
                    if not ok:
                        if count == 0:
                            raise RuntimeError("输入源没有可解码图像")
                        break
                    self.publish(predict(self.model, frame, confidence, device), source, device)
                    count += 1
        except Exception as error:
            self.events.put("识别失败：" + str(error))
        finally:
            if capture is not None:
                capture.release()
            self.events.put(None)

    def publish(self, result, source, device):
        item = (*result, str(source), device)
        try:
            self.frames.get_nowait()
        except queue.Empty:
            pass
        self.frames.put_nowait(item)

    def poll(self):
        try:
            while True:
                message = self.events.get_nowait()
                if message is None:
                    self.start_button.configure(state="normal")
                else:
                    self.status.set(message)
        except queue.Empty:
            pass
        try:
            item = self.frames.get_nowait()
            self.latest = item
            frame, records, elapsed, source, device = item
            from PIL import Image, ImageTk
            image = Image.fromarray(frame[:, :, ::-1])
            image.thumbnail((max(400, self.picture.winfo_width()), max(300, self.picture.winfo_height())))
            self.photo = ImageTk.PhotoImage(image)
            self.picture.configure(image=self.photo, text="")
            self.results.delete(*self.results.get_children())
            for row in records:
                self.results.insert("", "end", values=(row["class_name"], "{:.1%}".format(row["confidence"])))
            self.status.set("设备 {} · {} 个目标 · 本帧 {:.1f} ms · {}".format(device, len(records), elapsed, source))
        except queue.Empty:
            pass
        if not self.closing:
            self.root.after(80, self.poll)

    def save(self):
        if self.latest is None:
            self.status.set("尚无识别结果")
            return
        frame, records, elapsed, source, device = self.latest
        folder = save_result(frame, records, source, elapsed)
        self.status.set("已保存图像和检测 JSON：" + str(folder))

    def open_output(self):
        OUTPUTS.mkdir(parents=True, exist_ok=True)
        os.startfile(str(OUTPUTS))

    def close(self):
        if self.closing:
            return
        self.closing = True
        self.stop_event.set()
        self.start_button.configure(state="disabled")
        self.status.set("正在结束当前帧并释放输入源……")
        self.finish_close()

    def finish_close(self):
        if self.worker is not None and self.worker.is_alive():
            self.root.after(100, self.finish_close)
        else:
            self.root.destroy()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--sample", action="store_true", help="Recognize the bundled sample; no camera")
    parser.add_argument("--screenshot")
    args = parser.parse_args()
    log_folder = ROOT / "logs"
    log_folder.mkdir(parents=True, exist_ok=True)
    stream = (log_folder / "yolo-gui.log").open("a", encoding="utf-8", buffering=1)
    if sys.stdout is None:
        sys.stdout = stream
    if sys.stderr is None:
        sys.stderr = stream
    logging.basicConfig(filename=str(log_folder / "yolo-gui.log"), level=logging.WARNING)
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    root = tk.Tk()
    window = YoloWindow(root)
    callback_errors = []
    def report_callback(*error):
        callback_errors.append(error)
        logging.error("GUI operation failed", exc_info=error)
        window.status.set("界面操作失败：" + str(error[1]))
    root.report_callback_exception = report_callback
    if args.sample:
        root.after(300, window.start)
    if args.smoke:
        if args.screenshot:
            root.attributes("-topmost", True)
            root.lift()
        else:
            root.withdraw()
        started = time.monotonic()
        def finish():
            if args.sample and window.latest is None and window.worker and window.worker.is_alive() and time.monotonic() - started < 60:
                root.after(500, finish)
                return
            if args.screenshot:
                from PIL import ImageGrab
                root.update_idletasks()
                x, y = root.winfo_rootx(), root.winfo_rooty()
                Path(args.screenshot).parent.mkdir(parents=True, exist_ok=True)
                ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height())).save(args.screenshot)
            window.close()
        root.after(3000 if args.sample else 2000, finish)
    root.mainloop()
    if args.smoke and (callback_errors or (args.sample and window.latest is None)):
        raise RuntimeError("GUI smoke failed: " + str(callback_errors or window.status.get()))


if __name__ == "__main__":
    main()

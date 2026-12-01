"""Isolated QR pairing window; credentials and QR images are temporary."""
import queue
import tempfile
import threading
from pathlib import Path
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageTk


def run_pairing():
    root = tk.Tk()
    root.tk.call("tk", "scaling", 1.25)
    root.title("EP 扫码配网")
    root.geometry("540x680")
    root.option_add("*Font", ("Microsoft YaHei UI", 10))
    outer = ttk.Frame(root, padding=24)
    outer.pack(fill="both", expand=True)
    ttk.Label(outer, text="连接小车到 Wi-Fi", font=("Microsoft YaHei UI", 20, "bold")).pack(anchor="w", pady=(0, 12))
    ttk.Label(outer, text="电脑先接入目标网络。小车切到组网模式并启动扫码。\n二维码包含网络凭据，关闭窗口后会删除临时文件。", wraplength=480).pack(anchor="w", pady=(0, 15))
    ssid = tk.StringVar()
    password = tk.StringVar()
    status = tk.StringVar(value="填写 Wi-Fi 信息，再生成二维码")
    ttk.Label(outer, text="Wi-Fi 名称").pack(anchor="w")
    ssid_entry = ttk.Entry(outer, textvariable=ssid)
    ssid_entry.pack(fill="x", pady=(3, 10))
    ttk.Label(outer, text="Wi-Fi 密码").pack(anchor="w")
    password_entry = ttk.Entry(outer, textvariable=password, show="●")
    password_entry.pack(fill="x", pady=(3, 10))
    label = ttk.Label(outer, anchor="center")
    events = queue.Queue()
    temp = tempfile.TemporaryDirectory(prefix="ep-console-pair-")
    closing = threading.Event()
    state = {"photo": None, "thread": None}

    def worker(network, secret):
        try:
            from MyQR import myqr
            from robomaster import conn
            helper = conn.ConnectionHelper()
            data = helper.build_qrcode_string(ssid=network, password=secret)
            myqr.run(words=data, save_name="qrcode.png", save_dir=temp.name)
            if closing.is_set():
                return
            events.put(("qr", str(Path(temp.name) / "qrcode.png")))
            ok = helper.wait_for_connection()
            events.put(("done", ok))
        except Exception:
            # Do not include SDK exception strings that could contain credentials.
            events.put(("error", "配网未完成，请检查网络、配网模式，或关闭后重试。"))

    def start():
        network, secret = ssid.get().strip(), password.get()
        if not network:
            status.set("Wi-Fi 名称不能为空")
            return
        button.configure(state="disabled")
        ssid_entry.configure(state="disabled")
        password_entry.configure(state="disabled")
        password.set("")
        status.set("正在生成二维码……")
        state["thread"] = threading.Thread(target=worker, args=(network, secret), daemon=True)
        state["thread"].start()

    button = ttk.Button(outer, text="生成二维码并等待小车", command=start)
    button.pack(fill="x", pady=8)
    label.pack(fill="both", expand=True)
    ttk.Label(outer, textvariable=status, wraplength=480).pack(fill="x", pady=12)
    ttk.Button(outer, text="关闭配网窗口", command=root.destroy).pack(fill="x")

    def poll():
        try:
            while True:
                kind, value = events.get_nowait()
                if kind == "qr":
                    with Image.open(value) as image:
                        state["photo"] = ImageTk.PhotoImage(image.resize((280, 280), Image.Resampling.NEAREST))
                    label.configure(image=state["photo"])
                    status.set("请让小车扫描二维码。等待连接，最长约 6 分钟。")
                elif kind == "done":
                    status.set("配网成功！关闭本窗口后，在控制台选择 STA 并连接。" if value else "未收到配网确认，关闭后可重试。")
                    label.configure(image="")
                    state["photo"] = None
                    temp.cleanup()
                else:
                    status.set(value)
        except queue.Empty:
            pass
        root.after(100, poll)

    root.after(100, poll)
    try:
        root.mainloop()
    finally:
        closing.set()
        temp.cleanup()

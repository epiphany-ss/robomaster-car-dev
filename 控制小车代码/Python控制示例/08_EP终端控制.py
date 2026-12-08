"""从 Windows 终端控制 RoboMaster EP，并通过同一 SDK 会话查看图传。"""

import argparse
from collections import deque
from contextlib import contextmanager
from ipaddress import IPv4Address
import logging
import msvcrt
from pathlib import Path
import queue
import shutil
import sys
import time

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "小车交互显示"))
from ep_console.backend import ConsoleController, number
from ep_console.catalog import OUTPUT
from ep_connection import connection_address


VIDEO_WINDOW = "RoboMaster EP - Live Camera"
VIDEO_MAX_AGE = 0.45
CONNECTION_LABELS = {"sta": "组网 STA", "ap": "直连 AP", "rndis": "USB RNDIS"}
MOTION_KEYS = {
    "w": (1, 0, 0), "s": (-1, 0, 0), "a": (0, -1, 0), "d": (0, 1, 0),
    "q": (0, 0, -1), "e": (0, 0, 1),
}
ARROW_KEYS = {"H": "w", "P": "s", "K": "q", "M": "e"}
HELP = "W/S 前后 · A/D 横移 · Q/E 左右转 · 空格停 · Esc 退出"


@contextmanager
def terminal_screen(enabled):
    if not enabled:
        yield
        return
    import ctypes
    from ctypes import wintypes

    console = ctypes.WinDLL("kernel32", use_last_error=True)
    console.GetConsoleMode.argtypes = (wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD))
    console.SetConsoleMode.argtypes = (wintypes.HANDLE, wintypes.DWORD)
    handle = msvcrt.get_osfhandle(sys.stdout.fileno())
    mode = wintypes.DWORD()
    if not console.GetConsoleMode(handle, ctypes.byref(mode)) or not console.SetConsoleMode(handle, mode.value | 4):
        raise RuntimeError("终端无法显示真彩色画面，请在 VS Code 终端运行或选择 --video window。")
    try:
        sys.stdout.write("\x1b[?1049h\x1b[?25l\x1b[2J")
        sys.stdout.flush()
        yield
    finally:
        sys.stdout.write("\x1b[0m\x1b[?25h\x1b[?1049l")
        sys.stdout.flush()
        console.SetConsoleMode(handle, mode.value)


def read_key(kbhit=msvcrt.kbhit, getwch=msvcrt.getwch):
    """Consume queued keys once, giving stops priority over buffered movement."""
    move = None
    stop = False
    quit_requested = False
    for _ in range(64):
        if not kbhit():
            break
        key = getwch()
        if key in ("\x00", "\xe0"):
            key = ARROW_KEYS.get(getwch(), "")
        else:
            key = key.lower()
        quit_requested |= key in ("\x03", "\x1b")
        stop |= key == " "
        if key in MOTION_KEYS:
            move = key
    else:
        stop = True
    return "exit" if quit_requested else "stop" if stop else move


def motion_input(controller, key, args, frame_age):
    if key == "stop":
        if controller.connected:
            controller.emergency_stop()
        else:
            controller.release()
        return "已发送停止请求"
    if frame_age > VIDEO_MAX_AGE:
        controller.release()
        return "等待新画面，行驶指令暂不可用"
    if key in MOTION_KEYS:
        x, y, z = MOTION_KEYS[key]
        if controller.hold("chassis", (x * args.speed, y * args.speed, z * args.turn)):
            return "{} · 短时行驶请求".format(key.upper())
    return None


def terminal_image(frame, columns, rows):
    width = max(2, min(56, columns - 2, int(max(1, rows - 6) * 2 * frame.shape[1] / frame.shape[0])))
    height = max(2, round(width * frame.shape[0] / frame.shape[1] / 2) * 2)
    rgb = cv2.cvtColor(cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    output = []
    for top, bottom in zip(rgb[::2].tolist(), rgb[1::2].tolist()):
        line = "".join("\x1b[38;2;{};{};{}m\x1b[48;2;{};{};{}m▀".format(*upper, *lower)
                       for upper, lower in zip(top, bottom))
        output.append(line + "\x1b[0m\x1b[K")
    return "\n".join(output)


def terminal_session(controller, args, address):
    mode_label = CONNECTION_LABELS[args.mode]
    message = "正在建立 {} 连接，等待画面……".format(mode_label)
    notes = deque(maxlen=3)
    seen_link = False
    connect_deadline = time.monotonic() + 20
    last_status = 0
    last_stamp = 0
    opened = False
    controller.submit("connect", mode=args.mode, local_ip=address, protocol=args.protocol)
    try:
        while True:
            while True:
                try:
                    event, value = controller.events.get_nowait()
                except queue.Empty:
                    break
                if event == "connected":
                    seen_link = True
                    controller.submit("video_start", resolution=args.resolution, strategy="pipeline")
                    message = "已连接，等待相机"
                elif event == "disconnected":
                    notes.append(value)
                    return 1, " · ".join(notes)
                elif event == "error":
                    notes.append(value)
                    message = value
                elif event == "video" and value == "视频已关闭" and seen_link:
                    notes.append(value)
                    return 1, " · ".join(notes)

            key = read_key()
            if key == "exit":
                return 0, "已退出终端控制"
            if opened and ((cv2.waitKey(1) & 0xff) in (27, ord("q"), ord("Q"))
                           or cv2.getWindowProperty(VIDEO_WINDOW, cv2.WND_PROP_VISIBLE) < 1):
                return 0, "已关闭相机窗口"
            frame, stamp = controller.get_frame()
            now = time.monotonic()
            if not seen_link and now > connect_deadline:
                return 1, mode_label + " 连接超时，请检查当前连线和网卡设置"
            frame_age = now - stamp if frame is not None else float("inf")
            message = motion_input(controller, key, args, frame_age) or message

            if args.video == "window":
                if frame is not None and stamp != last_stamp and frame_age <= VIDEO_MAX_AGE:
                    cv2.imshow(VIDEO_WINDOW, frame)
                    opened = True
                    last_stamp = stamp
                elif opened and last_stamp and frame_age > VIDEO_MAX_AGE:
                    blank = np.full((360, 640, 3), 25, dtype=np.uint8)
                    cv2.putText(blank, "Waiting for fresh camera frames", (38, 180),
                                cv2.FONT_HERSHEY_SIMPLEX, .83, (240, 240, 240), 2)
                    cv2.imshow(VIDEO_WINDOW, blank)
                    last_stamp = 0

            if now - last_status >= (0.125 if args.video == "terminal" else 0.5):
                last_status = now
                data, _ = controller.snapshot()
                rate, gap = controller.get_video_metrics(now)
                rate_text = "—" if rate is None else "{:.1f}".format(rate)
                gap_text = "—" if gap is None else "{:.0f}".format(gap * 1000)
                battery = data.get("battery")
                charge = "{}%".format(battery[1]) if battery and now - battery[0] < 3 else "—"
                velocity = data.get("velocity")
                feedback = "{:+.2f}/{:+.2f} m/s".format(*velocity[1][3:5]) if velocity and now - velocity[0] < 3 else "—"
                label = "离线模拟" if args.demo else "RoboMaster EP"
                info = "{} · 收帧 {} fps · 最大间隔 {} ms · 电量 {} · 前后/横向 {}".format(
                    label, rate_text, gap_text, charge, feedback)
                if args.video == "terminal":
                    size = shutil.get_terminal_size((80, 25))
                    preview = terminal_image(frame, size.columns, size.lines) if frame_age <= VIDEO_MAX_AGE else "等待实时画面"
                    sys.stdout.write("\x1b[H" + "\x1b[K\n".join((HELP, info, message)) + "\x1b[K\n" + preview + "\x1b[J")
                    sys.stdout.flush()
                else:
                    print(info, "·", message, flush=True)
            time.sleep(0.015)
    finally:
        controller.release()
        controller.quit()
        if not controller.done.wait(10):
            logging.error("SDK cleanup did not complete before terminal exit")
        if opened:
            cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=tuple(CONNECTION_LABELS), default="sta", help="连接方式，默认 sta")
    parser.add_argument("--protocol", choices=("udp", "tcp"), default="udp", help="控制协议，默认 udp")
    parser.add_argument("--local-ip", type=IPv4Address, help="电脑的网卡 IPv4，Wi‑Fi 模式默认自动查找")
    parser.add_argument("--video", choices=("terminal", "window"), default="terminal", help="图传显示位置")
    parser.add_argument("--resolution", choices=("360p", "540p", "720p"), default="360p", help="相机图传分辨率")
    parser.add_argument("--speed", type=float, default=.12, help="平移速度（默认 0.12 m/s）")
    parser.add_argument("--turn", type=float, default=20, help="转向速度（默认 20°/s）")
    parser.add_argument("--demo", action="store_true", help="在本机模拟，无需连接小车")
    args = parser.parse_args()
    args.speed = number(args.speed, .05, .30, "平移速度")
    args.turn = number(args.turn, 10, 45, "转向速度")
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        parser.error("请在 VS Code 的集成终端或 Windows 终端中运行")
    address = "" if args.demo else connection_address(args.mode, args.local_ip)
    from ep_console.demo import DemoRobot

    log_dir = OUTPUT / "logs"
    log_dir.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(handlers=[logging.FileHandler(log_dir / "terminal.log", encoding="utf-8")], level=logging.WARNING,
                        format="%(asctime)s %(levelname)s %(message)s")
    if args.video == "window":
        print(HELP + " · 按键请在终端操作", flush=True)
    with terminal_screen(args.video == "terminal"):
        controller = ConsoleController(robot_factory=DemoRobot if args.demo else None)
        status, message = terminal_session(controller, args, address)
    print(message)
    return status


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("已中断，停止并退出。")
        raise SystemExit(130)
    except (OSError, RuntimeError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc

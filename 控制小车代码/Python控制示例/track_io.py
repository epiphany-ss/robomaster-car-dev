"""为循迹与叠加窗口提供同一份最新帧。"""

from collections import deque
from contextlib import contextmanager, suppress
from ipaddress import IPv4Address
from pathlib import Path
from queue import Empty
from threading import Condition, Event, Thread
from time import perf_counter, sleep

import cv2
import numpy as np

from ep_connection import connection_address
from track_drive import LaneSnapshot
from track_vision import track_frame


def add_connection_arguments(parser):
    parser.add_argument("--mode", choices=("sta", "ap", "rndis"), default="sta")
    parser.add_argument("--local-ip", type=IPv4Address, help="电脑网卡 IPv4，默认自动识别")
    endpoint = parser.add_mutually_exclusive_group()
    endpoint.add_argument("--robot-ip", type=IPv4Address, help="STA 模式下 EP 当前的 IPv4")
    endpoint.add_argument("--serial", help="STA 模式下按 EP 序列号发现设备")
    parser.add_argument("--protocol", choices=("udp", "tcp"), default="udp")
    parser.add_argument("--resolution", choices=("360p", "540p", "720p"), default="360p")


@contextmanager
def connect_ep(args):
    from robomaster import config, robot

    address = connection_address(args.mode, args.local_ip)
    robot_ip, serial = args.robot_ip, args.serial
    if (robot_ip is not None or serial) and args.mode != "sta":
        raise RuntimeError("--robot-ip 和 --serial 仅用于 STA 组网模式。")
    endpoint = " · EP {}".format(robot_ip) if robot_ip else ""
    print("连接 EP · {} / {} · 本机 {}{}".format(args.mode.upper(), args.protocol.upper(), address, endpoint),
          flush=True)
    previous_local_ip, previous_robot_ip = config.LOCAL_IP_STR, config.ROBOT_IP_STR
    config.LOCAL_IP_STR = address
    if robot_ip is not None:
        config.ROBOT_IP_STR = str(robot_ip)
    ep = None
    try:
        ep = robot.Robot()
        options = {"conn_type": args.mode, "proto_type": args.protocol}
        if serial:
            options["sn"] = serial
        try:
            initialized = ep.initialize(**options)
        except OSError as error:
            raise RuntimeError("EP 通信连接失败（本机 {}）：{}".format(address, error)) from error
        if not initialized:
            if args.mode == "sta":
                raise RuntimeError("未与 EP 建立 STA 握手。请确认手机热点的已连接设备里有 EP。"
                                   "如果能确认 EP 的当前 IPv4，可用 --robot-ip 指定地址。")
            raise RuntimeError("未与 EP 建立 {} 握手，请检查连接方式和设备状态。".format(args.mode.upper()))
        version = ep.get_version()
        if not version:
            raise RuntimeError("已建立 SDK 连接，但 EP 未返回固件版本。请检查通信并关闭其他 EP 控制程序。")
        print("已连接 EP · 固件 {}".format(version), flush=True)
        yield ep
    finally:
        if ep is not None:
            with suppress(Exception):
                ep.close()
        config.LOCAL_IP_STR, config.ROBOT_IP_STR = previous_local_ip, previous_robot_ip


@contextmanager
def open_camera(ep, resolution):
    camera = ep.camera
    try:
        if not camera.start_video_stream(display=False, resolution=resolution):
            raise RuntimeError("EP 未能开启视频流，请检查 EP 是否仍连接同一热点。")

        def read_frame():
            try:
                return camera.read_video_frame(timeout=0.12, strategy="newest")
            except Empty:
                return None

        yield read_frame
    finally:
        print("正在关闭视频流，随后取消订阅并退出 SDK 会话。", flush=True)
        with suppress(Exception):
            camera.stop_video_stream()


def load_image(path):
    try:
        image = cv2.imdecode(np.fromfile(Path(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    except (OSError, cv2.error) as error:
        raise RuntimeError("无法打开图像 {}".format(path)) from error
    if image is None:
        raise RuntimeError("无法解码图像 {}".format(path))
    return image


def demo_reader(image=None):
    def read_frame():
        sleep(1 / 30)
        if image is not None:
            return image
        frame = np.full((360, 640, 3), (110, 55, 30), dtype=np.uint8)
        shift = int(65 * np.sin(perf_counter() / 2))
        near_left, near_right = (105, 359), (535, 359)
        far_left, far_right = (208 + shift, 100), (431 + shift, 100)
        cv2.fillConvexPoly(frame, np.int32([near_left, near_right, far_right, far_left]), (180, 180, 180))
        cv2.line(frame, near_left, far_left, (0, 217, 235), 8)
        cv2.line(frame, near_right, far_right, (0, 217, 235), 8)
        # 一块不连接赛道的反光，用于对比掩膜与连通域两层。
        cv2.rectangle(frame, (571, 193), (635, 300), (72, 165, 160), -1)
        return frame

    return read_frame


class TrackFeed:
    def __init__(self, read_frame, route=None):
        self.read_frame = read_frame
        self.route = route
        self.stop = Event()
        self.lock = Condition()
        self.latest = None
        self.lane_snapshot = LaneSnapshot()
        self.frame_times = deque(maxlen=90)
        self.error = None
        self.worker = Thread(target=self._receive, name="track-vision", daemon=True)

    def __enter__(self):
        self.worker.start()
        return self

    def __exit__(self, *_):
        self.stop.set()
        with self.lock:
            self.lock.notify_all()
        self.worker.join()

    def _receive(self):
        try:
            while not self.stop.is_set():
                frame = self.read_frame()
                if frame is None:
                    self.stop.wait(0.005)
                    continue
                received_at = perf_counter()
                guidance = self.route.update(received_at) if self.route else None
                result = track_frame(frame, received_at, guidance)
                with self.lock:
                    self.latest = result
                    self.lane_snapshot = self.lane_snapshot.publish(result.lane)
                    self.frame_times.append(received_at)
                    self.lock.notify_all()
        except Exception as error:
            with self.lock:
                self.error = error
                self.latest = None
                self.lock.notify_all()

    def tracking(self):
        with self.lock:
            if self.error is not None:
                raise RuntimeError("实时图像处理失败：{}".format(self.error)) from self.error
            return self.lane_snapshot

    def display(self):
        with self.lock:
            if self.error is not None:
                raise RuntimeError("实时图像处理失败：{}".format(self.error)) from self.error
            now = perf_counter()
            recent = [stamp for stamp in self.frame_times if now - stamp <= 1.0]
            fps = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) >= 2 else 0.0
            return self.latest, fps

    def next_frame(self, previous, timeout):
        with self.lock:
            self.lock.wait_for(lambda: self.latest is not previous or self.error or self.stop.is_set(), timeout)
            if self.error is not None:
                raise RuntimeError("实时图像处理失败：{}".format(self.error)) from self.error
            return self.latest if self.latest is not previous else None

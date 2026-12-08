"""Explicit offline simulator. Never imports or instantiates an SDK Robot."""
import math
import queue
import threading
import time

import numpy as np
from PIL import Image, ImageDraw


class DemoAction:
    def __init__(self):
        self.deadline = time.monotonic() + 0.8
        self.cancelled = False

    @property
    def is_completed(self):
        return self.cancelled or time.monotonic() >= self.deadline

    @property
    def has_succeeded(self):
        return self.is_completed and not self.cancelled

    def cancel_for_console(self):
        self.cancelled = True


class DemoModule:
    def __init__(self, robot, name):
        self.robot = robot
        self.name = name

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        def invoke(*args, **kwargs):
            self.robot.calls.append((self.name, name, dict(kwargs)))
            if self.name == "vision" and name == "sub_detect_info":
                self.robot.vision_type = kwargs["name"]
            if name.startswith("sub_"):
                self.robot.callbacks[(self.name, name[4:])] = kwargs["callback"]
                return True
            if name.startswith("unsub_"):
                self.robot.callbacks.pop((self.name, name[6:]), None)
                return True
            if name in ("move", "moveto", "recenter"):
                return DemoAction()
            if name == "get_angle":
                return 0
            if name in ("get_adc", "get_io", "get_pulse_period"):
                return {"get_adc": 512, "get_io": 0, "get_pulse_period": 16}[name]
            if name == "sub_detect_info":
                return True
            return True
        return invoke


class DemoCamera:
    def __init__(self):
        self.video = False
        self.audio = False

    def start_video_stream(self, **kwargs):
        self.video = True
        return True

    def stop_video_stream(self):
        self.video = False
        return True

    def read_video_frame(self, **kwargs):
        time.sleep(0.08)
        if not self.video:
            raise queue.Empty()
        image = Image.new("RGB", (640, 360), "#152c3d")
        draw = ImageDraw.Draw(image)
        for y in range(180, 360, 28):
            draw.line((0, y, 640, y), fill="#284e65")
        for x in range(-200, 1000, 80):
            draw.line((320, 130, x, 360), fill="#284e65")
        draw.rectangle((255, 110, 385, 240), outline="#45d8bc", width=3)
        draw.text((24, 20), "OFFLINE DEMO / SIMULATED VIDEO", fill="#a5d4ef")
        draw.text((273, 165), "EP  01", fill="#45d8bc")
        draw.text((24, 328), time.strftime("%H:%M:%S") + "   640 x 360", fill="#a5d4ef")
        return np.asarray(image)[:, :, ::-1].copy()

    def start_audio_stream(self):
        self.audio = True
        return True

    def stop_audio_stream(self):
        self.audio = False
        return True

    def read_audio_frame(self, **kwargs):
        time.sleep(0.02)
        return bytes(1920)


class DemoRobot:
    def __init__(self):
        self.callbacks = {}
        self.calls = []
        self.closed = threading.Event()
        self.mode = "free"
        self.vision_type = "marker"
        for name in ("chassis", "gimbal", "sensor", "sensor_adaptor", "servo", "armor", "battery", "vision", "led", "blaster"):
            setattr(self, name, DemoModule(self, name))
        self.camera = DemoCamera()
        self.thread = None

    def initialize(self, **kwargs):
        self.thread = threading.Thread(target=self._publish, daemon=True)
        self.thread.start()
        return True

    def get_version(self):
        return "DEMO 01.00.00.00"

    def get_sn(self):
        return "DEMO-NO-REAL-DEVICE"

    def get_robot_mode(self):
        return self.mode

    def set_robot_mode(self, mode):
        self.mode = mode
        return True

    def close(self):
        self.closed.set()
        if self.thread:
            self.thread.join(timeout=1)

    def _publish(self):
        while not self.closed.wait(0.2):
            t = time.monotonic()
            angle = math.sin(t * 1.2) * 3
            data = {
                ("battery", "battery_info"): 86,
                ("chassis", "position"): (0.12, 0.04, 0),
                ("chassis", "attitude"): (angle, 1.4 * math.cos(t * 1.1), 0.7 * math.sin(t * 1.4 + 0.5)),
                ("chassis", "imu"): (0.01, 0, 1.0, 0, 0, 0.02),
                ("chassis", "esc"): ([0, 0, 0, 0], [0, 0, 0, 0], [100] * 4, [1] * 4),
                ("chassis", "velocity"): (0, 0, 0, 0, 0, 0),
                ("gimbal", "angle"): (0, 0, 0, 0),
                ("sensor", "distance"): [820, 0, 0, 0],
                ("sensor_adaptor", "adapter"): ([0] * 12, [512] * 12),
                ("servo", "servo_info"): ([1, 0, 0, 0], [0] * 4, [0] * 4),
                ("vision", "detect_info"): (
                    [0, (0.40, 0.8, 0, 0), (0.47, 0.6, 0, 0), (0.5, 0.4, 0, 0)]
                    if self.vision_type == "line" else
                    [(0.5, 0.48, 0.2, 0.36)] if self.vision_type == "person" else
                    [(0.5, 0.48, 0.2, 0.36, "V" if self.vision_type == "gesture" else "1")]
                ),
            }
            for key, callback in list(self.callbacks.items()):
                if key in data:
                    callback(data[key])

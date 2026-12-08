"""SDK orchestration, expiring manual commands, telemetry and media workers.

Tk never runs SDK I/O. Manual motion has its own worker so synchronous queries,
video startup and audio recording cannot starve release/stop handling. Callbacks
store bounded latest values and carry a connection generation to reject old data.
"""
import copy
from collections import deque
import ipaddress
import logging
import math
from pathlib import Path
import queue
import sys
import threading
import time
import wave

from .catalog import OUTPUT
from .recording import record_video
from .video_metrics import FrameRate

LOG = logging.getLogger(__name__)
TELEMETRY = {
    "battery": ("battery", "sub_battery_info", "unsub_battery_info"),
    "position": ("chassis", "sub_position", "unsub_position"),
    "attitude": ("chassis", "sub_attitude", "unsub_attitude"),
    "imu": ("chassis", "sub_imu", "unsub_imu"),
    "esc": ("chassis", "sub_esc", "unsub_esc"),
    "velocity": ("chassis", "sub_velocity", "unsub_velocity"),
    "gimbal": ("gimbal", "sub_angle", "unsub_angle"),
    "distance": ("sensor", "sub_distance", "unsub_distance"),
    "adapter": ("sensor_adaptor", "sub_adapter", "unsub_adapter"),
    "servo": ("servo", "sub_servo_info", "unsub_servo_info"),
    "armor": ("armor", "sub_hit_event", "unsub_hit_event"),
    "infrared": ("armor", "sub_ir_event", "unsub_ir_event"),
}
WAVE_TOPICS = (TELEMETRY.keys() - {"armor", "infrared"}) | {"drive_x"}
MOTION_PERIOD = 0.05
STRAIGHT_START_RAMP = 0.30


def number(value, low, high, name="数值"):
    value = float(value)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError("{}须在 {} 到 {} 之间".format(name, low, high))
    return value


def integer(value, low, high, name="数值"):
    result = number(value, low, high, name)
    if result != int(result):
        raise ValueError(name + "须为整数")
    return int(result)


def optional_module(device, name):
    try:
        return getattr(device, name, None)
    except (KeyError, AttributeError):
        # SDK properties can raise KeyError before module discovery completes.
        return None


class Lease:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.value = None
        self.expires = 0

    def set(self, kind, values):
        with self.lock:
            self.value = (kind, tuple(values))
            self.expires = self.clock() + 0.30

    def renew(self):
        with self.lock:
            now = self.clock()
            if self.value is None or now >= self.expires:
                return False
            self.expires = now + 0.30
            return True

    def clear(self):
        with self.lock:
            self.value = None
            self.expires = 0

    def get(self):
        with self.lock:
            return self.value if self.clock() < self.expires else None


class ConsoleController:
    def __init__(self, robot_factory=None):
        self.robot_factory = robot_factory
        self.events = queue.Queue(maxsize=400)
        self.commands = queue.Queue(maxsize=40)
        self.lease = Lease()
        self.stop_requested = threading.Event()
        self.shutdown = threading.Event()
        self.done = threading.Event()
        self.lock = threading.RLock()
        self.actuation_lock = threading.RLock()
        self.device = None
        self.connected = False
        self.generation = 0
        self.epoch = 0
        self.pending_connection = False
        self.latest = {}
        self.history = {key: deque(maxlen=3100) for key in WAVE_TOPICS}
        self.subscriptions = {}
        self.topic_tokens = {}
        self.actions = {}
        self.active_servos = set()
        self.vision_name = None
        self.vision_token = 0
        self.video_stop = threading.Event()
        self.recording_stop = threading.Event()
        self.recording_samples = None
        self.recording_drops = 0
        self.audio_stop = threading.Event()
        self.video_thread = None
        self.recording_thread = None
        self.audio_thread = None
        self.frame = None
        self.frame_stamp = 0
        self.video_frames = FrameRate()
        self.video_strategy = "pipeline"
        self.video_running = False
        self.audio_running = False
        self._last_drive = None
        self._disconnect_requested = False
        self._thread = threading.Thread(target=self._run, daemon=True, name="EP-commands")
        self._motion_thread = threading.Thread(target=self._motion_loop, daemon=True, name="EP-motion")
        self._health_thread = threading.Thread(target=self._health_loop, daemon=True, name="EP-health")
        for thread in (self._thread, self._motion_thread, self._health_thread):
            thread.start()

    def emit(self, kind, value):
        try:
            self.events.put_nowait((kind, value))
        except queue.Full:
            try:
                self.events.get_nowait()
                self.events.put_nowait((kind, value))
            except (queue.Empty, queue.Full):
                pass

    def submit(self, operation, **params):
        with self.lock:
            if operation == "connect":
                if self.connected or self.pending_connection:
                    return False
                self.pending_connection = True
            elif not self.connected:
                self.emit("error", "请先连接小车")
                return False
            ticket = (self.generation, self.epoch, operation, params)
        try:
            self.commands.put_nowait(ticket)
            return True
        except queue.Full:
            if operation == "connect":
                self.pending_connection = False
            self.emit("error", "操作队列已满，请稍候")
            return False

    def hold(self, kind, values):
        with self.lock:
            if not self.connected or self.stop_requested.is_set():
                return False
        limits = {"chassis": [(-0.4, 0.4)] * 2 + [(-60, 60)],
                  "wheels": [(-100, 100)] * 4,
                  "gimbal": [(-60, 60)] * 2}
        if kind not in limits or len(values) != len(limits[kind]):
            raise ValueError("无效的连续运动指令")
        checked = [number(v, *bounds) for v, bounds in zip(values, limits[kind])]
        with self.actuation_lock:
            if self.actions:
                self.emit("error", "当前有定位动作，请先停止或等待完成")
                return False
            with self.lock:
                if not self.connected or self.stop_requested.is_set():
                    return False
                self.lease.set(kind, checked)
        return True

    def release(self):
        self.lease.clear()

    def emergency_stop(self):
        with self.lock:
            self.epoch += 1  # queued pre-stop operations can never run later
            self.lease.clear()
            self.stop_requested.set()

    def disconnect(self):
        self.emergency_stop()
        with self.lock:
            self.connected = False
            self.generation += 1  # rejects callbacks immediately, before close()
        # Priority is conveyed independently of a possibly full normal queue.
        self._disconnect_requested = True

    def quit(self):
        self.disconnect()
        self.shutdown.set()

    def snapshot(self):
        with self.lock:
            return copy.deepcopy(self.latest), dict(self.subscriptions)

    def get_frame(self):
        with self.lock:
            return self.frame, self.frame_stamp

    def get_video_metrics(self, now):
        with self.lock:
            return self.video_frames.measure(now)

    def wave_snapshot(self):
        with self.lock:
            return {key: tuple(samples) for key, samples in self.history.items()}, dict(self.subscriptions)

    def _callback(self, key, generation, token=None, topic_token=None):
        def receive(data, *args, **kwargs):
            with self.lock:
                if not self.connected or generation != self.generation:
                    return
                if token is not None and token != self.vision_token:
                    return
                if topic_token is not None and topic_token != self.topic_tokens.get(key):
                    return
                sample = (time.monotonic(), copy.deepcopy(data))
                self.latest[key] = sample
                if key in self.history:
                    self.history[key].append(sample)
            if key in ("armor", "infrared"):
                self.emit("log", "{}：{}".format("装甲受击" if key == "armor" else "红外事件", data))
        return receive

    def _run(self):
        try:
            while not self.shutdown.is_set():
                if self._disconnect_requested:
                    self._disconnect_requested = False
                    self._close()
                    self.emit("disconnected", "已断开连接")
                try:
                    generation, epoch, name, params = self.commands.get(timeout=0.05)
                except queue.Empty:
                    continue
                if self.shutdown.is_set():
                    break
                with self.lock:
                    valid = generation == self.generation and epoch == self.epoch
                if not valid:
                    if name == "connect":
                        self.pending_connection = False
                    continue
                try:
                    if name == "connect":
                        self._connect(**params)
                    elif self.connected:
                        self._execute(name, params, epoch)
                except Exception as exc:
                    LOG.exception("Command %s failed", name)
                    self.emit("error", "{}：{}".format(name, exc))
                    if name == "connect":
                        self._close()
                        self.emit("disconnected", "连接失败，请检查网络、连接模式和设备")
                finally:
                    if name == "connect":
                        self.pending_connection = False
        finally:
            try:
                self._close()
            finally:
                self.done.set()

    def _connect(self, mode="sta", local_ip="", sn="", protocol="udp"):
        if mode not in ("ap", "sta", "rndis") or protocol not in ("udp", "tcp"):
            raise ValueError("连接参数无效")
        if local_ip:
            ipaddress.IPv4Address(local_ip)
        if self.robot_factory is None:
            from robomaster import config, robot
            config.LOCAL_IP_STR = local_ip or None
            device = robot.Robot()
        else:
            device = self.robot_factory()
        with self.lock:
            self.device = device
            generation = self.generation
        self.emit("connecting", "正在连接，请稍候……")
        if not device.initialize(conn_type=mode, proto_type=protocol, sn=sn or None):
            raise RuntimeError("SDK 未能建立连接")
        version = device.get_version()
        if not version:
            raise RuntimeError("未收到机器人版本回复")
        with self.lock:
            if generation != self.generation or self.shutdown.is_set():
                return
            self.connected = True
            self.latest.clear()
            self.subscriptions.clear()
            self.topic_tokens.clear()
            self._last_drive = None
            self.stop_requested.clear()
        self.emit("connected", {"version": str(version), "mode": mode})
        for key in ("battery", "position", "attitude", "imu", "esc", "velocity"):
            if not self.connected or generation != self.generation:
                break
            self._subscribe(key, True)
        self.emit("log", "已启动底盘与电量订阅；其他模块可在实时数据页按需订阅")

    def _subscribe(self, key, enabled, freq=None):
        if key not in TELEMETRY:
            raise ValueError("未知订阅")
        if freq is None:
            freq = 20 if key == "velocity" else 5
        with self.lock:
            generation = self.generation
            active = self.subscriptions.get(key) == "等待数据"
        obj, start, stop = TELEMETRY[key]
        module = optional_module(self.device, obj)
        if module is None:
            with self.lock:
                self.subscriptions[key] = "模块不可用"
            return
        with self.lock:
            topic_token = self.topic_tokens.get(key, 0) + 1
            self.topic_tokens[key] = topic_token
        try:
            if enabled:
                if active:
                    # A retry must replace the old SDK subject, including a
                    # subject that accepted subscription but never published.
                    result = getattr(module, stop)()
                    if result is False:
                        raise RuntimeError("未能取消旧订阅，请断开重连后重试")
                kw = {"callback": self._callback(key, generation, topic_token=topic_token)}
                if key not in ("armor", "infrared"):
                    kw["freq"] = integer(freq, 1, 50, "频率")
                if key == "position":
                    kw["cs"] = 1
                result = getattr(module, start)(**kw)
                if result is False:
                    raise RuntimeError("设备拒绝订阅或未响应")
                status = "等待数据"
            else:
                result = getattr(module, stop)()
                if result is False:
                    raise RuntimeError("取消订阅未获确认")
                status = "未订阅"
            with self.lock:
                if generation == self.generation:
                    self.subscriptions[key] = status
                    if not enabled:
                        self.latest.pop(key, None)
            self.emit("log", "{}：{}".format(key, "已订阅" if enabled else "已取消"))
        except Exception as exc:
            with self.lock:
                if generation == self.generation:
                    self.subscriptions[key] = "订阅失败" if enabled else "取消失败"
                    self.topic_tokens[key] = topic_token + 1
            self.emit("error", "{}：{}".format(key, exc))

    def _checked(self, result):
        if result is False or result is None:
            raise RuntimeError("设备未确认此操作，请检查对应模块与固件")
        return result

    def _execute(self, name, p, epoch):
        device = self.device
        if name == "subscribe":
            self._subscribe(p["key"], p["enabled"])
        elif name == "query":
            # False must be treated separately from valid zero-valued readings.
            info = {"固件版本": device.get_version(), "SN": device.get_sn(), "当前模式": device.get_robot_mode()}
            self.emit("info", info)
        elif name == "sensor_query":
            idx = integer(p["id"], 1, 8, "转接板编号")
            port = integer(p["port"], 1, 2, "端口")
            adapter = device.sensor_adaptor
            values = [getattr(adapter, method)(id=idx, port=port) for method in ("get_adc", "get_io", "get_pulse_period")]
            if any(v is None or v is False for v in values):
                raise RuntimeError("转接板未返回完整数据")
            self._callback("sensor_query", self.generation)({"id": idx, "port": port, "ADC": values[0], "IO": values[1], "脉宽 ms": values[2]})
        elif name == "servo_query":
            idx = integer(p["index"], 1, 3, "舵机编号")
            result = device.servo.get_angle(index=idx)
            if result is None or result is False:
                raise RuntimeError("舵机未返回角度")
            self._callback("servo_query", self.generation)({"舵机": idx, "角度 °": result})
        elif name == "video_start":
            self._start_video(p)
        elif name == "video_stop":
            self._stop_video()
        elif name == "recording_start":
            self._start_recording()
        elif name == "recording_stop":
            self._finish_recording()
        elif name == "video_strategy":
            if p["strategy"] not in ("newest", "pipeline"):
                raise ValueError("取帧策略无效")
            self.video_strategy = p["strategy"]
        elif name == "audio_start":
            self._start_audio(p)
        elif name == "audio_stop":
            self.audio_stop.set()
        elif name in ("vision_start", "vision_stop"):
            self._set_vision(p if name == "vision_start" else None)
        elif name in ("led", "gimbal_led", "fire", "blaster_led"):
            # These synchronous SDK methods may wait for an ACK. Do not block
            # manual-release processing behind an unrelated light/fire request.
            with self.lock:
                valid = epoch == self.epoch and self.connected and not self.stop_requested.is_set()
            if valid:
                self._actuate(name, p, device)
        else:
            # Only short actuation requests hold this lock. No wait_for_completed
            # or media/queries run here. Re-check stop epoch at the send boundary.
            with self.actuation_lock:
                with self.lock:
                    if epoch != self.epoch or not self.connected or self.stop_requested.is_set():
                        return
                self._actuate(name, p, device)
        self.emit("command_done", name)

    def _actuate(self, name, p, device):
        if name in ("move", "gimbal_move", "gimbal_center", "servo_move", "robot_mode"):
            if self.lease.get() or self.actions or (name == "robot_mode" and self._last_drive):
                raise RuntimeError("请先松开运动按钮，并等待当前动作完成或按停止")
        if name == "robot_mode":
            mode = p["mode"]
            if mode not in ("free", "chassis_lead", "gimbal_lead"):
                raise ValueError("运动模式无效")
            self._checked(device.set_robot_mode(mode=mode))
            current_mode = device.get_robot_mode()
            self.emit("robot_mode", current_mode)
            if current_mode != mode:
                raise RuntimeError("未能确认整机运动模式已切换")
        elif name == "move":
            x, y = (number(p[k], -1, 1, k + " 距离 m") for k in ("x", "y"))
            z = number(p["z"], -180, 180, "旋转角度 °")
            speed = number(p["speed"], 0.5, 1, "定距平移速度上限 m/s")
            if x == y == z == 0:
                raise ValueError("请填写移动距离或旋转角度")
            self._track("chassis", device.chassis.move(x=x, y=y, z=z, xy_speed=speed, z_speed=30), 20)
        elif name == "gimbal_move":
            relative = p.get("relative", False)
            pitch = number(p["pitch"], -20 if not relative else -30, 30, "俯仰角")
            yaw = number(p["yaw"], -180 if not relative else -90, 180 if not relative else 90, "偏航角")
            speed = number(p["speed"], 5, 60, "云台速度")
            method = device.gimbal.move if relative else device.gimbal.moveto
            self._track("gimbal", method(pitch=pitch, yaw=yaw, pitch_speed=speed, yaw_speed=speed), 20)
        elif name == "gimbal_center":
            self._track("gimbal", device.gimbal.recenter(pitch_speed=30, yaw_speed=30), 20)
        elif name in ("gimbal_suspend", "gimbal_resume"):
            if self.actions or self.lease.get():
                raise RuntimeError("请先停止当前运动")
            self._checked(getattr(device.gimbal, "suspend" if name.endswith("suspend") else "resume")())
        elif name == "servo_move":
            idx = integer(p["index"], 1, 3, "舵机编号")
            angle = number(p["angle"], -180, 180, "舵机角度")
            self.active_servos.add(idx)
            self._track("servo", device.servo.moveto(index=idx, angle=angle), 15)
        elif name == "led":
            comp = p["comp"]
            if comp not in ("all", "top_all", "bottom_all", "top_left", "top_right", "bottom_front", "bottom_back", "bottom_left", "bottom_right"):
                raise ValueError("灯组无效")
            effect = p["effect"]
            if effect not in ("on", "off", "breath", "flash"):
                raise ValueError("灯效无效")
            rgb = {k: integer(p[k], 0, 255, k.upper()) for k in ("r", "g", "b")}
            self._checked(device.led.set_led(comp=comp, effect=effect, **rgb))
        elif name == "fire":
            if p["type"] != "ir":
                raise ValueError("发射类型无效")
            self._checked(device.blaster.fire(fire_type=p["type"], times=1))
        elif name == "gimbal_led":
            if p["comp"] not in ("top_all", "top_left", "top_right") or p["effect"] not in ("on", "off"):
                raise ValueError("灯珠参数无效")
            leds = sorted(set(integer(v, 0, 7, "灯珠编号") for v in p["leds"]))
            if not leds:
                raise ValueError("请至少选择一颗灯珠")
            rgb = {k: integer(p[k], 0, 255, k.upper()) for k in ("r", "g", "b")}
            self._checked(device.led.set_gimbal_led(comp=p["comp"], effect=p["effect"], led_list=leds, **rgb))
        elif name == "blaster_led":
            effect = p["effect"]
            if effect not in ("on", "off", "flash", "breath"):
                raise ValueError("发射器灯效无效")
            self._checked(device.blaster.set_led(brightness=integer(p["brightness"], 0, 255), effect=effect))
        else:
            raise ValueError("未知操作：" + name)
        self.emit("log", "已提交：" + name)

    def _track(self, key, action, timeout):
        if action is None or action is False:
            raise RuntimeError("未创建动作")
        self.actions[key] = (action, time.monotonic() + timeout)
        self.emit("action", "动作执行中：" + key)

    def _cancel_action(self, device, key, action):
        # SDK 0.1.1.68 lacks a public wire-level cancel method. _abort() alone
        # changes local state and DOES NOT stop hardware. Send the same action
        # id with protocol action_ctrl=1 before retiring it locally.
        if hasattr(action, "cancel_for_console"):
            action.cancel_for_console()
            return
        from robomaster import action as action_module
        message = device.action_dispatcher.get_msg_by_action(action)
        proto = message.get_proto()
        if not hasattr(proto, "_action_ctrl"):
            raise RuntimeError("此 SDK 动作协议不支持取消")
        proto._action_ctrl = 1
        device.client.send_msg(message)
        action._changeto_state(action_module.ACTION_EXCEPTION)

    def _stop_motion(self, device, cancel=False):
        if device is None:
            return
        failures = []
        with self.actuation_lock:
            last_kind = self._last_drive[0] if self._last_drive else None
            if cancel:
                for key, (action, _) in list(self.actions.items()):
                    try:
                        self._cancel_action(device, key, action)
                    except Exception as exc:
                        failures.append(key + " 取消失败：" + str(exc))
                self.actions.clear()
            # Zero commands are attempted even when action cancellation fails.
            chassis = optional_module(device, "chassis")
            if chassis is not None and (last_kind == "chassis" or cancel):
                try:
                    self._send_chassis_speed(chassis, 0, 0, 0)
                except Exception as exc:
                    failures.append(str(exc))
            if last_kind == "gimbal" or cancel:
                gimbal = optional_module(device, "gimbal")
                if gimbal is not None:
                    try:
                        gimbal.drive_speed(pitch_speed=0, yaw_speed=0)
                    except Exception as exc:
                        failures.append(str(exc))
            if cancel:
                for idx in list(self.active_servos):
                    try:
                        device.servo.pause(index=idx)
                    except Exception as exc:
                        failures.append(str(exc))
                self.active_servos.clear()
            # The wheel command can wait for an ACK. Only use it when the
            # wheels were controlled directly, after the other stop requests.
            if chassis is not None and last_kind == "wheels":
                try:
                    if chassis.drive_wheels(w1=0, w2=0, w3=0, w4=0) is False:
                        failures.append("四轮停止未收到确认")
                except Exception as exc:
                    failures.append(str(exc))
            timer = getattr(chassis, "_auto_timer", None)
            if (cancel or last_kind in ("chassis", "wheels")) and timer is not None and hasattr(timer, "cancel"):
                timer.cancel()
            self._last_drive = None
        self.emit("log", "已发送停止请求" + ("；" + "；".join(failures) if failures else ""))

    def _send_chassis_speed(self, chassis, x, y, z, **kwargs):
        sent_at = time.monotonic()
        # The SDK's PUSH call does not wait for a receipt from the chassis.
        chassis.drive_speed(x=x, y=y, z=z, **kwargs)
        with self.lock:
            self.history["drive_x"].append((sent_at, x))

    def _motion_loop(self):
        drive_started = 0
        while not self.shutdown.wait(MOTION_PERIOD):
            with self.lock:
                device = self.device
                connected = self.connected
            try:
                if self.stop_requested.is_set():
                    self._stop_motion(device, cancel=True)
                    self.stop_requested.clear()
                    continue
                if not connected:
                    continue
                with self.actuation_lock:
                    # Stop can arrive while waiting for the actuation lock.
                    if self.stop_requested.is_set() or not self.connected:
                        continue
                    current = self.lease.get()
                    if self._last_drive and (current is None or current[0] != self._last_drive[0]):
                        self._stop_motion(device)
                    if current:
                        kind, values = current
                        now = time.monotonic()
                        if current != self._last_drive:
                            drive_started = now
                        self._last_drive = current
                        if kind == "chassis":
                            x, y, z = values
                            if x and y == z == 0:
                                x *= min(1.0, (now - drive_started + MOTION_PERIOD) / STRAIGHT_START_RAMP)
                            self._send_chassis_speed(device.chassis, x, y, z, timeout=0.4)
                        elif kind == "wheels":
                            device.chassis.drive_wheels(**dict(zip(("w1", "w2", "w3", "w4"), values)), timeout=0.4)
                        else:
                            device.gimbal.drive_speed(pitch_speed=values[0], yaw_speed=values[1])
                    for key, (action, deadline) in list(self.actions.items()):
                        if action.is_completed:
                            del self.actions[key]
                            self.emit("action", "{}：{}".format(key, "已完成" if action.has_succeeded else "动作失败"))
                        elif time.monotonic() > deadline:
                            self.emergency_stop()
                            self.emit("error", key + " 动作超时，已请求取消和停止")
            except Exception as exc:
                LOG.exception("Motion worker failed")
                self.lease.clear()
                self.emit("error", "运动通信异常：" + str(exc))
                self.disconnect()

    def _health_loop(self):
        failures = 0
        last_generation = None
        while not self.shutdown.wait(2):
            with self.lock:
                device, generation = self.device, self.generation
                connected = self.connected
            if generation != last_generation:
                failures = 0
                last_generation = generation
            if not connected or device is None:
                failures = 0
                continue
            try:
                ok = bool(device.get_version())
            except Exception:
                ok = False
            with self.lock:
                if generation != self.generation or not self.connected:
                    continue
                failures = 0 if ok else failures + 1
                self.latest["link"] = (time.monotonic(), "正常" if ok else "等待响应")
            if failures >= 2:
                self.emit("error", "连续两次未收到小车回复，已请求停止并断开")
                self.disconnect()

    def _start_video(self, p):
        if self.video_thread and self.video_thread.is_alive():
            raise RuntimeError("视频正在启动或运行")
        resolution = p.get("resolution", "360p")
        strategy = p.get("strategy", "pipeline")
        if resolution not in ("360p", "540p", "720p") or strategy not in ("newest", "pipeline"):
            raise ValueError("视频参数无效")
        device, generation = self.device, self.generation
        self.video_stop.clear()
        self.video_strategy = strategy
        with self.lock:
            self.video_frames = FrameRate()

        def run():
            camera = device.camera
            errors = 0
            try:
                self._checked(camera.start_video_stream(display=False, resolution=resolution))
                with self.lock:
                    if generation != self.generation:
                        return
                    self.video_running = True
                self.emit("video", "视频已开启")
                while not self.video_stop.is_set() and generation == self.generation and not self.shutdown.is_set():
                    try:
                        with self.lock:
                            recording = self.recording_samples is not None and not self.recording_stop.is_set()
                        strategy = "pipeline" if recording else self.video_strategy
                        frame = camera.read_video_frame(timeout=0.3, strategy=strategy)
                        if frame is not None:
                            stamp = time.monotonic()
                            with self.lock:
                                if generation == self.generation:
                                    self.frame, self.frame_stamp = frame, stamp
                                    self.video_frames.append(stamp)
                                    if self.recording_samples is not None and not self.recording_stop.is_set():
                                        try:
                                            self.recording_samples.put_nowait((stamp, frame))
                                        except queue.Full:
                                            self.recording_drops += 1
                            errors = 0
                    except queue.Empty:
                        errors += 1
                        if errors == 10:
                            self.emit("error", "视频连续 3 秒未收到图像，请检查图传与网络")
            except Exception as exc:
                LOG.exception("Video failed")
                self.emit("error", "视频：" + str(exc))
            finally:
                self.video_stop.set()
                self._finish_recording()
                try:
                    camera.stop_video_stream()
                except Exception:
                    LOG.exception("Video cleanup failed")
                self.video_running = False
                with self.lock:
                    self.frame, self.frame_stamp = None, 0
                self.emit("video", "视频已关闭")
        self.video_thread = threading.Thread(target=run, daemon=True, name="EP-video")
        self.video_thread.start()

    def _stop_video(self):
        self.video_stop.set()
        self._finish_recording()

    def _finish_recording(self):
        with self.lock:
            self.recording_stop.set()

    def _start_recording(self):
        if self.recording_thread and self.recording_thread.is_alive():
            raise RuntimeError("录像正在进行或保存中")
        samples = queue.Queue(maxsize=24)
        with self.lock:
            if not self.video_running or self.video_stop.is_set():
                raise RuntimeError("请先开启视频")
            self.recording_samples = samples
            self.recording_drops = 0
            self.recording_stop.clear()

        def run():
            self.emit("recording", "等待新画面……")
            try:
                saved = record_video(OUTPUT / "视频", samples, self.recording_stop,
                                     lambda status: self.emit("recording", status))
                self._finish_recording()
                if saved is None:
                    self.emit("recording", "未生成录像")
                    return
                path, stale, quality = saved
                self.emit("file", str(path))
                status = "图传中断，已保存 " if stale else "已保存 "
                if self.recording_drops:
                    quality += " · 编码队列丢帧 {}".format(self.recording_drops)
                self.emit("recording", status + path.name + " · " + quality)
            except Exception as exc:
                LOG.exception("Video recording failed")
                self.emit("recording", "录像失败：" + str(exc))
            finally:
                with self.lock:
                    self.recording_stop.set()
                    self.recording_samples = None

        self.recording_thread = threading.Thread(target=run, daemon=True, name="EP-recording")
        self.recording_thread.start()

    def _start_audio(self, p):
        if self.audio_thread and self.audio_thread.is_alive():
            raise RuntimeError("正在录音，请先停止")
        seconds = integer(p.get("seconds", 5), 1, 60, "录音时长 s")
        OUTPUT.mkdir(parents=True, exist_ok=True)
        path = OUTPUT / ("录音_" + time.strftime("%Y%m%d_%H%M%S") + "_{}.wav".format(time.time_ns() % 1000000))
        device, generation = self.device, self.generation
        self.audio_stop.clear()

        def run():
            frames = 0
            try:
                self._checked(device.camera.start_audio_stream())
                self.audio_running = True
                self.emit("audio", "正在录音……")
                deadline = time.monotonic() + seconds
                with wave.open(str(path), "wb") as stream:
                    stream.setparams((1, 2, 48000, 0, "NONE", "not compressed"))
                    while not self.audio_stop.is_set() and time.monotonic() < deadline and generation == self.generation and not self.shutdown.is_set():
                        try:
                            data = device.camera.read_audio_frame(timeout=0.2)
                            if data:
                                stream.writeframes(data)
                                frames += len(data)
                        except queue.Empty:
                            continue
                if not frames:
                    path.unlink(missing_ok=True)
                    raise RuntimeError("未收到音频，未保存空录音")
                self.emit("file", str(path))
            except Exception as exc:
                LOG.exception("Audio failed")
                self.emit("error", "录音：" + str(exc))
            finally:
                try:
                    device.camera.stop_audio_stream()
                except Exception:
                    LOG.exception("Audio cleanup failed")
                self.audio_running = False
                self.emit("audio", "录音已停止")
        self.audio_thread = threading.Thread(target=run, daemon=True, name="EP-audio")
        self.audio_thread.start()

    def _set_vision(self, p):
        if self.vision_name:
            self._checked(self.device.vision.unsub_detect_info(name=self.vision_name))
            self.vision_name = None
        with self.lock:
            self.vision_token += 1
            self.latest.pop("vision", None)
            token = self.vision_token
        if p:
            if p["name"] not in ("marker", "line", "person", "gesture"):
                raise ValueError("识别类型无效")
            if p.get("color", "blue") not in ("red", "green", "blue"):
                raise ValueError("识别颜色无效")
            # DJI uses `is` for these strings. Pass the SDK's actual constants.
            if self.robot_factory is None:
                from robomaster import vision
                name = getattr(vision, p["name"].upper())
            else:
                name = sys.intern(p["name"])
            callback = self._callback("vision", self.generation, token)
            self._checked(self.device.vision.sub_detect_info(name=name, color=p.get("color", "blue"), callback=callback))
            self.vision_name = name
            self.emit("vision", "识别已开启：" + name)
        else:
            self.emit("vision", "识别已关闭")

    def _close(self):
        with self.lock:
            self.connected = False
            self.generation += 1
            self.latest.clear()
            self.subscriptions.clear()
            for samples in self.history.values():
                samples.clear()
            device = self.device
        self.lease.clear()
        self._stop_video()
        self.audio_stop.set()
        if device is not None:
            self._stop_motion(device, cancel=True)
            for thread in (self.recording_thread, self.video_thread, self.audio_thread):
                if thread and thread is not threading.current_thread():
                    thread.join(timeout=4)
            if self.vision_name:
                try:
                    device.vision.unsub_detect_info(name=self.vision_name)
                except Exception:
                    LOG.exception("Vision cleanup failed")
            try:
                device.close()
            except Exception:
                LOG.exception("SDK close failed")
        with self.lock:
            self.device = None
            self.frame, self.frame_stamp = None, 0
            self.vision_name = None
            self.vision_token += 1
        self.stop_requested.clear()

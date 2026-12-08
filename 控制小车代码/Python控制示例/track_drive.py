"""200 Hz 底盘计算。输入为最新车道几何，输出为前进和偏航速度。"""

from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
from math import copysign, hypot, isfinite
from threading import Event, Thread
from time import perf_counter, sleep
from typing import TYPE_CHECKING, Optional, Tuple
import sys

if TYPE_CHECKING:
    from track_vision import Lane


CONTROL_HZ = 200
MAX_FRAME_AGE = 0.18
VIDEO_RECOVERY_SECONDS = 1.0
PERIOD = 1 / CONTROL_HZ
START_FRAMES = 3
DEFAULT_TRACK_SPEED = 0.20
DEFAULT_CURVE_SPEED = 0.24
TURN_SPEED_REFERENCE = 0.16
CURVE_TURN_SPEED_REFERENCE = 0.18
CURVE_HEADING_GAIN = 75.0
MAX_CURVE_HEADING_CORRECTION = 10.0
STRAIGHT_CONFIRM_SECONDS = 0.36
STRAIGHT_CONFIRM_DISTANCE = 0.035
MAX_NEAR_SPEED = 0.06
MAX_ACCELERATION = 0.45
MAX_YAW_SLEW = 250.0
STOP = (0.0, 0.0)
STALE_FRAME = "图传或识别超时"
MISSING_EDGES = "未确认两侧黄线"
MAX_POSITION_AGE = 0.25
DISTANCE_REACHED = "达到目标里程，已停车"
STRAIGHT_REACHED = "已进入直道，已停车"


class DistanceLimit:
    """Measure distance along the path from position samples after arming."""

    def __init__(self, target, clock=perf_counter):
        self.target = target
        self.clock = clock
        self.latest = None
        self.position = None
        self.travelled = 0.0
        self.last_progress = None

    def publish_position(self, data):
        x, y, _ = data
        if isfinite(x) and isfinite(y):
            self.latest = self.clock(), x, y

    def begin(self, now):
        self.position = self.latest[1:]
        self.last_progress = now

    def speed_limit(self):
        remaining = max(0.0, self.target - self.travelled)
        return max(0.05, 0.75 * remaining)

    def check(self, now):
        sample = self.latest
        if sample is None or now - sample[0] > MAX_POSITION_AGE:
            return "底盘位置未更新"
        if self.position is None:
            return None
        _, x, y = sample
        step = hypot(x - self.position[0], y - self.position[1])
        if step > 0.10:
            return "底盘位置回传跳变"
        # Ignore millimetre jitter, while retaining cumulative slow motion.
        if step >= 0.004:
            self.travelled += step
            self.position = x, y
            self.last_progress = now
        if self.target - self.travelled <= min(0.015, self.target * 0.05):
            return DISTANCE_REACHED
        if now - self.last_progress >= 2.0:
            return "底盘里程长时间未变化"
        return None


class CurveExit:
    """Confirm a turn from the yellow edges and chassis yaw, then look for its exit."""

    def __init__(self, clock=perf_counter):
        self.clock = clock
        self.attitude = None
        self.yaw_history = deque()
        self.frame_stamp = None
        self.bend_yaw = None
        self.last_bend = None
        self.curve_at = None
        self.straight_since = None
        self.straight_at = None

    def publish_attitude(self, data):
        yaw, _, _ = data
        if isfinite(yaw):
            self.attitude = self.clock(), yaw

    def check_attitude(self, now):
        sample = self.attitude
        if sample is None or now - sample[0] > MAX_POSITION_AGE:
            return "底盘朝向回传未更新"
        return None

    def phase(self):
        if self.straight_since is not None:
            return "确认直道"
        return "弯道循迹" if self.curve_at is not None else "寻找弯道"

    def pause(self):
        self.yaw_history.clear()
        self.straight_since = self.straight_at = None

    @staticmethod
    def yaw_delta(current, earlier):
        return abs((current - earlier + 180) % 360 - 180)

    def update(self, lane, travelled):
        if self.frame_stamp is not None and lane.received_at <= self.frame_stamp:
            return False
        self.frame_stamp = lane.received_at
        stamp, yaw = self.attitude
        history = self.yaw_history
        if not history or stamp > history[-1][0]:
            history.append((stamp, yaw))
        while len(history) > 1 and stamp - history[1][0] >= 0.30:
            history.popleft()

        span, heading, bend = centerline_shape(lane)
        if self.curve_at is None:
            if span >= 0.16 and (abs(heading) >= 0.06 or bend >= 0.023):
                if self.last_bend is None or stamp - self.last_bend > 0.4:
                    self.bend_yaw = yaw
                self.last_bend = stamp
            if (self.last_bend is not None and stamp - self.last_bend <= 0.4
                    and self.yaw_delta(yaw, self.bend_yaw) >= 7):
                self.curve_at = travelled
            return False

        steady_yaw = (stamp - history[0][0] >= 0.30 and
                      all(self.yaw_delta(value, history[0][1]) <= 3 for _, value in history))
        straight = (not lane.near_only and len(lane.pairs) >= 4 and span >= 0.16
                    and abs(heading) <= 0.05 and bend <= 0.018
                    and abs(lane.target[0] - 0.5) <= 0.08)
        if not straight or not steady_yaw or travelled - self.curve_at < 0.14:
            self.straight_since = self.straight_at = None
            return False
        if self.straight_since is None:
            self.straight_since = lane.received_at
            self.straight_at = travelled
        return (lane.received_at - self.straight_since >= STRAIGHT_CONFIRM_SECONDS
                and travelled - self.straight_at >= STRAIGHT_CONFIRM_DISTANCE)


@dataclass(frozen=True)
class LaneSnapshot:
    lane: Optional["Lane"] = None
    frames: int = 0
    valid_frames: int = 0
    interruption: Optional[Tuple[float, str]] = None

    def publish(self, lane):
        """Keep the latest geometry and retain any interruption between control reads."""
        previous = self.lane
        if previous is not None and lane.received_at <= previous.received_at:
            return self
        gap = previous is not None and lane.received_at - previous.received_at > MAX_FRAME_AGE
        interruption = self.interruption
        if lane.route_fault or not lane.pairs:
            valid_frames = 0
            interruption = (lane.received_at, lane.route_fault or MISSING_EDGES)
        elif gap:
            valid_frames = 1
            interruption = (lane.received_at, STALE_FRAME)
        else:
            valid_frames = self.valid_frames + 1
        return LaneSnapshot(lane, self.frames + 1, valid_frames, interruption)


@contextmanager
def deadline_waiter(stop):
    if sys.platform != "win32":
        yield lambda deadline: stop.wait(max(0.0, deadline - perf_counter()))
        return

    from ctypes import POINTER, WinDLL, byref, c_longlong
    from ctypes.wintypes import BOOL, DWORD, HANDLE, LPCWSTR, LPVOID

    # Python 3.8's Windows Event.wait can round a 5 ms wait to about 14 ms.
    kernel = WinDLL("kernel32", use_last_error=True)
    kernel.CreateWaitableTimerExW.argtypes = (LPVOID, LPCWSTR, DWORD, DWORD)
    kernel.CreateWaitableTimerExW.restype = HANDLE
    kernel.SetWaitableTimer.argtypes = (HANDLE, POINTER(c_longlong), DWORD, LPVOID, LPVOID, BOOL)
    kernel.SetWaitableTimer.restype = BOOL
    kernel.WaitForSingleObject.argtypes = (HANDLE, DWORD)
    kernel.WaitForSingleObject.restype = DWORD
    kernel.CloseHandle.argtypes = (HANDLE,)
    kernel.CloseHandle.restype = BOOL
    high_resolution = 0x00000002
    modify_and_wait = 0x00100002
    timer = kernel.CreateWaitableTimerExW(None, None, high_resolution, modify_and_wait)

    def wait(deadline):
        remaining = deadline - perf_counter()
        if remaining <= 0 or stop.is_set():
            return stop.is_set()
        # Wake early enough to absorb timer rounding, then align to the actual deadline.
        if timer and remaining > 0.002:
            due = c_longlong(-round((remaining - 0.002) * 10_000_000))
            if kernel.SetWaitableTimer(timer, byref(due), 0, None, None, False):
                kernel.WaitForSingleObject(timer, 5)
        while not stop.is_set() and perf_counter() < deadline:
            if deadline - perf_counter() > 0.00035:
                sleep(0)
        return stop.is_set()

    try:
        yield wait
    finally:
        if timer:
            kernel.CloseHandle(timer)


def centerline_shape(lane):
    centers = lane.centerline
    near_x, near_y = centers[0]
    far_x, far_y = centers[-1]
    span = near_y - far_y
    # Measure departure from the near-to-far chord, including bends that reverse direction.
    bend = 0.0
    if span > 0:
        bend = max(abs(x - (near_x + (far_x - near_x) * (near_y - y) / span)) for x, y in centers)
    return span, far_x - near_x, bend


def aim_speed(lane, speed, turn_reference=TURN_SPEED_REFERENCE, *, follow_heading=False):
    error = lane.target[0] - 0.5
    span, heading, bend = centerline_shape(lane)
    yaw = copysign(min(40.0, 100 * max(0.0, abs(error) - 0.02)), error)
    if follow_heading and span >= 0.16:
        # The aim point can be centered even while the farther centerline bends.
        limit = MAX_CURVE_HEADING_CORRECTION * (0.5 if lane.near_only else 1)
        heading_correction = min(limit, max(-limit, CURVE_HEADING_GAIN * heading))
        yaw = min(40.0, max(-40.0, yaw + heading_correction))
    slowdown = min(0.65, max(2 * abs(error), 10 * bend))
    turning_speed = min(speed, turn_reference)
    # Fade the extra straight-line speed as the bend or centerline offset increases.
    straight_boost = (speed - turning_speed) * max(0.0, 1 - slowdown / 0.25)
    forward = (turning_speed + straight_boost) * (1 - slowdown)
    if lane.near_only:
        forward = min(forward, MAX_NEAR_SPEED)
    return forward, yaw


def approach_speed(current, target, elapsed):
    if target == STOP:
        return STOP
    forward, yaw = current
    new_forward, new_yaw = target
    # Limit acceleration and turn slew. Slowing down can happen immediately.
    yaw_step = MAX_YAW_SLEW * elapsed
    return (min(new_forward, forward + MAX_ACCELERATION * elapsed),
            min(yaw + yaw_step, max(yaw - yaw_step, new_yaw)))


@dataclass(frozen=True)
class DriveState:
    tick_hz: float = 0
    send_hz: float = 0
    ticks: int = 0
    missed: int = 0
    sent: int = 0
    forward: float = 0
    yaw: float = 0
    status: str = "等待连续 3 帧双黄边"


def run_drive(read_tracking, send_speed, stop, *, seconds, speed, send_hz, report,
              guard=None, distance=None, curve=None):
    """以 200 Hz 计算，用独立线程按配置频率发送最新指令。"""
    armed = Event()
    pause_zero_sent = Event()
    pending = None
    sent = 0
    send_error = None
    turn_reference = CURVE_TURN_SPEED_REFERENCE if curve is not None else TURN_SPEED_REFERENCE
    allow_video_recovery = curve is not None or distance is None
    if curve is not None and distance is None:
        raise ValueError("过弯模式需要底盘里程。")

    def send_commands():
        nonlocal sent, send_error
        last_command = None
        send_period = 1 / send_hz
        try:
            armed.wait()
            with deadline_waiter(stop) as wait:
                deadline = perf_counter()
                while not wait(deadline):
                    latest = pending
                    now = perf_counter()
                    if latest is not None and latest is not last_command and not stop.is_set():
                        received_at, command = latest
                        if command == STOP or now - received_at <= MAX_FRAME_AGE:
                            sent += 1
                            send_speed(*command)
                            last_command = latest
                            if command == STOP:
                                pause_zero_sent.set()
                    deadline += (1 + max(0, int((now - deadline) / send_period))) * send_period
        except Exception as error:
            send_error = error
            stop.set()
        finally:
            try:
                # Keep the final zero on the same sender, after any in-flight call.
                send_speed(*STOP)
            except Exception as error:
                if send_error is None:
                    send_error = error
                stop.set()

    with deadline_waiter(stop) as wait:
        start = perf_counter()
        last_tick, report_at = start - PERIOD, start
        next_tick = ticks = missed = 0
        last_report_ticks = last_report_sent = 0
        arm_after_frame = 0
        armed_interruption = None
        moving_since = None
        paused_since = None
        command = STOP
        status = "手动停止"
        sender = Thread(target=send_commands, name="chassis-send")
        sender.start()
        try:
            while not stop.is_set():
                deadline = start + next_tick * PERIOD
                if wait(deadline):
                    break
                tracking = read_tracking()
                lane = tracking.lane
                now = perf_counter()
                elapsed = min(now - last_tick, 2 * PERIOD)
                last_tick = now
                late = max(0, int((now - deadline) / PERIOD))
                tick = next_tick + late
                next_tick = tick + 1
                ticks += 1
                missed += late

                fault = guard(now) if guard else None
                distance_status = distance.check(now) if distance is not None else None
                if distance_status != DISTANCE_REACHED:
                    fault = fault or distance_status
                if curve is not None and not fault:
                    fault = curve.check_attitude(now)
                if fault or lane is None or now - lane.received_at > MAX_FRAME_AGE:
                    arm_after_frame = tracking.frames
                    fault = fault or STALE_FRAME
                elif lane.route_fault:
                    fault = lane.route_fault
                elif not lane.pairs:
                    fault = MISSING_EDGES

                if moving_since is None:
                    valid_frames = min(tracking.valid_frames, tracking.frames - arm_after_frame)
                    if not fault and valid_frames >= START_FRAMES:
                        moving_since = now
                        armed_interruption = tracking.interruption
                        if distance is not None:
                            distance.begin(now)
                    elif now - start >= 5:
                        status = fault or "等待双黄边超时"
                        break
                if moving_since is not None:
                    if tracking.interruption != armed_interruption:
                        interruption = tracking.interruption[1]
                        if interruption != STALE_FRAME:
                            fault = fault if fault and fault != STALE_FRAME else interruption
                        elif paused_since is None:
                            fault = fault or STALE_FRAME
                    if fault and (fault != STALE_FRAME or not allow_video_recovery):
                        status = fault
                        break
                    if distance_status == DISTANCE_REACHED:
                        status = DISTANCE_REACHED if curve is None else "达到里程上限，尚未确认直道"
                        break
                    if now - moving_since >= seconds:
                        status = STALE_FRAME if fault or paused_since is not None else "试跑时长已到"
                        if curve is not None:
                            status = "达到时长上限，尚未确认直道"
                        break
                    if fault == STALE_FRAME and paused_since is None:
                        paused_since = now
                        arm_after_frame = tracking.frames
                        command = STOP
                        pause_zero_sent.clear()
                        pending = (now, STOP)
                        if curve is not None:
                            curve.pause()
                    if paused_since is not None:
                        if now - paused_since >= VIDEO_RECOVERY_SECONDS:
                            status = STALE_FRAME
                            break
                        valid_frames = min(tracking.valid_frames, tracking.frames - arm_after_frame)
                        if not fault and valid_frames >= START_FRAMES and pause_zero_sent.is_set():
                            paused_since = None
                            armed_interruption = tracking.interruption
                    if paused_since is None:
                        if curve is not None and curve.update(lane, distance.travelled):
                            status = STRAIGHT_REACHED
                            break
                        forward, yaw = aim_speed(lane, speed, turn_reference, follow_heading=curve is not None)
                        if distance is not None:
                            forward = min(forward, distance.speed_limit())
                        if curve is not None and curve.straight_since is not None:
                            forward = min(forward, 0.10)
                        command = approach_speed(command, (forward, yaw), elapsed)
                        pending = (lane.received_at, command)
                        if not armed.is_set():
                            armed.set()
                interval = now - report_at
                if interval >= 0.5:
                    reported_sent = sent
                    report(DriveState(
                        (ticks - last_report_ticks) / interval, (reported_sent - last_report_sent) / interval,
                        ticks, missed, reported_sent, *command,
                        "图传短时中断 · 已发送停车指令，等待新帧" if paused_since is not None else
                        "循迹中" if moving_since is not None else (fault or "等待连续 3 帧双黄边"),
                    ))
                    report_at = now
                    last_report_ticks, last_report_sent = ticks, reported_sent
        except Exception:
            status = "控制异常"
            raise
        finally:
            stop.set()
            end = perf_counter()
            armed.set()
            sender.join()
            if distance is not None and moving_since is not None:
                sleep(0.18)
                distance.check(perf_counter())
            elapsed = max(end - start, PERIOD)
            moving_elapsed = max(end - moving_since, PERIOD) if moving_since is not None else 1
            if send_error is not None:
                status = "速度指令调用异常"
            report(DriveState(ticks / elapsed, sent / moving_elapsed, ticks, missed, sent, status=status))
        if send_error is not None:
            raise RuntimeError(status) from send_error

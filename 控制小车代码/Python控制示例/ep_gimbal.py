"""循迹相机的下视角和云台随车头检查。"""

from math import isfinite
from threading import Condition
from time import monotonic

MAX_GIMBAL_AGE = 0.60
GIMBAL_PITCH_TOLERANCE = 7.0
GIMBAL_YAW_TOLERANCE = 15.0
START_PITCH_TOLERANCE = 3.0
START_YAW_TOLERANCE = 5.0
BODY_HOLD_TOLERANCE = 2.0


def move_camera(gimbal, pitch, yaw=0, timeout=8):
    action = gimbal.moveto(pitch=pitch, yaw=yaw, pitch_speed=30, yaw_speed=45)
    if not action or not action.wait_for_completed(timeout=timeout) or not action.has_succeeded:
        raise RuntimeError("云台未完成对准，请检查云台是否休眠或受阻。")


def move_for_aim(gimbal, aim, pitch, yaw=0, timeout=8):
    if not aim.chassis_relative:
        move_camera(gimbal, pitch, yaw, timeout)
        return

    after = None
    for _ in range(4):
        pose = aim.wait_for_feedback(after=after)
        pitch_error = pitch - pose[3]
        yaw_error = (yaw - pose[2] + 180) % 360 - 180
        if abs(pitch_error) <= 1 and abs(yaw_error) <= 1:
            return
        pitch_step = max(-25.0, min(25.0, pitch_error))
        yaw_step = max(-45.0, min(45.0, yaw_error))
        action = gimbal.move(pitch=pitch_step, yaw=yaw_step, pitch_speed=20, yaw_speed=30)
        if not action or not action.wait_for_completed(timeout=timeout) or not action.has_succeeded:
            raise RuntimeError("云台相对转动未完成。")
        if pitch_step == pitch_error and yaw_step == yaw_error:
            return
        after = aim.clock()
    raise RuntimeError("云台未能在限幅内对准车头。")


def follow_chassis(ep, follow_mode):
    if not ep.set_robot_mode(mode=follow_mode) or ep.get_robot_mode() != follow_mode:
        raise RuntimeError("未确认云台跟随底盘模式，无法开始循迹。")


def align_gimbal(ep, follow_mode, pitch):
    # Some firmware does not accept independent yaw movements in CHASSIS_LEAD.
    move_camera(ep.gimbal, pitch)
    follow_chassis(ep, follow_mode)


class GimbalAim:
    def __init__(self, pitch, clock=monotonic, chassis_relative=False):
        self.pitch = pitch
        self.clock = clock
        self.chassis_relative = chassis_relative
        self.condition = Condition()
        self.latest = None

    def publish(self, angles):
        # moveto uses the NED/power-on reference for pitch and the chassis for yaw.
        chassis_pitch, yaw, pitch, _ = angles
        if isfinite(pitch) and isfinite(yaw):
            with self.condition:
                self.latest = (self.clock(), pitch, yaw, chassis_pitch)
                self.condition.notify_all()

    def describe(self):
        with self.condition:
            sample = self.latest
        if sample is None or self.clock() - sample[0] > MAX_GIMBAL_AGE:
            return "云台角度回传未更新"
        _, pitch, yaw, chassis_pitch = sample
        status = "云台 · 上电参考俯仰 {:+.1f}° · 相对车身偏航 {:+.1f}°".format(pitch, yaw)
        if isfinite(chassis_pitch):
            status += " · 相对车身俯仰 {:+.1f}°".format(chassis_pitch)
        return status

    def has_fresh_feedback(self, now):
        with self.condition:
            sample = self.latest
        return sample is not None and now - sample[0] <= MAX_GIMBAL_AGE

    def _pitch_in_reference(self, sample):
        return sample[3] if self.chassis_relative else sample[1]

    def wait_for_feedback(self, timeout=1.5, after=None):
        def ready():
            return (self.latest is not None and self.clock() - self.latest[0] <= MAX_GIMBAL_AGE
                    and (after is None or self.latest[0] > after)
                    and isfinite(self._pitch_in_reference(self.latest)))

        with self.condition:
            if self.condition.wait_for(ready, timeout):
                return self.latest
        raise RuntimeError("未收到新鲜的云台角度回传。")

    def matches(self, pitch, yaw, now, since):
        with self.condition:
            sample = self.latest
        if sample is None:
            return False
        stamp, _, actual_yaw, _ = sample
        actual_pitch = self._pitch_in_reference(sample)
        return (stamp >= since and now - stamp <= MAX_GIMBAL_AGE
                and abs(actual_pitch - pitch) <= START_PITCH_TOLERANCE
                and abs(actual_yaw - yaw) <= START_YAW_TOLERANCE)

    def wait_until_aligned(self, timeout=2.0):
        def aligned():
            if self.latest is None:
                return False
            stamp, _, yaw, _ = self.latest
            pitch = self._pitch_in_reference(self.latest)
            return (self.clock() - stamp <= MAX_GIMBAL_AGE
                    and abs(pitch - self.pitch) <= START_PITCH_TOLERANCE
                    and abs(yaw) <= START_YAW_TOLERANCE)

        with self.condition:
            if self.condition.wait_for(aligned, timeout):
                return self._pitch_in_reference(self.latest), self.latest[2]
            if self.latest is None or self.clock() - self.latest[0] > MAX_GIMBAL_AGE:
                raise RuntimeError("云台校正超时，未收到新鲜角度回传。")
            pitch, yaw = self._pitch_in_reference(self.latest), self.latest[2]
        raise RuntimeError("云台校正超时，回传俯仰 {:+.1f}°、相对偏航 {:+.1f}°。".format(pitch, yaw))

    def check(self, now):
        with self.condition:
            latest = self.latest
        if latest is None or now - latest[0] > MAX_GIMBAL_AGE:
            return "未收到新鲜的云台角度"
        pitch, yaw = self._pitch_in_reference(latest), latest[2]
        if not isfinite(pitch):
            return "云台俯仰回传无效"
        if abs(pitch - self.pitch) > GIMBAL_PITCH_TOLERANCE or abs(yaw) > GIMBAL_YAW_TOLERANCE:
            reference = "相对车身" if self.chassis_relative else "上电参考"
            return "云台偏离循迹角度（{}俯仰 {:+.1f}°，相对偏航 {:+.1f}°）".format(reference, pitch, yaw)
        return None


def maintain_body_pitch(gimbal, aim, stop, report):
    while not stop.is_set():
        try:
            pose = aim.wait_for_feedback(timeout=0.3)
        except RuntimeError:
            report("云台角度回传过期 · 暂停校正")
            if stop.wait(0.15):
                return
            continue
        if stop.is_set():
            return
        _, _, yaw, body_pitch = pose
        pitch_error = aim.pitch - body_pitch
        if abs(yaw) > START_YAW_TOLERANCE:
            report("云台随车头模式 · 偏航尚未回到 0°")
        elif abs(pitch_error) > BODY_HOLD_TOLERANCE:
            increment = max(-4.0, min(4.0, pitch_error))
            action = gimbal.move(pitch=increment, yaw=0, pitch_speed=18, yaw_speed=25)
            if not action or not action.wait_for_completed(timeout=1.2) or not action.has_succeeded:
                raise RuntimeError("云台俯仰微调未完成。")
            report("正在补偿相对车身俯仰")
        else:
            report("云台已沿车头方向 · 保持俯仰 {:+g}°".format(aim.pitch))
        if stop.wait(0.25):
            return

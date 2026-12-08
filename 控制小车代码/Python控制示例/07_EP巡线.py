"""EP 黄线赛道与彩色单线循迹。默认只观察，通过 --run 控制底盘。"""

import argparse
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
from queue import Empty
from statistics import median
from threading import Lock
from time import monotonic, sleep

import cv2
import numpy as np

from ep_gimbal import GimbalAim, align_gimbal
from track_io import add_connection_arguments, connect_ep
from track_vision import calibrated_yellow_mask, corridor_rows, yellow_corridor

MAX_SAMPLE_AGE = 0.30
MAX_FRAME_AGE = 0.18
LOOKAHEAD_Y = 0.72
CENTER_X = 0.50
STEERING_GAIN = 90.0
MAX_TURN = 40.0
WINDOW = "EP line detection (Q / Esc to exit)"


def line_points(payload):
    """The SDK prepends a line type, followed by normalized (x, y, theta, C)."""
    points = []
    for item in payload or ():
        if not isinstance(item, (tuple, list)):
            continue
        try:
            x, y = float(item[0]), float(item[1])
        except (IndexError, TypeError, ValueError):
            continue
        if 0 <= x <= 1 and 0 <= y <= 1:
            points.append((x, y))
    return tuple(points)


def line_target(points):
    # Use nearby ground points and the median of up to three to reduce jitter.
    ground = [point for point in points if point[1] >= 0.45]
    if not ground:
        return None
    nearest = sorted(ground, key=lambda point: abs(point[1] - LOOKAHEAD_Y))[:3]
    xs = [point[0] for point in nearest]
    # Separated candidate points can indicate a junction or multiple lines.
    if max(xs) - min(xs) > 0.23:
        return None
    return median(xs), median(point[1] for point in nearest)


def steering(target_x, speed, bend=0):
    error = target_x - CENTER_X
    turn = max(-MAX_TURN, min(MAX_TURN, STEERING_GAIN * error))
    if abs(error) < 0.025:
        turn = 0.0
    forward = speed * (1 - min(0.65, max(2 * abs(error), 3 * abs(bend))))
    return forward, turn


@dataclass(frozen=True)
class LineSample:
    stamp: float = 0.0
    points: tuple = ()
    target: tuple = None
    consecutive: int = 0
    bend: float = 0.0


class LineFeed:
    def __init__(self):
        self.lock = Lock()
        self.latest = LineSample()

    def publish(self, payload):
        points = line_points(payload)
        self.update(points, line_target(points), monotonic())

    def update(self, points, target, stamp, bend=0):
        with self.lock:
            previous = self.latest
            consecutive = 0
            if target is not None:
                consecutive = 1
                if stamp - previous.stamp <= MAX_SAMPLE_AGE:
                    consecutive += previous.consecutive
            self.latest = LineSample(stamp, points, target, consecutive, bend)

    def get(self):
        with self.lock:
            return self.latest


def show_frame(frame, sample, fresh, receiving):
    if frame is not None:
        frame = frame.copy()
        height, width = frame.shape[:2]
        center = int(CENTER_X * width)
        cv2.line(frame, (center, height // 2), (center, height - 1), (255, 255, 255), 1)
        if fresh:
            for x, y in sample.points:
                cv2.circle(frame, (int(x * width), int(y * height)), 3, (60, 230, 100), -1)
            if sample.target:
                x, y = sample.target
                cv2.circle(frame, (int(x * width), int(y * height)), 7, (0, 210, 255), 2)
    elif not receiving:
        frame = np.zeros((360, 640, 3), dtype=np.uint8)
        cv2.putText(frame, "Waiting for live camera", (40, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
    if frame is not None:
        cv2.imshow(WINDOW, frame)
    key = cv2.waitKey(1) & 0xff
    return key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1


def follow_loop(camera, chassis, feed, args, aim=None):
    if args.run and aim is None:
        raise RuntimeError("自动循迹需要云台角度回传")
    opened_at = monotonic()
    moving_since = None
    report_at = 0.0
    frame_stamps = deque(maxlen=120)
    last_frame = 0.0
    try:
        while True:
            tick = monotonic()
            try:
                frame = camera.read_video_frame(timeout=0.035, strategy="newest")
            except Empty:
                frame = None

            if frame is not None:
                last_frame = monotonic()
                frame_stamps.append(last_frame)
                if args.color == "yellow":
                    pairs = yellow_corridor(frame, args.near_start, args.calibrated_yellow)
                    if pairs:
                        centers = [((left + right) / 2, row) for left, right, row in pairs]
                        bend = centers[-1][0] - centers[0][0]
                        target = (centers[0][0] + 0.68 * bend, centers[-1][1])
                        points = tuple((x, row) for left, right, row in pairs for x in (left, right))
                        feed.update(points, target, last_frame, bend)
                    else:
                        feed.update((), None, last_frame)

            now = monotonic()
            receiving = now - last_frame <= MAX_FRAME_AGE
            sample = feed.get()
            fresh = now - sample.stamp <= MAX_SAMPLE_AGE
            usable = receiving and fresh and sample.target is not None
            aim_fault = aim.check(now) if aim is not None else None

            if args.run:
                if moving_since is None:
                    if usable and sample.consecutive >= 2 and aim_fault is None:
                        moving_since = now
                        print("已识别到连续线点，开始低速巡线。", flush=True)
                    elif now - opened_at >= 8.0:
                        reason = aim_fault or "未获得稳定线点"
                        print(reason + "，结束试跑。请先用观察任务检查相机角度和两侧边界。")
                        return 1
                if moving_since is not None:
                    if not usable or aim_fault:
                        reason = aim_fault or ("图传没有新帧" if not receiving else "未确认线路或赛道边界")
                        print(reason + "，结束巡线。", flush=True)
                        return 0
                    if now - moving_since >= args.seconds:
                        print("已到设定巡线时长。")
                        return 0
                    speed = min(args.speed, 0.06) if args.color == "yellow" and sample.target[1] >= 0.82 else args.speed
                    forward, turn = steering(sample.target[0], speed, sample.bend)
                    # The EP speed interface is push-only. Positive z turns right.
                    chassis.drive_speed(x=forward, y=0, z=turn, timeout=0.35)
            elif now - opened_at >= args.seconds:
                return 0

            if now >= report_at:
                while frame_stamps and now - frame_stamps[0] > 2:
                    frame_stamps.popleft()
                rate = len(frame_stamps) / max(0.5, min(2, now - opened_at))
                if usable:
                    text = "确认线路 · 目标 x={:.3f}".format(sample.target[0])
                else:
                    text = "等待线路或两侧黄边" if receiving else "等待新画面"
                if aim_fault:
                    text += " · " + aim_fault
                print("代码收帧 {:4.1f} fps · {}".format(rate, text), flush=True)
                report_at = now + 0.5

            if args.preview and show_frame(frame, sample, fresh, receiving):
                return 0
            sleep(max(0.0, 0.05 - (monotonic() - tick)))
    finally:
        if moving_since is not None:
            chassis.drive_speed(x=0, y=0, z=0)
            print("已发送底盘停止指令。", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_connection_arguments(parser)
    parser.add_argument("--color", choices=("yellow", "blue", "green", "red"), default="yellow",
                        help="yellow 读取图传识别双黄边；其他颜色用 SDK 单线识别")
    parser.add_argument("--preview", action="store_true", help="显示相机画面和识别点，按 Q 或 Esc 退出")
    parser.add_argument("--run", action="store_true", help="允许小车低速巡线")
    parser.add_argument("--near-start", action="store_true",
                        help="允许双黄边仅在画面近处可见时低速起步（上限 0.06 m/s）")
    parser.add_argument("--calibrated-yellow", action="store_true",
                        help="使用场地标定的黄色阈值和两侧黄线的连通域去噪")
    parser.add_argument("--align-gimbal", action="store_true", help="观察时也对准云台并开启云台随车，底盘不行驶")
    parser.add_argument("--pitch", type=float, default=-15, help="云台下视俯仰角（-20 至 0°，默认 -15°）")
    parser.add_argument("--speed", type=float, default=0.16, help="直线速度上限 m/s，允许 0.05–0.20")
    parser.add_argument("--seconds", type=float, default=15.0, help="观察或巡线时长，允许 1–60 秒")
    args = parser.parse_args()
    if not 0.05 <= args.speed <= 0.20:
        parser.error("--speed 须在 0.05 至 0.20 m/s 之间")
    if not 1 <= args.seconds <= 60:
        parser.error("--seconds 须在 1 至 60 秒之间")
    if not -20 <= args.pitch <= 0:
        parser.error("--pitch 须在 -20 至 0° 之间")

    from robomaster import robot, vision

    with ExitStack() as cleanup:
        ep = cleanup.enter_context(connect_ep(args))

        aim = None
        if args.run or args.align_gimbal:
            print("正在对准云台，请保持底盘静止……", flush=True)
            align_gimbal(ep, robot.CHASSIS_LEAD, args.pitch)
            print("云台随车头 · 相对偏航 0° · 俯仰设定 {:g}°".format(args.pitch), flush=True)
            aim = GimbalAim(args.pitch)
            if not ep.gimbal.sub_angle(freq=10, callback=aim.publish):
                raise RuntimeError("云台角度订阅失败")
            cleanup.callback(ep.gimbal.unsub_angle)

        print("已连接 · {} · {} 线".format("巡线试跑" if args.run else "只观察识别", args.color), flush=True)
        camera = ep.camera
        cleanup.callback(camera.stop_video_stream)
        if not camera.start_video_stream(display=False, resolution=args.resolution):
            raise RuntimeError("开启 EP 图传失败。")

        feed = LineFeed()
        if args.color != "yellow":
            if not ep.vision.sub_detect_info(name=vision.LINE, color=args.color, callback=feed.publish):
                raise RuntimeError("线识别订阅失败，请检查 EP 视觉模块与连接。")
            cleanup.callback(ep.vision.unsub_detect_info, name=vision.LINE)

        if args.preview:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
            cleanup.callback(cv2.destroyAllWindows)
        return follow_loop(camera, ep.chassis, feed, args, aim)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("已中断，连接已清理。")
        raise SystemExit(130)
    except Exception as error:
        raise SystemExit("巡线程序退出：{}".format(error)) from error

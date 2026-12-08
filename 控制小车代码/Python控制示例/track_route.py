"""①–⑦ 赛道的有向路线及底盘里程计配准。"""

from bisect import bisect_right
from dataclasses import dataclass
from math import atan2, cos, degrees, hypot, isfinite, radians, sin, tan
from threading import Lock
from time import perf_counter
from typing import Optional


# 沿课件路线图的虚线描点，单位为原图像素。交叉口按行驶顺序重复出现。
PATH = (
    (715, 577), (714, 554), (706, 531), (697, 502), (696, 476),
    (702, 441), (709, 403), (711, 374), (706, 341), (695, 313),
    (677, 292), (649, 278), (618, 272), (593, 279), (576, 294),
    (570, 318), (572, 346), (576, 389), (579, 430), (577, 468),
    (575, 503), (569, 539), (555, 569), (529, 588), (494, 595),
    (452, 600), (415, 599), (392, 590), (380, 573), (376, 543),
    (375, 510), (378, 489), (392, 477), (423, 476), (457, 470),
    (476, 448), (487, 413), (492, 383), (495, 364), (495, 335),
    (494, 303), (485, 277), (467, 260), (442, 252), (417, 256),
    (396, 269), (382, 291), (377, 313), (381, 333), (395, 346),
    (417, 359), (443, 365), (472, 366), (496, 366), (518, 366),
    (542, 365), (561, 363), (572, 347), (571, 324), (572, 301),
    (588, 284), (611, 274), (635, 273), (661, 282), (685, 299),
    (700, 321), (709, 349), (711, 378), (708, 411), (701, 446),
    (688, 477), (676, 505), (670, 529), (668, 552), (668, 577),
)
CHECKPOINTS = (0, 18, 38, 43, 49, 55, len(PATH) - 1)
# 右下合流、两次通过中央交叉区、⑥之后转向、右下选终点支路。
DECISIONS = (3, 38, 53, 57, 70)
START_FINISH_PIXELS = 47
POSE_MAX_AGE = 0.25


@dataclass(frozen=True)
class RouteGuidance:
    status: str
    hint: Optional[float] = None
    fault: Optional[str] = None


class RouteFollower:
    def __init__(self, start_finish_spacing):
        self.scale = start_finish_spacing / START_FINISH_PIXELS
        self.lock = Lock()
        self.position = None
        self.attitude = None
        self.origin = None
        self.distance = [0.0]
        for (x1, y1), (x2, y2) in zip(PATH, PATH[1:]):
            self.distance.append(self.distance[-1] + hypot(x2 - x1, y2 - y1))
        self.progress = 0.0
        self.checkpoint = 0

    def publish_position(self, data):
        x, y, _ = data
        if isfinite(x) and isfinite(y):
            with self.lock:
                self.position = perf_counter(), x, y

    def publish_attitude(self, data):
        yaw, _, _ = data
        if isfinite(yaw):
            with self.lock:
                self.attitude = perf_counter(), yaw

    def update(self, frame_stamp):
        with self.lock:
            position, attitude = self.position, self.attitude
        if (position is None or attitude is None
                or max(abs(frame_stamp - position[0]), abs(frame_stamp - attitude[0])) > POSE_MAX_AGE):
            return RouteGuidance("等待底盘定位", fault="底盘位姿回传过期")
        _, x, y = position
        _, yaw = attitude
        if self.origin is None:
            self.origin = x, y, yaw
        origin_x, origin_y, origin_yaw = self.origin
        a = radians(origin_yaw)
        dx, dy = (x - origin_x) / self.scale, (y - origin_y) / self.scale
        point = PATH[0][0] - sin(a) * dx + cos(a) * dy, PATH[0][1] - cos(a) * dx - sin(a) * dy
        return self.locate(point, (yaw - origin_yaw + 180) % 360 - 180)

    def point_at(self, distance):
        index = min(len(PATH) - 2, bisect_right(self.distance, distance) - 1)
        x, y = PATH[index]
        end_x, end_y = PATH[index + 1]
        ratio = (distance - self.distance[index]) / (self.distance[index + 1] - self.distance[index])
        return x + ratio * (end_x - x), y + ratio * (end_y - y)

    def locate(self, point, yaw):
        names = "①②③④⑤⑥⑦"
        stage = "路线 {} → {}".format(names[self.checkpoint], names[min(6, self.checkpoint + 1)])
        end = self.distance[-1]
        low, high = max(0, self.progress - 16), min(end, self.progress + 28)
        start_index = bisect_right(self.distance, low) - 1
        end_index = min(len(PATH) - 2, bisect_right(self.distance, high) - 1)
        x, y = point
        candidates = []
        for i in range(start_index, end_index + 1):
            ax, ay = PATH[i]
            bx, by = PATH[i + 1]
            length = self.distance[i + 1] - self.distance[i]
            along = self.distance[i] + ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / length
            along = min(high, self.distance[i + 1], max(low, self.distance[i], along))
            px, py = self.point_at(along)
            candidates.append((hypot(px - x, py - y), along))
        deviation, along = min(candidates)
        if deviation > 15:
            return RouteGuidance(stage, fault="当前位置偏离地图路线")
        self.progress = max(self.progress, along)
        if hypot(x - PATH[-1][0], y - PATH[-1][1]) <= 9 and self.progress >= end - 9:
            return RouteGuidance("路线完成 ⑦", fault="到达 ⑦ 终点")
        upcoming = CHECKPOINTS[self.checkpoint + 1]
        if self.checkpoint < 5 and self.progress >= self.distance[upcoming] - 8:
            if hypot(x - PATH[upcoming][0], y - PATH[upcoming][1]) <= 15:
                self.checkpoint += 1
            elif self.progress > self.distance[upcoming] + 15:
                return RouteGuidance(stage, fault="未确认经过指定检查点")

        tx, ty = self.point_at(min(end, self.progress + 26))
        bearing = (degrees(atan2(tx - x, y - ty)) - yaw + 180) % 360 - 180
        if abs(bearing) > 75:
            return RouteGuidance(stage, fault="车头方向与地图路线不一致")
        if any(abs(self.distance[i] - self.progress) <= 34 for i in DECISIONS):
            hint = max(0.14, min(0.86, 0.5 + 0.50 * tan(radians(bearing))))
            return RouteGuidance(stage + " · 路口选向", hint=hint)
        return RouteGuidance(stage)

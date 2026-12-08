"""黄线赛道识别和供显示使用的各阶段图像。"""

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np
from track_route import RouteGuidance


NEAR_ROWS = (0.93, 0.88, 0.82)
FORWARD_ROWS = NEAR_ROWS + (0.76, 0.70, 0.64, 0.58, 0.52)
REFLECTION_NEAR_ROWS = (0.95, 0.93, 0.90, 0.88, 0.86, 0.84)
REFLECTION_ROWS = REFLECTION_NEAR_ROWS + (0.81, 0.77, 0.73, 0.69, 0.65, 0.61, 0.57, 0.53)
MAX_REFLECTION_GAP = 0.145


@dataclass(frozen=True)
class Lane:
    received_at: float
    pairs: tuple = ()
    near_only: bool = False
    route_fault: Optional[str] = None

    @property
    def centerline(self):
        return tuple(((left + right) / 2, y) for left, right, y in self.pairs)

    @property
    def target(self):
        points = self.centerline
        if not points:
            return None
        near, far = points[0], points[-1]
        aim_y = near[1] + 0.68 * (far[1] - near[1])
        for (x1, y1), (x2, y2) in zip(points, points[1:]):
            if y2 <= aim_y <= y1:
                return x1 + (x2 - x1) * (y1 - aim_y) / (y1 - y2), aim_y
        return far


@dataclass(frozen=True)
class TrackFrame:
    image: np.ndarray
    equalized: np.ndarray
    hsv_mask: np.ndarray
    filtered_mask: np.ndarray
    connected_mask: np.ndarray
    lane: Lane
    guidance: Optional[RouteGuidance] = None


def resize_frame(frame):
    height, width = frame.shape[:2]
    if width > 480:
        return cv2.resize(frame, (480, max(1, round(height * 480 / width))), interpolation=cv2.INTER_AREA)
    return frame


def track_frame(frame, received_at, guidance=None):
    image = resize_frame(frame)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    adjusted = equalize_value(hsv)
    raw = cv2.inRange(hsv, (18, 100, 115), (40, 255, 255))
    strict = cv2.bitwise_or(raw, cv2.inRange(adjusted, (16, 100, 95), (42, 255, 255)))
    strong = cv2.bitwise_or(strict, cv2.inRange(adjusted, (32, 64, 130), (78, 255, 255)))
    weak = cv2.bitwise_or(strong, cv2.inRange(adjusted, (32, 45, 130), (78, 255, 255)))
    filtered = cv2.medianBlur(weak, 3)

    anchors = corridor_rows(hsv, raw, NEAR_ROWS) or corridor_rows(hsv, strict, NEAR_ROWS)
    selected = anchored_regions(strong, filtered, anchors)
    hint = guidance.hint if guidance else None
    pairs = corridor_rows(hsv, selected, FORWARD_ROWS, allow_edge_branches=True, hint=hint)
    recovered = False
    if not pairs or pairs[-1][2] > 0.76:
        replacement, reflected_pairs = recover_reflection(hsv, strict, strong, filtered, hint)
        if reflected_pairs and (not pairs or reflected_pairs[-1][2] < pairs[-1][2]):
            selected, pairs = replacement, reflected_pairs
            recovered = True

    fault = guidance.fault if guidance else None
    if hint is not None and pairs:
        far_left, far_right, far_y = pairs[-1]
        if recovered or far_y > 0.76 or abs((far_left + far_right) / 2 - hint) > 0.19:
            fault = fault or "滤波画面尚未确认地图指定的出口"
    return TrackFrame(
        image, cv2.cvtColor(adjusted, cv2.COLOR_HSV2BGR), weak, filtered, selected,
        Lane(received_at, tuple(pairs), bool(pairs and (recovered or pairs[-1][2] > 0.76)), fault), guidance,
    )


def recover_reflection(hsv, strict, strong, filtered, hint):
    # Start with observed edges near the car. Overexposed pixels on their own get no vote.
    lower_saturation = cv2.inRange(hsv, (18, 75, 85), (48, 255, 255))
    candidates = cv2.bitwise_or(strict, lower_saturation)
    anchors = corridor_rows(hsv, candidates, REFLECTION_NEAR_ROWS, max_gap=0.075)
    if not anchors or anchors[0][2] < 0.90 or anchors[0][2] - anchors[-1][2] < 0.059:
        return None, []

    additional = cv2.bitwise_and(lower_saturation, cv2.medianBlur(lower_saturation, 3))
    mask = cv2.bitwise_or(filtered, additional)
    near = anchored_regions(cv2.bitwise_or(strong, lower_saturation), mask, anchors)
    extended = corridor_rows(hsv, mask, REFLECTION_ROWS, allow_edge_branches=True,
                             hint=hint, max_gap=MAX_REFLECTION_GAP)
    farther_anchors = [pair for pair in extended if pair[2] < anchors[-1][2]]
    if len(farther_anchors) >= 2:
        # A farther component must receive repeated votes from the same corridor scan.
        far = anchored_regions(strong, mask, farther_anchors)
        far[round(0.81 * (mask.shape[0] - 1)):] = 0
        near = cv2.bitwise_or(near, far)
    pairs = corridor_rows(hsv, near, REFLECTION_ROWS, allow_edge_branches=True,
                          hint=hint, max_gap=MAX_REFLECTION_GAP)
    return near, pairs


def yellow_corridor(frame, near_start=False, calibrated=False):
    """Find a continuous gray corridor between adjacent yellow boundaries."""
    frame = resize_frame(frame)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, (18, 100, 115), (40, 255, 255))
    normal_rows = (0.82, 0.71, 0.60, 0.49)
    if calibrated:
        anchors = corridor_rows(hsv, yellow, NEAR_ROWS) or corridor_rows(hsv, yellow, normal_rows)
        if not anchors:
            return []
        yellow = calibrated_yellow_mask(hsv, anchors)
    pairs = corridor_rows(hsv, yellow, normal_rows)
    return pairs or (corridor_rows(hsv, yellow, NEAR_ROWS) if near_start else [])


def equalize_value(hsv):
    adjusted = hsv.copy()
    adjusted[:, :, 2] = cv2.equalizeHist(adjusted[:, :, 2])
    return adjusted


def calibrated_yellow_mask(hsv, anchors):
    """Keep only the regions connected to the two stricter lane boundaries."""
    adjusted = equalize_value(hsv)
    strong = cv2.inRange(adjusted, (32, 64, 130), (78, 255, 255))
    weak = cv2.inRange(adjusted, (32, 45, 130), (78, 255, 255))
    return anchored_regions(strong, weak, anchors)


def anchored_regions(strong, weak, anchors):
    if not anchors:
        return np.zeros_like(weak)
    weak = weak.copy()
    height, width = weak.shape
    weak[:height // 2] = 0
    closed = cv2.morphologyEx(weak, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    closed[:height // 2] = 0
    _, labels, stats, _ = cv2.connectedComponentsWithStats(closed, connectivity=8)
    support = np.bincount(labels[strong != 0], minlength=len(stats))
    eligible = (support >= 8) & (stats[:, cv2.CC_STAT_HEIGHT] >= 5)
    eligible[0] = False
    sides = []
    for side in (0, 1):
        votes = {}
        for pair in anchors:
            x, y = round(pair[side] * width), round(pair[2] * (height - 1))
            label = labels[y, x]
            if eligible[label]:
                votes[label] = votes.get(label, 0) + 1
        if not votes or max(votes.values()) < 2:
            return np.zeros_like(weak)
        sides.append(max(votes, key=votes.get))
    return np.isin(labels, sides).astype(np.uint8) * 255


def corridor_rows(hsv, yellow, rows, allow_edge_branches=False, hint=None, *, max_gap=0):
    height, width = yellow.shape
    pairs = []
    previous_center = width / 2
    previous_width = None
    previous_edges = None
    for row in rows:
        if max_gap and pairs and pairs[-1][2] - row >= max_gap:
            break
        y = round(row * (height - 1))
        band = yellow[max(0, y - 2):y + 3]
        occupied = (np.count_nonzero(band, axis=0) >= 3).astype(np.int8)
        edges = np.flatnonzero(np.diff(np.pad(occupied, (1, 1))))
        markers = [(left + right) // 2 for left, right in zip(edges[::2], edges[1::2])
                   if 2 <= right - left <= 0.14 * width]
        candidates = []
        if allow_edge_branches:
            boundary_pairs = (
                (left, right) for i, left in enumerate(markers) for j, right in enumerate(markers[i + 1:], i + 1)
                if all(min(x - left, right - x) <= 0.24 * (right - left) for x in markers[i + 1:j])
            )
        else:
            boundary_pairs = zip(markers, markers[1:])
        for left, right in boundary_pairs:
            span = right - left
            if not 0.14 * width <= span <= 0.94 * width:
                continue
            center = (left + right) / 2
            if previous_width is None:
                margin = 0.12 * span
                if not left + margin < width / 2 < right - margin:
                    continue
            elif not (0.52 * previous_width <= span <= 1.36 * previous_width
                      and abs(center - previous_center) <= 0.22 * width):
                continue
            if max_gap and len(pairs) >= 2 and pairs[-1][2] - row > 0.05:
                older, latest = pairs[-2:]
                scale = (latest[2] - row) / (older[2] - latest[2])
                expected = tuple(latest[i] + (latest[i] - older[i]) * scale for i in (0, 1))
                if max(abs(left / width - expected[0]), abs(right / width - expected[1])) > 0.075:
                    continue
            interior = hsv[y, left + span // 5:right - span // 5]
            gray = (interior[:, 1] <= 85) & (interior[:, 2] >= 65)
            if np.mean(gray) >= 0.72:
                cost = abs(center - previous_center)
                if allow_edge_branches and previous_edges is not None:
                    previous_left, previous_right = previous_edges
                    cost += abs(left - previous_left) + abs(right - previous_right)
                if hint is not None and row < 0.88:
                    weight = min(1.0, (0.88 - row) / 0.20)
                    cost += 1.5 * weight * abs(center - hint * width)
                candidates.append((cost, left, right))
        if not candidates:
            if max_gap and (pairs or row == rows[0]):
                continue
            break
        _, left, right = min(candidates)
        pairs.append((left / width, right / width, row))
        previous_center, previous_width = (left + right) / 2, right - left
        previous_edges = left, right
    return pairs if len(pairs) >= 3 else []

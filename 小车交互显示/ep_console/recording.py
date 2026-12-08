"""Encode camera frames in receipt order on a real-time MP4 timeline."""
from datetime import datetime
from pathlib import Path
import queue
import time
from uuid import uuid4


FPS = 30
GAP_LIMIT = 2


def record_video(output, samples, stop, report):
    import cv2

    deadline = time.monotonic() + 3
    while True:
        try:
            first_stamp, frame = samples.get(timeout=0.1)
            break
        except queue.Empty:
            if stop.is_set() and samples.empty():
                return None
            if time.monotonic() >= deadline:
                raise RuntimeError("未收到新画面，请检查图传后重试")

    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    name = datetime.now().strftime("EP_%Y%m%d_%H%M%S_") + uuid4().hex[:8]
    path = output / (name + ".mp4")
    partial = output / (name + ".part.mp4")
    height, width = frame.shape[:2]
    writer = cv2.VideoWriter(str(partial), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (width, height))
    frames = 0
    stale = False
    received = 1
    longest_gap = 0
    last_stamp = first_stamp
    slot = 0
    next_report = 1

    def quality():
        duration = last_stamp - first_stamp
        rate = "{:.1f} fps".format((received - 1) / duration) if duration > 0 else "统计中"
        return "收帧 {} · 最大间隔 {:.0f} ms".format(rate, longest_gap * 1000)

    try:
        if not writer.isOpened():
            raise RuntimeError("无法创建 MP4 文件，请检查输出目录和编码器")
        report("录制中 · 0:00")
        while True:
            try:
                stamp, new_frame = samples.get(timeout=0.1)
            except queue.Empty:
                if stop.is_set():
                    if samples.empty():
                        break
                    continue
                if time.monotonic() - last_stamp >= GAP_LIMIT:
                    stale = True
                    break
                continue
            gap = stamp - last_stamp
            longest_gap = max(longest_gap, gap)
            if gap >= GAP_LIMIT:
                stale = True
                break
            if new_frame.shape[:2] != (height, width):
                raise RuntimeError("录制期间视频分辨率发生变化")
            received += 1
            last_stamp = stamp
            next_slot = int((stamp - first_stamp) * FPS + 0.5)
            # Each slot uses the last frame received for it. Fill holes between
            # frames to preserve playback time across short reception gaps.
            for _ in range(slot, next_slot):
                writer.write(frame)
                frames += 1
            frame, slot = new_frame, next_slot
            elapsed = int(stamp - first_stamp)
            if elapsed >= next_report:
                report("录制中 · {}:{:02d} · {}".format(*divmod(elapsed, 60), quality()))
                next_report = elapsed + 1
        writer.write(frame)
        frames += 1
    finally:
        writer.release()
        if not frames:
            partial.unlink(missing_ok=True)

    if not frames:
        return None
    # Finalize only a file OpenCV can decode. Keep a partial after I/O errors.
    capture = cv2.VideoCapture(str(partial))
    try:
        valid, _ = capture.read()
    finally:
        capture.release()
    if not valid:
        raise RuntimeError("录像无法读取，部分文件保存在 " + str(partial))
    partial.replace(path)
    return path, stale, quality()

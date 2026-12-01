"""Write the preview's latest camera frame at a regular playback cadence."""
from datetime import datetime
from pathlib import Path
import time
from uuid import uuid4


FPS = 15


def record_video(output, get_frame, stop, report):
    import cv2

    started = time.monotonic()
    while not stop.is_set():
        frame, stamp = get_frame()
        if frame is not None and stamp >= started:
            break
        if time.monotonic() - started >= 3:
            raise RuntimeError("未收到新画面，请检查图传后重试")
        stop.wait(0.03)
    else:
        return None

    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    name = datetime.now().strftime("EP_%Y%m%d_%H%M%S_") + uuid4().hex[:8]
    path = output / (name + ".mp4")
    partial = output / (name + ".part.mp4")
    height, width = frame.shape[:2]
    writer = cv2.VideoWriter(str(partial), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (width, height))
    frames = 0
    stale = False
    try:
        if not writer.isOpened():
            raise RuntimeError("无法创建 MP4 文件，请检查输出目录和编码器")
        next_frame = time.monotonic()
        # The camera delivers at a variable cadence. Sampling its latest frame
        # keeps recording independent from SDK reads and from the Tk preview.
        while not stop.is_set():
            frame, stamp = get_frame()
            now = time.monotonic()
            if frame is None or now - stamp > 2:
                stale = True
                break
            if frame.shape[:2] != (height, width):
                raise RuntimeError("录制期间视频分辨率发生变化")
            writer.write(frame)
            frames += 1
            if frames == 1:
                report("录制中 · 0:00")
            elif frames % FPS == 0:
                elapsed = frames // FPS
                report("录制中 · {}:{:02d}".format(*divmod(elapsed, 60)))
            if now - next_frame > 1 / FPS:
                next_frame = now
            next_frame += 1 / FPS
            stop.wait(max(0, next_frame - time.monotonic()))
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
    return path, stale

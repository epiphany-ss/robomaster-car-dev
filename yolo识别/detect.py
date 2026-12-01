"""CLI: images, video files, streams, or a selected USB webcam."""
import argparse
from pathlib import Path
import sys

from detector import ROOT, load_model, predict, read_image, save_result, select_device


def main():
    parser = argparse.ArgumentParser(description="YOLOv8 本地目标检测")
    parser.add_argument("--source", default=str(ROOT / "samples/bus.jpg"))
    parser.add_argument("--model", default=str(ROOT / "models/yolov8n.pt"))
    parser.add_argument("--device", default="auto", choices=("auto", "cpu", "0"))
    parser.add_argument("--conf", type=float, default=0.35)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--max-frames", type=int, default=0, help="视频最多处理多少帧，0 为不限")
    args = parser.parse_args()
    import cv2
    device = select_device(args.device)
    model = load_model(args.model)
    image_suffixes = (".jpg", ".jpeg", ".png", ".bmp", ".webp", ".tif", ".tiff")
    if Path(args.source).suffix.lower() in image_suffixes:
        annotated, records, elapsed = predict(model, read_image(args.source), args.conf, device, args.imgsz)
        folder = save_result(annotated, records, args.source, elapsed)
        print("设备：{}；检测目标：{}；处理时间：{:.1f} ms".format(device, len(records), elapsed))
        print("结果：" + str(folder))
        if args.show:
            cv2.imshow("YOLOv8 detection - press any key to close", annotated)
            cv2.waitKey(0)
            cv2.destroyAllWindows()
        return
    source = int(args.source) if args.source.isdigit() else args.source
    capture = cv2.VideoCapture(source, cv2.CAP_DSHOW) if isinstance(source, int) else cv2.VideoCapture(source)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError("无法打开视频源：" + args.source)
    count = 0
    last = None
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            annotated, records, elapsed = predict(model, frame, args.conf, device, args.imgsz)
            count += 1
            last = annotated, records, elapsed
            if args.show:
                cv2.imshow("YOLOv8 - Q / Esc to stop", annotated)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
            if args.max_frames and count >= args.max_frames:
                break
    finally:
        capture.release()
        cv2.destroyAllWindows()
    if last is None:
        raise RuntimeError("视频源没有可解码的画面")
    folder = save_result(last[0], last[1], args.source, last[2])
    print("已处理 {} 帧；最后一帧结果：{}".format(count, folder))


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print("识别失败：" + str(error), file=sys.stderr)
        raise SystemExit(1)

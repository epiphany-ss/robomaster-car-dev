"""Local YOLOv8 inference shared by the GUI, CLI and environment verifier."""
import json
import os
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parent
MODELS = ROOT / "models"
OUTPUTS = ROOT / "outputs"
for key, folder in (("YOLO_CONFIG_DIR", ROOT / "config"),
                    ("MPLCONFIGDIR", ROOT / "config/matplotlib"),
                    ("TORCH_HOME", ROOT / "config/torch"),
                    ("CUDA_CACHE_PATH", ROOT / "config/cuda-cache")):
    folder.mkdir(parents=True, exist_ok=True)
    os.environ[key] = str(folder)
os.environ["YOLO_AUTOINSTALL"] = "false"
os.environ["YOLO_OFFLINE"] = "true"


def load_model(weights=None):
    from ultralytics import YOLO, settings
    weights = Path(weights) if weights else MODELS / "yolov8n.pt"
    if not weights.is_file():
        raise FileNotFoundError("未找到模型：" + str(weights))
    configuration = {"weights_dir": str(MODELS), "runs_dir": str(OUTPUTS),
                     "datasets_dir": str(ROOT / "datasets")}
    if "sync" in settings:
        configuration["sync"] = False
    settings.update(configuration)
    return YOLO(str(weights), task="detect")


def select_device(requested="auto"):
    import torch
    if requested == "auto":
        return "0" if torch.cuda.is_available() else "cpu"
    if requested not in ("cpu", "0", "cuda:0"):
        raise ValueError("设备只能是 auto、cpu 或 0")
    if requested != "cpu" and not torch.cuda.is_available():
        raise RuntimeError("GPU 不可用，可选择 CPU 并运行环境检查")
    return "0" if requested == "cuda:0" else requested


def read_image(path):
    import cv2
    import numpy as np
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(str(path))
    image = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("无法读取图片：" + str(path))
    return image


def write_image(path, frame):
    import cv2
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    ok, encoded = cv2.imencode(path.suffix, frame)
    if not ok:
        raise RuntimeError("图像编码失败")
    encoded.tofile(str(path))


def predict(model, frame, confidence=0.35, device="auto", imgsz=640):
    confidence = float(confidence)
    if not 0 < confidence <= 1:
        raise ValueError("置信度须在 0 到 1 之间")
    device = select_device(device)
    before = time.perf_counter()
    result = model.predict(source=frame, conf=confidence, imgsz=int(imgsz), device=device,
                           verbose=False, save=False)[0]
    records = []
    if result.boxes is not None:
        for box in result.boxes:
            index = int(box.cls[0].item())
            records.append({"class_id": index, "class_name": model.names[index],
                            "confidence": round(float(box.conf[0].item()), 5),
                            "xyxy": [round(float(value), 2) for value in box.xyxy[0].tolist()]})
    return result.plot(), records, (time.perf_counter() - before) * 1000


def save_result(frame, records, source="", elapsed_ms=None):
    folder = OUTPUTS / (time.strftime("%Y%m%d_%H%M%S") + "_{}".format(time.time_ns() % 1000000))
    folder.mkdir(parents=True, exist_ok=False)
    write_image(folder / "result.jpg", frame)
    payload = {"source": str(source), "model": "YOLOv8", "elapsed_ms": elapsed_ms, "detections": records}
    (folder / "detections.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return folder

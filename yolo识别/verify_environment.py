"""Verify actual CPU/GPU inference on a bundled image, never open a camera."""
import hashlib
from importlib import metadata
import json
from pathlib import Path
import platform
import sys
import time

from detector import ROOT, load_model, predict, read_image, save_result


def main():
    import cv2
    import numpy as np
    import torch
    import torchvision
    import tkinter
    report = {
        "checked_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "python": platform.python_version(),
        "executable": sys.executable,
        "python_base": sys.base_prefix,
        "torch": torch.__version__,
        "torchvision": torchvision.__version__,
        "ultralytics": metadata.version("ultralytics"),
        "opencv": cv2.__version__,
        "numpy": np.__version__,
        "cuda_runtime": torch.version.cuda,
        "cuda_available": torch.cuda.is_available(),
        "gpu": None,
        "real_robot_connected": False,
        "camera_opened": False,
        "checks": {},
    }
    devices = ["cpu"]
    if report["cuda_available"]:
        report["gpu"] = torch.cuda.get_device_name(0)
        report["gpu_compute_capability"] = list(torch.cuda.get_device_capability(0))
        report["torch_cuda_architectures"] = torch.cuda.get_arch_list()
        a = torch.arange(16, dtype=torch.float32, device="cuda").reshape(4, 4)
        torch.cuda.synchronize()
        product = (a @ a.T).cpu()
        assert torch.isfinite(product).all()
        devices.append("0")
        report["checks"]["cuda_matrix_operation"] = "PASS"
    model = load_model()
    image_path = ROOT / "samples/bus.jpg"
    report["sample_sha256"] = hashlib.sha256(image_path.read_bytes()).hexdigest()
    report["model_sha256"] = hashlib.sha256((ROOT / "models/yolov8n.pt").read_bytes()).hexdigest()
    for device in devices:
        annotated, records, elapsed = predict(model, read_image(image_path), 0.35, device)
        cold_start = elapsed
        if device != "cpu":
            # Separate one-time CUDA initialization from steady frame latency.
            annotated, records, elapsed = predict(model, read_image(image_path), 0.35, device)
        assert any(row["class_name"] == "bus" for row in records), "Bundled bus not detected"
        assert annotated.shape[:2] == read_image(image_path).shape[:2]
        folder = save_result(annotated, records, image_path, elapsed)
        report["checks"]["inference_" + device] = {"result": "PASS", "detections": len(records), "classes": sorted({row["class_name"] for row in records}), "cold_start_ms": round(cold_start, 2), "elapsed_ms": round(elapsed, 2), "output": str(folder)}
    report["model_task"] = model.task
    report["model_classes"] = len(model.names)
    (ROOT / "models/classes.json").write_text(json.dumps(model.names, ensure_ascii=False, indent=2), encoding="utf-8")
    report["result"] = "PASS"
    target = ROOT / "logs/environment-check.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["cuda_available"]:
        print("CPU inference passed; GPU unavailable on this machine.")


if __name__ == "__main__":
    main()

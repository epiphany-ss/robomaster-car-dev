# YOLOv8 目标识别

这是独立的电脑端目标检测环境。Python 运行时、虚拟环境、模型、配置、识别脚本和结果都在本目录，不改动相邻的小车 SDK 环境。

## 使用

- `启动YOLO识别.cmd`：打开图片、视频、摄像头识别界面。窗口打开不会自动使用摄像头。
- `示例图片识别.cmd`：识别自带的公交车图片，保存带框图像和检测 JSON。
- `验证YOLO环境.cmd`：检查依赖并实际进行 CPU/GPU 推理，报告保存为 `logs/environment-check.json`。
- `打开环境终端.cmd`：进入本目录的 YOLO 环境。

选择输入文件，或选择“摄像头”并填写设备编号，然后点击“开始识别”。设备 `auto` 优先使用 CUDA，`0` 指第一块 NVIDIA 显卡，`cpu` 强制使用 CPU。“停止”或 Esc 停止后续帧处理。

控制台截图也可以作为输入，文件选择器默认打开相邻的 `小车交互显示/运行输出`。**当前没有自动接入 EP 实时图传，不会根据检测结果驱动小车。** 小车控制台原有的视觉功能使用 DJI 原生接口，与 YOLOv8 是不同实现。

## 目录与环境

| 位置 | 内容 |
| --- | --- |
| `Python310/` | 从本机既有 Python 3.10.1 复制的独立运行时；保留 Python 许可证，未复制原第三方包 |
| `.venv/` | 本目录专用虚拟环境和全部 YOLO 依赖 |
| `models/yolov8n.pt` | 官方 YOLOv8n 目标检测权重 |
| `samples/bus.jpg` | 官方公交车样例 |
| `detector.py` | 模型加载、Unicode 路径图片读写、推理与保存 |
| `detect.py` | 图片、视频、摄像头/视频流的命令行入口 |
| `yolo_app.py` | 本地交互识别窗口 |
| `verify_environment.py` | 实际推理检查，不打开摄像头、不连接小车 |
| `config/` | Ultralytics、Matplotlib、Torch 配置与缓存 |
| `outputs/` | 带框图像和检测 JSON |
| `logs/` | 安装日志和实际环境检查报告 |
| `pip-cache/` | 下载缓存与已校验的 CUDA 安装轮子 |
| `requirements.txt` | 主要依赖版本 |
| `requirements-lock.txt` | 安装成功后的完整版本快照 |
| `配置或修复环境.ps1` | 重建入口，优先使用本地 CUDA 安装文件 |

主要版本为 Ultralytics 8.4.220、PyTorch 2.10.0 + CUDA 12.8、torchvision 0.25.0 + CUDA 12.8。使用的模型明确为 **YOLOv8n**。CUDA 运行库随 PyTorch 轮子提供，无需额外安装完整 CUDA Toolkit。

默认权重检测 COCO 的 80 类常见目标，例如人、车、公交车、瓶子。特定装甲板、自制标志等自定义类别需要相应训练数据和训练后的权重，不能假定通用模型能够识别。

## 命令行

在本文件夹打开 PowerShell：

```powershell
# 默认示例，自动选择设备
& '.\.venv\Scripts\python.exe' -X utf8 '.\detect.py'
# 自己的图片，使用 GPU
& '.\.venv\Scripts\python.exe' -X utf8 '.\detect.py' --source 'C:\图片\测试.jpg' --device 0 --conf 0.35
# 视频；Q / Esc 结束
& '.\.venv\Scripts\python.exe' -X utf8 '.\detect.py' --source 'C:\视频\测试.mp4' --show
# 摄像头 0，执行后才打开
& '.\.venv\Scripts\python.exe' -X utf8 '.\detect.py' --source 0 --show
# 自定义目标检测权重
& '.\.venv\Scripts\python.exe' -X utf8 '.\detect.py' --model '.\models\best.pt' --source '.\samples\bus.jpg'
```

图片输出带框图像和 JSON，包含类别编号、名称、置信度和像素框 `xyxy`。视频逐帧处理，结束后只保存最后一帧及 JSON，不自动保存完整录像。界面的“保存当前结果”使用相同格式。

## 重建与验证

目录移动、重命名或复制到其他机器后，运行 `配置或修复环境.ps1` 更新虚拟环境路径；目标机器仍需 Windows x64 和兼容的显卡驱动。脚本只处理本目录环境，不修改系统 PATH、驱动或系统代理。保留 `pip-cache` 可复用 CUDA 安装文件。

`tools/download_torch.py` 可分段重下固定版本官方 CUDA 轮子，并检查完整 SHA256。正常识别只加载本地权重；权重不存在时直接报错。

实际验证结果见 `logs/environment-check.json`。样例推理只验证模型和本机软件环境，未验证用户摄像头、EP 图传或自定义目标的效果。

本机 CPU、RTX 5070 GPU、中文路径视频与识别界面均已通过验证，摘要见 [验证结果](验证结果.md)。首次 GPU 初始化约 10 秒，后续帧会明显更快。

官方来源：[YOLOv8 说明](https://docs.ultralytics.com/models/yolov8/)、[YOLOv8n 权重](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt)、[公交车样例](https://github.com/ultralytics/ultralytics/blob/main/ultralytics/assets/bus.jpg)、[PyTorch 版本组合](https://pytorch.org/get-started/previous-versions/#v2100)、[Ultralytics 许可](https://github.com/ultralytics/ultralytics/blob/main/LICENSE)。

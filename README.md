# RoboMaster 小车开发记录

保存 RoboMaster EP 小车的调试代码、环境信息和开发历程。

## 项目目录

- `小车交互显示/`：综合控制台页面、控制逻辑、配网、离线演示、测试和使用说明。
- `yolo识别/`：独立 YOLOv8 环境、GPU 依赖、预训练模型与图片/视频/摄像头识别入口。
- `控制小车代码/`：原配网、连接检查和简易运动控制；`04_ep_console.py` 仅为新目录的兼容入口。
- `RoboMaster Python SDK/`：原有小车 SDK 环境。
- `RoboMaster-SDK-master/`：官方参考源码和完整示例。

YOLO 使用方式见 [yolo识别/README.md](yolo识别/README.md)。

## 当前功能

新增综合控制台：双击项目根目录的 `启动EP综合控制台.cmd`，可连接小车并集中操作底盘、云台、相机、视觉、灯光、发射器、舵机和传感器，同时观察电量与实时数据。没有小车时可用 `预览EP控制台（离线）.cmd` 查看模拟界面。

保留功能的示例和 SDK 接口已核对齐全，实车表现仍待联调。页面、操作方式、模块条件及软件验证详见 [综合控制台使用说明](小车交互显示/使用说明.md)。

| 文件 | 用途 |
| --- | --- |
| `控制小车代码/01_sta_pair.py` | 交互输入 Wi-Fi 信息，生成临时二维码并等待小车加入网络 |
| `控制小车代码/02_sta_check.py` | 通过 STA 模式连接小车，读取固件版本，不发送运动指令 |
| `控制小车代码/03_ep_control.py` | Tkinter 控制窗口，支持 STA/AP 连接、按住方向按钮运动和松开停止 |
| `小车交互显示/04_ep_console.py` | 综合控制台入口；`--demo` 为离线演示 |
| `小车交互显示/ep_console/` | 界面、SDK 后台调度、媒体、实时订阅、核验与配网 |
| `小车交互显示/tests/test_console.py` | 无硬件自动化测试 |
| `控制小车代码/*.cmd` | 本机 Windows 双击启动入口 |
| `requirements.txt` | 当前本机环境的 Python 包版本快照 |
| `docs/开发历程.md` | 已知的开发进度、证据和待办 |
| `docs/调试记录模板.md` | 每次实车调试可复制使用的记录模板 |

## 本机运行

现有环境为 Windows、64 位 Python 3.8.8、RoboMaster SDK 0.1.1.68。
本机通过 `D:\RoboMaster` 兼容路径访问 SDK 环境，双击三个 `.cmd` 文件即可启动对应程序。

新增综合控制台的启动器通过项目内的相对位置定位环境，不依赖 `D:\RoboMaster`。原有三个程序和启动器保留。

也可以在仓库根目录用 PowerShell 执行：

```powershell
# 1. 首次配网或更换网络时使用
& 'D:\RoboMaster\venv\Scripts\python.exe' -X utf8 '.\控制小车代码\01_sta_pair.py'

# 2. 检查连接并读取固件版本
& 'D:\RoboMaster\venv\Scripts\python.exe' -X utf8 '.\控制小车代码\02_sta_check.py'

# 3. 打开运动控制窗口，手动连接后操作
& 'D:\RoboMaster\venv\Scripts\python.exe' -X utf8 '.\控制小车代码\03_ep_control.py'
```

STA 模式下，电脑和小车需要接入同一网络。连接测试支持 `--local-ip` 指定电脑所用网卡的 IPv4，支持 `--sn` 选择小车。
窗口打开时不会自动连接小车；运动前请确认周围空旷，并准备使用停止按钮或空格键停止。

## 换电脑时

本仓库不包含 Python 解释器、虚拟环境、安装包和下载的完整第三方 SDK。
按 [RoboMaster 开发文档](https://robomaster-dev.readthedocs.io/zh-cn/latest/python_sdk/installs.html) 安装兼容环境，参考 `requirements.txt` 对齐依赖。
依赖清单来自当前机器，尚未在全新环境中验证安装。

当前 `.cmd` 启动器、配网临时目录以及运动控制日志目录使用 `D:\RoboMaster` 路径；换电脑时需按实际目录调整。
代码保留当前调试版本，后续可将这些路径改成配置项。

## 记录方式

每次调试后，复制调试模板记录目标、操作、现象、结论及对应提交。确认有效的结论再补入开发历程。
提交示例：`git add .`，然后 `git commit -m "记录：STA 连接调试结果"`，最后 `git push`。
本机已成功使用现有 Git 凭据推送，`main` 分支已关联远端 `origin/main`。
换电脑后需配置 Git 的 GitHub 身份验证；网页已登录不等于命令行已登录。

公开提交前不放入 Wi-Fi 密码、配网二维码、令牌、设备序列号和含私人信息的原始日志。
当前没有为自有代码选择开源许可证。

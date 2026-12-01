# 手机热点下用电脑代码控制 EP

## 已观察到的连接（2026-12-01）

- 电脑已连接手机热点 `epiphany`，使用 2.4 GHz Wi-Fi。
- 当前电脑 WLAN 地址为 `192.168.81.23`。
- 控制台进程已通过该网卡与 `192.168.81.37` 通信。
- 用户提供的控制台截图显示：已连接 STA，固件版本 `01.01.1150`。

因此已经具备通过电脑 SDK 操作小车的通信基础，无需再走一次配网。IP 是当前网络分配的地址，重连热点后可能改变。

## 先断开控制台，再运行独立脚本

界面本身就是电脑 Python 程序在调用 SDK。要改成独立脚本，先在控制台右上角点“断开连接”，避免两个 SDK 程序同时接管同一台车。随后在项目根目录打开 PowerShell：

```powershell
# 只查询版本，不发送运动指令
& '.\RoboMaster Python SDK\venv\Scripts\python.exe' -X utf8 '.\控制小车代码\Python控制示例\05_python_control.py' --local-ip 192.168.81.23

# 将装甲灯设为红色，用来确认代码指令生效
& '.\RoboMaster Python SDK\venv\Scripts\python.exe' -X utf8 '.\控制小车代码\Python控制示例\05_python_control.py' --local-ip 192.168.81.23 --led red

# 确认车前空旷后执行：0.1 m/s 前进 1 秒，然后发送停止
& '.\RoboMaster Python SDK\venv\Scripts\python.exe' -X utf8 '.\控制小车代码\Python控制示例\06_向前运动.py' --speed 0.10 --seconds 1
```

`05_python_control.py` 默认只查询版本，仍支持 `--forward`。`06_向前运动.py` 连接成功后会立即前进一次。运动结束或按 Ctrl+C 时，脚本会发送零速度指令并断开连接。热点重新分配地址后，可用 `--local-ip` 指定当前电脑的 WLAN 地址。

`06_向前运动.py` 用 `drive_speed()` 下发速度，并用 `sub_velocity()` 读取车身 X 方向速度。输出包含运动期间的回传样本数、平均值和范围。平均值包括起步阶段。控制台的「定距 / 转角」使用 `move()`，其中的平移速度上限适用于一次定距动作。

## 改自己的代码

编辑 `控制小车代码/Python控制示例/05_python_control.py`，在 `# Add your own SDK operations here` 下方添加操作。基本流程为：

```python
from robomaster import config, robot

config.LOCAL_IP_STR = "192.168.81.23"  # 电脑 WLAN 地址，不是小车地址
ep = robot.Robot()
try:
    ep.initialize(conn_type="sta", proto_type="udp")
    print(ep.get_version())
    # 在这里调用 ep.chassis、ep.gimbal、ep.camera 等对象
finally:
    ep.close()
```

动作逻辑示例参考同项目的 `RoboMaster-SDK-master/examples/02_chassis` 等目录。直接运行官方运动示例会让小车执行其中写好的动作。

需要界面控制时，结束独立脚本后，再回到综合控制台点击连接即可。

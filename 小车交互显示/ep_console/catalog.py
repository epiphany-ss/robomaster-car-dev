"""Feature inventory. Inspection never constructs a Robot or connects to hardware."""
from importlib import import_module, metadata
from pathlib import Path

APP_ROOT = Path(__file__).resolve().parents[1]
PROJECT = APP_ROOT.parent
EXAMPLES = PROJECT / "RoboMaster-SDK-master" / "examples"
OUTPUT = APP_ROOT / "运行输出"

# Title, example directory, SDK class and required methods.
FEATURES = [
    ("SDK 版本", "00_general", "robot.Robot", ["get_version"]),
    ("连接 / SN / 模式", "01_robot", "robot.Robot", ["initialize", "get_sn", "get_robot_mode", "set_robot_mode"]),
    ("底盘 / 位置 / 姿态 / IMU", "02_chassis", "chassis.Chassis", ["move", "drive_speed", "drive_wheels", "sub_position", "sub_attitude", "sub_imu", "sub_esc"]),
    ("云台", "03_gimbal", "gimbal.Gimbal", ["move", "moveto", "drive_speed", "suspend", "resume", "recenter", "sub_angle"]),
    ("相机 / 取帧 / 录音", "04_camera", "camera.EPCamera", ["start_video_stream", "read_cv2_image", "start_audio_stream", "read_audio_frame", "record_audio"]),
    ("视觉识别", "05_vision", "vision.Vision", ["sub_detect_info", "unsub_detect_info"]),
    ("发射器", "06_blaster", "blaster.Blaster", ["fire", "set_led"]),
    ("装甲灯", "07_led", "led.Led", ["set_led", "set_gimbal_led"]),
    ("电量", "08_battery", "battery.Battery", ["sub_battery_info"]),
    ("装甲受击 / 红外事件", "09_armor", "armor.Armor", ["sub_hit_event", "sub_ir_event"]),
    ("舵机角度", "13_servo", "servo.Servo", ["moveto", "get_angle", "sub_servo_info", "pause"]),
    ("测距 / 传感器", "14_sensor", "sensor.DistanceSensor", ["sub_distance"]),
]


def sdk_version():
    try:
        return metadata.version("robomaster")
    except metadata.PackageNotFoundError:
        return "未安装"


def audit_features():
    result = []
    for title, folder, klass, methods in FEATURES:
        paths = sorted((EXAMPLES / folder).glob("*.py"))
        try:
            module, name = klass.split(".")
            cls = getattr(import_module("robomaster." + module), name)
            missing = [method for method in methods if not hasattr(cls, method)]
            if folder == "14_sensor":
                cls = getattr(import_module("robomaster.sensor"), "SensorAdaptor")
                missing += [m for m in ("get_adc", "get_io", "get_pulse_period", "sub_adapter") if not hasattr(cls, m)]
            if folder == "01_robot":
                helper = getattr(import_module("robomaster.conn"), "ConnectionHelper")
                missing += [m for m in ("build_qrcode_string", "wait_for_connection") if not hasattr(helper, m)]
            status = "齐全" if paths and not missing else "缺少：" + ", ".join(missing or ["示例文件"])
        except Exception as exc:
            status = "检查失败：" + str(exc)
        result.append({"title": title, "folder": folder, "count": len(paths), "status": status})
    return result

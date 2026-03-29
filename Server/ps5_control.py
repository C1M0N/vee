#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PS5 DualSense → Raspberry Pi 直接蓝牙控制麦轮小车（GT7 风格）
在树莓派上运行，无需显示器，无需网络。

操控说明：
  R2 扳机（右）     前进（线性）
  L2 扳机（左）     后退（线性）
  左摇杆 X         原地旋转
  方向键 左/右      横向平移
  方向键 上/下      前后移动
  右摇杆 X/Y       摄像头/超声波 Pan / Tilt
  ✕ (Cross)        紧急停止
  Options          退出程序

配对手柄（只做一次）：
  sudo bluetoothctl
    power on / agent on / scan on
    pair / trust / connect  XX:XX:XX:XX:XX:XX
    quit

运行：
  sudo python3 Code/Server/ps5_control.py
"""

import select
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

import evdev
from evdev import InputDevice, ecodes
from camera import Camera
from motor import Ordinary_Car
from servo import Servo

# ── 配置 ──────────────────────────────────────────────────────────────────────

MAX_SPEED  = 2000   # 最大电机 duty（≤ 4095）
DPAD_SPEED = 1500   # 方向键平移 / 前后的固定速度
DEADZONE   = 0.08   # 摇杆死区（0–1）
LOOP_HZ    = 50     # 主循环频率

SERVO_RATE = 3      # 右摇杆满偏时每帧转动度数
PAN_MIN,  PAN_MAX,  PAN_INIT  =  30, 150,  90   # Pan  角度范围和初始值
TILT_MIN, TILT_MAX, TILT_INIT =  80, 150, 115   # Tilt 角度范围和初始值

# evdev 轴编号（PS5 DualSense，Linux）
ABS_LX    = ecodes.ABS_X      # 左摇杆 X   0–255 中心128
ABS_L2    = ecodes.ABS_Z      # L2 扳机    0–255
ABS_R2    = ecodes.ABS_RZ     # R2 扳机    0–255
ABS_RX    = ecodes.ABS_RX     # 右摇杆 X   0–255 中心128
ABS_RY    = ecodes.ABS_RY     # 右摇杆 Y   0–255 中心128
ABS_DPADX = ecodes.ABS_HAT0X  # 方向键左右 -1/0/1
ABS_DPADY = ecodes.ABS_HAT0Y  # 方向键上下 -1(上)/0/1(下)

BTN_CROSS   = ecodes.BTN_SOUTH
BTN_OPTIONS = ecodes.BTN_START

TRACKED_AXES = {ABS_LX, ABS_L2, ABS_R2, ABS_RX, ABS_RY, ABS_DPADX, ABS_DPADY}

MJPEG_PORT = 8080   # 浏览器打开 http://<Pi-IP>:8080 查看摄像头


# ── MJPEG 服务 ────────────────────────────────────────────────────────────────

class _MjpegHandler(BaseHTTPRequestHandler):
    cam: Camera = None

    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        try:
            while True:
                frame = _MjpegHandler.cam.get_frame()
                self.wfile.write(
                    b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + frame + b'\r\n'
                )
        except Exception:
            pass

    def log_message(self, *_):
        pass  # 关闭访问日志


def start_mjpeg(cam: Camera):
    _MjpegHandler.cam = cam
    cam.start_stream()
    server = HTTPServer(('0.0.0.0', MJPEG_PORT), _MjpegHandler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    # 获取本机局域网 IP 用于提示（避免 gethostbyname 返回 127.0.1.1）
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
    except Exception:
        ip = '<Pi-IP>'
    print(f"[ps5] 摄像头画面: http://{ip}:{MJPEG_PORT}  （浏览器打开）")


# ── 工具函数 ──────────────────────────────────────────────────────────────────

def find_gamepad() -> InputDevice:
    """查找 DualSense 主设备（排除 Touchpad / Motion 节点）"""
    for path in evdev.list_devices():
        dev = InputDevice(path)
        name = dev.name
        if 'DualSense' not in name and 'PlayStation' not in name:
            continue
        if 'Touchpad' in name or 'Motion' in name:
            continue
        caps = dev.capabilities()
        abs_axes = [code for code, _ in caps.get(ecodes.EV_ABS, [])]
        if ecodes.ABS_X in abs_axes and ecodes.ABS_RX in abs_axes:
            return dev
    return None


def normalize_stick(raw: int) -> float:
    """摇杆原始值 (0–255) → -1.0 ~ 1.0，带死区"""
    v = (raw - 128) / 128.0
    v = max(-1.0, min(1.0, v))
    return 0.0 if abs(v) < DEADZONE else v


def normalize_trigger(raw: int) -> float:
    """扳机原始值 (0–255) → 0.0 ~ 1.0"""
    return raw / 255.0


def clamp(v: int, lo: int = -4095, hi: int = 4095) -> int:
    return max(lo, min(hi, v))


def mecanum(vy: float, vx: float, vr: float):
    """
    运动学：
      LF =  Vy + Vx + Vω
      LR =  Vy - Vx + Vω
      RF =  Vy - Vx - Vω
      RR =  Vy + Vx - Vω
    """
    return (
        clamp(int(vy + vx + vr)),  # LF
        clamp(int(vy - vx + vr)),  # LR
        clamp(int(vy - vx - vr)),  # RF
        clamp(int(vy + vx - vr)),  # RR
    )


# ── 主程序 ────────────────────────────────────────────────────────────────────

def main():
    print("[ps5] 正在查找 PS5 手柄…")
    gamepad = find_gamepad()
    if gamepad is None:
        print("[ps5] 未找到手柄，请先配对并连接 DualSense。")
        sys.exit(1)
    print(f"[ps5] 已找到: {gamepad.name}  ({gamepad.path})")

    motor = Ordinary_Car()
    servo = Servo()
    cam   = Camera()
    start_mjpeg(cam)

    # 舵机归中
    pan_angle  = PAN_INIT
    tilt_angle = TILT_INIT
    servo.set_servo_pwm('0', pan_angle)
    servo.set_servo_pwm('1', tilt_angle)

    print("[ps5] 初始化完成。")
    print("[ps5] R2=前进 L2=后退 左摇杆=旋转 方向键=平移 右摇杆=摄像头 ✕=停止 Options=退出")

    # 轴状态（原始值）
    axes = {
        ABS_LX:    128,
        ABS_L2:    0,
        ABS_R2:    0,
        ABS_RX:    128,
        ABS_RY:    128,
        ABS_DPADX: 0,
        ABS_DPADY: 0,
    }

    quit_flag = False
    interval  = 1.0 / LOOP_HZ

    gamepad.grab()
    try:
        while not quit_flag:
            t0 = time.monotonic()

            # 读取事件（select 非阻塞）
            r, _, _ = select.select([gamepad.fd], [], [], 0)
            events = gamepad.read() if r else []

            for event in events:
                if event.type == ecodes.EV_ABS and event.code in axes:
                    axes[event.code] = event.value
                elif event.type == ecodes.EV_KEY and event.value == 1:
                    if event.code == BTN_CROSS:
                        motor.set_motor_model(0, 0, 0, 0)
                    elif event.code == BTN_OPTIONS:
                        print("[ps5] Options — 退出。")
                        quit_flag = True

            if quit_flag:
                break

            # ── 车辆运动 ──────────────────────────────────────────────────
            r2  = normalize_trigger(axes[ABS_R2])
            l2  = normalize_trigger(axes[ABS_L2])
            lx  = normalize_stick(axes[ABS_LX])

            vy = (r2 - l2) * MAX_SPEED              # 扳机控制前后
            vy += -axes[ABS_DPADY] * DPAD_SPEED      # 方向键上下叠加（上=-1取反=正）
            vx  = axes[ABS_DPADX] * DPAD_SPEED       # 方向键左右平移
            vr  = lx * MAX_SPEED                     # 左摇杆旋转

            lf, lr, rf, rr = mecanum(vy, vx, vr)
            motor.set_motor_model(lf, lr, rf, rr)

            # ── 舵机 Pan / Tilt ───────────────────────────────────────────
            rx = normalize_stick(axes[ABS_RX])
            ry = normalize_stick(axes[ABS_RY])

            new_pan  = int(pan_angle  + rx * SERVO_RATE)   # 右摇杆右 → pan 增大（向右转）
            new_tilt = int(tilt_angle - ry * SERVO_RATE)   # 右摇杆上(负) → tilt 增大（向上抬）

            new_pan  = max(PAN_MIN,  min(PAN_MAX,  new_pan))
            new_tilt = max(TILT_MIN, min(TILT_MAX, new_tilt))

            if new_pan != pan_angle:
                pan_angle = new_pan
                servo.set_servo_pwm('0', pan_angle)
            if new_tilt != tilt_angle:
                tilt_angle = new_tilt
                servo.set_servo_pwm('1', tilt_angle)

            elapsed = time.monotonic() - t0
            time.sleep(max(0.0, interval - elapsed))

    except KeyboardInterrupt:
        print("\n[ps5] Ctrl-C — 停止。")
    finally:
        motor.set_motor_model(0, 0, 0, 0)
        motor.close()
        cam.close()
        try:
            gamepad.ungrab()
        except Exception:
            pass
        print("[ps5] 已停止。")


if __name__ == "__main__":
    main()

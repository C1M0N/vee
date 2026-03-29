#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Robot Agent — 双频自主执行系统（在树莓派上运行）

Fast Loop  ~15 Hz : 摄像头 → YOLO → 执行 LLM 生成的 behavior 函数 → 电机
LLM Loop   每5秒  : {任务 + 当前场景 + 日志} → Claude Sonnet → 新 behavior 函数

运行：
  export ANTHROPIC_API_KEY="sk-ant-..."
  sudo -E python3 Code/Server/robot_agent.py

Mac 端发指令：
  python3 Code/Client/nl_control.py
"""

import math
import os
import socket
import sys
import threading
import time
import traceback
import json
from collections import deque

import cv2
import numpy as np

from motor import Ordinary_Car
from servo import Servo
from buzzer import Buzzer
from camera import Camera

try:
    from ultralytics import YOLO as _YOLO
    _YOLO_OK = True
except ImportError:
    _YOLO_OK = False
    print("[agent] 未找到 ultralytics，请运行：pip install ultralytics --break-system-packages")

try:
    import anthropic as _anthropic
    _ANTHROPIC_OK = True
except ImportError:
    _ANTHROPIC_OK = False
    print("[agent] 未找到 anthropic，请运行：pip install anthropic --break-system-packages")

# ── 配置 ──────────────────────────────────────────────────────────────────────
FAST_HZ      = 15
LLM_INTERVAL = 5.0
LLM_RETRY    = 1
TCP_PORT     = 5002
YOLO_MODEL   = 'yolov8n.pt'

# LLM 后端：'claude'（需要 ANTHROPIC_API_KEY）或 'ollama'（本地 phi4-mini）
LLM_BACKEND  = 'claude'
CLAUDE_MODEL = 'claude-sonnet-4-6'
OLLAMA_URL   = 'http://localhost:11434/api/chat'
OLLAMA_MODEL = 'phi4-mini'

# ── 系统提示词 ─────────────────────────────────────────────────────────────────
SYSTEM_PROMPT = """You are the controller of a 4-wheel mecanum robot car with YOLO vision.

Output a Python function `behavior(state)` that runs at 15Hz to control the robot.

═══ AVAILABLE FUNCTIONS ═══
Motor commands (return ONE of these each call):
  forward(speed)       backward(speed)       # speed: 0–2000
  turn_right(speed)    turn_left(speed)
  strafe_right(speed)  strafe_left(speed)
  steer(fwd, turn)     # forward + rotation combined; e.g. steer(1000, 400)
  stop()               # (0,0,0,0)

Side effects (call freely, still return a motor command):
  beep(ms=100)         # non-blocking buzzer
  log(msg)             # message shown in terminal and fed back next iteration
  task_done()          # signal task complete → robot stops, waits for new task

Camera:
  pan(angle)           # 30–150°, center=90
  tilt(angle)          # 80–150°, center=115

═══ state OBJECT ═══
state.detections  →  list of dicts per detected object:
  'label'    str    YOLO class name (person, chair, cup, cat, car …)
  'cx'       float  0.0=left  0.5=center  1.0=right
  'cy'       float  0.0=top   0.5=mid     1.0=bottom
  'w','h'    float  bbox size as fraction of frame
  'conf'     float  0.0–1.0
  'dist_m'   float  estimated distance in metres
  'color_hsv' tuple (h 0-179, s 0-255, v 0-255) dominant color of object

state.elapsed        float   seconds since task was received
state.phase_elapsed  float   seconds since THIS behavior was installed (use this for timed movement)
state.log_buffer     deque   recent log() messages (helps you self-correct)

═══ COLOR REFERENCE ═══
black:  v < 50          white: v>180 and s<60
red:    h<15 or h>165   blue:  100<h<130
green:  40<h<80         yellow: 20<h<40

═══ CALIBRATION CONSTANTS (use these for distance/angle math) ═══
FORWARD_MPS = 0.28   # metres per second at speed=1500
STRAFE_MPS  = 0.21   # metres per second at speed=1500
TURN_DPS    = 58.0   # degrees per second at speed=1500

Use state.elapsed (seconds since task start) for timed movement.
Do NOT use time.sleep() — it will block the control loop.

═══ RULES ═══
1. Output ONLY the Python function — no markdown, no explanation, no imports.
2. First line must be exactly:  def behavior(state):
3. ALWAYS return a motor command every call — never return None.
4. For timed movement use state.elapsed, NOT time.sleep().
5. state.detections may be empty if YOLO is unavailable — handle gracefully.
6. When task is complete: call task_done() then return stop().
7. Use log() to narrate decisions — you will see these messages next iteration.

═══ EXAMPLE 1 — "go forward 1 metre" ═══
def behavior(state):
    duration = 1.0 / FORWARD_MPS   # ≈ 3.6 seconds
    if state.phase_elapsed < duration:
        return forward(1500)
    task_done()
    return stop()

═══ EXAMPLE 2 — "follow person in black and beep for 60 seconds" ═══
def behavior(state):
    persons = [d for d in state.detections if d['label'] == 'person']
    targets = [p for p in persons if p['color_hsv'][2] < 50]
    if not targets:
        log("no black person, scanning")
        return turn_right(300)
    t = min(targets, key=lambda d: abs(d['cx'] - 0.5))
    dx = t['cx'] - 0.5
    if state.elapsed >= 60:
        beep(800)
        task_done()
        return stop()
    if int(state.elapsed) % 2 == 0:
        beep(80)
    if t['dist_m'] > 0.9:
        return steer(900, int(dx * 1800))
    elif t['dist_m'] < 0.4:
        return backward(500)
    else:
        return steer(0, int(dx * 700))"""


# ── 共享状态 ───────────────────────────────────────────────────────────────────
class RobotState:
    def __init__(self):
        self._lock = threading.Lock()
        # 视觉
        self.detections: list = []
        self.frame = None
        # 任务
        self.task: str | None = None
        self._task_start: float | None = None
        self.task_done_flag: bool = False
        # Behavior（LLM 生成）
        self.behavior_fn = None
        self.behavior_src: str = ''
        self.behavior_error: str | None = None
        self._behavior_set_at: float | None = None   # behavior 被安装的时刻
        # 日志
        self.log_buffer: deque = deque(maxlen=20)
        # 控制事件
        self.new_task_event = threading.Event()
        self.stop_event = threading.Event()
        # 状态回调（TCP 线程使用）
        self._status_cb = None

    @property
    def elapsed(self) -> float:
        """总任务时长（收到任务起）"""
        return (time.monotonic() - self._task_start) if self._task_start else 0.0

    @property
    def phase_elapsed(self) -> float:
        """当前 behavior 运行时长（behavior 被安装起）——用于计时运动"""
        return (time.monotonic() - self._behavior_set_at) if self._behavior_set_at else 0.0

    def set_task(self, task: str):
        with self._lock:
            self.task = task
            self._task_start = time.monotonic()
            self.task_done_flag = False
            self.behavior_fn = None
            self.behavior_src = ''
            self.behavior_error = None
            self.log_buffer.clear()
        self.new_task_event.set()

    def set_task_done(self):
        self.task_done_flag = True

    def log(self, msg: str):
        entry = f"[{self.elapsed:.1f}s] {msg}"
        self.log_buffer.append(entry)
        print(f"  [behavior] {entry}")
        if self._status_cb:
            self._status_cb(f"  {entry}")


# ── 沙箱（behavior 函数的安全执行环境） ──────────────────────────────────────────
_state_ref: list = [None]   # behavior 执行时指向当前 state


def _clamp(v: int, lo: int = -4095, hi: int = 4095) -> int:
    return max(lo, min(hi, int(v)))


def _make_buzzer_fn(buzzer: Buzzer):
    def beep(ms: int = 100):
        buzzer.set_state(True)
        threading.Timer(ms / 1000.0, lambda: buzzer.set_state(False)).start()
    return beep


def _make_servo_fn(servo: Servo):
    def pan(angle: int):
        servo.set_servo_pwm('0', max(30, min(150, int(angle))))
    def tilt(angle: int):
        servo.set_servo_pwm('1', max(80, min(150, int(angle))))
    return pan, tilt


def build_sandbox(buzzer: Buzzer, servo: Servo) -> dict:
    beep_fn = _make_buzzer_fn(buzzer)
    pan_fn, tilt_fn = _make_servo_fn(servo)

    return {
        # 电机指令（返回值）
        'forward':      lambda s=1000: (_clamp(s),  _clamp(s),  _clamp(s),  _clamp(s)),
        'backward':     lambda s=1000: (-_clamp(s), -_clamp(s), -_clamp(s), -_clamp(s)),
        'turn_right':   lambda s=800:  (_clamp(s),  _clamp(s),  -_clamp(s), -_clamp(s)),
        'turn_left':    lambda s=800:  (-_clamp(s), -_clamp(s), _clamp(s),  _clamp(s)),
        'strafe_right': lambda s=800:  (_clamp(s),  -_clamp(s), -_clamp(s), _clamp(s)),
        'strafe_left':  lambda s=800:  (-_clamp(s), _clamp(s),  _clamp(s),  -_clamp(s)),
        'steer':  lambda fwd, turn: (
            _clamp(fwd + turn), _clamp(fwd + turn),
            _clamp(fwd - turn), _clamp(fwd - turn)
        ),
        'stop': lambda: (0, 0, 0, 0),
        # 副作用
        'beep':      beep_fn,
        'log':       lambda msg: _state_ref[0].log(str(msg)) if _state_ref[0] else None,
        'task_done': lambda: _state_ref[0].set_task_done() if _state_ref[0] else None,
        'pan':       pan_fn,
        'tilt':      tilt_fn,
        # 标定常数（与 calibrate.py 保持一致）
        'FORWARD_MPS': 0.280,
        'STRAFE_MPS':  0.213,
        'TURN_DPS':    58.0,
        # 安全内置
        'abs': abs, 'int': int, 'float': float, 'round': round,
        'min': min, 'max': max, 'len': len, 'sum': sum,
        'range': range, 'enumerate': enumerate, 'zip': zip,
        'list': list, 'dict': dict, 'sorted': sorted,
        'any': any, 'all': all, 'math': math,
        'True': True, 'False': False, 'None': None,
    }


def compile_behavior(src: str, sandbox: dict):
    """编译 LLM 生成的代码，返回 behavior 函数。失败则抛出异常。"""
    # 清理 markdown 代码块
    if '```' in src:
        import re
        m = re.search(r'```(?:python)?\n?(.*?)```', src, re.DOTALL)
        src = m.group(1).strip() if m else src.replace('```', '').strip()

    # 截取从 def behavior 开始的部分（丢弃 LLM 在函数前输出的任何说明文字）
    idx = src.find('def behavior')
    if idx == -1:
        raise ValueError(f"LLM 输出中没有 'def behavior'，原始输出：\n{src[:300]}")
    src = src[idx:]

    # 语法检查
    compile(src, '<behavior>', 'exec')

    # 执行定义
    ns = dict(sandbox)
    exec(src, ns)

    fn = ns.get('behavior')
    if fn is None:
        raise ValueError("LLM 输出中没有找到 'behavior' 函数")
    return fn, src


# ── YOLO 处理 ──────────────────────────────────────────────────────────────────
def extract_color(frame_bgr: np.ndarray, x1: int, y1: int, x2: int, y2: int) -> tuple:
    """提取 bbox 上半部分（衣服区域）的主色 HSV"""
    mid_y = y1 + int((y2 - y1) * 0.6)
    roi = frame_bgr[max(0, y1):mid_y, max(0, x1):x2]
    if roi.size == 0:
        return (0, 0, 0)
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    avg = cv2.mean(hsv)
    return (int(avg[0]), int(avg[1]), int(avg[2]))


def run_yolo(yolo, frame: np.ndarray) -> list:
    h, w = frame.shape[:2]
    results = yolo(frame, verbose=False, conf=0.4)
    detections = []
    for r in results:
        for box in r.boxes:
            x1, y1, x2, y2 = (int(v) for v in box.xyxy[0].tolist())
            cx = ((x1 + x2) / 2) / w
            cy = ((y1 + y2) / 2) / h
            bw = (x2 - x1) / w
            bh = (y2 - y1) / h
            dist_m = round(0.3 / bh, 2) if bh > 0.01 else 9.9
            label = yolo.names[int(box.cls[0])]
            color_hsv = extract_color(frame, x1, y1, x2, y2)
            detections.append({
                'label': label,
                'cx': round(cx, 3), 'cy': round(cy, 3),
                'w': round(bw, 3),  'h': round(bh, 3),
                'conf': round(float(box.conf[0]), 2),
                'dist_m': dist_m,
                'color_hsv': color_hsv,
            })
    return detections


# ── LLM 查询 ──────────────────────────────────────────────────────────────────
def format_scene(detections: list) -> str:
    if not detections:
        return "  (nothing detected)"
    lines = []
    for d in detections:
        h, s, v = d['color_hsv']
        color_tag = ('black' if v < 50 else 'white' if v > 180 and s < 60 else
                     'red' if h < 15 or h > 165 else 'blue' if 100 < h < 130 else
                     'green' if 40 < h < 80 else f'hsv({h},{s},{v})')
        lines.append(
            f"  {d['label']} cx={d['cx']:.2f} dist={d['dist_m']:.1f}m "
            f"conf={d['conf']:.0%} color={color_tag}"
        )
    return '\n'.join(lines)


def query_llm(task: str, scene: str, logs: list, elapsed: float,
              prev_src: str, prev_error: str | None) -> str:
    user_msg = (
        f"TASK: {task}\n"
        f"ELAPSED: {elapsed:.1f}s\n\n"
        f"CURRENT SCENE:\n{scene}\n\n"
        f"RECENT LOGS:\n" +
        ('\n'.join(logs[-8:]) if logs else '  (none)') +
        (f"\n\nPREVIOUS BEHAVIOR (last 600 chars):\n{prev_src[-600:]}" if prev_src else '') +
        (f"\n\nLAST RUNTIME ERROR:\n{prev_error}" if prev_error else '')
    )

    if LLM_BACKEND == 'claude':
        client = _anthropic.Anthropic(api_key=os.environ['ANTHROPIC_API_KEY'])
        message = client.messages.create(
            model=CLAUDE_MODEL,
            max_tokens=1024,
            system=SYSTEM_PROMPT,
            messages=[{'role': 'user', 'content': user_msg}],
        )
        return message.content[0].text.strip()

    else:  # ollama
        import urllib.request
        payload = json.dumps({
            'model': OLLAMA_MODEL,
            'messages': [
                {'role': 'system', 'content': SYSTEM_PROMPT},
                {'role': 'user',   'content': user_msg},
            ],
            'stream': True,
            'options': {'num_predict': 600, 'temperature': 0.1},
        }).encode('utf-8')
        req = urllib.request.Request(
            OLLAMA_URL, data=payload,
            headers={'Content-Type': 'application/json'},
        )
        tokens = []
        with urllib.request.urlopen(req, timeout=180) as resp:
            for line in resp:
                line = line.strip()
                if not line:
                    continue
                chunk = json.loads(line)
                tokens.append(chunk.get('message', {}).get('content', ''))
                if chunk.get('done'):
                    break
        return ''.join(tokens).strip()


# ── 快速循环（~15 Hz） ─────────────────────────────────────────────────────────
def fast_loop(state: RobotState, motor: Ordinary_Car, yolo, sandbox: dict):
    interval = 1.0 / FAST_HZ
    while not state.stop_event.is_set():
        t0 = time.monotonic()

        # 1. 摄像头 + YOLO
        frame = state.frame
        if frame is not None and yolo is not None:
            try:
                state.detections = run_yolo(yolo, frame)
            except Exception:
                pass

        # 2. 执行 behavior
        fn = state.behavior_fn
        if fn is not None and state.task is not None:
            _state_ref[0] = state
            try:
                cmd = fn(state)
                if isinstance(cmd, tuple) and len(cmd) == 4:
                    motor.set_motor_model(*cmd)
                    state.behavior_error = None
                else:
                    state.behavior_error = f"behavior 返回了非法值：{cmd}"
                    motor.set_motor_model(0, 0, 0, 0)
            except Exception:
                state.behavior_error = traceback.format_exc(limit=5)
                motor.set_motor_model(0, 0, 0, 0)

        # 3. 任务完成检测
        if state.task_done_flag and state.task is not None:
            motor.set_motor_model(0, 0, 0, 0)
            print(f"[agent] ✓ 任务完成：{state.task}")
            if state._status_cb:
                state._status_cb("DONE")
            state.task = None
            state.behavior_fn = None
            state.task_done_flag = False

        elapsed = time.monotonic() - t0
        time.sleep(max(0.0, interval - elapsed))


# ── 摄像头采集循环 ─────────────────────────────────────────────────────────────
def camera_loop(state: RobotState, cam: Camera):
    while not state.stop_event.is_set():
        try:
            jpeg = cam.get_frame()
            buf = np.frombuffer(jpeg, np.uint8)
            frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            if frame is not None:
                state.frame = frame
        except Exception:
            time.sleep(0.05)


# ── LLM 循环（每5秒） ──────────────────────────────────────────────────────────
def llm_loop(state: RobotState, sandbox: dict):
    while not state.stop_event.is_set():
        # 等待新任务或超时
        triggered_by_new = state.new_task_event.wait(timeout=LLM_INTERVAL)
        state.new_task_event.clear()

        task = state.task
        if task is None:
            continue

        print(f"[llm] {'新任务' if triggered_by_new else '迭代'}: {task[:60]}")
        if state._status_cb:
            state._status_cb(f"[LLM] {'解析新任务' if triggered_by_new else '5秒迭代'}…")

        scene = format_scene(state.detections)
        logs  = list(state.log_buffer)

        # LLM 生成 + 重试
        src, error_msg = None, None
        for attempt in range(1 + LLM_RETRY):
            try:
                raw = query_llm(
                    task, scene, logs, state.elapsed,
                    state.behavior_src,
                    error_msg or state.behavior_error
                )
                print(f"[llm] 原始输出：\n{raw[:400]}\n---")
                fn, src = compile_behavior(raw, sandbox)
                state.behavior_fn = fn
                state.behavior_src = src
                state._behavior_set_at = time.monotonic()   # 计时从现在开始
                state.behavior_error = None
                preview = src.split('\n')[1][:60] if '\n' in src else src[:60]
                print(f"[llm] ✓ behavior 已更新: {preview}…")
                if state._status_cb:
                    state._status_cb(f"[LLM] behavior 已生成")
                break
            except urllib.error.URLError as e:
                print(f"[llm] ollama 无响应：{e}")
                break
            except Exception as e:
                error_msg = traceback.format_exc(limit=3)
                print(f"[llm] 编译失败（尝试 {attempt+1}）：{e}")
                if attempt == LLM_RETRY:
                    print("[llm] 放弃，下次迭代重试")


# ── TCP 服务器 ─────────────────────────────────────────────────────────────────
def tcp_server(state: RobotState):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', TCP_PORT))
    srv.listen(1)
    print(f"[tcp] 监听 :{TCP_PORT}，等待 Mac 连接…")

    while not state.stop_event.is_set():
        try:
            srv.settimeout(1.0)
            conn, addr = srv.accept()
        except socket.timeout:
            continue
        except Exception:
            break

        print(f"[tcp] 已连接：{addr}")
        conn.settimeout(None)
        buf = b''

        def send(msg: str):
            try:
                conn.sendall((msg + '\n').encode('utf-8'))
            except OSError:
                pass

        state._status_cb = send

        try:
            while not state.stop_event.is_set():
                chunk = conn.recv(1024)
                if not chunk:
                    break
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    text = line.decode('utf-8').strip()
                    if text:
                        print(f"[tcp] 新任务: {text}")
                        send(f"[收到] {text}")
                        state.set_task(text)
        except Exception:
            pass
        finally:
            state._status_cb = None
            conn.close()
            print(f"[tcp] 断开：{addr}")

    srv.close()


# ── 主程序 ─────────────────────────────────────────────────────────────────────
def main():
    print("[agent] 初始化硬件…")
    motor  = Ordinary_Car()
    servo  = Servo()
    buzzer = Buzzer()
    cam    = Camera()

    # YOLO
    yolo = None
    if _YOLO_OK:
        print(f"[agent] 加载 YOLO 模型 {YOLO_MODEL}（首次运行自动下载）…")
        try:
            yolo = _YOLO(YOLO_MODEL)
            print("[agent] YOLO 就绪")
        except Exception as e:
            print(f"[agent] YOLO 加载失败：{e}，仅文字任务可用")
    else:
        print("[agent] YOLO 不可用，behavior 中 state.detections 始终为空")

    # 摄像头流
    cam.start_stream()
    print("[agent] 摄像头已启动")

    # 沙箱
    sandbox = build_sandbox(buzzer, servo)

    # 共享状态
    state = RobotState()

    # 舵机归中
    servo.set_servo_pwm('0', 90)
    servo.set_servo_pwm('1', 115)

    print("[agent] 系统就绪，等待任务…")
    print(f"[agent] Mac 端运行：python3 Code/Client/nl_control.py")

    threads = [
        threading.Thread(target=camera_loop, args=(state, cam),          daemon=True, name='camera'),
        threading.Thread(target=fast_loop,   args=(state, motor, yolo, sandbox), daemon=True, name='fast'),
        threading.Thread(target=llm_loop,    args=(state, sandbox),       daemon=True, name='llm'),
        threading.Thread(target=tcp_server,  args=(state,),               daemon=True, name='tcp'),
    ]
    for t in threads:
        t.start()

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\n[agent] 停止…")
    finally:
        state.stop_event.set()
        motor.set_motor_model(0, 0, 0, 0)
        motor.close()
        cam.close()
        buzzer.set_state(False)
        buzzer.close()
        print("[agent] 已停止。")


if __name__ == '__main__':
    main()

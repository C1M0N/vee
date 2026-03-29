#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
自然语言 → 麦轮小车运动控制（在树莓派上运行）

架构：
  Mac 输入自然语言 → TCP 5002 → 本脚本接收
  → ollama Phi-4-mini 解析为 JSON 指令序列
  → 按顺序执行运动 → 回复 DONE

前提：
  1. ollama 已安装并运行：ollama serve
  2. Phi-4-mini 已下载：ollama pull phi4-mini
  3. I2C 已启用（sudo raspi-config → Interface Options）

运行：
  ollama serve &
  sudo python3 Code/Server/llm_control.py

标定：
  首次使用前请在空地上测试，调整下方 CALIBRATION 参数
  让小车在各速度下实测运动距离/角度后填入正确值
"""

import json
import socket
import sys
import time
import urllib.request
import urllib.error

from motor import Ordinary_Car

# ── 配置 ──────────────────────────────────────────────────────────────────────

LLM_PORT   = 5002
OLLAMA_URL = 'http://localhost:11434/api/chat'
MODEL      = 'phi4-mini'   # 若报错可改为 phi4:mini 或 phi3.5

# 执行速度（duty 范围 0–4095，建议 1200–2000）
EXEC_SPEED = 1500

# ── 运动标定（需实测调整！） ───────────────────────────────────────────────────
# 在 EXEC_SPEED=1500 下的实测值，误差较大时可在空地上测几次后平均
FORWARD_MPS = 0.900   # 前进/后退速度（米/秒）
STRAFE_MPS  = 0.640   # 横向平移速度（米/秒）
TURN_DPS    = 330.0     # 原地旋转角速度（度/秒）

# 每条指令之间的停顿（秒），让车身稳定后再执行下一条
PAUSE = 0.15

# ── LLM 系统提示词 ─────────────────────────────────────────────────────────────

SYSTEM_PROMPT = """You control a 4-wheel mecanum robot car. Convert the user's instruction into a JSON array of movement commands.

Available commands:
  {"cmd": "forward",      "meters": <float>}
  {"cmd": "backward",     "meters": <float>}
  {"cmd": "turn_right",   "degrees": <float>}
  {"cmd": "turn_left",    "degrees": <float>}
  {"cmd": "strafe_right", "meters": <float>}
  {"cmd": "strafe_left",  "meters": <float>}
  {"cmd": "stop"}

Rules:
- Output ONLY a valid JSON array. No explanation, no markdown, no code block.
- "右转" / "turn right" without angle = 90 degrees.
- "左转" / "turn left"  without angle = 90 degrees.
- "掉头" / "U-turn" = turn_right 180 degrees.
- Be literal: if user says "10米", use meters=10.

Example:
User: 往前走10米然后右转走5米
Output: [{"cmd":"forward","meters":10},{"cmd":"turn_right","degrees":90},{"cmd":"forward","meters":5}]"""


# ── LLM 查询 ──────────────────────────────────────────────────────────────────

def query_llm(text: str) -> list:
    """发送自然语言到 ollama，返回解析后的命令列表"""
    payload = json.dumps({
        'model': MODEL,
        'messages': [
            {'role': 'system', 'content': SYSTEM_PROMPT},
            {'role': 'user',   'content': text},
        ],
        'stream': False,
    }).encode('utf-8')

    req = urllib.request.Request(
        OLLAMA_URL,
        data=payload,
        headers={'Content-Type': 'application/json'},
    )
    with urllib.request.urlopen(req, timeout=120) as resp:
        data = json.loads(resp.read())

    content = data['message']['content'].strip()

    # 清理 LLM 可能输出的 markdown 代码块包裹
    if '```' in content:
        parts = content.split('```')
        # 取第二段（代码块内容），去掉可能的 "json" 前缀
        content = parts[1]
        if content.lower().startswith('json'):
            content = content[4:]
        content = content.strip()

    return json.loads(content)


# ── 运动执行 ──────────────────────────────────────────────────────────────────

def _run(motor: Ordinary_Car, d1, d2, d3, d4, seconds: float):
    """以指定 duty 运动 seconds 秒后停车"""
    motor.set_motor_model(d1, d2, d3, d4)
    time.sleep(seconds)
    motor.set_motor_model(0, 0, 0, 0)


def execute_commands(motor: Ordinary_Car, commands: list, send_status):
    s = EXEC_SPEED
    for cmd in commands:
        c = cmd.get('cmd', '')

        if c == 'forward':
            m = float(cmd.get('meters', 0))
            send_status(f"  → 前进 {m} m")
            _run(motor, s, s, s, s, m / FORWARD_MPS)

        elif c == 'backward':
            m = float(cmd.get('meters', 0))
            send_status(f"  → 后退 {m} m")
            _run(motor, -s, -s, -s, -s, m / FORWARD_MPS)

        elif c == 'turn_right':
            d = float(cmd.get('degrees', 90))
            send_status(f"  → 右转 {d}°")
            _run(motor, s, s, -s, -s, d / TURN_DPS)

        elif c == 'turn_left':
            d = float(cmd.get('degrees', 90))
            send_status(f"  → 左转 {d}°")
            _run(motor, -s, -s, s, s, d / TURN_DPS)

        elif c == 'strafe_right':
            m = float(cmd.get('meters', 0))
            send_status(f"  → 右平移 {m} m")
            _run(motor, s, -s, -s, s, m / STRAFE_MPS)

        elif c == 'strafe_left':
            m = float(cmd.get('meters', 0))
            send_status(f"  → 左平移 {m} m")
            _run(motor, -s, s, s, -s, m / STRAFE_MPS)

        elif c == 'stop':
            send_status("  → 停止")
            motor.set_motor_model(0, 0, 0, 0)

        else:
            send_status(f"  ⚠ 未知指令：{c}，跳过")

        time.sleep(PAUSE)


# ── TCP 服务器 ────────────────────────────────────────────────────────────────

def handle_client(conn: socket.socket, motor: Ordinary_Car):
    def send(msg: str):
        try:
            conn.sendall((msg + '\n').encode('utf-8'))
        except OSError:
            pass

    buf = b''
    try:
        while True:
            chunk = conn.recv(4096)
            if not chunk:
                break
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                text = line.decode('utf-8').strip()
                if not text:
                    continue

                print(f"[llm] 收到：{text}")
                send(f"[收到] {text}")
                send("[LLM] 正在解析…（首次加载模型约 10–30 秒）")

                try:
                    commands = query_llm(text)
                    readable = ', '.join(
                        f"{c.get('cmd')}({c.get('meters', c.get('degrees', ''))})"
                        for c in commands
                    )
                    send(f"[LLM] 指令序列：{readable}")
                    execute_commands(motor, commands, send)
                    send("DONE")
                    print(f"[llm] 执行完毕：{readable}")
                except urllib.error.URLError:
                    send("ERROR: 无法连接 ollama，请确认 ollama serve 已运行")
                    print("[llm] ERROR: ollama 未响应")
                except json.JSONDecodeError as e:
                    send(f"ERROR: LLM 输出无法解析为 JSON：{e}")
                    print(f"[llm] JSON 解析失败：{e}")
                except Exception as e:
                    send(f"ERROR: {e}")
                    motor.set_motor_model(0, 0, 0, 0)
                    print(f"[llm] 异常：{e}")

    except Exception as e:
        print(f"[llm] 连接异常：{e}")
    finally:
        try:
            conn.close()
        except Exception:
            pass
        motor.set_motor_model(0, 0, 0, 0)


def check_ollama():
    """检查 ollama 是否可用"""
    try:
        req = urllib.request.Request('http://localhost:11434/api/tags')
        with urllib.request.urlopen(req, timeout=3):
            pass
        return True
    except Exception:
        return False


def main():
    print("[llm] 初始化电机…")
    motor = Ordinary_Car()

    if not check_ollama():
        print("[llm] 警告：ollama 未响应，请先运行：ollama serve")
        print("[llm] 继续启动，等待连接…（每次接收指令时会重试 ollama）")
    else:
        print(f"[llm] ollama 已就绪，使用模型：{MODEL}")

    print(f"[llm] 监听 TCP {LLM_PORT}，等待来自 Mac 的自然语言指令…")

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('0.0.0.0', LLM_PORT))
    server.listen(1)

    try:
        while True:
            conn, addr = server.accept()
            print(f"[llm] Mac 已连接：{addr}")
            handle_client(conn, motor)
            print(f"[llm] 断开：{addr}，等待下一连接…")
    except KeyboardInterrupt:
        print("\n[llm] 停止。")
    finally:
        motor.set_motor_model(0, 0, 0, 0)
        motor.close()
        server.close()


if __name__ == '__main__':
    main()

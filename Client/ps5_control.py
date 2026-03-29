#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PS5 DualSense → WiFi → 树莓派（在 Mac/PC 上运行）

在树莓派上直接用手柄控制请用：
  Code/Server/ps5_control.py

Controls:
  Left  stick        — Move (forward / backward / strafe)
  Right stick X      — Rotate in place
  Cross  (X)         — Emergency stop
  Options            — Quit

Requirements:
  pip install pygame
"""

import os
import socket
import sys
import time

import pygame

# ── Configuration ─────────────────────────────────────────────────────────────

MAX_SPEED  = 2000
DEADZONE   = 0.08
SEND_HZ    = 50
CMD_PORT   = 5000

AXIS_LX = 0
AXIS_LY = 1
AXIS_RX = 2

BTN_CROSS   = 0
BTN_OPTIONS = 9


# ── Helpers ───────────────────────────────────────────────────────────────────

def load_ip() -> str:
    ip_path = os.path.join(os.path.dirname(__file__), "IP.txt")
    with open(ip_path) as f:
        return f.read().strip()


def deadzone(v: float) -> float:
    return 0.0 if abs(v) < DEADZONE else v


def clamp(v: int, lo: int = -4095, hi: int = 4095) -> int:
    return max(lo, min(hi, v))


def mecanum(lx: float, ly: float, rx: float) -> tuple:
    vx = lx * MAX_SPEED
    vy = -ly * MAX_SPEED
    vr = rx * MAX_SPEED
    return (
        clamp(int(vy + vx + vr)),
        clamp(int(vy - vx + vr)),
        clamp(int(vy - vx - vr)),
        clamp(int(vy + vx - vr)),
    )


def motor_cmd(lf, lr, rf, rr) -> bytes:
    return f"CMD_MOTOR#{lf}#{lr}#{rf}#{rr}\n".encode("utf-8")


STOP = b"CMD_MOTOR#0#0#0#0\n"


# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    ip = load_ip()
    print(f"[vee-nerv] Connecting to {ip}:{CMD_PORT} …")

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(5)
    try:
        sock.connect((ip, CMD_PORT))
    except OSError as e:
        print(f"[vee-nerv] Connection failed: {e}")
        sys.exit(1)
    sock.settimeout(None)
    print("[vee-nerv] Connected.")

    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print("[vee-nerv] No controller found.")
        sock.close()
        sys.exit(1)

    joy = pygame.joystick.Joystick(0)
    joy.init()
    print(f"[vee-nerv] Controller: {joy.get_name()}")
    print("[vee-nerv] Left stick=move | Right X=rotate | ✕=stop | Options=quit")

    interval = 1.0 / SEND_HZ
    prev = None

    try:
        while True:
            t0 = time.monotonic()
            pygame.event.pump()

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return

            if joy.get_button(BTN_OPTIONS):
                break

            if joy.get_button(BTN_CROSS):
                sock.sendall(STOP)
                prev = STOP
                time.sleep(interval)
                continue

            lx = deadzone(joy.get_axis(AXIS_LX))
            ly = deadzone(joy.get_axis(AXIS_LY))
            rx = deadzone(joy.get_axis(AXIS_RX))

            cmd = motor_cmd(*mecanum(lx, ly, rx))
            if cmd != prev:
                sock.sendall(cmd)
                prev = cmd

            time.sleep(max(0.0, interval - (time.monotonic() - t0)))

    except KeyboardInterrupt:
        pass
    finally:
        try:
            sock.sendall(STOP)
        except OSError:
            pass
        sock.close()
        pygame.quit()


if __name__ == "__main__":
    main()

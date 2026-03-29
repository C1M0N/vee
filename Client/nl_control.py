#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
自然语言控制台（在 Mac/PC 上运行）

连接树莓派的 LLM 控制服务，发送自然语言指令控制小车。
小车执行完所有动作后回复 DONE，然后等待下一条指令。

用法：
  python3 Code/Client/nl_control.py
  python3 Code/Client/nl_control.py --ip 192.168.1.100

示例指令：
  往前走2米
  右转90度然后前进1米
  向左平移50厘米后掉头走3米
  停止
"""

import argparse
import os
import socket
import sys

LLM_PORT = 5002


def load_ip() -> str:
    ip_path = os.path.join(os.path.dirname(__file__), 'IP.txt')
    with open(ip_path) as f:
        return f.read().strip()


def main():
    parser = argparse.ArgumentParser(description='自然语言控制小车')
    parser.add_argument('--ip', default=None, help='树莓派 IP（默认读 IP.txt）')
    args = parser.parse_args()

    try:
        ip = args.ip or load_ip()
    except FileNotFoundError:
        print("错误：找不到 IP.txt，请用 --ip 192.168.x.x 指定树莓派地址")
        sys.exit(1)

    print(f"[nl] 连接 {ip}:{LLM_PORT} …")
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(10)
    try:
        sock.connect((ip, LLM_PORT))
    except OSError as e:
        print(f"[nl] 连接失败：{e}")
        print(f"[nl] 请确认树莓派上已运行：sudo python3 Code/Server/robot_agent.py")
        sys.exit(1)
    sock.settimeout(None)

    print("[nl] 已连接。\n")
    print("  输入自然语言指令，小车执行完毕后显示 DONE 再输入下一条")
    print("  输入 quit 或 Ctrl-C 退出\n")

    buf = b''
    try:
        while True:
            try:
                text = input(">>> ").strip()
            except EOFError:
                break

            if not text:
                continue
            if text.lower() in ('quit', 'exit', 'q', '退出'):
                break

            sock.sendall((text + '\n').encode('utf-8'))

            # 持续接收回应，直到收到 DONE 或 ERROR 行
            done = False
            while not done:
                try:
                    chunk = sock.recv(4096)
                except OSError:
                    print("[nl] 连接断开")
                    sys.exit(0)

                if not chunk:
                    print("[nl] 服务端断开连接")
                    sys.exit(0)

                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    msg = line.decode('utf-8').strip()
                    if not msg:
                        continue
                    print(f"  {msg}")
                    if msg == 'DONE' or msg.startswith('ERROR'):
                        done = True
                        break

    except KeyboardInterrupt:
        print()
    finally:
        try:
            sock.close()
        except OSError:
            pass
        print("[nl] 已断开。")


if __name__ == '__main__':
    main()

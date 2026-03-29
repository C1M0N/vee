#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
麦轮小车运动标定程序
在树莓派上运行：sudo python3 Code/Server/calibrate.py

流程：
  1. 每个动作跑固定时间（TEST_DURATION 秒）
  2. 用尺子量实际距离 / 量角器量实际角度
  3. 程序计算标定值并写回 llm_control.py
"""

import os
import re
import time

from motor import Ordinary_Car

# ── 配置 ──────────────────────────────────────────────────────────────────────
TEST_DURATION = 3.0   # 每次测试运动的秒数（越长测量越准，但需要更大空地）
EXEC_SPEED    = 1500  # 与 llm_control.py 保持一致

LLM_CONTROL   = os.path.join(os.path.dirname(__file__), 'llm_control.py')

# ── 颜色输出 ──────────────────────────────────────────────────────────────────
def green(s):  return f"\033[92m{s}\033[0m"
def yellow(s): return f"\033[93m{s}\033[0m"
def cyan(s):   return f"\033[96m{s}\033[0m"
def bold(s):   return f"\033[1m{s}\033[0m"


# ── 运动函数 ──────────────────────────────────────────────────────────────────
def run_test(motor, d1, d2, d3, d4, duration):
    """倒计时提示后运动 duration 秒"""
    for i in (3, 2, 1):
        print(f"  {yellow(str(i))}…", end=' ', flush=True)
        time.sleep(1)
    print(green("开始！"))
    motor.set_motor_model(d1, d2, d3, d4)
    time.sleep(duration)
    motor.set_motor_model(0, 0, 0, 0)
    print(green(f"  停止（运动了 {duration} 秒）"))


def ask_measurement(prompt_text, unit) -> float:
    """让用户输入测量值，返回浮点数"""
    while True:
        raw = input(f"  {prompt_text}（{unit}）: ").strip()
        try:
            v = float(raw)
            if v > 0:
                return v
            print("  请输入正数")
        except ValueError:
            print("  请输入数字，例如：1.23")


def confirm(prompt_text) -> bool:
    while True:
        r = input(f"  {prompt_text} [y/n]: ").strip().lower()
        if r in ('y', 'yes', '是', ''):
            return True
        if r in ('n', 'no', '否'):
            return False


# ── 写回 llm_control.py ───────────────────────────────────────────────────────
def update_llm_control(fwd, strafe, turn):
    with open(LLM_CONTROL, 'r', encoding='utf-8') as f:
        src = f.read()

    src = re.sub(r'(FORWARD_MPS\s*=\s*)[\d.]+', f'\\g<1>{fwd:.3f}', src)
    src = re.sub(r'(STRAFE_MPS\s*=\s*)[\d.]+',  f'\\g<1>{strafe:.3f}', src)
    src = re.sub(r'(TURN_DPS\s*=\s*)[\d.]+',    f'\\g<1>{turn:.1f}', src)

    with open(LLM_CONTROL, 'w', encoding='utf-8') as f:
        f.write(src)

    print(green(f"  llm_control.py 已更新："))
    print(f"    FORWARD_MPS = {fwd:.3f}")
    print(f"    STRAFE_MPS  = {strafe:.3f}")
    print(f"    TURN_DPS    = {turn:.1f}")


# ── 主程序 ────────────────────────────────────────────────────────────────────
def main():
    print()
    print(bold("=" * 52))
    print(bold("  麦轮小车运动标定"))
    print(bold("=" * 52))
    print(f"  测试速度：EXEC_SPEED = {EXEC_SPEED}")
    print(f"  每次运动时长：{TEST_DURATION} 秒")
    print()
    print("  准备工作：")
    print("  · 把小车放在平整空地上，周围留足空间")
    print("  · 准备一把卷尺（或量距 App）")
    print("  · 旋转测试需要量角器或在地上画标记")
    print()
    input("  准备好后按 Enter 开始 → ")

    motor = Ordinary_Car()
    s = EXEC_SPEED
    results = {}

    try:
        # ── 1. 前进测试 ────────────────────────────────────────────────────────
        print()
        print(cyan(bold("【1/3】前进标定")))
        print(f"  小车将向前直行 {TEST_DURATION} 秒，请标记起点和终点后量距离。")
        print("  提示：在地板贴胶布标记起点，运动结束后量到停止位置的距离。")
        print()
        input("  小车已摆好位置，按 Enter 开始倒计时 → ")
        run_test(motor, s, s, s, s, TEST_DURATION)
        dist_fwd = ask_measurement("请量出实际前进距离", "米，例如 0.85")
        fwd_mps  = dist_fwd / TEST_DURATION
        print(f"  → FORWARD_MPS = {fwd_mps:.3f} 米/秒")
        results['forward'] = fwd_mps
        input("  把小车移回起点，按 Enter 继续 → ")

        # ── 2. 平移测试 ────────────────────────────────────────────────────────
        print()
        print(cyan(bold("【2/3】横向平移标定")))
        print(f"  小车将向右平移 {TEST_DURATION} 秒，请量横向位移。")
        print("  提示：麦轮平移时车身不会旋转，沿垂直于车头方向量距。")
        print()
        input("  按 Enter 开始 → ")
        run_test(motor, s, -s, -s, s, TEST_DURATION)
        dist_strafe = ask_measurement("请量出实际横移距离", "米，例如 0.60")
        strafe_mps  = dist_strafe / TEST_DURATION
        print(f"  → STRAFE_MPS = {strafe_mps:.3f} 米/秒")
        results['strafe'] = strafe_mps
        input("  把小车移回起点，按 Enter 继续 → ")

        # ── 3. 旋转测试 ────────────────────────────────────────────────────────
        print()
        print(cyan(bold("【3/3】旋转标定")))
        print(f"  小车将原地右转 {TEST_DURATION} 秒，请量实际旋转角度。")
        print("  提示：用胶布在地板标记车头初始朝向，运动后用量角器量偏转角。")
        print("        或者在地板画一个圆，估算转过的圈数 × 360°。")
        print()
        input("  按 Enter 开始 → ")
        run_test(motor, s, s, -s, -s, TEST_DURATION)
        deg_turn = ask_measurement("请量出实际旋转角度", "度，例如 175.0")
        turn_dps = deg_turn / TEST_DURATION
        print(f"  → TURN_DPS = {turn_dps:.1f} 度/秒")
        results['turn'] = turn_dps

    except KeyboardInterrupt:
        print("\n  已中止标定。")
        motor.set_motor_model(0, 0, 0, 0)
        motor.close()
        return

    finally:
        motor.set_motor_model(0, 0, 0, 0)
        motor.close()

    # ── 结果汇总 ───────────────────────────────────────────────────────────────
    print()
    print(bold("=" * 52))
    print(bold("  标定结果汇总"))
    print(bold("=" * 52))
    print(f"  FORWARD_MPS = {results['forward']:.3f}  （前进速度 米/秒）")
    print(f"  STRAFE_MPS  = {results['strafe']:.3f}  （平移速度 米/秒）")
    print(f"  TURN_DPS    = {results['turn']:.1f}  （旋转速度 度/秒）")
    print()

    if confirm("是否将以上数值写入 llm_control.py？"):
        try:
            update_llm_control(results['forward'], results['strafe'], results['turn'])
            print()
            print(green("  完成！重启 llm_control.py 后生效。"))
        except Exception as e:
            print(f"  写入失败：{e}")
            print("  请手动修改 llm_control.py 中的对应参数。")
    else:
        print("  未写入。如需手动修改，编辑 llm_control.py 中：")
        print(f"    FORWARD_MPS = {results['forward']:.3f}")
        print(f"    STRAFE_MPS  = {results['strafe']:.3f}")
        print(f"    TURN_DPS    = {results['turn']:.1f}")

    print()


if __name__ == '__main__':
    main()

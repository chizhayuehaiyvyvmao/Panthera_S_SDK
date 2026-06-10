#!/usr/bin/env python3
"""
位置速度控制例程：先回零位，再在两个位置之间循环运动
完成或中途停止后自动返回零位
"""
import time
import numpy as np
from Panthera_lib import Panthera

# ========== 可调参数 ==========
DURATION     = 600.0  # 总运动持续时间（秒），设为 float('inf') 则一直循环
CONTROL_RATE = 2000   # 控制频率 Hz
CYCLE_TIME   = 1.0   # 单次来回周期（秒），越大越慢
# ==============================

def main():
    dt = 1.0 / CONTROL_RATE

    pos_a = np.array([0.0, 0.5,  0.5,  0.2, 0.0, 0.0])
    pos_b = np.array([0.0, 1.9,  1.75, 0.2, 0.0, 0.0])

    # 正弦插值在两点之间循环：t=0 从 pos_a 出发
    center = (pos_a + pos_b) / 2.0
    amp    = (pos_b - pos_a) / 2.0
    omega  = 2 * np.pi / CYCLE_TIME

    print(f"\n开始循环运动，持续 {DURATION} 秒，控制频率 {CONTROL_RATE} Hz，周期 {CYCLE_TIME} 秒")
    print("按 Ctrl+C 可提前停止\n")

    start_time = time.time()
    step = 0

    while (time.time() - start_time) < DURATION:
        loop_start = time.time()
        t = time.time() - start_time

        pos = center + amp * np.sin(omega * t - np.pi / 2)
        vel = amp * omega * np.cos(omega * t - np.pi / 2)

        robot.Joint_Pos_Vel(pos, vel, max_torque, iswait=False)

        if step % CONTROL_RATE == 0:
            print(f"\r时间: {t:.1f}s / {DURATION}s  J2: {pos[1]:.3f}  J3: {pos[2]:.3f}", end="", flush=True)

        step += 1
        elapsed = time.time() - loop_start
        if elapsed < dt:
            time.sleep(dt - elapsed)

    print("\n\n运动完成，返回零位...")

if __name__ == "__main__":
    robot = Panthera()

    zero_pos = [0.0] * robot.motor_count
    vel_slow = [0.5] * robot.motor_count
    vel = [3.0] * robot.motor_count
    max_torque = [21.0, 36.0, 36.0, 21.0, 10.0, 10.0]

    print("\n[1] 回零位...")
    robot.Joint_Pos_Vel(zero_pos, vel_slow, max_torque, iswait=True)
    time.sleep(1)

    print("\n[2] 移动到起始位置...")
    robot.Joint_Pos_Vel([0.0, 0.5, 0.5, 0.2, 0.0, 0.0], vel_slow, max_torque, iswait=True)
    time.sleep(1)

    try:
        main()
    except KeyboardInterrupt:
        print("\n\n程序被中断")
    except Exception as e:
        print(f"\n错误: {e}")
    finally:
        print("返回零位...")
        robot.Joint_Pos_Vel(zero_pos, vel_slow, max_torque, iswait=True)
        print("已回零位")

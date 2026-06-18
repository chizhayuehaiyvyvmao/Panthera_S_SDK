#!/usr/bin/env python3
"""
重力补偿程序
仅补偿重力项
"""
import time
import numpy as np
from Panthera_lib import Panthera


CONTROL_PERIOD = 0.002
LOG_INTERVAL = 0.5
GRIPPER_INTERVAL = 0.2
last_log_time = 0.0
last_gripper_time = 0.0
last_overrun_log_time = 0.0


def main():
    global last_log_time, last_gripper_time, last_overrun_log_time
    loop_start = time.monotonic()
    robot.send_get_motor_state_cmd()
    robot.motor_send_cmd()
    pos = robot.get_current_pos()
    urdf_q = np.asarray(pos)
    tor = robot.get_Gravity(urdf_q)  # 调用函数获取重力补偿力矩
    # 力矩限幅（基于电机规格）
    tau_limit = np.asarray(robot.max_torque)
    tor = np.clip(tor, -tau_limit, tau_limit)
    robot.pos_vel_tqe_kp_kd(zero_pos, zero_vel, tor, zero_kp, zero_kd)
    now = time.monotonic()
    if now - last_gripper_time >= GRIPPER_INTERVAL:
        robot.gripper_control_MIT(0,0,0,0,0)
        last_gripper_time = now
    if now - last_log_time >= LOG_INTERVAL:
        last_log_time = now
        print(f"当前位置：", pos)
        print(f"URDF计算角：", urdf_q)
        print(f"角度差值：", urdf_q - np.asarray(pos))
        print(f"重力补偿力矩：", tor)
    elapsed = time.monotonic() - loop_start
    if elapsed > CONTROL_PERIOD and now - last_overrun_log_time >= 1.0:
        last_overrun_log_time = now
        print(f"控制周期超时：{elapsed * 1000:.2f} ms")
    time.sleep(max(0.0, CONTROL_PERIOD - elapsed))
    #结束后电机会自动掉电，请注意安全！！

if __name__ == "__main__":
    robot = Panthera()
    # 创建零位置和零速度数组
    zero_pos = [0.0] * robot.motor_count
    zero_vel = [0.0] * robot.motor_count
    zero_kp = [0.0] * robot.motor_count
    zero_kd = [0.0] * robot.motor_count
    zero_tor = [0.0] * robot.motor_count #调试使用
    try:
        while(1):
            main()
    except KeyboardInterrupt:
        # 不加这行电机在程序停止后也会掉电
        # robot.set_stop()
        print("\n\n程序被中断")
        print("\n\n所有电机已停止")
    except Exception as e:
        print(f"\n错误: {e}")

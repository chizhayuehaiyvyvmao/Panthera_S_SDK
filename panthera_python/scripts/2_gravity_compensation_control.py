#!/usr/bin/env python3
"""
重力补偿程序
仅补偿重力项
"""
import time
import numpy as np
from Panthera_lib import Panthera


# 电机读数/力矩到 URDF 坐标的方向映射。
# Mini 当前先不反 joint2：之前反号后大臂托不起来，说明至少 joint2 力矩方向不能这样改。
MOTOR_TO_URDF_SIGN = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])

# 使用和现有重力/摩擦补偿脚本一致的重力补偿增益。
GRAVITY_GAIN = np.array([0.9, 0.8, 0.8, 0.7, 0.5, 0.9])

# Python 循环和总线不是严格实时的，直接发送跳变力矩会有顶手/卡顿感。
CONTROL_PERIOD = 0.002
TORQUE_FILTER_ALPHA = 0.2
TORQUE_RATE_LIMIT = np.array([20.0, 20.0, 20.0, 10.0, 2.0, 2.0])
LOG_INTERVAL = 0.2
GRIPPER_INTERVAL = 0.2


def motor_to_urdf_joint(values):
    return np.asarray(values) * MOTOR_TO_URDF_SIGN


def urdf_to_motor_torque(values):
    return np.asarray(values) * MOTOR_TO_URDF_SIGN


def smooth_torque(target_tor):
    global filtered_tor, last_update_time

    now = time.monotonic()
    if last_update_time is None:
        dt = CONTROL_PERIOD
        filtered_tor = np.zeros_like(target_tor)
    else:
        dt = min(max(now - last_update_time, CONTROL_PERIOD), 0.02)
    last_update_time = now

    low_pass_tor = filtered_tor + TORQUE_FILTER_ALPHA * (target_tor - filtered_tor)
    max_step = TORQUE_RATE_LIMIT[: len(target_tor)] * dt
    filtered_tor = filtered_tor + np.clip(low_pass_tor - filtered_tor, -max_step, max_step)
    return filtered_tor.copy()


def main():
    global last_log_time, last_gripper_time

    loop_start = time.monotonic()
    pos = robot.get_current_pos()
    tor_urdf = robot.get_Gravity(motor_to_urdf_joint(pos))  # 调用函数获取重力补偿力矩
    tor = GRAVITY_GAIN * urdf_to_motor_torque(tor_urdf)
    # 力矩限幅（基于电机规格）
    tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])
    tor = np.clip(tor, -tau_limit, tau_limit)
    tor_send = smooth_torque(tor)
    robot.pos_vel_tqe_kp_kd(zero_pos, zero_vel, tor_send, zero_kp, zero_kd)
    now = time.monotonic()
    if now - last_gripper_time >= GRIPPER_INTERVAL:
        robot.gripper_control_MIT(0,0,0,0,0)
        last_gripper_time = now
    if now - last_log_time >= LOG_INTERVAL:
        print(f"URDF重力补偿力矩：", tor_urdf)
        print(f"目标重力补偿力矩：", tor)
        print(f"发送重力补偿力矩：", tor_send)
        last_log_time = now
    time.sleep(max(0.0, CONTROL_PERIOD - (time.monotonic() - loop_start)))
    #结束后电机会自动掉电，请注意安全！！

if __name__ == "__main__":
    robot = Panthera()
    # 创建零位置和零速度数组
    zero_pos = [0.0] * robot.motor_count
    zero_vel = [0.0] * robot.motor_count
    zero_kp = [0.0] * robot.motor_count
    zero_kd = [0.0] * robot.motor_count
    zero_tor = [0.0] * robot.motor_count #调试使用
    filtered_tor = None
    last_update_time = None
    last_log_time = 0.0
    last_gripper_time = 0.0
    print(f"电机到URDF方向映射: {MOTOR_TO_URDF_SIGN}")
    print(f"重力补偿增益: {GRAVITY_GAIN}")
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

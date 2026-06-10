#!/usr/bin/env python3
"""
重力+摩擦力补偿程序
补偿重力项和摩擦力项
使用库伦摩擦 + 粘性摩擦模型
"""
import time
import numpy as np
from Panthera_lib import Panthera


# 电机坐标到URDF坐标的方向映射。
MOTOR_TO_URDF_SIGN = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
GRAVITY_GAIN = np.array([0.9, 0.8, 0.8, 0.7, 0.5, 0.9])
FRICTION_GAIN = np.array([0.5, 0.5, 0.5, 0.2, 0.0, 0.5])


CONTROL_PERIOD = 0.002
TORQUE_FILTER_ALPHA = 0.2
TORQUE_RATE_LIMIT = np.array([20.0, 20.0, 20.0, 10.0, 2.0, 2.0])
LOG_INTERVAL = 0.2


def motor_to_urdf_joint(values):
    return np.asarray(values) * MOTOR_TO_URDF_SIGN


def urdf_to_motor_torque(values):
    return np.asarray(values) * MOTOR_TO_URDF_SIGN


def smooth_torque(target_tor):
    global filtered_tau, last_update_time

    now = time.monotonic()
    if last_update_time is None:
        dt = CONTROL_PERIOD
        filtered_tau = np.zeros_like(target_tor)
    else:
        dt = min(max(now - last_update_time, CONTROL_PERIOD), 0.02)
    last_update_time = now

    low_pass_tau = filtered_tau + TORQUE_FILTER_ALPHA * (target_tor - filtered_tau)
    max_step = TORQUE_RATE_LIMIT[: len(target_tor)] * dt
    filtered_tau = filtered_tau + np.clip(low_pass_tau - filtered_tau, -max_step, max_step)
    return filtered_tau.copy()


def main():
    global last_log_time

    loop_start = time.monotonic()
    # 获取当前关节位置和速度
    pos = robot.get_current_pos()

    # 获取当前关节速度
    vel = robot.get_current_vel()

    # 获取重力补偿力矩：先转到URDF坐标计算，再转回电机坐标发送
    tau_gravity_urdf = robot.get_Gravity(motor_to_urdf_joint(pos))
    tau_gravity = GRAVITY_GAIN * urdf_to_motor_torque(tau_gravity_urdf)

    # 计算摩擦力补偿力矩（按电机速度方向补偿）
    tau_friction = FRICTION_GAIN * robot.get_friction_compensation(vel, Fc, Fv, vel_threshold)

    # 总补偿力矩 = 重力补偿 + 摩擦力补偿
    tau_total = tau_gravity + tau_friction

    # 力矩限幅（基于电机规格）
    tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])
    tau_total = np.clip(tau_total, -tau_limit, tau_limit)
    tau_send = smooth_torque(tau_total)

    # 发送控制指令
    robot.pos_vel_tqe_kp_kd(zero_pos, zero_vel, tau_send, zero_kp, zero_kd)

    # 打印信息
    now = time.monotonic()
    if now - last_log_time >= LOG_INTERVAL:
        print(f"速度: {vel}")
        print(f"URDF重力补偿: {tau_gravity_urdf}")
        print(f"重力补偿: {tau_gravity}")
        print(f"摩擦补偿: {tau_friction}")
        print(f"目标总补偿力矩: {tau_total}")
        print(f"发送总补偿力矩: {tau_send}")
        print("-" * 60)
        last_log_time = now

    time.sleep(max(0.0, CONTROL_PERIOD - (time.monotonic() - loop_start)))


if __name__ == "__main__":
    robot = Panthera()

    # ==================== 摩擦参数配置 ====================
    # 注意：这些参数需要根据实际机器人进行辨识和调整

    # 库伦摩擦系数 Fc (Nm) - 恒定摩擦力，与速度大小无关
    # 建议初始值：较小的关节用较小值，较大的关节用较大值
    # 参数辨识方法：让关节以极低速度匀速运动，测量所需的最小恒定力矩
    Fc = np.array([
        0.20,  # 关节1
        0.15,  # 关节2
        0.15,  # 关节3
        0.15,  # 关节4
        0.04, # 关节5
        0.04  # 关节6
    ])

    # 粘性摩擦系数 Fv (Nm·s/rad) - 线性速度相关摩擦系数
    # 建议初始值：通常比库伦摩擦小一个数量级
    # 参数辨识方法：让关节以不同速度匀速运动，测量力矩-速度曲线的斜率
    Fv = np.array([
        0.06,  # 关节1
        0.06,   # 关节2
        0.06,   # 关节3
        0.03,  # 关节4
        0.02,  # 关节5
        0.02   # 关节6
    ])

    # 速度阈值 (rad/s) - 低于此速度时不使用库伦摩擦项
    # 建议值：0.01-0.05 rad/s
    vel_threshold = 0.02

    # ====================================================

    # 创建零位置、速度、刚度、阻尼数组
    zero_pos = [0.0] * robot.motor_count
    zero_vel = [0.0] * robot.motor_count
    zero_kp = [0.0] * robot.motor_count
    zero_kd = [0.0] * robot.motor_count
    filtered_tau = None
    last_update_time = None
    last_log_time = 0.0

    print("=" * 60)
    print("重力 + 摩擦力补偿控制启动")
    print("=" * 60)
    print(f"库伦摩擦系数 Fc: {Fc}")
    print(f"粘性摩擦系数 Fv: {Fv}")
    print(f"速度阈值: {vel_threshold} rad/s")
    print(f"电机到URDF方向映射: {MOTOR_TO_URDF_SIGN}")
    print(f"重力补偿增益: {GRAVITY_GAIN}")
    print(f"摩擦补偿增益: {FRICTION_GAIN}")
    print("=" * 60)
    print("\n按 Ctrl+C 停止程序\n")

    try:
        while True:
            main()
    except KeyboardInterrupt:
        # robot.set_stop()
        print("\n\n程序被中断")
        print("所有电机已停止")
    except Exception as e:
        # robot.set_stop()
        print(f"\n错误: {e}")
        print("所有电机已停止")

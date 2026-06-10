#!/usr/bin/env python3
import os
import sys
import tty
import termios

parent_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.append(parent_dir)
import hightorque_robot as htr

CONFIG_PATH = os.path.join(parent_dir, "robot_param/motor_param/robot_config_acm2.yaml")

def get_char():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    if ch == '\x03':  # Ctrl+C in raw mode
        raise KeyboardInterrupt
    return ch

if __name__ == "__main__":
    robot = htr.Robot(CONFIG_PATH)
    motor = robot.get_motors()[0]

    pos = 0.0
    STEP = 0.2  # rad per keypress

    print("N=正转  M=反转  Q=退出")
    print(f"当前目标位置: {pos:.2f} rad")

    while True:
        ch = get_char().lower()
        if ch == 'q':
            break
        elif ch == 'n':
            pos += STEP
        elif ch == 'm':
            pos -= STEP
        else:
            continue

        motor.position(pos)
        robot.motor_send_cmd()
        print(f"目标位置: {pos:.2f} rad")

    robot.set_stop()
    print("已停止")

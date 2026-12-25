#!/usr/bin/env python3
# Copyright (c) 2019, The Personal Robotics Lab, The MuSHR Team, The Contributors of MuSHR
# License: BSD 3-Clause.
"""
    窗口键盘遥控阿克曼 / 三轮车: 按住 WASD 行驶, 松开停车, Q 退出
    ---原来的 ackermann_teleop.py 改成 rclpy 写法
"""
from tkinter import Frame, Label, Tk

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node

UP = "w"
LEFT = "a"
DOWN = "s"
RIGHT = "d"
QUIT = "q"


class AckermannTeleop(Node):
    def __init__(self, name):
        super().__init__(name)
        self.get_logger().info("This is a AckermannTeleop.")
        self.declare_parameter("speed", 2.0)
        self.declare_parameter("max_steering_angle", 0.6)
        self.speed = self.get_parameter("speed").value
        self.max_steering_angle = self.get_parameter("max_steering_angle").value

        self.keys = {UP: False, LEFT: False, DOWN: False, RIGHT: False}
        # 松开所有按键后再发一次 0, 然后就不再发, 不和导航抢控制
        self.control = False
        self.release_timers = {}
        self.ackermann_pub_ = self.create_publisher(AckermannDriveStamped, "ackermann_cmd_mux/output", 1)

        self.root = Tk()
        self.root.title("ackermann_teleop")
        frame = Frame(self.root, width=100, height=100)
        frame.bind("<KeyPress>", self.keydown)
        frame.bind("<KeyRelease>", self.keyup)
        frame.pack()
        frame.focus_set()
        Label(
            frame,
            height=10,
            width=30,
            text="Focus on this window\nand use the WASD keys\nto drive the car.\n\nPress Q to quit",
        ).pack()
        self.root.after(100, self.on_timer)

    def keydown(self, event):
        key = event.keysym.lower()
        if key == QUIT:
            self.root.destroy()
            return
        if key not in self.keys:
            return
        # 按住不放时系统会反复产生 松开+按下, 取消还没生效的松开就不会一顿一顿
        timer = self.release_timers.pop(key, None)
        if timer is not None:
            self.root.after_cancel(timer)
        self.keys[key] = True
        opposite = {UP: DOWN, DOWN: UP, LEFT: RIGHT, RIGHT: LEFT}[key]
        self.keys[opposite] = False
        self.control = True

    def keyup(self, event):
        key = event.keysym.lower()
        if key in self.keys:
            self.release_timers[key] = self.root.after(50, lambda: self.release(key))

    def release(self, key):
        self.release_timers.pop(key, None)
        self.keys[key] = False
        self.control = True

    def on_timer(self):
        if not rclpy.ok():
            self.root.destroy()
            return
        rclpy.spin_once(self, timeout_sec=0.0)
        if self.control:
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.drive.speed = self.speed * (self.keys[UP] - self.keys[DOWN])
            msg.drive.steering_angle = self.max_steering_angle * (self.keys[LEFT] - self.keys[RIGHT])
            self.ackermann_pub_.publish(msg)
            self.control = any(self.keys.values())
        self.root.after(100, self.on_timer)

    def stop(self):
        # 按着键退出时要停车
        if self.control and rclpy.ok():
            self.ackermann_pub_.publish(AckermannDriveStamped())


def main():
    rclpy.init()
    node = AckermannTeleop("ackermann_teleop")
    try:
        node.root.mainloop()
    except KeyboardInterrupt:
        pass
    node.stop()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

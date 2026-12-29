#!/usr/bin/env python3
"""
    调度自动测试: 在 Gazebo 的五层楼里, 让一台机器人按调度的安排干活、充电, 最后列一张表
    ---先启动 xju_simu 的 elevator_world_launch.py、xju_elevator 的 elevator_launch.py 和 xju_scheduler 的 scheduler_launch.py
    ---检查: 任务都做完了; 急件插到前面; 每件做完时确实在那一层; 没有活就回去充电; 电量没有低于底线
"""
import argparse
import os
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from xju_interfaces.msg import FloorState, ScheduledRobot, ScheduledTask, SchedulerState
from xju_interfaces.srv import AddTask

# 过几秒提出来, 名字, 缓急, 从哪里取, 送到哪里, 在取货的地方停多久 s, 多久之内要做完 s
# 位置是那一层地图里的坐标 x, y, 朝向
URGENT, NORMAL, FLEXIBLE = ScheduledTask.URGENT, ScheduledTask.NORMAL, ScheduledTask.FLEXIBLE
TASKS = [
    (0, "文件", NORMAL, ("F1", 3.55, -4.2, 0.0), ("F3", 3.43, -4.95, 2.09), 10, 1800),
    (5, "巡检五楼", FLEXIBLE, ("F5", 0.5, 2.0, 0.0), None, 30, 1500),
    (30, "急件", URGENT, ("F1", 1.0, 0.0, 0.0), ("F5", -2.8, -2.2, 0.0), 10, 600),
    (60, "退货", NORMAL, ("F4", 3.44, 2.45, -2.62), ("F1", 3.55, -4.2, 0.0), 10, 1800),
]
# 前面的都做完、开始充电以后再提
LATER = (0, "补货", NORMAL, ("F1", 1.0, 0.0, 0.0), ("F2", -1.0, 1.5, 1.57), 10, 1800)
KINDS = {URGENT: "急件", NORMAL: "普通", FLEXIBLE: "不急"}


class SchedulerTrial(Node):
    def __init__(self):
        super().__init__("scheduler_trial", parameter_overrides=[Parameter("use_sim_time", value=True)])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tasks = {}
        self.order = []           # 按做完的先后
        self.robot = None
        self.floor = ""
        self.floor_at_end = {}
        self.lowest = 1.0
        self.charged = False
        self.client = self.create_client(AddTask, "scheduler/add_task")
        self.create_subscription(SchedulerState, "scheduler/state", self.state_cb, latched)
        self.create_subscription(FloorState, "elevator/floor_state", self.floor_cb, latched)

    def get_time(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def floor_cb(self, msg):
        self.floor = msg.name

    def state_cb(self, msg):
        for task in msg.tasks:
            if task.status in (ScheduledTask.DONE, ScheduledTask.FAILED) and task.id not in self.floor_at_end:
                self.floor_at_end[task.id] = self.floor
                self.order.append(task.id)
            self.tasks[task.id] = task
        self.robot = msg.robots[0]
        if self.robot.status != ScheduledRobot.OFFLINE:
            self.lowest = min(self.lowest, self.robot.battery)
        self.charged = self.charged or self.robot.status == ScheduledRobot.CHARGING

    def log(self, text):
        print("[%6.1f] %s" % (self.get_time(), text), flush=True)

    def wait(self, condition, timeout):
        """timeout 是仿真里的时间 s"""
        start, wall = self.get_time(), time.time()
        while not condition():
            time.sleep(0.2)
            if self.get_time() - start > timeout or time.time() - wall > 5 * timeout + 60:
                return False
        return True

    def add(self, item):
        _, name, urgency, source, target, load, due = item
        request = AddTask.Request(name=name, urgency=urgency, from_floor=source[0], load_time=float(load), unload_time=10.0, due=float(due))
        request.from_pose.x, request.from_pose.y, request.from_pose.yaw = (float(v) for v in source[1:])
        if target is not None:
            request.to_floor = target[0]
            request.to_pose.x, request.to_pose.y, request.to_pose.yaw = (float(v) for v in target[1:])
        future = self.client.call_async(request)
        self.wait(future.done, 20)
        ok = future.done() and future.result().success
        self.log("提出 %s: %s" % (name, "编号 %d" % future.result().id if ok else "没有收下"))
        return future.result().id if ok else -1

    def all_done(self, ids):
        return all(i in self.floor_at_end for i in ids)

    def run(self):
        if not self.wait(lambda: self.client.service_is_ready() and self.robot is not None and
                         self.robot.status == ScheduledRobot.IDLE and self.floor != "", 300):
            self.log("没有准备好: 调度、电量或者楼层没有收到")
            return False
        start, ids, wanted = self.get_time(), [], {}
        for item in TASKS:
            self.wait(lambda: self.get_time() - start >= item[0], 600)
            ids.append(self.add(item))
            wanted[ids[-1]] = item
        done = self.wait(lambda: self.all_done(ids), 1800)
        # 没有活了, 应该自己回去充电。规则法马上就去, 强化学习会等到电量低一些
        went = self.wait(lambda: self.robot.status == ScheduledRobot.CHARGING, 1200)
        self.log("回去充电: %s, 电量 %.0f%%" % ("是" if went else "没有", 100 * self.robot.battery))
        ids.append(self.add(LATER))
        wanted[ids[-1]] = LATER
        done = self.wait(lambda: self.all_done(ids), 1800) and done

        print("\n| 任务 | 缓急 | 路线 | 用时 | 结果 |\n| --- | --- | --- | --- | --- |")
        passed = done and went and self.lowest > 0.1
        for i in ids:
            task = self.tasks.get(i)
            if task is None or i not in self.floor_at_end:
                print("| %s | | | | **没做完** |" % wanted[i][1])
                passed = False
                continue
            finished = task.finished.sec + task.finished.nanosec * 1e-9
            created = task.created.sec + task.created.nanosec * 1e-9
            due = task.due.sec + task.due.nanosec * 1e-9
            place = self.floor_at_end[i] == task.to_floor
            good = task.status == ScheduledTask.DONE and place and finished <= due
            passed = passed and good
            print("| %s | %s | %s->%s | %.0f s | %s |" % (
                task.name, KINDS[task.urgency], task.from_floor, task.to_floor, finished - created,
                "准时" if good else "**%s**" % ("在 %s, 不对" % self.floor_at_end[i] if not place else "晚了或者失败")))
        names = [self.tasks[i].name for i in self.order]
        # 急件是第三个提出来的, 当时第一件已经开始做了, 所以应该第二个做完
        early = "急件" in names and names.index("急件") <= 1
        passed = passed and early
        print("做完的先后: %s; 急件%s插到前面; 最低电量 %.0f%%" % ("、".join(names), "" if early else "没有", 100 * self.lowest))
        print("通过" if passed else "**失败**", flush=True)
        return passed


def main():
    argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter).parse_known_args()
    rclpy.init()
    node = SchedulerTrial()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    passed = node.run()
    # 另一个线程还在收消息, 直接退出
    os._exit(0 if passed else 1)


if __name__ == "__main__":
    main()

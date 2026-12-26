#!/usr/bin/env python3
"""
    乘梯自动测试: 在仿真里让机器人一趟一趟地坐电梯, 每一趟让不同的传感器出故障, 最后列一张表
    ---先启动 xju_simu 的 elevator_world_launch.py 和 xju_elevator 的 elevator_launch.py
    ---机器人从一楼出发, 每个项目都从现在所在的楼层开始, 所以可以任意组合
"""
import argparse
import math
import os
import sys
import threading
import time
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import Float32Array
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from xju_interfaces.action import GoToFloor
from xju_interfaces.msg import ElevatorPrompt, FloorState, SensorHealth
from xju_interfaces.srv import SetFault

# 每一层的目标位置, 世界坐标 x, y, 朝向(度)
GOALS = {"F1": (0.0, 0.0, 0.0), "F2": (0.5, 0.0, 180.0), "F3": (-0.5, -3.0, 90.0)}

# 项目: 说明, 目标楼层, 故障。目标楼层写 far 表示离现在最远的那一层
# 故障: (什么时候, 过几秒, 传感器, 方式, 数值)。时候是 start 或者流程里的一个阶段, 见 elevator_coordinator_node 的说明
CASES = {
    "up": ("正常, 去三楼", "F3", []),
    "down": ("正常, 去一楼", "F1", []),
    "middle": ("正常, 去二楼", "F2", []),
    "laser_lost": ("二维激光从头就没有数据", "far", [("start", 0, "laser", "drop", 0)]),
    "laser_frozen": ("在轿厢里时二维激光卡死", "far", [("WAIT_FLOOR", 1, "laser", "freeze", 0)]),
    "laser_blocked": ("在轿厢里时二维激光被挡住", "far", [("WAIT_FLOOR", 1, "laser", "block", 0)]),
    "lidar3d_lost": ("三维激光从头就没有数据", "far", [("start", 0, "lidar3d", "drop", 0)]),
    "lidars_lost": ("在轿厢里时二维、三维激光都坏了", "far", [("WAIT_FLOOR", 1, "laser", "drop", 0), ("WAIT_FLOOR", 1, "lidar3d", "drop", 0)]),
    "lidars_lost_all": ("二维、三维激光从头就没有数据", "far", [("start", 0, "laser", "drop", 0), ("start", 0, "lidar3d", "drop", 0)]),
    "imu_lost": ("IMU 从头就没有数据", "far", [("start", 0, "imu", "drop", 0)]),
    "imu_lost_riding": ("电梯走到一半 IMU 坏了", "far", [("RIDING", 2, "imu", "drop", 0)]),
    "imu_frozen": ("在轿厢里时 IMU 卡死", "far", [("WAIT_FLOOR", 1, "imu", "freeze", 0)]),
    "imu_bias": ("在轿厢里时 IMU 读数偏了 3 m/s2", "far", [("WAIT_FLOOR", 1, "imu", "bias", 3.0)]),
    "barometer_lost": ("气压计从头就没有数据", "far", [("start", 0, "barometer", "drop", 0)]),
    "barometer_lost_riding": ("电梯走到一半气压计坏了", "far", [("RIDING", 2, "barometer", "drop", 0)]),
    "barometer_drift": ("乘梯时气压计每秒漂 5 Pa", "far", [("RIDING", 0, "barometer", "drift", 5.0)]),
    "imu_barometer_lost": ("IMU 和气压计从头就没有数据", "far", [("start", 0, "imu", "drop", 0), ("start", 0, "barometer", "drop", 0)]),
    "imu_barometer_lost_riding": ("电梯走到一半 IMU 和气压计都坏了", "far", [("RIDING", 2, "imu", "drop", 0), ("RIDING", 2, "barometer", "drop", 0)]),
    "imu_barometer_camera_lost": ("IMU、气压计、相机从头就没有数据", "far",
                                  [("start", 0, "imu", "drop", 0), ("start", 0, "barometer", "drop", 0), ("start", 0, "camera", "drop", 0)]),
    "camera_lost": ("相机从头就没有数据", "far", [("start", 0, "camera", "drop", 0)]),
    "camera_frozen": ("IMU、气压计坏了, 相机又卡在看得到这一层标签的画面上", "far",
                      [("start", 0, "imu", "drop", 0), ("start", 0, "barometer", "drop", 0), ("WAIT_FLOOR", 0, "camera", "freeze", 0)]),
    "ranging_lost": ("候梯时三种测距传感器全坏 20 s", "far",
                     [("WAIT_CALL", 1, "laser", "drop", 0), ("WAIT_CALL", 1, "lidar3d", "drop", 0), ("WAIT_CALL", 1, "camera", "drop", 0),
                      ("WAIT_CALL", 21, "all", "none", 0)]),
    "ranging_lost_cabin": ("在轿厢里时三种测距传感器全坏 30 s", "far",
                           [("RIDING", 1, "laser", "drop", 0), ("RIDING", 1, "lidar3d", "drop", 0), ("RIDING", 1, "camera", "drop", 0),
                            ("RIDING", 31, "all", "none", 0)]),
    "odom_lost": ("出电梯时里程计断了 15 s", "far", [("EXITING", 1, "odom", "drop", 0), ("EXITING", 16, "all", "none", 0)]),
    "odom_frozen": ("去候梯点的路上里程计卡死 15 s", "far", [("GO_WAITING", 4, "odom", "freeze", 0), ("GO_WAITING", 19, "all", "none", 0)]),
}


def get_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ElevatorTrial(Node):
    def __init__(self):
        super().__init__("elevator_trial", parameter_overrides=[Parameter("use_sim_time", value=True)])
        with open(os.path.join(get_package_share_directory("xju_simu"), "config", "elevator_building.yaml"), encoding="utf-8") as file:
            building = yaml.safe_load(file)
        self.floors = {floor["name"]: floor for floor in building["floors"]}
        self.names = list(self.floors)
        self.cabin = building["elevator"]["pose"]
        self.robot = None
        self.elevator_floor = 0
        self.robot_floor = 0
        self.stage = ""
        self.floor_state = None
        self.health = None
        self.prompts = []
        self.faults = []
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "sim/odom", self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(Float32Array, "elevator_sim/state", self.elevator_cb, 10)
        self.create_subscription(String, "elevator/stage", self.stage_cb, latched)
        self.create_subscription(ElevatorPrompt, "elevator/prompt", self.prompt_cb, 10)
        self.create_subscription(FloorState, "elevator/floor_state", lambda msg: setattr(self, "floor_state", msg), latched)
        self.create_subscription(SensorHealth, "sensor_health", lambda msg: setattr(self, "health", msg), latched)
        self.fault_client = self.create_client(SetFault, "set_fault")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.action_client = ActionClient(self, GoToFloor, "go_to_floor")
        self.create_timer(0.1, self.on_timer)
        self.start_time = 0.0

    # ---------- 话题 ----------
    def get_time(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, msg):
        p = msg.pose.pose
        self.robot = (p.position.x, p.position.y, get_yaw(p.orientation))
        if max(abs(p.position.x - self.cabin[0]), abs(p.position.y - self.cabin[1])) < 0.8:
            self.robot_floor = self.elevator_floor

    def elevator_cb(self, msg):
        self.elevator_floor = int(round(msg.data[3]))

    def stage_cb(self, msg):
        self.stage = msg.data
        try:
            error = self.get_localization_error()
            self.log(f"阶段 {msg.data}, 定位误差 {error[0]:.3f} m {error[1]:.1f} 度")
        except Exception:  # 刚启动时还没有 TF
            self.log(f"阶段 {msg.data}")
        for fault in self.faults:
            if fault["when"] == msg.data and fault["time"] is None:
                fault["time"] = self.get_time() + fault["delay"]

    def prompt_cb(self, msg):
        self.prompts.append(msg.type)
        self.log(f"机器人说: {msg.text}")

    def on_timer(self):
        for fault in self.faults:
            if fault["time"] is not None and not fault["done"] and self.get_time() >= fault["time"]:
                fault["done"] = True
                self.set_fault(*fault["args"])

    def log(self, text):
        print(f"  [{self.get_time() - self.start_time:6.1f}] {text}", flush=True)

    def set_fault(self, sensor, mode, value=0.0):
        self.fault_client.call_async(SetFault.Request(sensor=sensor, mode=mode, value=float(value)))
        self.log(f"故障 {sensor}: {mode}")

    # ---------- 等待, 时间按仿真时钟算 ----------
    def wait(self, condition, timeout):
        start = self.get_time()
        wall = time.time()
        while self.get_time() - start < timeout and time.time() - wall < timeout * 10.0:
            if condition():
                return True
            time.sleep(0.05)
        return False

    def is_ready(self):
        return (self.robot is not None and self.floor_state is not None and self.health is not None and
                self.action_client.server_is_ready() and self.fault_client.service_is_ready())

    def all_sensors_ok(self):
        return self.health is not None and all(state == SensorHealth.OK for state in self.health.states)

    def to_map(self, floor, x, y, yaw):
        """世界坐标换算成那一层的地图坐标"""
        ox, oy, oyaw = self.floors[floor]["map_origin"]
        oyaw = math.radians(oyaw)
        return ((x - ox) * math.cos(oyaw) + (y - oy) * math.sin(oyaw), -(x - ox) * math.sin(oyaw) + (y - oy) * math.cos(oyaw), wrap(yaw - oyaw))

    def get_localization_error(self):
        """定位和真实位置差多少"""
        t = self.buffer.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        x, y, yaw = self.to_map(self.names[self.robot_floor], *self.robot)
        return math.hypot(t.translation.x - x, t.translation.y - y), abs(math.degrees(wrap(get_yaw(t.rotation) - yaw)))

    # ---------- 一个项目 ----------
    def get_target(self, floor):
        if floor != "far":
            return floor
        here = self.robot_floor
        return max(self.names, key=lambda name: abs(self.names.index(name) - here))

    def run(self, name, timeout):
        description, floor, faults = CASES[name]
        self.start_time = self.get_time()
        self.prompts.clear()
        floor = self.get_target(floor)
        origin = self.names[self.robot_floor]
        print(f"\n===== {name}: {description}, {origin} -> {floor}", flush=True)
        self.set_fault("all", "none")
        if not self.wait(self.all_sensors_ok, 20.0):
            print("  有传感器一直没有恢复:", self.health.names, list(self.health.states), flush=True)
        self.start_time = self.get_time()
        self.faults = [{"when": when, "delay": delay, "args": (sensor, mode, value), "done": False,
                        "time": self.get_time() + delay if when == "start" else None} for when, delay, sensor, mode, value in faults]
        # 一开始就坏的, 等监视节点发现了再出发
        self.wait(lambda: False, 2.0 if any(fault["when"] == "start" for fault in self.faults) else 0.2)

        goal = GoToFloor.Goal(floor=floor, use_pose=True)
        x, y, yaw = GOALS[floor]
        yaw = math.radians(yaw)
        goal.pose.x, goal.pose.y, goal.pose.yaw = self.to_map(floor, x, y, yaw)
        future = self.action_client.send_goal_async(goal)
        if not self.wait(future.done, 10.0) or not future.result().accepted:
            return {"name": name, "ok": False, "message": "目标没有被接受", "time": 0.0}
        result = future.result().get_result_async()
        finished = self.wait(result.done, timeout)
        used = self.get_time() - self.start_time
        self.faults = []
        if not finished:
            future.result().cancel_goal_async()
            self.wait(result.done, 10.0)
            return {"name": name, "ok": False, "message": f"超过 {timeout:.0f} s 没有完成, 停在 {self.stage}", "time": used}
        reply = result.result()
        success = reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.success
        error = math.hypot(self.robot[0] - x, self.robot[1] - y)
        angle = abs(math.degrees(wrap(self.robot[2] - yaw)))
        right_floor = self.names[self.robot_floor] == floor
        # 再和真实位置核对一次, 不能只听机器人自己说
        ok = success and right_floor and error < 0.35 and angle < 20.0
        asked = "问过楼层 " if ElevatorPrompt.TELL_FLOOR in self.prompts else ""
        helped = "求助过 " if ElevatorPrompt.HELP in self.prompts else ""
        message = f"{origin}->{floor} 离目标 {error:.2f} m {angle:.0f} 度, 定位误差 {self.get_localization_error()[0]:.2f} m {asked}{helped}"
        if not ok:
            message += f"{reply.result.message}, 实际在 {self.names[self.robot_floor]}"
        return {"name": name, "ok": ok, "message": message, "time": used}


def main():
    parser = argparse.ArgumentParser(description="乘梯自动测试", formatter_class=argparse.RawDescriptionHelpFormatter,
                                     epilog="\n".join(f"  {name:28s}{case[0]}" for name, case in CASES.items()))
    parser.add_argument("cases", nargs="*", default=["up", "down"], help="要跑的项目, all 表示全部, 默认 up down")
    parser.add_argument("--timeout", type=float, default=420.0, help="每个项目最多多少秒(仿真时间)")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    cases = list(CASES) if args.cases == ["all"] else args.cases
    for name in cases:
        if name not in CASES:
            parser.error(f"没有这个项目: {name}")

    rclpy.init()
    trial = ElevatorTrial()
    threading.Thread(target=rclpy.spin, args=(trial,), daemon=True).start()
    print("等待仿真和导航启动...", flush=True)
    start = time.time()
    while not (trial.is_ready() and trial.all_sensors_ok()):
        if time.time() - start > 300.0:
            print("5 分钟还没有准备好", trial.health)
            os._exit(1)
        time.sleep(0.5)
    trial.wait(lambda: False, 5.0)

    results = []
    for name in cases:
        results.append(trial.run(name, args.timeout))
        print(f"  {'通过' if results[-1]['ok'] else '失败'} {results[-1]['message']}", flush=True)
    trial.set_fault("all", "none")
    print("\n| 项目 | 说明 | 结果 | 用时 | 备注 |\n| --- | --- | --- | --- | --- |")
    for result in results:
        print(f"| {result['name']} | {CASES[result['name']][0]} | {'通过' if result['ok'] else '**失败**'} | {result['time']:.0f} s | {result['message']} |")
    failed = [result["name"] for result in results if not result["ok"]]
    print(f"\n{len(results) - len(failed)} / {len(results)} 通过", "失败:" if failed else "", " ".join(failed), flush=True)
    time.sleep(0.5)
    os._exit(1 if failed else 0)


if __name__ == "__main__":
    main()

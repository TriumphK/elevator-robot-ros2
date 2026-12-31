#!/usr/bin/env python3
"""
    乘梯自动测试: 在仿真里让机器人一趟一趟地坐电梯, 每一趟安排不同的乘客, 或者让不同的传感器出故障, 最后列一张表
    ---先启动 xju_simu 的 elevator_world_launch.py 和 xju_elevator 的 elevator_launch.py
    ---到没到、碰没碰到人、话说得对不对, 都和仿真里的真实位置核对, 不听机器人自己说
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
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import Float32Array
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformListener
from xju_interfaces.action import GoToFloor, PressButton
from xju_interfaces.msg import ElevatorPrompt, FloorState, RideState, SensorHealth
from xju_interfaces.srv import SetFault

# 每一层的目标位置, 世界坐标 x, y, 朝向(度)
GOALS = {"F1": (0.0, 0.0, 0.0), "F2": (0.5, 0.0, 180.0), "F3": (-0.5, -3.0, 90.0), "F4": (2.6, 2.2, -90.0), "F5": (0.5, 0.0, 180.0)}

# 项目: 说明, 目标楼层, 乘客的场面, 故障
# 目标楼层写 far 表示离现在最远的那一层。场面见 xju_simu 的 elevator_passengers.yaml
# 故障: (什么时候, 过几秒, 传感器, 方式, 数值)。时候是 start 或者流程里的一个阶段, 见 elevator_coordinator_node 的说明
LIFT_LOST = ("RIDING", 1, "lift", "drop", 0)
# creep 不是故障, 是把电梯换成双速梯: 停层前以多快的速度爬行, 爬行多久。car 也不是, 是有人把电梯叫走了
TWO_SPEED = ("start", 0, "creep", 0.2, 1.5)
CASES = {
    # 正常
    "up": ("正常, 去五楼", "F5", "empty", []),
    "down": ("正常, 去一楼", "F1", "empty", []),
    "middle": ("正常, 去三楼", "F3", "empty", []),
    "standard": ("正常, 去四楼, 和三楼布置一样", "F4", "empty", []),
    # 有人
    "everyday": ("平常的样子, 三个人在各层之间来来往往", "far", "everyday", []),
    "rider": ("有人一直站在轿厢的角上", "far", "rider", []),
    "leaving": ("里面的两个人正要出来", "far", "leaving", []),
    "via_in": ("中途有人上来, 到同一层下", "far", "via_in", []),
    "via_out": ("里面的人中途要下", "far", "via_out", []),
    "step_out": ("里面的人中途要下, 机器人正好挡着", "far", "step_out", []),
    "door_held": ("里面的人中途要下, 但是没有动, 只是按着开门键", "far", "door_held", []),
    "boarding": ("机器人停在靠门的一边, 中途有人上来, 没有人要下", "far", "boarding", []),
    "first_out": ("后面的人和机器人到同一层, 被它挡着", "far", "first_out", []),
    "doorside": ("门边一直站着一个人", "far", "doorside", []),
    "between": ("两边和门边都站着人, 只有中间停得下", "far", "between", []),
    "full": ("轿厢满了, 等下一趟", "far", "full", []),
    "blocker": ("到站时有人站在门口, 过一会儿才让开", "far", "blocker", []),
    "stubborn": ("到站时有人站在门口一直不走", "far", "stubborn", []),
    "crowd": ("到站时外面的人抢着进来", "far", "crowd", []),
    "spot_taken": ("候梯点站着人", "far", "spot_taken", []),
    "queue": ("门两边都有人在等, 排在他们后面", "far", "queue", []),
    "rush": ("正要进去时有人抢先进去", "far", "rush", []),
    "squeeze": ("走到门口时里面的人挪了一步, 没有位置了", "far", "squeeze", []),
    "walker": ("有人在大厅里走来走去", "far", "walker", []),
    # 和电梯的通信
    "link_lost_call": ("等电梯时通信断了 30 s", "far", "empty", [("WAIT_CALL", 1, "lift", "drop", 0), ("WAIT_CALL", 31, "lift", "none", 0)]),
    "link_lost_enter": ("刚进轿厢通信就断了 60 s, 还没来得及选楼层", "far", "empty", [("ENTERING", 2, "lift", "drop", 0), ("ENTERING", 62, "lift", "none", 0)]),
    "link_lost_riding": ("电梯走到一半通信断了", "far", "empty", [LIFT_LOST]),
    "link_frozen": ("电梯走到一半通信卡住, 一直是旧的状态", "far", "empty", [("RIDING", 1, "lift", "freeze", 0)]),
    "link_wrong": ("电梯报告的楼层一直差一层", "far", "empty", [("start", 0, "lift", "bias", 1)]),
    # 用机械臂按按钮, 启动仿真时要加 arm:=true
    "arm": ("一直没有通信, 全用机械臂按", "far", "empty", [("start", 0, "lift", "drop", 0)]),
    "arm_away": ("用机械臂, 电梯在别的楼层, 要等它来", "far", "empty", [("start", 0, "lift", "drop", 0), ("start", 0, "car", "away", 0)]),
    "arm_rider": ("用机械臂, 有人一直站在轿厢的角上", "far", "rider", [("start", 0, "lift", "drop", 0)]),
    "arm_leaving": ("用机械臂, 里面的两个人正要出来", "far", "leaving", [("start", 0, "lift", "drop", 0)]),
    "arm_via_in": ("用机械臂, 中途有人上来", "far", "via_in", [("start", 0, "lift", "drop", 0)]),
    "arm_panel": ("用机械臂, 有人站在呼梯面板前面", "far", "panel", [("start", 0, "lift", "drop", 0)]),
    "arm_takeover": ("刚进轿厢通信就断了, 换成机械臂按", "far", "empty", [("ENTERING", 2, "lift", "drop", 0)]),
    # 激光、相机
    "laser_lost": ("二维激光从头就没有数据", "far", "empty", [("start", 0, "laser", "drop", 0)]),
    "laser_frozen": ("在轿厢里时二维激光卡死", "far", "empty", [("WAIT_FLOOR", 1, "laser", "freeze", 0)]),
    "laser_blocked": ("在轿厢里时二维激光被挡住", "far", "empty", [("WAIT_FLOOR", 1, "laser", "block", 0)]),
    "lidar3d_lost": ("三维激光从头就没有数据", "far", "empty", [("start", 0, "lidar3d", "drop", 0)]),
    "lidar3d_lost_held": ("三维激光坏了, 看不到身后, 后面有人中途要下", "far", "door_held", [("start", 0, "lidar3d", "drop", 0)]),
    "lidars_lost": ("在轿厢里时二维、三维激光都坏了", "far", "empty", [("WAIT_FLOOR", 1, "laser", "drop", 0), ("WAIT_FLOOR", 1, "lidar3d", "drop", 0)]),
    "lidars_lost_all": ("二维、三维激光从头就没有数据", "far", "empty", [("start", 0, "laser", "drop", 0), ("start", 0, "lidar3d", "drop", 0)]),
    "camera_lost": ("相机从头就没有数据", "far", "empty", [("start", 0, "camera", "drop", 0)]),
    # 倒着进的时候才用得到后相机
    "back_camera_lost": ("后相机没有数据, 靠三维激光看身后", "far", "leaving", [("start", 0, "back_camera", "drop", 0)]),
    "back_lidar3d_lost": ("三维激光没有数据, 靠后相机看身后", "far", "leaving", [("start", 0, "lidar3d", "drop", 0)]),
    "back_blind": ("等电梯时后相机、三维激光都坏了, 看不到身后, 要转过来正着进", "far", "empty",
                   [("WAIT_CALL", 1, "back_camera", "drop", 0), ("WAIT_CALL", 1, "lidar3d", "drop", 0)]),
    "back_blind_enter": ("正在往里走时后相机、三维激光都坏了", "far", "empty",
                         [("ENTERING", 1, "back_camera", "drop", 0), ("ENTERING", 1, "lidar3d", "drop", 0)]),
    # IMU、气压计
    "imu_lost": ("IMU 从头就没有数据", "far", "empty", [("start", 0, "imu", "drop", 0)]),
    "imu_lost_riding": ("电梯走到一半 IMU 坏了", "far", "empty", [("RIDING", 2, "imu", "drop", 0)]),
    "imu_frozen": ("在轿厢里时 IMU 卡死", "far", "empty", [("WAIT_FLOOR", 1, "imu", "freeze", 0)]),
    "imu_bias": ("在轿厢里时 IMU 读数偏了 3 m/s2", "far", "empty", [("WAIT_FLOOR", 1, "imu", "bias", 3.0)]),
    "barometer_lost": ("气压计从头就没有数据", "far", "empty", [("start", 0, "barometer", "drop", 0)]),
    "barometer_lost_riding": ("电梯走到一半气压计坏了", "far", "empty", [("RIDING", 2, "barometer", "drop", 0)]),
    "barometer_drift": ("乘梯时气压计每秒漂 5 Pa", "far", "empty", [("RIDING", 0, "barometer", "drift", 5.0)]),
    "imu_barometer_lost": ("IMU 和气压计从头就没有数据", "far", "empty", [("start", 0, "imu", "drop", 0), ("start", 0, "barometer", "drop", 0)]),
    # 不一样的电梯, 不一样的地方, 通信也断了, 在哪一层只能自己判断
    "two_speed": ("双速梯, 停层前以 0.2 m/s 爬行 1.5 s", "far", "empty", [TWO_SPEED, LIFT_LOST]),
    "two_speed_imu": ("双速梯, 气压计没有数据", "far", "empty", [TWO_SPEED, ("start", 0, "barometer", "drop", 0), LIFT_LOST]),
    "highland": ("气压像在昆明一样低, IMU 没有数据", "far", "empty", [("start", 0, "barometer", "scale", 0.8), ("start", 0, "imu", "drop", 0), LIFT_LOST]),
    "imu_gap": ("电梯走的时候 IMU 断了两次, 0.4 s 和 1.5 s", "far", "empty",
                [("RIDING", 2, "imu", "drop", 0), ("RIDING", 2.4, "imu", "none", 0), ("RIDING", 7, "imu", "drop", 0), ("RIDING", 8.5, "imu", "none", 0), LIFT_LOST]),
    # 几样一起坏
    "imu_barometer_link_lost": ("IMU、气压计坏了, 走到一半通信也断了", "far", "empty",
                                [("start", 0, "imu", "drop", 0), ("start", 0, "barometer", "drop", 0), LIFT_LOST]),
    "only_laser": ("IMU、气压计、相机坏了, 走到一半通信也断了", "far", "empty",
                   [("start", 0, "imu", "drop", 0), ("start", 0, "barometer", "drop", 0), ("start", 0, "camera", "drop", 0), LIFT_LOST]),
    "camera_frozen": ("IMU、气压计坏了, 相机卡在看得到这一层标签的画面上, 通信也断了", "far", "empty",
                      [("start", 0, "imu", "drop", 0), ("start", 0, "barometer", "drop", 0), ("WAIT_FLOOR", 0, "camera", "freeze", 0), LIFT_LOST]),
    "drift_link_wrong": ("气压计漂移, 电梯报告的楼层又差一层", "far", "empty", [("RIDING", 0, "barometer", "drift", 5.0), ("start", 0, "lift", "bias", 1)]),
    # 走不了, 停下来等恢复
    "ranging_lost": ("候梯时三种测距传感器全坏 20 s", "far", "empty",
                     [("WAIT_CALL", 1, "laser", "drop", 0), ("WAIT_CALL", 1, "lidar3d", "drop", 0), ("WAIT_CALL", 1, "camera", "drop", 0),
                      ("WAIT_CALL", 21, "all", "none", 0)]),
    "ranging_lost_cabin": ("在轿厢里时三种测距传感器全坏 30 s", "far", "empty",
                           [("RIDING", 1, "laser", "drop", 0), ("RIDING", 1, "lidar3d", "drop", 0), ("RIDING", 1, "camera", "drop", 0),
                            ("RIDING", 31, "all", "none", 0)]),
    "odom_lost": ("出电梯时里程计断了 15 s", "far", "empty", [("EXITING", 1, "odom", "drop", 0), ("EXITING", 16, "all", "none", 0)]),
    "odom_frozen": ("去候梯点的路上里程计卡死 15 s", "far", "empty", [("GO_WAITING", 4, "odom", "freeze", 0), ("GO_WAITING", 19, "all", "none", 0)]),
}

# 这些项目必须真的经过某个阶段, 否则到了也不算, 说明没有检查到想检查的事
EXPECTED = {"step_out": "STEP_OUT", "door_held": "STEP_OUT", "lidar3d_lost_held": "STEP_OUT", "squeeze": "STEP_OUT",
            "full": "LET_GO", "stubborn": "LET_GO",
            "ranging_lost": "PAUSED", "ranging_lost_cabin": "PAUSED", "odom_lost": "PAUSED", "odom_frozen": "PAUSED"}
EXPECTED.update({name: "PRESS" for name in CASES if name.startswith("arm")})

# 用机械臂时停的地方、等的地方和用通信时不一样, 这些项目不一定要退出来、不一定说等下一趟, 只看有没有碰到人, 要下的人下去没有
FREE_BY_ARM = ("step_out", "squeeze")

# 这些项目不应该经过某个阶段, 经过了说明它看错了
FORBIDDEN = {"boarding": "STEP_OUT", "first_out": "STEP_OUT", "via_in": "STEP_OUT", "via_out": "STEP_OUT",
             "doorside": "LET_GO"}

# 这些项目里有人要在中途下, 最后他真的要在那一层的厅外
LEAVING = ("step_out", "via_out")

# 后相机、三维激光还有一个是好的, 应该照样倒着进
BACKWARD = {"back_camera_lost", "back_lidar3d_lost"}

# 这些项目里升降检测必须每趟都给出可信的高度。其他项目只要不算错就行, 也可以说不知道
SURE_RIDES = {"up", "down", "middle", "standard", "imu_lost", "imu_lost_riding", "imu_frozen", "barometer_lost", "barometer_lost_riding",
              "two_speed", "two_speed_imu", "highland", "imu_gap"}

# 除了每趟都要说的去几楼、要出来, 这些项目里还应该说什么
EXPECTED_PROMPTS = {
    "up": [ElevatorPrompt.ARRIVING], "down": [ElevatorPrompt.ARRIVING], "middle": [ElevatorPrompt.ARRIVING], "standard": [ElevatorPrompt.ARRIVING],
    "rider": [ElevatorPrompt.ARRIVING], "via_in": [ElevatorPrompt.GOING, ElevatorPrompt.ARRIVING], "via_out": [ElevatorPrompt.GOING],
    "step_out": [ElevatorPrompt.STEP_OUT], "door_held": [ElevatorPrompt.STEP_OUT],
    "lidar3d_lost_held": [ElevatorPrompt.STEP_OUT], "boarding": [ElevatorPrompt.GOING],
    "full": [ElevatorPrompt.WAIT_NEXT], "squeeze": [ElevatorPrompt.WAIT_NEXT],
    "stubborn": [ElevatorPrompt.MAKE_WAY, ElevatorPrompt.WAIT_NEXT],
    "arm": [ElevatorPrompt.PRESSING], "arm_rider": [ElevatorPrompt.PRESSING, ElevatorPrompt.ARRIVING],
    "arm_panel": [ElevatorPrompt.GO_FIRST, ElevatorPrompt.MAKE_WAY, ElevatorPrompt.PRESSING],
    "ranging_lost": [ElevatorPrompt.HELP, ElevatorPrompt.RECOVERED], "ranging_lost_cabin": [ElevatorPrompt.HELP, ElevatorPrompt.RECOVERED],
}
PROMPT_NAMES = {getattr(ElevatorPrompt, name): name for name in ("ENTERING", "GOING", "ARRIVING", "EXITING", "PRESSING", "GO_FIRST", "WAIT_NEXT", "STEP_OUT",
                                                                 "MAKE_WAY", "THANKS", "HELP", "RECOVERED", "CALL", "SELECT_FLOOR", "OPEN_DOOR", "TELL_FLOOR")}

# 车体的范围, base_link 坐标系: x 从 -0.1 到 0.3, y 从 -0.2 到 0.2。乘客按半径 0.18 m 的圆算
BODY = (-0.1, 0.3, 0.2)
PERSON_RADIUS = 0.18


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
        self.people = []       # 每个乘客现在离轿厢中心多远, 多高
        self.elevator_floor = 0
        self.height = 0.0
        self.elevator_height = None    # 机器人在轿厢里时, 轿厢的高度
        self.robot_floor = 0
        self.stage = ""
        self.stages = set()    # 这一趟经过了哪些阶段
        self.floor_state = None
        self.health = None
        self.prompts = []      # 这一趟说过的话: 时间, 类型, 说的楼层, 当时真实的楼层和高度
        self.moves = []        # 这一趟进出轿厢的时间: 时间, 进去还是出来
        self.inside = False
        self.rides = []        # 机器人在轿厢里时, 电梯真正的每次升降, 和升降检测说的
        self.lift_moving = False
        self.ride_count = None
        self.faults = []
        self.gap = math.inf
        self.gap_stage = ""
        self.door = 0.0
        self.closed_time = -1e9
        self.open_time = 0.0   # 电梯停在这里以后, 门是什么时候开的
        self.boardings = []    # 每次进轿厢: 门什么时候开的, 什么时候整个车都进去了, 停好了, 电梯走了, 在里面一共转了多少
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "sim/odom", self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(Float32Array, "elevator_sim/state", self.elevator_cb, 10)
        self.create_subscription(PoseArray, "elevator_sim/people", self.people_cb, 10)
        self.create_subscription(String, "elevator/stage", self.stage_cb, latched)
        self.create_subscription(ElevatorPrompt, "elevator/prompt", self.prompt_cb, 10)
        self.create_subscription(FloorState, "elevator/floor_state", lambda msg: setattr(self, "floor_state", msg), latched)
        self.create_subscription(SensorHealth, "sensor_health", lambda msg: setattr(self, "health", msg), latched)
        self.create_subscription(RideState, "elevator/ride_state", self.ride_cb, latched)
        self.creep_pub = self.create_publisher(Float32Array, "elevator_sim/creep", 10)
        self.press_pub = self.create_publisher(Int32, "elevator_sim/press", 10)
        self.scene_pub = self.create_publisher(String, "elevator_sim/scene", 10)
        self.fault_client = self.create_client(SetFault, "set_fault")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.action_client = ActionClient(self, GoToFloor, "go_to_floor")
        self.arm = ActionClient(self, PressButton, "press_button")
        self.create_timer(0.1, self.on_timer)
        self.start_time = 0.0

    # ---------- 话题 ----------
    def get_time(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, msg):
        p = msg.pose.pose
        self.robot = (p.position.x, p.position.y, get_yaw(p.orientation))
        # 退出来时会在门槛上来回蹭, 出去时多算 10 cm, 免得当成又进去了一次
        inside = max(abs(p.position.x - self.cabin[0]), abs(p.position.y - self.cabin[1])) < (0.9 if self.inside else 0.8)
        if inside:
            self.robot_floor = self.elevator_floor
        self.elevator_height = self.height if inside else None
        if inside != self.inside:
            self.inside = inside
            self.moves.append((self.get_time(), inside))
        self.watch_boarding(msg.twist.twist)

    def watch_boarding(self, twist):
        """记下每次进轿厢花的时间。走了多少、转了多少都看真实的位姿"""
        now = self.get_time()
        # 车体的四个角离门最近的那个, 电梯坐标系, 门在 0.8
        cx, cy, cyaw = self.cabin[0], self.cabin[1], math.radians(self.cabin[2])
        yaw = wrap(self.robot[2] - cyaw)
        x = (self.robot[0] - cx) * math.cos(cyaw) + (self.robot[1] - cy) * math.sin(cyaw)
        front = max(x + a * math.cos(yaw) - b * math.sin(yaw) for a in BODY[:2] for b in (-BODY[2], BODY[2]))
        last = self.boardings[-1] if self.boardings else None
        if front < 0.8 and self.inside and (last is None or last["out"]):
            self.boardings.append({"open": self.open_time, "in": now, "still": None, "go": None, "out": False, "turn": 0.0, "yaw": yaw, "rest": None,
                                   "back": abs(yaw) < math.pi / 2.0})
            return
        if last is None or last["out"]:
            return
        if not self.inside:
            last["out"] = True
        if last["still"] is None:
            last["turn"] += abs(wrap(yaw - last["yaw"]))
            last["yaw"] = yaw
            resting = abs(twist.linear.x) < 0.02 and abs(twist.angular.z) < 0.05
            last["rest"] = (last["rest"] or now) if resting else None
            if resting and now - last["rest"] > 0.5:
                last["still"] = last["rest"]

    def elevator_cb(self, msg):
        self.height = msg.data[0]
        self.elevator_floor = int(round(msg.data[3]))
        moving = int(round(msg.data[4])) == 5  # 在升降
        now = self.get_time()
        if self.door <= 0.9 < msg.data[2] and now - self.closed_time > 3.0:
            self.open_time = now  # 关上又马上打开的, 还算上一次
        if self.door > 0.02 >= msg.data[2]:
            self.closed_time = now
            self.log(f"门关上了, 开了 {now - self.open_time:.1f} s, 机器人在{'里面' if self.inside else '外面'}")
        self.door = msg.data[2]
        if moving and not self.lift_moving and self.inside and self.boardings and self.boardings[-1]["go"] is None:
            self.boardings[-1]["go"] = now
        if moving and not self.lift_moving and self.inside:
            self.rides.append({"from": self.height, "stop": None, "told": None})
        if not moving and self.rides and self.rides[-1]["stop"] is None:
            self.rides[-1]["stop"] = self.get_time()
        self.lift_moving = moving

    def ride_cb(self, msg):
        """升降检测给出了一趟的结果, 记下来和真实的高度比"""
        new = self.ride_count is not None and msg.ride_count != self.ride_count
        self.ride_count = msg.ride_count
        if not new or not self.rides or self.rides[-1]["told"] is not None:
            return
        change = self.height - self.rides[-1]["from"]
        self.rides[-1]["told"] = {"reliable": msg.reliable, "note": msg.note, "error": msg.height - change, "time": self.get_time()}
        self.log(f"升降检测: {msg.height:.2f} m, 真的升降了 {change:.2f} m {msg.note}")

    def people_cb(self, msg):
        """这一趟里离人最近的时候, 车体和人之间还有多远"""
        self.people = [(math.hypot(pose.position.x - self.cabin[0], pose.position.y - self.cabin[1]), pose.position.z) for pose in msg.poses]
        if self.robot is None:
            return
        height = self.floors[self.names[self.robot_floor]]["height"] if self.elevator_height is None else self.elevator_height
        for pose in msg.poses:
            if abs(pose.position.z - height) > 1.5:
                continue
            dx, dy = pose.position.x - self.robot[0], pose.position.y - self.robot[1]
            x = dx * math.cos(self.robot[2]) + dy * math.sin(self.robot[2])
            y = -dx * math.sin(self.robot[2]) + dy * math.cos(self.robot[2])
            gap = math.hypot(max(BODY[0] - x, 0.0, x - BODY[1]), max(abs(y) - BODY[2], 0.0)) - PERSON_RADIUS
            if gap < self.gap:
                self.gap = gap
                self.gap_stage = self.stage

    def stage_cb(self, msg):
        self.stage = msg.data
        self.stages.add(msg.data)
        try:
            error = self.get_localization_error()
            self.log(f"阶段 {msg.data}, 定位误差 {error[0]:.3f} m {error[1]:.1f} 度")
        except Exception:  # 刚启动时还没有 TF
            self.log(f"阶段 {msg.data}")
        for fault in self.faults:
            if fault["when"] == msg.data and fault["time"] is None:
                fault["time"] = self.get_time() + fault["delay"]

    def prompt_cb(self, msg):
        self.prompts.append((self.get_time(), msg.type, msg.floor, self.names[self.robot_floor], self.elevator_height))
        self.log(f"机器人说: {msg.text}{msg.detail}")

    def on_timer(self):
        for fault in self.faults:
            if fault["time"] is not None and not fault["done"] and self.get_time() >= fault["time"]:
                fault["done"] = True
                self.set_fault(*fault["args"])

    def log(self, text):
        print(f"  [{self.get_time() - self.start_time:6.1f}] {text}", flush=True)

    def set_fault(self, sensor, mode, value=0.0):
        if sensor == "creep":
            self.set_creep(mode, value)
            return
        if sensor == "car":
            # 有人把电梯叫走了
            middle = len(self.names) // 2
            self.press_pub.publish(Int32(data=0 if self.robot_floor == middle else middle))
            self.log("电梯被叫到别的楼层去了")
            return
        self.fault_client.call_async(SetFault.Request(sensor=sensor, mode=mode, value=float(value)))
        self.log(f"故障 {sensor}: {mode}")

    def set_creep(self, speed, duration):
        self.creep_pub.publish(Float32Array(data=[float(speed), float(duration)]))
        if speed > 0.0:
            self.log(f"电梯停层前以 {speed} m/s 爬行 {duration} s")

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
                self.action_client.server_is_ready() and self.fault_client.service_is_ready() and
                self.buffer.can_transform("map", "base_link", rclpy.time.Time()))  # 定位还没有好就出发, 导航一动就失败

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

    def check_prompts(self, name, start, floor):
        """该说的说了没有, 说的对不对。返回有问题的地方"""
        problems = []
        types = {prompt[1] for prompt in self.prompts}
        height = {key: value["height"] for key, value in self.floors.items()}
        last = start
        for when, entering in self.moves:
            wanted = ElevatorPrompt.ENTERING if entering else ElevatorPrompt.EXITING
            told = any(last <= prompt[0] <= when and prompt[1] == wanted and prompt[2] == floor for prompt in self.prompts)
            # 中途让别人先下, 或者没法选楼层, 出来时说的是别的
            if not told and (entering or self.names[self.robot_floor] == floor and when == self.moves[-1][0]):
                problems.append("进去之前没有说去几楼" if entering else "出来之前没有说要出来")
            last = when
        for _, kind, target, here, elevator_height in self.prompts:
            if target != floor or (kind == ElevatorPrompt.EXITING and here != floor) or (kind == ElevatorPrompt.GOING and here == floor):
                problems.append(f"在 {here} 说 {PROMPT_NAMES[kind]} {target}")
            if kind == ElevatorPrompt.ARRIVING:
                # 说快到了的时候, 离目标应该不到一层
                left = abs(elevator_height - height[floor]) if elevator_height is not None else math.inf
                if left > min(abs(value - height[floor]) for key, value in height.items() if key != floor) + 0.5:
                    problems.append(f"还差 {left:.1f} m 就说快到了")
        # 中途停靠时还要按楼层的, 说的是要按几楼, 不再说自己还没到
        origin = self.prompts[0][3] if self.prompts else floor
        if any(kind == ElevatorPrompt.PRESSING and here not in (origin, floor) for _, kind, _, here, _ in self.prompts):
            types.add(ElevatorPrompt.GOING)
        expected = [] if name in FREE_BY_ARM and "PRESS" in self.stages else EXPECTED_PROMPTS.get(name, [])
        problems += [f"没有说 {PROMPT_NAMES[kind]}" for kind in expected if kind not in types]
        return problems

    def check_rides(self, name):
        """升降检测说的和电梯真正的升降比。返回有问题的地方, 和每趟差多少"""
        problems = []
        told = []
        for ride in self.rides:
            if ride["told"] is None or not ride["told"]["reliable"]:
                note = "没有结果" if ride["told"] is None else ride["told"]["note"]
                told.append(note)
                if name in SURE_RIDES:
                    problems.append(f"升降没有算出来 {note}")
                continue
            error = ride["told"]["error"]
            delay = ride["told"]["time"] - ride["stop"] if ride["stop"] is not None else -1.0
            told.append(f"差 {error:+.2f} m, {delay:.1f} s 知道停了")
            if abs(error) > 1.0:
                problems.append(f"升降算错了 {error:+.2f} m")
            elif name in SURE_RIDES and not -0.1 < delay < 4.0:
                problems.append("还没停就说停了" if delay < 0.0 else "过了很久才知道停了")
        return problems, told

    def tell_boardings(self):
        """每次上车从开门到电梯走了多久, 占用电梯的时间主要是这一段"""
        texts = []
        for b in self.boardings:
            if b["go"] is None:
                continue  # 又出来了, 比如让里面的人先下
            still = b["still"] or b["go"]
            texts.append(f"{'倒着' if b['back'] else '正着'}进, 开门到出发 {b['go'] - b['open']:.1f} s (车全进去 {b['in'] - b['open']:.1f} s, 再停好 {still - b['in']:.1f} s, 在里面转了 {math.degrees(b['turn']):.0f} 度)")
        return texts

    # ---------- 一个项目 ----------
    def get_target(self, floor):
        if floor != "far":
            return floor
        here = self.robot_floor
        return max(self.names, key=lambda name: abs(self.names.index(name) - here))

    def run(self, name, timeout):
        description, floor, scene, faults = CASES[name]
        if __import__("os").environ.get("NO3D"):
            faults = [("start", 0, "lidar3d", "drop", 0)] + faults
        self.start_time = self.get_time()
        self.stages.clear()
        floor = self.get_target(floor)
        origin = self.names[self.robot_floor]
        print(f"\n===== {name}: {description}, {origin} -> {floor}", flush=True)
        self.set_fault("all", "none")
        self.set_creep(0.0, 0.0)
        if not self.wait(self.all_sensors_ok, 20.0):
            print("  有传感器一直没有恢复:", self.health.names, list(self.health.states), flush=True)
        # 途经的楼层取中间那一层
        names = self.names
        via = names[(names.index(origin) + names.index(floor)) // 2]
        self.scene_pub.publish(String(data=f"{scene} {origin} {via} {floor}"))
        self.start_time = self.get_time()
        self.gap = math.inf
        self.prompts.clear()
        self.moves.clear()
        self.rides = []
        self.boardings = []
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
        notes = [text for kind, text in ((ElevatorPrompt.WAIT_NEXT, "等了下一趟"), (ElevatorPrompt.TELL_FLOOR, "问过楼层"), (ElevatorPrompt.HELP, "停下求助过"))
                 if kind in {prompt[1] for prompt in self.prompts}]
        if "STEP_OUT" in self.stages:
            notes.append("中途出来过")
        if name in EXPECTED and EXPECTED[name] not in self.stages and not (name in FREE_BY_ARM and "PRESS" in self.stages):
            notes.append(f"没有经过 {EXPECTED[name]}")
            ok = False
        if name in FORBIDDEN and FORBIDDEN[name] in self.stages:
            notes.append(f"不应该经过 {FORBIDDEN[name]}")
            ok = False
        if name in LEAVING and not any(far > 1.5 and abs(z - self.floors[via]["height"]) < 1.0 for far, z in self.people):
            notes.append(f"要下的人没有在 {via} 下去")
            ok = False
        if name in BACKWARD and any(not boarding["back"] for boarding in self.boardings):
            notes.append("没有倒着进")
            ok = False
        if self.gap < 1.5:
            notes.append(f"离人最近 {self.gap:.2f} m, 在 {self.gap_stage}")
            ok = ok and self.gap > 0.0
        problems = self.check_prompts(name, self.start_time, floor)
        notes.append("说的话不对: " + "、".join(problems) if problems else f"说了 {len(self.prompts)} 句")
        ok = ok and not problems
        problems, told = self.check_rides(name)
        notes.append("升降 " + "; ".join(problems if problems else told) if told else "没有乘梯")
        ok = ok and not problems
        notes += self.tell_boardings()
        message = ", ".join([f"{origin}->{floor} 离目标 {error:.2f} m {angle:.0f} 度", f"定位误差 {self.get_localization_error()[0]:.2f} m"] + notes)
        if not ok:
            message += f", {reply.result.message}, 实际在 {self.names[self.robot_floor]}"
        return {"name": name, "ok": ok, "message": message, "time": used}


def main():
    parser = argparse.ArgumentParser(description="乘梯自动测试", formatter_class=argparse.RawDescriptionHelpFormatter,
                                     epilog="\n".join(f"  {name:28s}{case[0]}" for name, case in CASES.items()))
    parser.add_argument("cases", nargs="*", default=["up", "down"], help="要跑的项目, all 表示全部, 默认 up down")
    parser.add_argument("--timeout", type=float, default=600.0, help="每个项目最多多少秒(仿真时间)")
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
    if not trial.arm.server_is_ready():
        skipped = [name for name in cases if name.startswith("arm")]
        cases = [name for name in cases if name not in skipped]
        if skipped:
            print("没有机械臂, 跳过:", " ".join(skipped), " 启动仿真时加上 arm:=true 才能跑", flush=True)

    results = []
    for name in cases:
        results.append(trial.run(name, args.timeout))
        print(f"  {'通过' if results[-1]['ok'] else '失败'} {results[-1]['message']}", flush=True)
    trial.set_fault("all", "none")
    trial.set_creep(0.0, 0.0)
    print("\n| 项目 | 说明 | 结果 | 用时 | 备注 |\n| --- | --- | --- | --- | --- |")
    for result in results:
        print(f"| {result['name']} | {CASES[result['name']][0]} | {'通过' if result['ok'] else '**失败**'} | {result['time']:.0f} s | {result['message']} |")
    failed = [result["name"] for result in results if not result["ok"]]
    print(f"\n{len(results) - len(failed)} / {len(results)} 通过", "失败:" if failed else "", " ".join(failed), flush=True)
    time.sleep(0.5)
    os._exit(1 if failed else 0)


if __name__ == "__main__":
    main()

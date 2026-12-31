#!/usr/bin/env python3
# 真的 Nav2 障碍层（apt 装的）：两路 LaserScan 会不会崩溃，后一路换成 PointCloud2 还会不会。
# 前一路的 TF 晚到，在接收 TF 的线程里算；后一路的 TF 早就有了，在代价地图自己的线程里算。两路同时到，让它们撞上
import math, subprocess, sys, time
import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

EXE = get_package_prefix("nav2_costmap_2d") + "/lib/nav2_costmap_2d/nav2_costmap_2d"
SOURCE = """      {n}:
        topic: /{n}
        data_type: {t}
        marking: true
        clearing: true
        max_obstacle_height: 2.0
        obstacle_max_range: 4.4
        raytrace_max_range: 4.5
"""


def write_params(back_type):
    path = "/tmp/race_%s.yaml" % back_type
    with open(path, "w") as f:
        f.write("""/costmap:
  ros__parameters:
    global_frame: odom
    robot_base_frame: base_link
    rolling_window: true
    width: 5
    height: 5
    resolution: 0.05
    update_frequency: 5.0
    publish_frequency: 1.0
    transform_tolerance: 0.5
    plugins: ["obstacle_layer"]
    obstacle_layer:
      plugin: "nav2_costmap_2d::ObstacleLayer"
      enabled: true
      observation_sources: front back
""" + SOURCE.format(n="front", t="LaserScan") + SOURCE.format(n="back", t=back_type))
    return path


def to_stamp(t):
    return Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))


def get_scan(n, half, distance):
    s = LaserScan()
    s.header.frame_id = "base_link"
    s.angle_min, s.angle_max, s.angle_increment = -half, half, 2 * half / (n - 1)
    s.range_min, s.range_max = 0.05, 10.0
    s.ranges = [distance] * n
    return s


def get_cloud(scan):
    a = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
    p = np.stack([np.cos(a), np.sin(a), 0 * a], 1).astype(np.float32) * scan.ranges[0]
    c = PointCloud2()
    c.header.frame_id = "base_link"
    c.height, c.width, c.point_step, c.row_step, c.is_dense = 1, len(a), 12, 12 * len(a), True
    c.fields = [PointField(name=k, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, k in enumerate("xyz")]
    c.data = p.tobytes()
    return c


def run(node, back_type, limit, gdb=False):
    cmd = [EXE, "--ros-args", "--params-file", write_params(back_type)]
    if gdb:
        cmd = ["gdb", "-batch", "-ex", "run", "-ex", "bt 14", "--args"] + cmd
    log = open("/tmp/race.log", "w")
    process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
    client = node.create_client(ChangeState, "/costmap/change_state")
    tf_pub = node.create_publisher(TFMessage, "/tf", 100)
    front, back_scan = get_scan(1387, 1.937315, 2.0), get_scan(720, math.pi, 1.0)
    back = back_scan if back_type == "LaserScan" else get_cloud(back_scan)
    front_pub = node.create_publisher(LaserScan, "/front", qos_profile_sensor_data)
    back_pub = node.create_publisher(type(back), "/back", qos_profile_sensor_data)

    def send(dt=0.01):
        t = time.time()
        front.header.stamp = to_stamp(t - 0.05 - 0.2 * dt)
        front_pub.publish(front)
        time.sleep(0.002)
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = to_stamp(t), "odom", "base_link"
        tf.transform.rotation.w = 1.0
        back.header.stamp = to_stamp(t - 0.3)
        tf_pub.publish(TFMessage(transforms=[tf]))
        back_pub.publish(back)
        time.sleep(max(0.0, dt - (time.time() - t)))

    # configure、activate。activate 要等 TF，边等边发。上一次的程序刚崩溃时，它的服务看起来还在，所以没有回答就再问
    states = []
    for transition in (1, 3):
        done, end = False, time.time() + 90
        while not done and time.time() < end and process.poll() is None:
            request = ChangeState.Request()
            request.transition.id = transition
            future, retry = client.call_async(request), time.time() + 15
            while not future.done() and time.time() < retry and process.poll() is None:
                send()
                rclpy.spin_once(node, timeout_sec=0.0)
            done = future.done() and future.result().success
        states.append(done)
    start, count = time.time(), 0
    while process.poll() is None and time.time() - start < limit:
        send()
        count += 1
    code = process.poll()
    if code is None:
        process.terminate()
        try:
            process.wait(10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    print("后一路 %-11s %s 两路各 %5d 帧，%5.1f s，%s" % (
        back_type, states, count, time.time() - start,
        "没有崩溃" if code is None else ("gdb 结束了" if gdb else "崩溃，退出码 %d" % code)), flush=True)
    if gdb:
        text = open("/tmp/race.log").read()
        print("\n".join(l[:200] for l in text.splitlines()
                        if l.startswith("#") or "received signal" in l or "corrupt" in l or "free()" in l or "malloc" in l), flush=True)
    for p in (tf_pub, front_pub, back_pub):
        node.destroy_publisher(p)
    node.destroy_client(client)
    time.sleep(2)


rclpy.init()
node = rclpy.create_node("race_test")
for i in range(5):
    run(node, "LaserScan", 120.0)
for i in range(2):
    run(node, "LaserScan", 120.0, gdb=True)
for i in range(5):
    run(node, "PointCloud2", 240.0)

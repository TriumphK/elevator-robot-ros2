#!/usr/bin/env python3
import argparse
import json
import math

"""
    把 SBPL 的运动基元文件（.mprim）转换成 Nav2 Smac 状态格子规划器用的 json
    ---用法: ros2 run xju_pnc mprim_to_lattice.py <输入.mprim> <输出.json>
    ---倒车的基元不转换, Nav2 用参数 allow_reverse_expansion 自己反向展开
"""

def read_mprim(file_name):
    with open(file_name) as f:
        lines = [line.strip() for line in f if line.strip()]
    header = {}
    primitives = []
    i = 0
    while i < len(lines):
        key, value = lines[i].split(":")
        if key != "primID":
            header[key] = float(value)
            i += 1
            continue
        start = int(lines[i + 1].split(":")[1])
        end = [int(v) for v in lines[i + 2].split(":")[1].split()]
        number = int(lines[i + 4].split(":")[1])
        poses = [[float(v) for v in line.split()] for line in lines[i + 5:i + 5 + number]]
        primitives.append((start, end, poses))
        i += 5 + number
    return header, primitives

def convert(header, primitives):
    angle_num = int(header["numberofangles"])
    resolution = header["resolution_m"]
    step = 2.0 * math.pi / angle_num
    # 终点在车头后方的是倒车
    primitives = [p for p in primitives if p[1][0] * math.cos(p[0] * step) + p[1][1] * math.sin(p[0] * step) > 0]

    # mprim 里 16 个朝向按 22.5 度等分, 但直行基元受栅格限制, 实际方向是 0、26.6、45、63.4 度...
    # 这里用直行基元的实际方向当朝向, 直线才走得直
    headings = [i * step for i in range(angle_num)]
    for start, end, _ in primitives:
        if end[2] % angle_num == start:
            headings[start] = math.atan2(end[1], end[0]) % (2.0 * math.pi)

    result = []
    min_radius = float("inf")
    for start, end, poses in primitives:
        goal = end[2] % angle_num
        turn = math.remainder(headings[goal] - headings[start], 2.0 * math.pi)
        old_turn = math.remainder((goal - start) * step, 2.0 * math.pi)
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:]))
        radius = length / abs(turn) if goal != start else 0.0
        if goal != start:
            min_radius = min(min_radius, radius)
        new_poses = []
        for x, y, yaw in poses[1:-1]:
            ratio = math.remainder(yaw - start * step, 2.0 * math.pi) / old_turn if goal != start else 0.0
            new_poses.append([x, y, (headings[start] + ratio * turn) % (2.0 * math.pi)])
        new_poses.append([end[0] * resolution, end[1] * resolution, headings[goal]]) # 终点对齐到栅格
        result.append({
            "trajectory_id": len(result),
            "start_angle_index": start,
            "end_angle_index": goal,
            "left_turn": turn >= 0,
            "trajectory_radius": round(radius, 5),
            "trajectory_length": round(length, 5),
            "arc_length": round(length, 5) if goal != start else 0.0,
            "straight_length": round(length, 5) if goal == start else 0.0,
            "poses": [[round(v, 6) for v in pose] for pose in new_poses]
        })
    return {
        "version": 1.0,
        "lattice_metadata": {
            "motion_model": "ackermann",
            "turning_radius": round(min_radius, 3),
            "grid_resolution": resolution,
            "num_of_headings": angle_num,
            "heading_angles": headings,
            "number_of_trajectories": len(result)
        },
        "primitives": result
    }

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mprim")
    parser.add_argument("json")
    args = parser.parse_args()
    lattice = convert(*read_mprim(args.mprim))
    with open(args.json, "w") as f:
        json.dump(lattice, f)
    meta = lattice["lattice_metadata"]
    print("%d primitives, %d headings, min turning radius %.3f m" % (meta["number_of_trajectories"], meta["num_of_headings"], meta["turning_radius"]))

if __name__ == "__main__":
    main()

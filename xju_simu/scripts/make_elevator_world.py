#!/usr/bin/env python3
"""
    按 elevator_building.yaml 生成带电梯的多层楼场景, 以及每一层的地图
    ---场景和地图用同一份数据, 所以墙的位置完全一致
    ---地图里电梯门是开着的, 轿厢停在这一层, 相当于开着门建图
"""
import argparse
import math
import os
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

THICKNESS = 0.1        # 隔墙厚度
CABIN_WALL = 0.05      # 轿厢壁厚度
RESOLUTION = 0.05      # 地图分辨率
TAG_PLATE = 0.4        # 标签板的边长, 10 格, 其中黑框占 8 格, 所以标签边长是 0.32
FREE, OCCUPIED, UNKNOWN = 254, 0, 205


def inertial(mass, dx, dy, dz):
    """长方体的惯量"""
    ixx, iyy, izz = (mass / 12.0 * (a * a + b * b) for a, b in ((dy, dz), (dx, dz), (dx, dy)))
    return (f"<inertial><mass>{mass}</mass><inertia><ixx>{ixx:.4f}</ixx><iyy>{iyy:.4f}</iyy><izz>{izz:.4f}</izz>"
            "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>")


class Box:
    """水平放置的长方体, 位置是中心"""
    def __init__(self, name, center, size, yaw=0.0, color=(0.8, 0.8, 0.8), alpha=1.0, texture=None, pitch=0.0, collide=True):
        self.name, self.center, self.size, self.yaw = name, center, size, yaw
        self.color, self.alpha, self.texture, self.pitch, self.collide = color, alpha, texture, pitch, collide

    def to_sdf(self):
        pose = "{:.4f} {:.4f} {:.4f} 0 {:.5f} {:.5f}".format(*self.center, self.pitch, self.yaw)
        geometry = "<geometry><box><size>{:.4f} {:.4f} {:.4f}</size></box></geometry>".format(*self.size)
        rgb = "{:.2f} {:.2f} {:.2f} {:.2f}".format(*self.color, self.alpha)
        material = f"<ambient>{rgb}</ambient><diffuse>{rgb}</diffuse><specular>0.1 0.1 0.1 1</specular>"
        if self.texture:
            material += (f"<pbr><metal><albedo_map>model://xju_simu/media/textures/{self.texture}</albedo_map>"
                         "<roughness>0.9</roughness><metalness>0.0</metalness></metal></pbr>")
        text = f"""
        <visual name="{self.name}">
          <pose>{pose}</pose>{geometry}
          <transparency>{1.0 - self.alpha:.2f}</transparency>
          <material>{material}</material>
        </visual>"""
        if self.collide:
            text += f"""
        <collision name="{self.name}"><pose>{pose}</pose>{geometry}</collision>"""
        return text

    def covers(self, x, y):
        """哪些点在这个长方体的水平投影里"""
        dx, dy = x - self.center[0], y - self.center[1]
        u = dx * math.cos(self.yaw) + dy * math.sin(self.yaw)
        v = -dx * math.sin(self.yaw) + dy * math.cos(self.yaw)
        return (np.abs(u) <= self.size[0] / 2.0) & (np.abs(v) <= self.size[1] / 2.0)


class Building:
    def __init__(self, config):
        self.config = config
        self.floors = config["floors"]
        elevator = config["elevator"]
        self.elevator = elevator
        x, y, yaw = elevator["pose"]
        self.pose = (x, y, math.radians(yaw))
        self.length, self.width, self.cabin_height = elevator["cabin"]
        self.door_width, self.door_height = elevator["door"]
        # 沿门外方向从里到外: 轿厢前壁、轿门、缝隙、厅门、厅门墙
        self.cabin_front = self.length / 2.0 + CABIN_WALL
        self.cabin_door = self.cabin_front + 0.02
        self.cabin_sill = self.cabin_front + 0.055
        self.hall_sill = self.cabin_sill + 0.01
        self.hall_door = self.hall_sill + 0.025
        self.hall_wall = (self.hall_sill + 0.045, self.hall_sill + 0.185)

    def elevator_to_world(self, x, y):
        cx, cy, yaw = self.pose
        return cx + x * math.cos(yaw) - y * math.sin(yaw), cy + x * math.sin(yaw) + y * math.cos(yaw)

    def elevator_box(self, name, x, y, z, size, **kwargs):
        """用电梯坐标系的数值建一个世界坐标系里的长方体"""
        wx, wy = self.elevator_to_world(x, y)
        return Box(name, (wx, wy, z), size, yaw=self.pose[2], **kwargs)

    # ---------- 建筑 ----------
    def floor_walls(self, index):
        """这一层所有的墙和家具, 高度从这一层的地面算起"""
        floor = self.floors[index]
        x0, x1, y0, y1 = self.config["hall"]
        height = self.config["wall_height"]
        color = floor["color"]
        boxes = []

        def wall(name, xa, ya, xb, yb, **kwargs):
            length = math.hypot(xb - xa, yb - ya) + THICKNESS
            boxes.append(Box(name, ((xa + xb) / 2.0, (ya + yb) / 2.0, height / 2.0), (length, THICKNESS, height),
                             yaw=math.atan2(yb - ya, xb - xa), color=color, **kwargs))

        half = THICKNESS / 2.0
        # 南北两面墙半透明, 方便在界面里看到里面
        wall("wall_south", x0 - half, y0 - half, x1, y0 - half, alpha=0.4)
        wall("wall_north", x0 - half, y1 + half, x1, y1 + half, alpha=0.4)
        wall("wall_west", x0 - half, y0, x0 - half, y1)
        for i, (xa, ya, xb, yb) in enumerate(floor.get("walls", [])):
            wall(f"wall_{i}", xa, ya, xb, yb)
        for i, (x, y, dx, dy, dz) in enumerate(floor.get("blocks", [])):
            boxes.append(Box(f"block_{i}", (x, y, dz / 2.0), (dx, dy, dz), color=(0.55, 0.45, 0.35)))

        # 电梯门所在的墙, 中间留出门洞
        inner, outer = self.hall_wall
        depth = outer - inner
        side = (max(abs(y0), abs(y1)) + THICKNESS) - self.door_width / 2.0
        for name, sign in (("left", 1.0), ("right", -1.0)):
            boxes.append(self.elevator_box(f"hall_wall_{name}", (inner + outer) / 2.0, sign * (self.door_width + side) / 2.0,
                                           height / 2.0, (depth, side, height), color=color))
        return boxes

    def lintel(self):
        inner, outer = self.hall_wall
        height = self.config["wall_height"]
        return self.elevator_box("lintel", (inner + outer) / 2.0, 0.0, (height + self.door_height) / 2.0,
                                 (outer - inner, self.door_width, height - self.door_height), color=(0.6, 0.6, 0.65))

    def slab(self):
        """大厅的地面, 到厅门地坎为止"""
        x0, _, y0, y1 = self.config["hall"]
        edge = self.pose[0] - self.hall_sill
        thickness = self.config["slab_thickness"]
        return Box("slab", ((x0 - THICKNESS + edge) / 2.0, (y0 + y1) / 2.0, -thickness / 2.0),
                   (edge - x0 + THICKNESS, y1 - y0 + 2.0 * THICKNESS, thickness), color=(0.75, 0.75, 0.72))

    def building_sdf(self):
        links = ""
        for i, floor in enumerate(self.floors):
            boxes = [self.slab(), self.lintel()] + self.floor_walls(i)
            tag = floor["tag"]
            x, y, z, yaw = tag["pose"]
            # 薄板的正面(z 轴)朝着电梯
            boxes.append(Box("floor_tag", (x, y, z), (TAG_PLATE, TAG_PLATE, 0.01), yaw=math.radians(yaw), pitch=math.pi / 2.0,
                             color=(1, 1, 1), texture=f"tag36h11_{tag['id']}.png", collide=False))
            x, y, z = self.elevator["hall_panel"]
            boxes.append(self.elevator_box("hall_panel", x, y, z, (0.02, 0.12, 0.25), color=(0.25, 0.25, 0.3), collide=False))
            body = "".join(box.to_sdf() for box in boxes)
            links += f"""
      <link name="{floor['name']}">
        <pose>0 0 {floor['height']} 0 0 0</pose>{body}
      </link>"""
        # 电梯井的三面墙
        top = self.floors[-1]["height"] + self.config["wall_height"]
        bottom = -0.4
        middle, height = (top + bottom) / 2.0, top - bottom
        back = -(self.length / 2.0 + CABIN_WALL + 0.15)
        half = 1.05
        depth = self.hall_wall[0] - back
        shaft = [
            self.elevator_box("shaft_back", back - 0.05, 0.0, middle, (0.1, 2.0 * half + 0.1, height), alpha=0.3),
            self.elevator_box("shaft_left", back + depth / 2.0, half, middle, (depth, 0.1, height), alpha=0.3),
            self.elevator_box("shaft_right", back + depth / 2.0, -half, middle, (depth, 0.1, height), alpha=0.3),
        ]
        links += f"""
      <link name="shaft">{"".join(box.to_sdf() for box in shaft)}
      </link>"""
        return f"""
    <model name="building">
      <static>true</static>{links}
    </model>"""

    # ---------- 电梯 ----------
    def cabin_boxes(self):
        """轿厢, 用电梯坐标系的数值"""
        length, width, height = self.length, self.width, self.cabin_height
        steel = (0.72, 0.74, 0.78)
        side = (width - self.door_width) / 2.0
        front = length / 2.0 + CABIN_WALL / 2.0
        outer = width + 2.0 * CABIN_WALL
        return [
            Box("floor", ((self.cabin_sill - self.cabin_front) / 2.0, 0.0, -0.04),
                (self.cabin_sill + self.cabin_front, outer, 0.08), color=(0.4, 0.4, 0.42)),
            Box("ceiling", (0.0, 0.0, height + CABIN_WALL / 2.0), (length + 2.0 * CABIN_WALL, outer, CABIN_WALL), color=steel, alpha=0.5),
            Box("back", (-front, 0.0, height / 2.0), (CABIN_WALL, outer, height), color=steel),
            # 朝南的这一面半透明, 方便在界面里看到轿厢里面
            Box("left", (0.0, width / 2.0 + CABIN_WALL / 2.0, height / 2.0), (length, CABIN_WALL, height), color=steel, alpha=0.3),
            Box("right", (0.0, -width / 2.0 - CABIN_WALL / 2.0, height / 2.0), (length, CABIN_WALL, height), color=steel),
            Box("front_left", (front, (self.door_width + side) / 2.0, height / 2.0), (CABIN_WALL, side, height), color=steel),
            Box("front_right", (front, -(self.door_width + side) / 2.0, height / 2.0), (CABIN_WALL, side, height), color=steel),
            Box("front_top", (front, 0.0, (height + self.door_height) / 2.0), (CABIN_WALL, self.door_width, height - self.door_height), color=steel),
        ]

    def door_sdf(self, name, parent, x, z, sign):
        """一扇门板。关节正方向是开门方向"""
        width = self.door_width / 2.0
        panel = Box("panel", (0.0, 0.0, self.door_height / 2.0), (0.03, width + 0.01, self.door_height - 0.02), color=(0.6, 0.62, 0.68))
        return f"""
      <link name="{name}_panel">
        <pose>{x:.4f} {sign * width / 2.0:.4f} {z:.4f} 0 0 0</pose>
        <gravity>false</gravity>
        {inertial(30, *panel.size)}{panel.to_sdf()}
      </link>
      <joint name="{name}" type="prismatic">
        <parent>{parent}</parent><child>{name}_panel</child>
        <axis><xyz>0 {sign:.0f} 0</xyz><limit><lower>-0.01</lower><upper>{width + 0.02:.3f}</upper><effort>1e6</effort></limit></axis>
      </joint>"""

    def elevator_sdf(self):
        x, y, yaw = self.pose
        elevator = self.elevator
        doors = self.door_sdf("cabin_door_left", "cabin", self.cabin_door, 0.0, 1)
        doors += self.door_sdf("cabin_door_right", "cabin", self.cabin_door, 0.0, -1)
        for i, floor in enumerate(self.floors):
            doors += self.door_sdf(f"landing_door_{i}_left", "world", self.hall_door, floor["height"], 1)
            doors += self.door_sdf(f"landing_door_{i}_right", "world", self.hall_door, floor["height"], -1)
        cabin_tag = Box("cabin_tag", (-self.length / 2.0 + 0.006, 0.0, 0.75), (TAG_PLATE, TAG_PLATE, 0.01), pitch=math.pi / 2.0,
                        color=(1, 1, 1), texture="tag36h11_0.png", collide=False)
        cabin_panel = Box("cabin_panel", elevator["cabin_panel"], (0.2, 0.02, 0.5), color=(0.25, 0.25, 0.3), collide=False)
        cabin = "".join(box.to_sdf() for box in self.cabin_boxes() + [cabin_tag, cabin_panel])
        names = " ".join(["xju"] + [f"passenger_{i + 1}" for i in range(self.config.get("passengers", 0))])
        heights = " ".join(str(floor["height"]) for floor in self.floors)
        travel = self.floors[-1]["height"] - self.floors[0]["height"]
        return f"""
    <model name="elevator">
      <pose>{x} {y} {self.floors[0]['height']} 0 0 {yaw:.6f}</pose>
      <link name="cabin">
        <gravity>false</gravity>
        {inertial(800, self.length, self.width, self.cabin_height)}{cabin}
      </link>
      <joint name="lift" type="prismatic">
        <parent>world</parent><child>cabin</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-0.1</lower><upper>{travel + 0.1:.2f}</upper><effort>1e6</effort></limit></axis>
      </joint>{doors}
      <plugin filename="xju_elevator_system" name="xju_gz_plugins::ElevatorSystem">
        <topic>elevator_sim</topic>
        <floor_heights>{heights}</floor_heights>
        <start_floor>{elevator['start_floor']}</start_floor>
        <max_speed>{elevator['max_speed']}</max_speed>
        <max_acc>{elevator['max_acc']}</max_acc>
        <max_jerk>{elevator['max_jerk']}</max_jerk>
        <door_dwell>{elevator['door_dwell']}</door_dwell>
        <door_travel>{self.door_width / 2.0}</door_travel>
        <door_x>{(self.cabin_door + self.hall_door) / 2.0:.3f}</door_x>
        <door_width>{self.door_width}</door_width>
        <curtain_models>{names}</curtain_models>
      </plugin>
    </model>"""

    def passenger_sdf(self, index):
        """乘客: 两条腿加上半身, 只给激光和相机看, 不参与碰撞。由 elevator_passenger_node 移动, 出场前站在电梯井后面"""
        def cylinder(name, px, py, z, radius, length, color):
            return f"""
        <visual name="{name}">
          <pose>{px} {py} {z} 0 0 0</pose>
          <geometry><cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>"""
        cloth = ("0.2 0.4 0.7 1", "0.7 0.35 0.2 1", "0.25 0.55 0.3 1", "0.5 0.3 0.6 1")[index % 4]
        x, y = self.elevator_to_world(-4.0, 0.8 * index - 1.2)
        body = cylinder("leg_left", 0, 0.1, 0.4, 0.07, 0.8, "0.2 0.2 0.25 1") + cylinder("leg_right", 0, -0.1, 0.4, 0.07, 0.8, "0.2 0.2 0.25 1")
        body += cylinder("body", 0, 0, 1.1, 0.18, 0.6, cloth) + cylinder("head", 0, 0, 1.55, 0.1, 0.25, "0.85 0.7 0.6 1")
        return f"""
    <model name="passenger_{index + 1}">
      <pose>{x:.2f} {y:.2f} {self.floors[0]['height']} 0 0 0</pose>
      <link name="link">
        <gravity>false</gravity>
        {inertial(60, 0.3, 0.4, 1.7)}{body}
      </link>
    </model>"""

    def world_sdf(self):
        passengers = "".join(self.passenger_sdf(i) for i in range(self.config.get("passengers", 0)))
        return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- 由 make_elevator_world.py 按 elevator_building.yaml 生成, 不要直接改这个文件 -->
<sdf version="1.9">
  <world name="default">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <scene>
      <ambient>0.7 0.7 0.7 1</ambient>
      <background>0.75 0.8 0.85 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.6 0.6 0.6 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.5 0.2 -0.8</direction>
    </light>{self.building_sdf()}{self.elevator_sdf()}{passengers}
  </world>
</sdf>
"""

    # ---------- 地图 ----------
    def map_origin(self, index):
        x, y, yaw = self.floors[index]["map_origin"]
        return x, y, math.radians(yaw)

    def world_to_map(self, index, x, y, yaw):
        ox, oy, oyaw = self.map_origin(index)
        dx, dy = x - ox, y - oy
        return (dx * math.cos(oyaw) + dy * math.sin(oyaw), -dx * math.sin(oyaw) + dy * math.cos(oyaw),
                math.atan2(math.sin(yaw - oyaw), math.cos(yaw - oyaw)))

    def draw_map(self, index):
        """返回栅格(第 0 行是最上面)和地图左下角的坐标"""
        ox, oy, oyaw = self.map_origin(index)
        x0, x1, y0, y1 = self.config["hall"]
        back = -(self.length / 2.0 + CABIN_WALL + 0.1)
        corners = [(x0, y0), (x0, y1), (x1, y0), (x1, y1), self.elevator_to_world(back, 1.1), self.elevator_to_world(back, -1.1)]
        points = np.array([self.world_to_map(index, x, y, 0.0)[:2] for x, y in corners])
        low = np.floor((points.min(axis=0) - 0.5) / RESOLUTION) * RESOLUTION
        high = points.max(axis=0) + 0.5
        cols, rows = np.ceil((high - low) / RESOLUTION).astype(int)
        # 每个栅格取 3x3 个点, 有三分之一以上在墙里就算墙
        offsets = (np.arange(3) + 0.5) / 3.0
        wall = np.zeros((rows, cols))
        inside = np.zeros((rows, cols))
        boxes = self.floor_walls(index)
        cx, cy, cyaw = self.pose
        for box in self.cabin_boxes()[2:7]:
            wx, wy = self.elevator_to_world(box.center[0], box.center[1])
            boxes.append(Box(box.name, (wx, wy, 0.0), box.size, yaw=cyaw))
        # 开着的门板缩在两侧, 和门套一起围出门洞
        for sign in (1.0, -1.0):
            gap = self.hall_wall[0] - self.length / 2.0
            wx, wy = self.elevator_to_world(self.length / 2.0 + gap / 2.0, sign * (self.door_width / 2.0 + 0.2))
            boxes.append(Box("panel", (wx, wy, 0.0), (gap, 0.4, 1.0), yaw=cyaw))
        for i in offsets:
            for j in offsets:
                mx = low[0] + (np.arange(cols) + i) * RESOLUTION
                my = low[1] + (np.arange(rows) + j) * RESOLUTION
                mx, my = np.meshgrid(mx, my)
                wx = ox + mx * math.cos(oyaw) - my * math.sin(oyaw)
                wy = oy + mx * math.sin(oyaw) + my * math.cos(oyaw)
                hit = np.zeros(wx.shape, bool)
                for box in boxes:
                    hit |= box.covers(wx, wy)
                wall += hit
                ex = (wx - cx) * math.cos(cyaw) + (wy - cy) * math.sin(cyaw)
                ey = -(wx - cx) * math.sin(cyaw) + (wy - cy) * math.cos(cyaw)
                hall = (wx > x0) & (wx < x1) & (wy > y0) & (wy < y1) & (ex > self.hall_wall[1])
                cabin = (np.abs(ex) < self.length / 2.0) & (np.abs(ey) < self.width / 2.0)
                door = (ex >= self.length / 2.0) & (ex <= self.hall_wall[1]) & (np.abs(ey) < self.door_width / 2.0)
                inside += hall | cabin | door
        grid = np.full((rows, cols), UNKNOWN, np.uint8)
        grid[inside > 4] = FREE
        grid[wall >= 3] = OCCUPIED
        return grid[::-1], low

    def save_maps(self, directory):
        for i, floor in enumerate(self.floors):
            grid, low = self.draw_map(i)
            name = f"elevator_{floor['name'].lower()}"
            with open(os.path.join(directory, name + ".pgm"), "wb") as file:
                file.write(b"P5\n%d %d\n255\n" % (grid.shape[1], grid.shape[0]) + grid.tobytes())
            with open(os.path.join(directory, name + ".yaml"), "w") as file:
                file.write(f"image: {name}.pgm\nresolution: {RESOLUTION}\norigin: [{low[0]:.3f}, {low[1]:.3f}, 0.0]\n"
                           "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
            pose = self.world_to_map(i, *self.pose)
            print(f"{name}: {grid.shape[1]} x {grid.shape[0]}, elevator_pose: [{pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:.4f}]")


def main():
    config = os.path.join(get_package_share_directory("xju_simu"), "config", "elevator_building.yaml")
    parser = argparse.ArgumentParser(description="生成带电梯的多层楼场景和地图")
    parser.add_argument("--config", default=config, help="楼的描述")
    parser.add_argument("--world", default="elevator.sdf", help="生成的场景文件")
    parser.add_argument("--map-dir", default=".", help="地图放到哪个目录")
    args = parser.parse_args()
    with open(args.config, encoding="utf-8") as file:
        building = Building(yaml.safe_load(file))
    with open(args.world, "w", encoding="utf-8") as file:
        file.write(building.world_sdf())
    building.save_maps(args.map_dir)


if __name__ == "__main__":
    main()

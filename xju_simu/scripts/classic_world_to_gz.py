#!/usr/bin/env python3
"""
    把 Gazebo Classic 的 .world 或 model.sdf 转成 Gazebo Harmonic 能直接加载的 .sdf
    ---Classic 加载时会用 <state> 里保存的位姿覆盖模型自己的 <pose>, Harmonic 会忽略 <state>,
        所以要先把 <state> 里的位姿和缩放写回模型
    ---Harmonic 不支持 OGRE 材质脚本, 这里换成颜色或者贴图
    ---model:// 引用的外部网格换成同尺寸的圆柱或方块, 不联网也能加载
"""
import argparse
import math
import re
import sys

import numpy as np
from lxml import etree

# 材质脚本名 -> 颜色
COLORS = {
    "Gazebo/Grey": "0.3 0.3 0.3 1",
    "Gazebo/Bricks": "0.55 0.27 0.18 1",
    "Gazebo/Wood": "0.6 0.42 0.25 1",
    "Gazebo/Red": "0.8 0.1 0.1 1",
    "Gazebo/Blue": "0.1 0.1 0.8 1",
    "BrickBox/Diffuse": "0.55 0.27 0.18 1",
    "Table/Marble_Lightmap": "0.85 0.85 0.82 1",
    "TexturedShape/Squares": "0.7 0.6 0.2 1",
}
# 材质脚本名 -> 贴图
TEXTURES = {
    "WoodGround/Image": "woodground1024.png",
    "Gazebo/table_8_9_10": "tag36h11_8_9_10.png",
}
# 外部网格 -> 代替的形状: (形状, 尺寸, 网格原点到形状中心的高度, 颜色)
MESHES = {
    "drc_practice_blue_cylinder/meshes/cylinder.dae": ("cylinder", (0.279, 0.863), 0.4315, "0.1 0.2 0.8 1"),
    "first_2015_trash_can/meshes/trash_can.dae": ("cylinder", (0.283, 0.737), 0.3685, "0.35 0.35 0.35 1"),
    "construction_barrel/meshes/construction_barrel.dae": ("cylinder", (0.36, 1.55), 0.775, "1.0 0.45 0.05 1"),
    "construction_cone/meshes/construction_cone.dae": ("cylinder", (0.25, 1.09), 0.545, "1.0 0.45 0.05 1"),
    "table_marble/meshes/table_lightmap.dae": ("box", (2.61, 1.9, 0.96), -0.165, "0.85 0.85 0.82 1"),
    "brick_box_3x1x3/meshes/simple_box.dae": ("box", (3.0, 1.0, 3.0), 0.0, "0.55 0.27 0.18 1"),
}
# Harmonic 的系统插件: 物理, 用户命令, 场景广播, 传感器, IMU
PLUGINS = [
    ("gz-sim-physics-system", "gz::sim::systems::Physics", {}),
    ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands", {}),
    ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster", {}),
    ("gz-sim-sensors-system", "gz::sim::systems::Sensors", {"render_engine": "ogre2"}),
    ("gz-sim-imu-system", "gz::sim::systems::Imu", {}),
]


def pose_to_matrix(text):
    x, y, z, roll, pitch, yaw = [float(v) for v in (text or "0 0 0 0 0 0").split()]
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    mat = np.eye(4)
    mat[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    mat[:3, 3] = [x, y, z]
    return mat


def matrix_to_pose(mat):
    pitch = math.asin(max(-1.0, min(1.0, -mat[2, 0])))
    if abs(abs(pitch) - math.pi / 2) < 1e-6:
        roll, yaw = 0.0, math.atan2(-mat[0, 1], mat[1, 1])
    else:
        roll, yaw = math.atan2(mat[2, 1], mat[2, 2]), math.atan2(mat[1, 0], mat[0, 0])
    values = [mat[0, 3], mat[1, 3], mat[2, 3], roll, pitch, yaw]
    # 静止物体在 state 里会留下 1e-6 量级的抖动, 直接取整
    return " ".join("%g" % (0.0 if abs(v) < 2e-5 else round(v, 5)) for v in values)


def set_child_text(parent, tag, text, index=0):
    child = parent.find(tag)
    if child is None:
        child = etree.Element(tag)
        parent.insert(index, child)
    child.attrib.clear()
    child.text = text


def scale_geometry(element, scale):
    for geometry in element.iter("geometry"):
        for size in geometry.iter("size"):
            size.text = " ".join("%g" % (float(v) * s) for v, s in zip(size.text.split(), scale))
        for radius in geometry.iter("radius"):
            radius.text = "%g" % (float(radius.text) * scale[0])
        for length in geometry.iter("length"):
            length.text = "%g" % (float(length.text) * scale[2])


def apply_state(world):
    """把 <state> 里的位姿和缩放写回模型"""
    state = world.find("state")
    if state is None:
        return
    models = {m.get("name"): m for m in world.findall("model")}
    for model_state in state.findall("model"):
        model = models.get(model_state.get("name"))
        if model is None:
            continue
        model_mat = pose_to_matrix(model_state.findtext("pose"))
        set_child_text(model, "pose", matrix_to_pose(model_mat))
        links = {link.get("name"): link for link in model.findall("link")}
        for link_state in model_state.findall("link"):
            link = links.get(link_state.get("name"))
            if link is not None:
                relative = np.linalg.inv(model_mat) @ pose_to_matrix(link_state.findtext("pose"))
                set_child_text(link, "pose", matrix_to_pose(relative))
        scale = [float(v) for v in (model_state.findtext("scale") or "1 1 1").split()]
        size_text = [s.text for s in model.iter("size")] + [r.text for r in model.iter("radius")]
        # state 里的缩放只在模型还是单位尺寸时才需要乘上去, 另存过的模型已经带了缩放后的尺寸
        if scale != [1.0, 1.0, 1.0] and any(t in ("1 1 1", "0.5") for t in size_text):
            scale_geometry(model, scale)
    world.remove(state)


def replace_mesh(element):
    mesh = element.find("geometry/mesh")
    if mesh is None:
        return
    uri = re.sub(r"^model:/+", "", mesh.findtext("uri").strip())
    if uri not in MESHES:
        sys.exit("没有登记网格 %s 的代替形状, 请先在 MESHES 里补上" % uri)
    shape, size, height, color = MESHES[uri]
    geometry = element.find("geometry")
    geometry.clear()
    node = etree.SubElement(geometry, shape)
    if shape == "cylinder":
        etree.SubElement(node, "radius").text = "%g" % size[0]
        etree.SubElement(node, "length").text = "%g" % size[1]
    else:
        etree.SubElement(node, "size").text = " ".join("%g" % v for v in size)
    offset = np.eye(4)
    offset[2, 3] = height
    set_child_text(element, "pose", matrix_to_pose(pose_to_matrix(element.findtext("pose")) @ offset))
    if element.tag == "visual":
        for material in element.findall("material"):
            element.remove(material)
        set_material(etree.SubElement(element, "material"), color)


def set_material(material, color=None, texture=None):
    material.clear()
    rgba = color or "1 1 1 1"
    etree.SubElement(material, "ambient").text = rgba
    etree.SubElement(material, "diffuse").text = rgba
    etree.SubElement(material, "specular").text = "0.1 0.1 0.1 1"
    if texture:
        metal = etree.SubElement(etree.SubElement(material, "pbr"), "metal")
        etree.SubElement(metal, "albedo_map").text = "model://xju_simu/media/textures/" + texture
        etree.SubElement(metal, "roughness").text = "0.9"
        etree.SubElement(metal, "metalness").text = "0.0"


def convert_material(material):
    script = material.find("script")
    if script is None:
        return
    name = script.findtext("name")
    wallpaper = re.match(r"wallpaper/wallpaper(\d+)$", name or "")
    if wallpaper:
        set_material(material, texture="wall%s.png" % wallpaper.group(1))
    elif name in TEXTURES:
        set_material(material, texture=TEXTURES[name])
    elif name in COLORS:
        set_material(material, color=COLORS[name])
    else:
        sys.exit("没有登记材质 %s, 请先在 COLORS 或 TEXTURES 里补上" % name)


def convert_world(world):
    apply_state(world)
    for tag in ("gui", "audio", "wind", "atmosphere"):
        for node in world.findall(tag):
            world.remove(node)
    physics = world.find("physics")
    physics.clear()
    physics.set("name", "default_physics")
    physics.set("type", "ode")
    etree.SubElement(physics, "max_step_size").text = "0.001"
    etree.SubElement(physics, "real_time_factor").text = "1"
    for i, (filename, name, params) in enumerate(PLUGINS):
        plugin = etree.Element("plugin", filename=filename, name=name)
        for key, value in params.items():
            etree.SubElement(plugin, key).text = value
        world.insert(i, plugin)


def convert(root):
    root.set("version", "1.9")
    world = root.find("world")
    if world is not None:
        convert_world(world)
    for node in list(root.iter("collision", "visual")):
        replace_mesh(node)
    for material in list(root.iter("material")):
        convert_material(material)
    for pose in root.iter("pose"):
        pose.attrib.clear()


def main():
    parser = argparse.ArgumentParser(description="Gazebo Classic 的 world 或模型转 Gazebo Harmonic sdf")
    parser.add_argument("input", help="Classic 的 .world 或 model.sdf 文件")
    parser.add_argument("output", help="输出的 .sdf 文件")
    args = parser.parse_args()

    tree = etree.parse(args.input, etree.XMLParser(remove_blank_text=True, remove_comments=True))
    convert(tree.getroot())
    tree.write(args.output, pretty_print=True, xml_declaration=True, encoding="utf-8")
    print("%s -> %s" % (args.input, args.output))


if __name__ == "__main__":
    main()

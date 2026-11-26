from pathlib import Path
import math
import json
import os
import xml.etree.ElementTree as ET

os.chdir(Path(__file__).resolve().parents[1])
ET.register_namespace("xacro", "http://www.ros.org/wiki/xacro")

source = Path("config/underground_loop.sdf.xacro")
target = Path("config/underground_loop_obstacles.sdf.xacro")
tree = ET.parse(source)
world = tree.getroot().find("world")
assert world is not None
items = []

def add(name, shape, dimensions, pose, color):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(map(str, pose))
    link = ET.SubElement(model, "link", name="body")

    for kind in ("collision", "visual"):
        part = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(part, "geometry")
        primitive = ET.SubElement(geometry, shape)
        if shape == "box":
            ET.SubElement(primitive, "size").text = (
                " ".join(map(str, dimensions))
            )
        else:
            ET.SubElement(primitive, "radius").text = str(dimensions[0])
            ET.SubElement(primitive, "length").text = str(dimensions[1])
        if kind == "visual":
            material = ET.SubElement(part, "material")
            for field in ("ambient", "diffuse"):
                ET.SubElement(material, field).text = color

    items.append(dict(
        name=name, shape=shape,
        dimensions=dimensions, pose=pose
    ))

def block(name, x, y, length, width, height,
          yaw=0, color="0.38 0.34 0.29 1", z=None):
    if z is None:
        z = height / 2
    add(name, "box", [length, width, height],
        [x, y, z, 0, 0, yaw], color)

def barrier(name, x, y, length):
    block(
        name + "_panel", x, y, length, 0.14, 0.55,
        color="1 0.48 0.04 1", z=0.325
    )
    for i, side in enumerate((-1, 1)):
        block(
            name + f"_post_{i}",
            x + side * length * 0.4, y,
            0.08, 0.26, 0.65,
            color="0.85 0.85 0.85 1"
        )

barrier("barrier_west_inner", -3.7, 0.7, 0.8)
barrier("barrier_west_outer", -5.25, -1.1, 1.0)
barrier("barrier_east", 5.35, 1.5, 0.95)

for i, x in enumerate((-2.8, -1.3)):
    add(
        f"maintenance_pipe_{i}", "cylinder", [0.2, 1.1],
        [x, 3.2, 0.2, 0, math.pi / 2, 0],
        "0.28 0.36 0.40 1"
    )

rocks = [
    (1.55, 1.95, 0.38, 0.28, 0.26, 0.4),
    (2.05, 2.12, 0.46, 0.32, 0.34, -0.3),
    (2.48, 1.90, 0.30, 0.24, 0.24, 0.6),
    (-1.80, -3.08, 0.42, 0.30, 0.28, 0.3),
    (-1.30, -3.05, 0.34, 0.26, 0.25, -0.4),
    (-0.86, -3.10, 0.28, 0.24, 0.22, 0.7)
]

for i, (x, y, length, width, height, yaw) in enumerate(rocks):
    block(f"rubble_{i:02d}", x, y, length, width, height, yaw)

start = Path("scripts/start_loop.sh").read_text()
old_name = "underground_loop.sdf.xacro"
assert start.count(old_name) == 1, "Check world path in start_loop.sh."
start = start.replace(old_name, target.name)

ET.indent(tree, space="  ")
tree.write(target, encoding="utf-8", xml_declaration=True)
ET.parse(target)

Path("scripts/start_loop_obstacles.sh").write_text(start)
Path("config/underground_loop_obstacles.json").write_text(
    json.dumps(
        {"frame": "world", "units": "metres", "objects": items},
        indent=2
    )
)

print("Created:", target)
print("Created: scripts/start_loop_obstacles.sh")
print("Added: 3 barriers, 2 pipes, 6 rubble blocks")
print("Original loop world preserved.")
print("XML check: PASS")

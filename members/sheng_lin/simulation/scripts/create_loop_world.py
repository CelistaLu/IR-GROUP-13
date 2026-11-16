from pathlib import Path
import math
import os
import xml.etree.ElementTree as ET

os.chdir(Path(__file__).resolve().parents[1])
ET.register_namespace("xacro", "http://www.ros.org/wiki/xacro")

source = Path("config/tb3_software.sdf.xacro")
target = Path("config/underground_loop.sdf.xacro")
launcher = Path("scripts/start_loop.sh")

assert not target.exists(), "Loop world already exists; stop to avoid overwriting."

tree = ET.parse(source)
world = tree.getroot().find("world")
assert world is not None

old = world.find("model[@name='turtlebot3_world']")
assert old is not None, "Original environment model not found."
world.remove(old)

def box(name, x, y, length, width, height, yaw=0):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = (
        f"{x} {y} {height / 2} 0 0 {yaw}"
    )
    link = ET.SubElement(model, "link", name="body")
    for kind in ("collision", "visual"):
        part = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(part, "geometry")
        shape = ET.SubElement(geometry, "box")
        ET.SubElement(shape, "size").text = (
            f"{length} {width} {height}"
        )
        if kind == "visual":
            material = ET.SubElement(part, "material")
            for field in ("ambient", "diffuse"):
                ET.SubElement(material, field).text = "0.5 0.52 0.55 1"

def walls(prefix, points):
    following = points[1:] + points[:1]
    for i, (a, b) in enumerate(zip(points, following)):
        dx, dy = b[0] - a[0], b[1] - a[1]
        box(
            f"{prefix}_{i:02d}",
            (a[0] + b[0]) / 2,
            (a[1] + b[1]) / 2,
            math.hypot(dx, dy) + 0.16,
            0.16, 1.5, math.atan2(dy, dx)
        )

outer = [
    (-6, -3.5), (1.5, -3.5),
    (1.5, -5), (3.5, -5),
    (4.2, -4.3), (4.2, -3.5),
    (5, -3.5), (6, -2.5),
    (6, 2.5), (4.8, 3.7),
    (1.2, 3.7), (1.2, 5.2),
    (-1.2, 5.2), (-1.2, 3.7),
    (-5, 3.7), (-6, 2.7)
]

island = [
    (-3, -1.5), (3, -1.5),
    (3, 0.8), (2.3, 1.5),
    (-3, 1.5)
]

walls("loop_outer", outer)
walls("loop_island", island)

box("equipment_east", 4.6, -1.0, 0.65, 1.0, 0.8)
box("equipment_northwest", -4.6, 2.2, 0.5, 0.5, 1.0)

start = Path("scripts/start_branch.sh").read_text()
old_name = "underground_branch.sdf.xacro"
assert old_name in start, "World path not found in launcher."
assert "x_pose:=-2.0" in start, "Check original spawn setting."

start = start.replace(old_name, target.name)
start = start.replace("x_pose:=-2.0", "x_pose:=-4.5")
assert '"$@"' in start, "Launcher argument forwarding not found."

start = start.replace(
    '"$@"',
    'robot_sdf:="$PWD/config/tb3_rgb.sdf.xacro" "$@"'
)

ET.indent(tree, space="  ")
tree.write(target, encoding="utf-8", xml_declaration=True)
ET.parse(target)
launcher.write_text(start)

print("Created:", target)
print("Created:", launcher)
print("Walls: 21; equipment obstacles: 2")
print("Robot spawn: x=-4.5, y=0.0")
print("XML check: PASS")

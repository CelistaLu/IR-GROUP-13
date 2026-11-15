from pathlib import Path
import copy
import math
import json
import os
import xml.etree.ElementTree as ET

os.chdir(Path(__file__).resolve().parents[1])
ET.register_namespace("xacro", "http://www.ros.org/wiki/xacro")

original = ET.parse(
    "config/underground_branch_signs.sdf.xacro"
).getroot().find("world")
assert original is not None

templates = {}
for model in original.findall("model"):
    uri = model.findtext(".//mesh/uri", "")
    for label in ("EXIT", "VALVE", "ELECTRIC"):
        if uri.endswith(f"/{label}.dae"):
            templates[label] = model

assert len(templates) == 3, "Could not find all three sign models."

tree = ET.parse("config/underground_loop_obstacles.sdf.xacro")
world = tree.getroot().find("world")
assert world is not None

placements = [
    ("EXIT", -5.90, 0.0, 0.0),
    ("EXIT", -4.0, -3.40, math.pi / 2),
    ("VALVE", 0.0, 5.10, -math.pi / 2),
    ("VALVE", -0.4, 1.60, math.pi / 2),
    ("ELECTRIC", 2.5, -4.90, math.pi / 2),
    ("ELECTRIC", 5.90, 0.0, math.pi)
]

records = []
for i, (label, x, y, yaw) in enumerate(placements):
    model = copy.deepcopy(templates[label])
    name = f"loop_sign_{label.lower()}_{i:02d}"
    model.set("name", name)
    pose = model.find("pose")
    assert pose is not None, "Sign model pose missing."
    pose.text = f"{x} {y} 0.34 0 0 {yaw}"
    world.append(model)
    records.append(dict(
        id=name, **{"class": label}, frame="world",
        position=[x, y, 0.34], yaw=yaw
    ))

for label in templates:
    mesh = Path(f"models/inspection_signs/meshes/{label}.dae")
    assert mesh.exists(), f"Missing sign mesh: {mesh}"

target = Path("config/underground_loop_obstacles_signs.sdf.xacro")
start = Path("scripts/start_loop_obstacles.sh").read_text()
old_name = "underground_loop_obstacles.sdf.xacro"
assert start.count(old_name) == 1, "Check launcher world path."
assert "exec ros2 launch" in start, "Launch command not found."

start = start.replace(old_name, target.name)
resource = (
    'export GZ_SIM_RESOURCE_PATH='
    '"$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"'
)
start = start.replace(
    "exec ros2 launch",
    resource + "\nexec ros2 launch",
    1
)

ET.indent(tree, space="  ")
tree.write(target, encoding="utf-8", xml_declaration=True)
ET.parse(target)

Path("config/underground_loop_signs.json").write_text(
    json.dumps(records, indent=2)
)
Path("scripts/start_loop_signs.sh").write_text(start)

print("Created:", target)
print("Created: scripts/start_loop_signs.sh")
print("Signs: EXIT x2, VALVE x2, ELECTRIC x2")
print("XML check: PASS")

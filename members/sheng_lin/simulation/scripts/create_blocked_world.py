from pathlib import Path
import json
import xml.etree.ElementTree as ET

base = Path(__file__).resolve().parent.parent
source = base / "config/underground_loop_obstacles_signs.sdf.xacro"
target = base / "config/underground_blocked.sdf.xacro"
metadata = base / "config/underground_blocked.json"
launcher = base / "scripts/start_blocked.sh"

for output in (target, metadata, launcher):
    assert not output.exists(), f"Already exists: {output}"

ET.register_namespace("xacro", "http://www.ros.org/wiki/xacro")
tree = ET.parse(source)
world = tree.getroot().find("world")
assert world is not None

objects = [
    {
        "name": "blocked_ring",
        "pose": [0, -2.5, 0.45, 0, 0, 0],
        "size": [0.6, 2.16, 0.9],
        "purpose": "Close lower ring; use alternative route"
    },
    {
        "name": "blocked_north_branch",
        "pose": [0, 4.05, 0.45, 0, 0, 0],
        "size": [2.56, 0.5, 0.9],
        "purpose": "Make northern valve inspection point unreachable"
    },
    {
        "name": "partial_rubble",
        "pose": [-3.9, 3.05, 0.25, 0, 0, 0.25],
        "size": [0.7, 0.8, 0.5],
        "purpose": "Leave a narrow passage on the inner side"
    }
]


for item in objects:
    model = ET.SubElement(world, "model", name=item["name"])
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(map(str, item["pose"]))
    link = ET.SubElement(model, "link", name="body")

    for kind in ("collision", "visual"):
        element = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(element, "geometry")
        box = ET.SubElement(geometry, "box")
        ET.SubElement(box, "size").text = " ".join(map(str, item["size"]))
        if kind == "visual":
            material = ET.SubElement(element, "material")
            color = "0.85 0.35 0.08 1"
            if item["name"] == "partial_rubble":
                color = "0.35 0.32 0.28 1"
            ET.SubElement(material, "ambient").text = color
            ET.SubElement(material, "diffuse").text = color

old_world = "underground_loop_obstacles_signs.sdf.xacro"
text = (base / "scripts/start_loop_signs.sh").read_text()
assert text.count(old_world) == 1, "Unexpected launcher content"
text = text.replace(old_world, target.name)

ET.indent(tree, space="  ")
tree.write(target, encoding="utf-8", xml_declaration=True)
metadata.write_text(json.dumps({
    "frame": "world",
    "units": "metres",
    "spawn_xy": [-4.5, 0],
    "added_obstacles": objects
}, indent=2) + "\n")
launcher.write_text(text)
ET.parse(target)

print("Created:", target.name)
print("Created:", metadata.name)
print("Created:", launcher.name)
print("XML check: PASS")
print("Spawn unchanged: (-4.5, 0)")
print("Previous scenes preserved.")

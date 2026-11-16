from pathlib import Path
import os
import math
import json
import xml.etree.ElementTree as ET

os.chdir(Path(__file__).resolve().parents[1])
ET.register_namespace("xacro", "http://www.ros.org/wiki/xacro")
assets = Path("models/inspection_signs/meshes")
assets.mkdir(parents=True, exist_ok=True)
from pathlib import Path
import os
import math
import json
import xml.etree.ElementTree as ET

os.chdir(Path(__file__).resolve().parents[1])
ET.register_namespace("xacro", "http://www.ros.org/wiki/xacro")
assets = Path("models/inspection_signs/meshes")
assets.mkdir(parents=True, exist_ok=True)

font = {
    "A": "01110/10001/10001/11111/10001/10001/10001",
    "C": "01111/10000/10000/10000/10000/10000/01111",
    "E": "11111/10000/10000/11110/10000/10000/11111",
    "I": "11111/00100/00100/00100/00100/00100/11111",
    "L": "10000/10000/10000/10000/10000/10000/11111",
    "R": "11110/10001/10001/11110/10100/10010/10001",
    "T": "11111/00100/00100/00100/00100/00100/00100",
    "V": "10001/10001/10001/10001/10001/01010/00100",
    "X": "10001/10001/01010/00100/01010/10001/10001",
}

def make_graphic(label):
    vertices = []

    def triangle(a, b, c):
        cross = ((b[0]-a[0])*(c[1]-a[1])
                 - (b[1]-a[1])*(c[0]-a[0]))
        if cross < 0:
            b, c = c, b
        vertices.extend([(0, *a), (0, *b), (0, *c)])

    def polygon(points):
        for i in range(1, len(points)-1):
            triangle(points[0], points[i], points[i+1])

    def rectangle(left, bottom, right, top):
        polygon([(left, bottom), (right, bottom),
                 (right, top), (left, top)])

    def stroke(a, b, width):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        nx, ny = -dy/length*width/2, dx/length*width/2
        polygon([(a[0]+nx, a[1]+ny),
                 (b[0]+nx, b[1]+ny),
                 (b[0]-nx, b[1]-ny),
                 (a[0]-nx, a[1]-ny)])

    if label == "ELECTRIC":
        polygon([(0.02, 0.12), (-0.075, 0.015),
                 (-0.005, 0.015), (0.005, 0.055)])
        polygon([(-0.005, 0.015), (-0.035, -0.075),
                 (0.075, 0.055), (0.005, 0.055)])
    elif label == "VALVE":
        radius = 0.055
        for i in range(20):
            a = 2*math.pi*i/20
            b = 2*math.pi*(i+1)/20
            stroke((radius*math.cos(a),
                    0.045+radius*math.sin(a)),
                   (radius*math.cos(b),
                    0.045+radius*math.sin(b)), 0.01)
        stroke((-radius, 0.045), (radius, 0.045), 0.01)
        stroke((0, 0.045-radius), (0, 0.045+radius), 0.01)
        stroke((0, -0.01), (0, -0.05), 0.012)
        stroke((-0.10, -0.05), (0.10, -0.05), 0.015)
    else:
        rectangle(-0.03, 0.02, 0.13, 0.06)
        polygon([(-0.13, 0.04), (-0.03, -0.025),
                 (-0.03, 0.105)])

    pixel = 0.006
    left = -(len(label)*6-1)*pixel/2
    for letter_index, letter in enumerate(label):
        for row, bits in enumerate(font[letter].split("/")):
            for col, bit in enumerate(bits):
                if bit == "1":
                    u = left + (letter_index*6+col)*pixel
                    top = -0.10-row*pixel
                    rectangle(u, top-pixel, u+pixel, top)
    return vertices

def write_mesh(label):
    vertices = make_graphic(label)
    positions = " ".join(str(v) for p in vertices for v in p)
    indices = " ".join(f"{i} 0" for i in range(len(vertices)))
    xml = f'''<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema"
 version="1.4.1">
 <asset>
  <created>2026-11-08T00:00:00Z</created>
  <modified>2026-11-08T00:00:00Z</modified>
  <unit name="meter" meter="1"/><up_axis>Z_UP</up_axis>
 </asset>
 <library_geometries><geometry id="graphic"><mesh>
  <source id="positions">
   <float_array id="positions-array" count="{len(vertices)*3}">
    {positions}
   </float_array>
   <technique_common>
    <accessor source="#positions-array" count="{len(vertices)}" stride="3">
     <param name="X" type="float"/><param name="Y" type="float"/>
     <param name="Z" type="float"/>
    </accessor>
   </technique_common>
  </source>
  <source id="normals">
   <float_array id="normals-array" count="3">1 0 0</float_array>
   <technique_common>
    <accessor source="#normals-array" count="1" stride="3">
     <param name="X" type="float"/><param name="Y" type="float"/>
     <param name="Z" type="float"/>
    </accessor>
   </technique_common>
  </source>
  <vertices id="vertices">
   <input semantic="POSITION" source="#positions"/>
  </vertices>
  <triangles count="{len(vertices)//3}">
   <input semantic="VERTEX" source="#vertices" offset="0"/>
   <input semantic="NORMAL" source="#normals" offset="1"/>
   <p>{indices}</p>
  </triangles>
 </mesh></geometry></library_geometries>
 <library_visual_scenes><visual_scene id="Scene">
  <node id="graphic-node"><instance_geometry url="#graphic"/></node>
 </visual_scene></library_visual_scenes>
 <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>'''
    ET.fromstring(xml)
    (assets / f"{label}.dae").write_text(xml)

def material(visual, colour):
    mat = ET.SubElement(visual, "material")
    for channel in ("ambient", "diffuse"):
        ET.SubElement(mat, channel).text = colour

tree = ET.parse("config/underground_branch.sdf.xacro")
world = tree.getroot().find("world")
assert world is not None, "World not found."

signs = [
    ("ELECTRIC", 3.40, 0.0, math.pi, "1 0.8 0 1"),
    ("VALVE", 0.10, 2.3, math.pi, "0.02 0.25 0.8 1"),
    ("EXIT", -3.40, 0.0, 0.0, "0.02 0.55 0.12 1"),
]

records = []
for label, x, y, yaw, colour in signs:
    write_mesh(label)
    model = ET.SubElement(world, "model", name=f"sign_{label.lower()}")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{x} {y} 0.34 0 0 {yaw}"
    link = ET.SubElement(model, "link", name="sign")

    for kind in ("collision", "visual"):
        part = ET.SubElement(link, kind, name="board")
        box = ET.SubElement(ET.SubElement(part, "geometry"), "box")
        ET.SubElement(box, "size").text = "0.02 0.48 0.32"
        if kind == "visual":
            material(part, colour)

    graphic = ET.SubElement(link, "visual", name="graphic")
    ET.SubElement(graphic, "pose").text = "0.011 0 0 0 0 0"
    mesh = ET.SubElement(ET.SubElement(graphic, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = (
        f"model://inspection_signs/meshes/{label}.dae"
    )
    material(graphic, "0 0 0 1" if label == "ELECTRIC" else "1 1 1 1")
    records.append({
        "id": f"sign_{label.lower()}",
        "class": label, "frame": "world",
        "position": [x, y, 0.34], "yaw": yaw,
        "width": 0.48, "height": 0.32,
    })

target = Path("config/underground_branch_signs.sdf.xacro")
ET.indent(tree, space="  ")
tree.write(target, encoding="utf-8", xml_declaration=True)
ET.parse(target)

Path("config/underground_branch_signs.json").write_text(
    json.dumps(records, indent=2)
)

text = Path("scripts/start_branch.sh").read_text()
assert text.count("underground_branch.sdf.xacro") == 1
assert text.count('"$@"') == 1
assert "exec ros2 launch" in text

text = text.replace(
    "underground_branch.sdf.xacro",
    "underground_branch_signs.sdf.xacro"
)
text = text.replace(
    "exec ros2 launch",
    'export GZ_SIM_RESOURCE_PATH="$PWD/models'
    '${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"\n'
    'exec ros2 launch', 1
)
text = text.replace(
    '"$@"',
    'robot_sdf:="$PWD/config/tb3_rgb.sdf.xacro" "$@"'
)
Path("scripts/start_branch_signs.sh").write_text(text)

print("Created:", target)
print("Sign types: ELECTRIC, VALVE, EXIT")
print("Created: scripts/start_branch_signs.sh")
print("XML check: PASS")


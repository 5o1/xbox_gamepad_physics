"""Freeze a small URDF and existing inertial/drive evidence before simulation."""
import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
source = ROOT / "build/resources/robotwin/full_controls"
urdf = (source / "mobility.urdf").read_bytes()
manifest_bytes = (source / "manifest.json").read_bytes()
tree = ET.fromstring(urdf)
links = {x.get("name"): x for x in tree.findall("link")}
joints = {x.get("name"): x for x in tree.findall("joint")}
manifest = json.loads(manifest_bytes)
drives = [v for v in manifest["joint_dynamics"] if v["name"] in {"left_stick_x", "left_stick_y"}]
mesh_name = links["left_stick"].find("collision/geometry/mesh").get("filename")
mesh_bytes = (source / mesh_name).read_bytes()
vertices = [list(map(float, s.split()[1:4])) for s in mesh_bytes.decode().splitlines() if s.startswith("v ")]
length = max(v[2] for v in vertices)
model = ET.Element("robot", name="minimal_two_hinge_stick")
for name in ["left_stick_x_frame", "left_stick_y_frame", "left_stick"]:
    link = ET.SubElement(model, "link", name=name)
    link.append(copy.deepcopy(links[name].find("inertial")))
for name in ["left_stick_x", "left_stick_y"]:
    model.append(copy.deepcopy(joints[name]))
ET.indent(model)
ET.ElementTree(model).write(HERE / "minimal.urdf", encoding="unicode", xml_declaration=True)
limit = float(joints["left_stick_x"].find("limit").get("upper"))
force = 2 * drives[0]["force_limit"] / (length * math.cos(limit))
fixture = {
    "source_urdf": str(source.relative_to(ROOT) / "mobility.urdf"),
    "source_urdf_sha256": hashlib.sha256(urdf).hexdigest(),
    "source_manifest_sha256": hashlib.sha256(manifest_bytes).hexdigest(),
    "source_mesh": mesh_name, "source_mesh_sha256": hashlib.sha256(mesh_bytes).hexdigest(),
    "tip_and_anchor_length_m": length,
    "length_derivation": "URDF-referenced collision mesh maximum local z above the pivot; fixture lever arm, not measured shaft length",
    "drives": drives, "limit_rad": limit,
    "distance_max_m": 2 * length * math.sin(limit / 2),
    "load_force_n": force,
    "force_derivation": "2 * existing drive effort cap / (L*cos(23 deg)); diagonal per-axis moment exceeds effort cap near the boundary",
    "mass_status": "existing URDF simulation estimates, not identified hardware parameters",
}
(HERE / "fixture.json").write_text(json.dumps(fixture, indent=2) + "\n")
(HERE / "evidence/source_mobility.urdf").write_bytes(urdf)
(HERE / "evidence/source_manifest.json").write_bytes(manifest_bytes)
print(json.dumps(fixture, indent=2))

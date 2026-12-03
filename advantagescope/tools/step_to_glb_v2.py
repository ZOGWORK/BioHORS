"""Builds the V2 AdvantageScope robot asset (advantagescope/Robot_BioHORS_V2) from "Main Brobot.step".

Usage (Python with cadquery-ocp and numpy installed):
    python step_to_glb_v2.py "Main Brobot.step" <out_dir> [linear_deflection_mm]

Same method as step_to_glb.py (V1), with V2's frame and moving parts:
    model.glb    everything except the moving parts below
    model_0.glb  the turret: the shooter ("Daniel Shooter V3 Assembly", less the flywheel) and the
                 100 T ring gear it sits on. Turns about the robot's +z (up). The turret plate under
                 the ring is fixed to the chassis and stays in model.glb.
    model_1.glb  the flywheel (the 72 mm Rhino wheel and its 192 mm shaft). Spins about its axle,
                 which turns with the turret.
    model_2.glb  the flower bar ("Flower Bar Assembled" and "Flower Bar Axle"), drawn STOWED as the
                 CAD has it. Turns about its axle, the robot's +y.

Robot frame (inches, then metres): forward = cadX - 6.775, left = cadY - 6.10 (the drive centre, the
middle of the four wheels: docs/ROBOT_CAD.md), up = cadZ + 4.292 (the mecanum rollers' lowest point).
Each joint is printed at the end with config.json's zeroedPosition (minus the joint, metres).
"""
import json
import struct
import sys
import time

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorTool, XCAFDoc_ColorType, XCAFDoc_DocumentTool
from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence

MM_TO_IN = 1 / 25.4
IN_TO_M = 0.0254
DRIVE_CENTRE_CAD_X_IN = 6.775  # MEASURED FROM CAD, docs/ROBOT_CAD.md (V2)
DRIVE_CENTRE_CAD_Y_IN = 6.10   # MEASURED FROM CAD
FLOOR_CAD_Z_IN = -4.292        # MEASURED FROM CAD: the mecanum rollers' lowest point
SMALL_PART_IN = 0.45
DEFAULT_RGB = (0.55, 0.57, 0.6)

src, out_dir = sys.argv[1], sys.argv[2]
deflection_mm = float(sys.argv[3]) if len(sys.argv) > 3 else 0.8

t0 = time.time()
doc = TDocStd_Document(TCollection_ExtendedString("doc"))
reader = STEPCAFControl_Reader()
reader.SetNameMode(True)
reader.SetColorMode(True)
reader.SetLayerMode(False)
if reader.ReadFile(src) != IFSelect_RetDone:
    sys.exit("read failed")
reader.Transfer(doc)
print("transferred in %.1f s" % (time.time() - t0), flush=True)
shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())


def name_of(label):
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return "?"


def color_of(label):
    c = Quantity_Color()
    for kind in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        if XCAFDoc_ColorTool.GetColor_s(label, kind, c):
            return (c.Red(), c.Green(), c.Blue())
    return None


def to_robot_m(p):
    """CAD millimetres (n x 3) to robot-frame metres."""
    x_in, y_in, z_in = p[:, 0] * MM_TO_IN, p[:, 1] * MM_TO_IN, p[:, 2] * MM_TO_IN
    return np.stack([x_in - DRIVE_CENTRE_CAD_X_IN, y_in - DRIVE_CENTRE_CAD_Y_IN, z_in - FLOOR_CAD_Z_IN], axis=1) * IN_TO_M


# Moving parts, in config.json component order: (output file, what it is, which parts go there
# given the joined assembly path, which of those parts give the joint (their bounding-box centre)).
FLYWHEEL = lambda j: "Daniel Shooter V3" in j and ("Rhino Wheel" in j or "192mm Steel Shaft" in j)
COMPONENTS = [
    ("model_0", "turret",
     lambda j: not FLYWHEEL(j) and ("Daniel Shooter V3" in j or "Healical Gear (100R" in j),
     lambda name: name.startswith("Healical Gear (100R")),
    ("model_1", "flywheel", FLYWHEEL, lambda name: "Rhino Wheel" in name),
    ("model_2", "flower bar",
     lambda j: "Flower Bar Assembled" in j or "Flower Bar Axle" in j,
     lambda name: name.startswith("2106-4008-2880")),
]


def component_of(path):
    joined = "/".join(path)
    for comp in COMPONENTS:
        if comp[2](joined):
            return comp
    return None


def target_of(path):
    comp = component_of(path)
    return comp[0] if comp else "model"


# target -> rgb -> list of (positions, indices)
meshes = {"model": {}, **{c[0]: {} for c in COMPONENTS}}
dropped = 0
joint_points = {}  # target -> list of joint points (robot frame, m)


def add_part(shape, loc, path, rgb):
    global dropped
    if path[-1] == "Pollen":
        return
    placed = shape.Moved(loc)
    box = Bnd_Box()
    BRepBndLib.Add_s(placed, box, False)
    if box.IsVoid():
        return
    lo, hi = box.CornerMin(), box.CornerMax()
    size_in = max(hi.X() - lo.X(), hi.Y() - lo.Y(), hi.Z() - lo.Z()) * MM_TO_IN
    comp = component_of(path)
    target = comp[0] if comp else "model"
    if comp and comp[3](path[-1]):
        # The joint: the joint part's bounding-box centre.
        joint_points.setdefault(target, []).append(
            to_robot_m(np.array([[(lo.X() + hi.X()) / 2, (lo.Y() + hi.Y()) / 2, (lo.Z() + hi.Z()) / 2]]))[0])
    if size_in < SMALL_PART_IN and target == "model":
        dropped += 1
        return
    BRepMesh_IncrementalMesh(placed, deflection_mm, False, 0.6, True)
    exp = TopExp_Explorer(placed, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        floc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, floc)
        exp.Next()
        if tri is None:
            continue
        trsf = floc.Transformation()
        pts = []
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(trsf)
            pts.append((p.X(), p.Y(), p.Z()))
        idx = np.empty((tri.NbTriangles(), 3), dtype=np.int64)
        for i in range(1, tri.NbTriangles() + 1):
            idx[i - 1] = tri.Triangle(i).Get()
        idx -= 1
        if face.Orientation() == TopAbs_REVERSED:
            idx = idx[:, [0, 2, 1]]
        key = tuple(round(v, 2) for v in rgb)
        meshes[target].setdefault(key, []).append((to_robot_m(np.array(pts)), idx))


def walk(label, loc, path, rgb):
    rgb = color_of(label) or rgb
    if shapes.IsReference_s(label):
        ref = TDF_Label()
        shapes.GetReferredShape_s(label, ref)
        walk(ref, loc.Multiplied(shapes.GetLocation_s(label)), path + [name_of(label)], rgb)
        return
    if shapes.IsAssembly_s(label):
        comps = TDF_LabelSequence()
        shapes.GetComponents_s(label, comps, False)
        for c in comps:
            walk(c, loc, path, rgb)
        return
    shape = shapes.GetShape_s(label)
    if not shape.IsNull():
        add_part(shape, loc, path + [name_of(label)], rgb or DEFAULT_RGB)


free = TDF_LabelSequence()
shapes.GetFreeShapes(free)
for lab in free:
    walk(lab, TopLoc_Location(), [name_of(lab)], None)
print("meshed in %.1f s, dropped %d small parts" % (time.time() - t0, dropped), flush=True)


def vertex_normals(pos, idx):
    """Area-weighted vertex normals. AdvantageScope draws a mesh without NORMAL as nothing at all."""
    tri = np.asarray(idx, dtype=np.int64).reshape(-1, 3)
    p = np.asarray(pos, dtype=np.float64)
    face = np.cross(p[tri[:, 1]] - p[tri[:, 0]], p[tri[:, 2]] - p[tri[:, 0]])
    n = np.zeros_like(p)
    for k in range(3):
        np.add.at(n, tri[:, k], face)
    length = np.linalg.norm(n, axis=1, keepdims=True)
    return np.where(length > 1e-12, n / np.maximum(length, 1e-12), [0.0, 0.0, 1.0]).astype(np.float32)


def write_glb(path, groups):
    """One mesh, one primitive per colour: float32 positions and normals, uint32 indices."""
    bin_parts, views, accessors, prims, materials = [], [], [], [], []
    offset = 0
    tris = 0

    def add_view(data, target):
        nonlocal offset
        pad = (-len(data)) % 4
        bin_parts.append(data + b"\0" * pad)
        views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(data), "target": target})
        offset += len(data) + pad
        return len(views) - 1

    for rgb, parts in sorted(groups.items()):
        pos_list, idx_list, base = [], [], 0
        for pos, idx in parts:
            pos_list.append(pos)
            idx_list.append(idx + base)
            base += len(pos)
        pos = np.concatenate(pos_list).astype(np.float32)
        idx = np.concatenate(idx_list).astype(np.uint32).ravel()
        tris += len(idx) // 3
        pv = add_view(pos.tobytes(), 34962)
        nv = add_view(vertex_normals(pos, idx).tobytes(), 34962)
        iv = add_view(idx.tobytes(), 34963)
        accessors.append({"bufferView": pv, "componentType": 5126, "count": len(pos), "type": "VEC3",
                          "min": pos.min(axis=0).tolist(), "max": pos.max(axis=0).tolist()})
        accessors.append({"bufferView": nv, "componentType": 5126, "count": len(pos), "type": "VEC3"})
        accessors.append({"bufferView": iv, "componentType": 5125, "count": len(idx), "type": "SCALAR"})
        materials.append({"pbrMetallicRoughness": {"baseColorFactor": [*rgb, 1.0], "metallicFactor": 0.1,
                                                   "roughnessFactor": 0.7}, "doubleSided": True})
        prims.append({"attributes": {"POSITION": len(accessors) - 3, "NORMAL": len(accessors) - 2},
                      "indices": len(accessors) - 1, "material": len(materials) - 1})
    gltf = {"asset": {"version": "2.0", "generator": "BioHORS step_to_glb_v2.py"}, "scene": 0,
            "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}], "meshes": [{"primitives": prims}],
            "materials": materials, "accessors": accessors, "bufferViews": views,
            "buffers": [{"byteLength": offset}]}
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((-len(js)) % 4)
    binary = b"".join(bin_parts)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(binary)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(binary), 0x004E4942) + binary)
    return tris


# Parts are found by their CAD names: after a rename, stop before overwriting any file with an
# empty model or leaving config.json zeroed at an axle that is no longer found.
axles = {n: np.mean(p, axis=0) for n, p in joint_points.items()}
missing = [n for n, g in meshes.items() if not g] + ["%s joint" % c[0] for c in COMPONENTS if c[0] not in axles]
if missing:
    sys.exit("nothing found for %s; check COMPONENTS against the CAD names. "
             "No file written." % ", ".join(missing))
for name, groups in meshes.items():
    n = write_glb("%s/%s.glb" % (out_dir, name), groups)
    print(name, "triangles", n, "colours", len(groups))
for name, what, _, _ in COMPONENTS:
    a = axles[name]
    print("%s %s joint (robot frame): forward %.3f in, left %.3f in, up %.3f in; zeroedPosition [%.6f, %.6f, %.6f]"
          % (name, what, a[0] / IN_TO_M, a[1] / IN_TO_M, a[2] / IN_TO_M, -a[0], -a[1], -a[2]))
print("done in %.1f s" % (time.time() - t0))

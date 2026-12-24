"""Builds the adjustable-hood robot's AdvantageScope asset (advantagescope/Robot_BioHORS_V3) from
"Main Zeke V3.step" (2026-12-24). AdvantageScope and Control Scope both read it.

Usage (Python with cadquery-ocp and numpy installed):
    python step_to_glb_v3.py "Main Zeke V3.step" <out_dir> [linear_deflection_mm]

Same method and robot frame as step_to_glb_v2.py. Moving parts, in config.json's order:
    model_0.glb  the turret: the shooter less the parts below, and the 100 T ring it sits on
    model_1.glb  the flywheel and its shaft
    model_2.glb  the flower bar, drawn STOWED as the CAD has it
    model_3.glb  the hood: two arms, two compression walls and the gear on the wheel's axle. It
                 swings about the flywheel's axle; the CAD has it at 25 deg back from vertical.
The export merges the shooter's custom parts into one compound, so they are told apart by shape. The
CAD has the turret turned TURRET_CAD_YAW_DEG: its parts are turned back to face forward.
"""
import json
import struct
import sys
import time

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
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


# Joints, robot frame inches (utilities/RlogTelemetry has the same numbers). MEASURED FROM CAD.
TURRET_JOINT = (-0.209, 0.002, 7.931)
AXLE_JOINT = (-0.803, 0.002, 11.314)
JOINTS = {"model_0": TURRET_JOINT, "model_1": AXLE_JOINT, "model_2": (7.483, 0.022, 5.197), "model_3": AXLE_JOINT}
TURRET_CAD_YAW_DEG = -16.91   # MEASURED FROM CAD: the flywheel shaft's direction
ON_TURRET = ("model_0", "model_1", "model_3")
SHOOTER = "Daniel V6 Shooter Assembly"
DARK, PURPLE = (0.2, 0.22, 0.24), (0.45, 0.33, 0.65)


def turn_back(p):
    """Robot-frame metres, turned so the shooter faces forward."""
    a = np.radians(-TURRET_CAD_YAW_DEG)
    c, s = np.cos(a), np.sin(a)
    x, y = p[:, 0] - TURRET_JOINT[0] * IN_TO_M, p[:, 1] - TURRET_JOINT[1] * IN_TO_M
    return np.stack([c * x - s * y + TURRET_JOINT[0] * IN_TO_M, s * x + c * y + TURRET_JOINT[1] * IN_TO_M, p[:, 2]], axis=1)


def shooter_solid(solid):
    """(target, colour) of one solid of the shooter's compound, from its cylinders about the axle."""
    axle_radii = set()
    exp = TopExp_Explorer(solid, TopAbs_FACE)
    while exp.More():
        surf = BRepAdaptor_Surface(TopoDS.Face(exp.Current()))
        exp.Next()
        if surf.GetType() != GeomAbs_Cylinder:
            continue
        p = surf.Cylinder().Location()
        q = turn_back(to_robot_m(np.array([[p.X(), p.Y(), p.Z()]])))[0] / IN_TO_M
        if abs(q[0] - AXLE_JOINT[0]) < 0.01 and abs(q[2] - AXLE_JOINT[2]) < 0.01:
            axle_radii.add(round(surf.Cylinder().Radius(), 1))
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, props)
    m = props.CentreOfMass()
    forward = turn_back(to_robot_m(np.array([[m.X(), m.Y(), m.Z()]])))[0][0] / IN_TO_M - AXLE_JOINT[0]
    if 36.0 in axle_radii:
        return "model_1", DARK
    if 18.9 in axle_radii or forward > 2.5:   # the arms; the two walls
        return "model_3", PURPLE
    if 25.8 in axle_radii or 25.7 in axle_radii:   # the 54 T gear on the axle
        return "model_3", DARK
    return "model_0", DARK


def pieces(shape, path, rgb):
    """The shape's parts as (shape, target, colour)."""
    joined = "/".join(path)
    if "Flower Bar Assembled" in joined or "Flower Bar Axle" in joined:
        return [(shape, "model_2", rgb)]
    if SHOOTER in joined:
        if "COMPOUND" in path[-1]:
            return [(s, *shooter_solid(s)) for s in solids(shape)]
        if "192mm Steel Shaft" in joined:
            b = Bnd_Box()
            BRepBndLib.Add_s(shape, b, False)
            up = (b.CornerMin().Z() + b.CornerMax().Z()) / 2 * MM_TO_IN - FLOOR_CAD_Z_IN
            return [(shape, "model_1" if abs(up - AXLE_JOINT[2]) < 0.1 else "model_0", rgb)]
        return [(shape, "model_0", rgb)]
    if path[1:2] and path[1].startswith("Turret Stack") and "COMPOUND" in path[-1] and "Dual Servo" not in joined:
        # Its tallest solid is the 100 T ring the shooter sits on; the plates under it are fixed.
        parts = solids(shape)
        vols = [volume(s) for s in parts]
        return [(s, "model_0" if v == max(vols) else "model", DARK) for s, v in zip(parts, vols)]
    return [(shape, "model", rgb)]


def solids(shape):
    out, exp = [], TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        out.append(exp.Current())
        exp.Next()
    return out


def volume(solid):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, props)
    return props.Mass()


# target -> rgb -> list of (positions, indices)
meshes = {"model": {}, **{n: {} for n in JOINTS}}
dropped = 0


def add_part(shape, loc, path, rgb):
    for piece, target, colour in pieces(shape.Moved(loc), path, rgb):
        add_piece(piece, target, colour)


def add_piece(placed, target, rgb):
    global dropped
    box = Bnd_Box()
    BRepBndLib.Add_s(placed, box, False)
    if box.IsVoid():
        return
    lo, hi = box.CornerMin(), box.CornerMax()
    size_in = max(hi.X() - lo.X(), hi.Y() - lo.Y(), hi.Z() - lo.Z()) * MM_TO_IN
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
        pos = to_robot_m(np.array(pts))
        meshes[target].setdefault(key, []).append((turn_back(pos) if target in ON_TURRET else pos, idx))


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
    gltf = {"asset": {"version": "2.0", "generator": "BioHORS step_to_glb_v3.py"}, "scene": 0,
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


# Parts are found by CAD name and shape: after a change, stop before overwriting a file with an empty model.
missing = [n for n, g in meshes.items() if not g]
if missing:
    sys.exit("nothing found for %s; check pieces() against the CAD. No file written." % ", ".join(missing))
for name, groups in meshes.items():
    n = write_glb("%s/%s.glb" % (out_dir, name), groups)
    print(name, "triangles", n, "colours", len(groups))
for name, j in JOINTS.items():
    print("%s zeroedPosition [%.6f, %.6f, %.6f]" % (name, *(-v * IN_TO_M for v in j)))
print("done in %.1f s" % (time.time() - t0))

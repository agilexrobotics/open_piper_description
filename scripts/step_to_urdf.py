#!/usr/bin/env python3
"""Convert a STEP/XCAF assembly into a metre-scale, all-fixed reference URDF.

This preserves CAD placement; it deliberately does NOT invent robot joints,
material density, inertias, camera optical frames, or collision properties.
Install the optional CAD dependencies in an isolated environment; see
README.md. The source STEP is never modified.
"""
from __future__ import annotations

import argparse
from importlib.metadata import version
import json
import math
from pathlib import Path
import re
import struct
import tempfile
import xml.etree.ElementTree as ET

from open_piper_common import ascii_name, read_step, rpy_from_rotation, vector_text

PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def load_cad():
    try:
        import numpy as np
        from OCP.Bnd import Bnd_Box
        from OCP.BRep import BRep_Tool
        from OCP.BRepBndLib import BRepBndLib
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.IFSelect import IFSelect_RetDone
        from OCP.Interface import Interface_Static
        from OCP.STEPCAFControl import STEPCAFControl_Reader
        from OCP.TCollection import TCollection_ExtendedString
        from OCP.TDataStd import TDataStd_Name
        from OCP.TDF import TDF_Label, TDF_LabelSequence
        from OCP.TDocStd import TDocStd_Document
        from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopoDS import TopoDS
        from OCP.TopLoc import TopLoc_Location
        from OCP.XCAFDoc import XCAFDoc_DocumentTool
    except ImportError as exc:
        raise SystemExit("CAD dependencies missing. Install cadquery-ocp and numpy in a "
                         "Python 3.10+ environment; see README.md.") from exc
    return locals()


def transform_matrix(transform, np):
    matrix = np.eye(4)
    for i in range(3):
        for j in range(4):
            matrix[i, j] = transform.Value(i + 1, j + 1)
    # OCCT is explicitly configured to millimetres; every URDF/STL uses metres.
    matrix[:3, 3] *= 0.001
    return matrix


def triangulate(shape, cad, linear, angular):
    np = cad["np"]
    mesher = cad["BRepMesh_IncrementalMesh"](shape, linear, False, angular, True)
    if not mesher.IsDone():
        raise RuntimeError("OpenCascade tessellation failed")
    faces = cad["TopExp_Explorer"](shape, cad["TopAbs_FACE"])
    chunks = []
    while faces.More():
        face = cad["TopoDS"].Face_s(faces.Current())
        location = cad["TopLoc_Location"]()
        mesh = cad["BRep_Tool"].Triangulation_s(face, location)
        if mesh is not None and mesh.NbTriangles():
            nodes = np.array([[mesh.Node(i).X(), mesh.Node(i).Y(), mesh.Node(i).Z()]
                              for i in range(1, mesh.NbNodes() + 1)], dtype=float) * 0.001
            pose = transform_matrix(location.Transformation(), np)
            nodes = nodes @ pose[:3, :3].T + pose[:3, 3]
            indices = np.array([mesh.Triangle(i).Get()
                                for i in range(1, mesh.NbTriangles() + 1)]) - 1
            if face.Orientation() == cad["TopAbs_REVERSED"]:
                indices = indices[:, [0, 2, 1]]
            chunks.append(nodes[indices])
        faces.Next()
    if not chunks:
        raise RuntimeError("No triangles in STEP shape")
    triangles = np.concatenate(chunks)
    areas = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                   triangles[:, 2] - triangles[:, 0]), axis=1)
    return triangles[areas > 1e-16]


def write_binary_stl(path, triangles, np):
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(lengths[:, None], 1e-30)
    dtype = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)),
                      ("attribute", "<u2")])
    records = np.zeros(len(triangles), dtype=dtype)
    records["normal"] = normals
    records["vertices"] = triangles
    header = b"Open Piper STEP tessellation; vertices in METRES".ljust(80, b"\0")
    with path.open("wb") as stream:
        stream.write(header)
        stream.write(struct.pack("<I", len(triangles)))
        stream.write(records.tobytes())


def write_xml(path, root):
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def component_color(name):
    lower = name.lower()
    if "intel" in lower or "camera" in lower:
        return "0.12 0.13 0.15 1"
    if "piper" in lower or "机械臂" in name:
        return "0.75 0.77 0.8 1"
    if "夹爪" in name or "法兰" in name:
        return "0.24 0.26 0.29 1"
    return "0.52 0.55 0.6 1"


def convert(args):
    source = args.input.resolve()
    body, provenance = read_step(source)
    if not re.search(rb"SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.\s*\)", body):
        raise ValueError("This converter currently requires the verified millimetre Open Piper STEP files")
    root_dir = args.package_root.resolve()
    model = args.name or ascii_name(source.stem)
    if model != ascii_name(model):
        raise ValueError("--name must contain only lowercase ASCII letters, digits and underscores")
    mesh_dir = root_dir / "meshes" / "open_piper" / model
    urdf_path = root_dir / "urdf" / "open_piper" / f"{model}_static.urdf"
    manifest_path = root_dir / "config" / "open_piper" / f"{model}_assembly.json"
    if not args.force and (urdf_path.exists() or manifest_path.exists() or mesh_dir.exists()):
        raise FileExistsError(f"Outputs exist for {model}; choose another --name or use --force")

    cad = load_cad()
    np = cad["np"]
    doc = cad["TDocStd_Document"](cad["TCollection_ExtendedString"]("BinXCAF"))
    reader = cad["STEPCAFControl_Reader"]()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    if not cad["Interface_Static"].SetCVal_s("read.step.codepage", "GB"):
        raise RuntimeError("STEP reader cannot select the GB character encoding")
    # OCCT's STEP reader uses millimetres as its internal length unit by default;
    # set it explicitly after ReadFile so this does not depend on global settings.
    with tempfile.TemporaryDirectory(prefix="open_piper_step_") as temporary:
        cleaned = Path(temporary) / "source.step"
        cleaned.write_bytes(body)
        print(f"Reading {source.name}; removed {provenance['removed_nul_prefix_bytes']} NUL prefix bytes", flush=True)
        if reader.ReadFile(str(cleaned)) != cad["IFSelect_RetDone"]:
            raise RuntimeError(f"STEP reader failed: {source}")
        reader.Reader().SetSystemLengthUnit(1.0)
        if not reader.Transfer(doc):
            raise RuntimeError("STEP/XCAF assembly transfer failed")
    del body
    shape_tool = cad["XCAFDoc_DocumentTool"].ShapeTool_s(doc.Main())
    roots = cad["TDF_LabelSequence"]()
    shape_tool.GetFreeShapes(roots)
    if roots.Length() < 1:
        raise RuntimeError("STEP contains no free shapes")
    for path in (mesh_dir, urdf_path.parent, manifest_path.parent):
        path.mkdir(parents=True, exist_ok=True)

    robot = ET.Element("robot", {"name": f"{model}_static"})
    robot.append(ET.Comment("Exact CAD assembly reference: all joints FIXED, units METRES. "
                           "No inferred mass/inertia or robot articulation. See assembly manifest."))
    ET.SubElement(robot, "link", {"name": "world"})
    components = []
    assets = {}
    world_bounds = []
    instance_count = 0

    def visit(instance, parent_name, parent_world):
        nonlocal instance_count
        definition = cad["TDF_Label"]()
        if not shape_tool.GetReferredShape_s(instance, definition):
            definition = instance
        name_attr = cad["TDataStd_Name"]()
        name = (name_attr.Get().ToExtString()
                if definition.FindAttribute(cad["TDataStd_Name"].GetID_s(), name_attr)
                else f"shape_{definition.Tag()}")
        # SolidWorks 2019 exports these names as GBK bytes. OCCT may have decoded
        # those bytes as Latin-1; recover readable Chinese when possible.
        try:
            if any(0x80 <= ord(c) <= 0xff for c in name):
                name = name.encode("latin1").decode("gb18030")
        except (UnicodeEncodeError, UnicodeDecodeError):
            pass
        shape = shape_tool.GetShape_s(definition)
        if shape.IsNull():
            raise RuntimeError(f"Empty XCAF shape: {name}")
        # In XCAF, component locations place the referred definition; geometry
        # remains in definition coordinates. Preserve the component transform.
        local_pose = transform_matrix(shape_tool.GetLocation_s(instance).Transformation(), np)
        # Non-reference free shapes already expose their own Location through
        # GetLocation. Do not apply the same location twice.
        if definition != instance and not shape.Location().IsIdentity():
            local_pose = local_pose @ transform_matrix(shape.Location().Transformation(), np)
        world_pose = parent_world @ local_pose
        instance_count += 1
        link_name = f"cad_{instance_count:02d}_{ascii_name(name)}"
        link = ET.SubElement(robot, "link", {"name": link_name})
        joint = ET.SubElement(robot, "joint", {"name": f"{link_name}_fixed", "type": "fixed"})
        ET.SubElement(joint, "parent", {"link": parent_name})
        ET.SubElement(joint, "child", {"link": link_name})
        ET.SubElement(joint, "origin", {"xyz": vector_text(local_pose[:3, 3]),
                                       "rpy": vector_text(rpy_from_rotation(local_pose[:3, :3]))})
        is_assembly = shape_tool.IsAssembly_s(definition)
        record = {"link": link_name, "parent": parent_name, "product_name": name,
                  "definition_tag": definition.Tag(), "is_assembly": is_assembly,
                  "xyz_m": local_pose[:3, 3].tolist(),
                  "rpy_rad": list(rpy_from_rotation(local_pose[:3, :3])),
                  "world_transform_m": world_pose.tolist()}
        components.append(record)
        print(f"  {link_name}: {name}{' [assembly]' if is_assembly else ''}", flush=True)
        if is_assembly:
            children = cad["TDF_LabelSequence"]()
            shape_tool.GetComponents_s(definition, children)
            for i in range(1, children.Length() + 1):
                visit(children.Value(i), link_name, world_pose)
        else:
            key = definition.Tag()
            if key not in assets:
                filename = f"shape_{key:03d}_{ascii_name(name)}.stl"
                local_shape = shape.Located(cad["TopLoc_Location"]())
                triangles = triangulate(local_shape, cad, args.linear_deflection, args.angular_deflection)
                target = mesh_dir / filename
                if target.exists() and not args.force:
                    raise FileExistsError(target)
                write_binary_stl(target, triangles, np)
                points = triangles.reshape(-1, 3)
                assets[key] = {"file": target.relative_to(root_dir).as_posix(),
                               "triangles": len(triangles),
                               "local_bounds_m": [points.min(axis=0).tolist(), points.max(axis=0).tolist()],
                               "_points": points}
                print(f"    {len(triangles):,} triangles -> {filename}", flush=True)
            asset = assets[key]
            record["mesh"] = asset["file"]
            points = asset["_points"] @ world_pose[:3, :3].T + world_pose[:3, 3]
            record["world_bounds_m"] = [points.min(axis=0).tolist(), points.max(axis=0).tolist()]
            world_bounds.extend(record["world_bounds_m"])
            visual = ET.SubElement(link, "visual")
            geometry = ET.SubElement(visual, "geometry")
            ET.SubElement(geometry, "mesh", {"filename": f"package://open_piper_description/{asset['file']}"})
            material = ET.SubElement(visual, "material", {"name": f"{link_name}_material"})
            ET.SubElement(material, "color", {"rgba": component_color(name)})
            if args.collision:
                collision = ET.SubElement(link, "collision")
                collision_geometry = ET.SubElement(collision, "geometry")
                ET.SubElement(collision_geometry, "mesh", {"filename": f"package://open_piper_description/{asset['file']}"})

    for i in range(1, roots.Length() + 1):
        visit(roots.Value(i), "world", np.eye(4))
    if not assets:
        raise RuntimeError("No mesh assets were exported")
    bounds = np.asarray(world_bounds)
    generated_bounds = [bounds.min(axis=0).tolist(), bounds.max(axis=0).tolist()]
    reference_box = cad["Bnd_Box"]()
    for i in range(1, roots.Length() + 1):
        cad["BRepBndLib"].Add_s(shape_tool.GetShape_s(roots.Value(i)), reference_box, False)
    reference_bounds = np.array(reference_box.Get()).reshape(2, 3) * 0.001
    bounds_error = float(np.max(np.abs(np.array(generated_bounds) - reference_bounds)))
    if bounds_error > max(args.linear_deflection * 0.001 * 4, 0.003):
        raise RuntimeError(f"Exported bounds disagree with source CAD by {bounds_error:.6g} m; "
                           "check assembly placement before using the model")
    write_xml(urdf_path, robot)
    manifest = {"schema_version": 1, "model": model, **provenance,
                "cad_reader": f"cadquery-ocp {version('cadquery-ocp')}",
                "step_name_encoding": "GB (SolidWorks Chinese names)",
                "mesh_units": "metres", "joint_units": "metres/radians",
                "tessellation": {"linear_deflection_mm": args.linear_deflection,
                                 "angular_deflection_rad": args.angular_deflection},
                "model_kind": "all-fixed CAD reference; NOT a dynamics model",
                "source_axes_preserved": True,
                "colors": "category-based display colors, not source face colors",
                "collision_meshes": bool(args.collision),
                "urdf": urdf_path.relative_to(root_dir).as_posix(),
                "world_bounds_m": generated_bounds,
                "source_world_bounds_m": reference_bounds.tolist(),
                "bounds_max_error_m": bounds_error,
                "components": components,
                "meshes": [{k: v for k, v in asset.items() if not k.startswith("_")}
                           for asset in assets.values()]}
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {urdf_path}\nWrote {manifest_path}\n"
          f"{len(components)} instances, {len(assets)} shared STL assets; "
          f"source/export bounds error {bounds_error:.6g} m", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="Original STEP/STP assembly")
    parser.add_argument("--name", help="Output model identifier, e.g. open_piper_x600_d435")
    parser.add_argument("--package-root", type=Path, default=PACKAGE_ROOT)
    parser.add_argument("--linear-deflection", type=float, default=0.35, help="Tessellation error in millimetres")
    parser.add_argument("--angular-deflection", type=float, default=0.35, help="Tessellation angular error in radians")
    parser.add_argument("--collision", action="store_true", help="Also reference CAD meshes as collisions (not simplified)")
    parser.add_argument("--force", action="store_true", help="Regenerate this model's generated outputs")
    args = parser.parse_args()
    if (not math.isfinite(args.linear_deflection) or args.linear_deflection <= 0
            or not math.isfinite(args.angular_deflection)
            or not 0 < args.angular_deflection < math.pi):
        parser.error("Deflections must be positive and angular deflection less than pi")
    convert(args)


if __name__ == "__main__":
    main()

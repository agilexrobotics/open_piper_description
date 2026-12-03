#!/usr/bin/env python3
"""Build an Open Piper / Piper X workcell from a STEP assembly manifest and existing URDF.

Outputs a physical-geometry reference, a 12-axis articulated VISUALIZATION
PROTOTYPE, a zero-pose fixed counterpart, model-specific prefixed arm macros,
and initial joint positions.
No hardware calibration, finger articulation or rigid-body dynamics is inferred.
"""
from __future__ import annotations

import argparse
import copy
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from open_piper_common import rotation_from_rpy, rpy_from_rotation, vector_text
from step_to_urdf import write_xml
from open_piper_frames import (FRAME_SCHEMA_VERSION, source_assembly, semantic_arm_elements,
                              semantic_arm_name, make_context, fixed_model, articulated_model, frame_report)

ROOT = Path(__file__).resolve().parents[1]
XACRO = "http://www.ros.org/wiki/xacro"
ET.register_namespace("xacro", XACRO)


def stl_reader(path, vtk):
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(path))
    reader.Update()
    return reader.GetOutput()


def regions(poly, vtk, numpy_from_vtk):
    connectivity = vtk.vtkPolyDataConnectivityFilter()
    connectivity.SetInputData(poly)
    connectivity.SetExtractionModeToAllRegions()
    connectivity.ColorRegionsOn()
    connectivity.Update()
    result = connectivity.GetOutput()
    points = numpy_from_vtk(result.GetPoints().GetData())
    ids = numpy_from_vtk(result.GetPointData().GetScalars()).reshape(-1)
    return connectivity, points, ids


def extract_region(connectivity, region, vtk):
    connectivity.SetExtractionModeToSpecifiedRegions()
    connectivity.InitializeSpecifiedRegionList()
    connectivity.AddSpecifiedRegion(int(region))
    connectivity.Update()
    clean = vtk.vtkCleanPolyData()
    clean.SetInputData(connectivity.GetOutput())
    clean.Update()
    result = vtk.vtkPolyData()
    result.DeepCopy(clean.GetOutput())
    return result


def split_camera(path, vtk, np, numpy_from_vtk, camera_type="d435"):
    """Preserve physical D435/Dabai regions and exclude metre-sized CAD FOVs.

    Keep definition-coordinate offsets: Dabai enclosures are over a metre from
    their definition origins, compensated by their STEP instance placements.
    """
    poly = stl_reader(path, vtk)
    connectivity, points, ids = regions(poly, vtk, numpy_from_vtk)
    body, fov = vtk.vtkAppendPolyData(), vtk.vtkAppendPolyData()
    body_regions, fov_regions = [], []
    for region in np.unique(ids):
        region_points = points[ids == region]
        is_fov = float(np.ptp(region_points, axis=0).max()) > 0.25
        part = extract_region(connectivity, region, vtk)
        (fov if is_fov else body).AddInputData(part)
        (fov_regions if is_fov else body_regions).append(int(region))
    if not body_regions:
        raise ValueError("No physical camera enclosure could be separated from the CAD field of view")
    body.Update()
    bounds = np.array(body.GetOutput().GetBounds()).reshape(3, 2)
    if (bounds[:, 1] - bounds[:, 0]).max() > 0.15:
        raise ValueError("Extracted camera body is unexpectedly large; manual inspection required")
    target = path.with_name(path.stem + "_body.stl")
    writer = vtk.vtkSTLWriter()
    writer.SetFileTypeToBinary()
    writer.SetInputConnection(body.GetOutputPort())
    writer.SetFileName(str(target))
    if not writer.Write():
        raise RuntimeError(f"Could not write {target}")
    return target, {"camera_type": camera_type, "physical_regions": body_regions, "fov_regions_excluded": fov_regions,
                    "physical_bounds_m": bounds.tolist(),
                    "physical_triangles": body.GetOutput().GetNumberOfCells(),
                    "original_triangles": poly.GetNumberOfCells()}


def align_base(source_path, cad_path, vtk, np, numpy_from_vtk):
    """Find the base housing and infer an axis-aligned CAD/URDF frame mapping.

    Deliberately do not use unconstrained ICP: internal geometry differs between
    CAD versions and can spuriously tilt the mounting frame. Report the mismatch.
    This is a geometric mounting estimate, NOT manufacturer calibration.
    """
    source = stl_reader(source_path, vtk)
    cad = stl_reader(cad_path, vtk)
    connectivity, points, ids = regions(cad, vtk, numpy_from_vtk)
    bounds = np.array(source.GetBounds()).reshape(3, 2)
    dimensions = bounds[:, 1] - bounds[:, 0]
    candidates = []
    for region in np.unique(ids):
        p = points[ids == region]
        if len(p) > 100 and np.linalg.norm(np.sort(np.ptp(p, axis=0)) - np.sort(dimensions)) < 0.001:
            candidates.append(int(region))
    composite_regions = []
    if not candidates:
        # The JXB external Piper CAD splits the same mounting housing into five
        # physical solids. Recognize their union using the verified CAD frame
        # convention, not a relaxed dimension or distance acceptance threshold.
        profile_rotation = np.array([[0., -1., 0.], [0., 0., 1.], [-1., 0., 0.]])
        profile_translation = np.array([0., -0.004, 0.])
        source_points = numpy_from_vtk(source.GetPoints().GetData())
        proposal = source_points @ profile_rotation.T + profile_translation
        lower, upper = proposal.min(axis=0), proposal.max(axis=0)
        union = vtk.vtkAppendPolyData()
        for region in np.unique(ids):
            q = points[ids == region]
            if np.all(q.min(axis=0) >= lower - 0.0005) and np.all(q.max(axis=0) <= upper + 0.0005):
                composite_regions.append(int(region))
                union.AddInputData(extract_region(connectivity, region, vtk))
        if not composite_regions:
            raise ValueError("No matching base housing or validated composite housing")
        union.Update()
        target = vtk.vtkPolyData()
        target.DeepCopy(union.GetOutput())
        union_bounds = np.array(target.GetBounds()).reshape(3, 2)
        if np.max(np.abs(union_bounds - np.stack([lower, upper], axis=1))) > 0.0005:
            raise ValueError("Composite mounting housing bounds do not match the source base")
    elif len(candidates) == 1:
        target = extract_region(connectivity, candidates[0], vtk)
    else:
        raise ValueError(f"Ambiguous matching base housings: {candidates}")
    target_bounds = np.array(target.GetBounds()).reshape(3, 2)
    distance = vtk.vtkImplicitPolyDataDistance()
    distance.SetInput(target)
    source_points = numpy_from_vtk(source.GetPoints().GetData())
    sample = source_points[::max(len(source_points) // 2000, 1)]
    estimates = []
    for permutation in itertools.permutations(range(3)):
        for signs in itertools.product((-1, 1), repeat=3):
            rotation = np.zeros((3, 3))
            rotation[np.arange(3), permutation] = signs
            if np.linalg.det(rotation) < 0:
                continue
            if np.linalg.norm(np.abs(rotation) @ dimensions - np.ptp(target_bounds, axis=1)) > 0.001:
                continue
            translation = target_bounds.mean(axis=1) - rotation @ bounds.mean(axis=1)
            transformed = sample @ rotation.T + translation
            errors = np.array([abs(distance.EvaluateFunction(p)) for p in transformed])
            # A robust score reduces the influence of missing internal/bolt geometry.
            estimates.append((float(np.minimum(errors, 0.001).mean()), rotation, translation, errors))
    if not estimates:
        raise ValueError("No proper axis-aligned base frame mapping")
    score, rotation, translation, errors = min(estimates, key=lambda x: x[0])
    if float(np.median(errors)) > 0.0005:
        raise ValueError("Base housing registration failed; manual calibration required")
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = rotation, translation
    return transform, {"method": "axis-aligned housing bounding-box and robust surface matching",
                       "status": "geometric estimate, NOT manufacturer calibration",
                       "cad_base_region": candidates[0] if candidates else None,
                       "cad_composite_base_regions": composite_regions,
                       "urdf_base_to_cad_arm_m": transform.tolist(),
                       "surface_error_median_m": float(np.median(errors)),
                       "surface_error_p95_m": float(np.quantile(errors, 0.95)),
                       "geometry_identical": False}


def pose(element, np):
    origin = element.find("origin")
    matrix = np.eye(4)
    if origin is not None:
        matrix[:3, :3] = rotation_from_rpy([float(x) for x in origin.get("rpy", "0 0 0").split()])
        matrix[:3, 3] = [float(x) for x in origin.get("xyz", "0 0 0").split()]
    return matrix


def solve_pose(arm, target, np, Rotation, least_squares):
    joints = [j for j in arm.findall("joint") if j.get("type") == "revolute"]
    origins = [pose(j, np) for j in joints]
    axes = [np.array([float(v) for v in j.find("axis").get("xyz").split()]) for j in joints]
    limits = np.array([[float(j.find("limit").get(k)) for k in ("lower", "upper")] for j in joints])

    def forward(q):
        result = np.eye(4)
        for origin, axis, angle in zip(origins, axes, q):
            motion = np.eye(4)
            motion[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
            result = result @ origin @ motion
        return result

    def residual(active_q):
        # A CAD flange's in-plane axes are arbitrary and cannot establish the
        # robot's joint6 zero. Fit position and flange normal only; retain q6=0.
        q = np.r_[active_q, 0.0]
        actual = forward(q)
        return np.r_[actual[:3, 3] - target[:3, 3],
                     0.1 * (actual[:3, 2] - target[:3, 2])]

    random = np.random.default_rng(0)
    best = None
    for attempt in range(15):
        active_limits = limits[:-1]
        initial = active_limits.mean(axis=1) if attempt == 0 else random.uniform(active_limits[:, 0], active_limits[:, 1])
        result = least_squares(residual, initial, bounds=(active_limits[:, 0], active_limits[:, 1]),
                               max_nfev=1500, ftol=1e-11, xtol=1e-11, gtol=1e-11)
        error = float(np.linalg.norm(residual(result.x)))
        if best is None or error < best[0]:
            best = error, result.x
        if error < 1e-7:
            break
    fitted_q = np.r_[best[1], 0.0]
    actual = forward(fitted_q)
    position_error = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
    rotation_error = float(np.arccos(np.clip(target[:3, 2] @ actual[:3, 2], -1, 1)))
    if position_error > 0.002 or rotation_error > 0.035:
        raise ValueError(f"Existing arm model cannot reach the selected CAD flange frame: "
                         f"{position_error} m, {rotation_error} rad; keep using the reference model")
    return {j.get("name"): float(q) for j, q in zip(joints, fitted_q)}, {
        "position_error_m": position_error, "normal_angle_error_rad": rotation_error,
        "flange_roll": "NOT inferred; joint6 initial value is 0; accessory orientations are not hardware-calibrated",
        "target_frame_assumption": "CAD flange origin and normal used as geometric wrist target; manufacturer NOT verified"}, actual


def arm_elements(arm, prefix):
    """Clone only one arm, excluding its world root; prefix all named entities."""
    result = []
    for child in arm:
        if child.tag == "link" and child.get("name") == "world":
            continue
        if child.tag == "joint" and child.find("parent").get("link") == "world":
            continue
        node = copy.deepcopy(child)
        for element in node.iter():
            if element.tag in ("link", "joint", "material") and element.get("name"):
                element.set("name", prefix + element.get("name"))
            if element.tag in ("parent", "child"):
                element.set("link", prefix + element.get("link"))
            if element.tag == "mimic":
                element.set("joint", prefix + element.get("joint"))
            # Keep the original mesh assets; only names/parentage change.
        result.append(node)
    return result


def fixed_joint(name, parent, child, matrix):
    joint = ET.Element("joint", {"name": name, "type": "fixed"})
    ET.SubElement(joint, "parent", {"link": parent})
    ET.SubElement(joint, "child", {"link": child})
    ET.SubElement(joint, "origin", {"xyz": vector_text(matrix[:3, 3]),
                                   "rpy": vector_text(rpy_from_rotation(matrix[:3, :3]))})
    return joint


def infer_piper_wrist(cad_arm, gripper, vtk, np, numpy_from_vtk):
    """Geometrically identify the slim round wrist plate nearest the gripper.

    The external JXB STEP lacks a separately named flange definition. Infer a
    geometric pose from its outermost planar face; do NOT claim a hardware zero.
    """
    poly = stl_reader(ROOT / cad_arm["mesh"], vtk)
    connectivity, points, ids = regions(poly, vtk, numpy_from_vtk)
    grip_in_arm = np.linalg.inv(np.array(cad_arm["world_transform_m"])) @ np.array(gripper["world_transform_m"])
    grip_origin = grip_in_arm[:3, 3]
    candidates = []
    for region in np.unique(ids):
        q = points[ids == region]
        if len(q) < 200:
            continue
        eigenvalues, axes = np.linalg.eigh(np.cov(q.T))
        plane = q @ axes[:, 1:]
        spans = np.ptp(plane, axis=0)
        thickness = np.ptp(q @ axes[:, 0])
        if (np.all(spans > 0.053) and np.all(spans < 0.062)
                and 0.003 < thickness < 0.014):
            candidates.append((float(np.linalg.norm(q.mean(axis=0) - grip_origin)), int(region)))
    if not candidates:
        raise ValueError("No slim round Piper wrist plate identifiable near the CAD gripper")
    candidates.sort()
    distance, region = candidates[0]
    if distance > 0.09 or (len(candidates) > 1 and candidates[1][0] - distance < 0.01):
        raise ValueError(f"Ambiguous wrist-plate identification: {candidates}")
    target = extract_region(connectivity, region, vtk)
    q = numpy_from_vtk(target.GetPoints().GetData()).astype(float)
    indices = numpy_from_vtk(target.GetPolys().GetConnectivityArray()).reshape(-1, 3)
    triangles = q[indices]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    area = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(area[:, None], 1e-20)
    # Largest individual triangle lies on a planar end face for these CAD disks;
    # verify that many other coplanar triangles support its normal.
    normal = normals[int(np.argmax(area))]
    supporting_area = area[np.abs(normals @ normal) > 0.99999].sum()
    if supporting_area / area.sum() < 0.5:
        raise ValueError("Wrist disk does not have dominant parallel planar end faces")
    if normal @ (grip_origin - q.mean(axis=0)) < 0:
        normal = -normal
    first_axis = np.cross(normal, [1., 0., 0.])
    first_axis /= np.linalg.norm(first_axis)
    second_axis = np.cross(normal, first_axis)
    plane_axes = np.column_stack([first_axis, second_axis])
    projected = q @ plane_axes
    matrix = np.column_stack([2 * projected, np.ones(len(q))])
    center = np.linalg.lstsq(matrix, np.sum(projected ** 2, axis=1), rcond=None)[0][:2]
    for _ in range(3):
        radius = np.linalg.norm(projected - center, axis=1)
        outer = radius >= np.quantile(radius, 0.8)
        center = np.linalg.lstsq(matrix[outer], np.sum(projected[outer] ** 2, axis=1), rcond=None)[0][:2]
    radius = np.linalg.norm(projected - center, axis=1)
    if abs(np.quantile(radius, 0.95) - 0.0285) > 0.001:
        raise ValueError("Piper wrist plate radius is not the expected 28.5 mm")
    local = np.eye(4)
    local[:3, :3] = np.column_stack([first_axis, second_axis, normal])
    local[:3, 3] = plane_axes @ center + normal * np.max(q @ normal)
    return np.array(cad_arm["world_transform_m"]) @ local, {
        "method": "round CAD wrist plate nearest locked gripper, center of outward planar face",
        "cad_region": region, "radius_m": float(np.quantile(radius, 0.95)),
        "status": "geometric frame estimate; not a manufacturer flange or joint6 calibration",
    }


def write_reference(manifest, urdf_dir, vtk, np, numpy_from_vtk):
    model = manifest["model"]
    records = manifest["components"]
    cameras = [c for c in records if c["product_name"] == "IntelRealsense_D435" or "大白" in c["product_name"]]
    if len(cameras) != 3:
        raise ValueError(f"Expected three camera occurrences, found {len(cameras)}")
    types = {"d435" if c["product_name"] == "IntelRealsense_D435" else "dabai" for c in cameras}
    if len(types) != 1 or len({c["mesh"] for c in cameras}) != 1:
        raise ValueError("Mixed camera definitions require manual review")
    camera_type = next(iter(types))
    body_path, camera_info = split_camera(ROOT / cameras[0]["mesh"], vtk, np, numpy_from_vtk, camera_type)
    body_uri = "package://open_piper_description/" + body_path.relative_to(ROOT).as_posix()
    reference = source_assembly(manifest, np)
    reference.set("name", model + "_reference")
    reference.find("link[@name='world']").set("name", "cad_frame")
    for parent in reference.iter("parent"):
        if parent.get("link") == "world":
            parent.set("link", "cad_frame")
    ET.SubElement(reference, "link", {"name": "world"})
    cad_to_ros = np.eye(4)
    cad_to_ros[:3, :3] = rotation_from_rpy([np.pi / 2, 0, 0])
    reference.append(fixed_joint("world_to_cad_frame", "world", "cad_frame", cad_to_ros))
    for camera in cameras:
        link = reference.find(f"link[@name='{camera['link']}']")
        link.find("visual/geometry/mesh").set("filename", body_uri)
        collision_mesh = link.find("collision/geometry/mesh")
        if collision_mesh is not None:
            collision_mesh.set("filename", body_uri)
    return reference, cameras, body_path, camera_info, cad_to_ros


def write_arm_macro(arm, model, urdf_dir, np):
    """Write model-specific arm macros without changing source joint frames."""
    macro_file = model + "_arms.urdf.xacro"
    macro_root = ET.Element("robot", {"name": model + "_arm_macros"})
    macro_names = {}
    for side in ("left", "right"):
        macro_name = f"open_{model}_{side}_arm"
        macro_names[side] = macro_name
        macro = ET.SubElement(macro_root, f"{{{XACRO}}}macro", {
            "name": macro_name, "params": "prefix parent xyz rpy"})
        for node in semantic_arm_elements(arm, "${prefix}"):
            macro.append(node)
        mount = fixed_joint("${prefix}base_link_mount_joint", "${parent}", "${prefix}base_link", np.eye(4))
        mount.find("origin").set("xyz", "${xyz}")
        mount.find("origin").set("rpy", "${rpy}")
        macro.append(mount)
    write_xml(urdf_dir / macro_file, macro_root)
    return macro_names, macro_file


def build(args):
    import numpy as np
    import vtk
    from vtkmodules.util.numpy_support import vtk_to_numpy
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation

    manifest = json.loads(args.manifest.read_text())
    model = manifest["model"]
    urdf_dir = ROOT / "urdf/open_piper"
    marker = urdf_dir / f"{model}_articulated.urdf"
    if marker.exists() and not args.force:
        raise FileExistsError(f"{marker} exists; use --force to regenerate generated files")
    records = manifest["components"]
    # Exact reference conversion is independent of the ability to infer joints.
    reference, cameras, body_path, camera_info, cad_to_ros = write_reference(
        manifest, urdf_dir, vtk, np, vtk_to_numpy)
    arm_records = [c for c in records if c["is_assembly"] and c["product_name"].startswith("PIPER-X带夹爪")]
    arm_type = "piper_x" if arm_records else "piper"
    if arm_type == "piper":
        arm_records = [c for c in records if c["product_name"] == "JXB机械臂外发"]
    if len(arm_records) != 2:
        raise ValueError("Expected two identifiable Piper/Piper X arm occurrences")
    arm_records.sort(key=lambda c: c["world_transform_m"][0][3], reverse=True)
    arm = ET.parse(ROOT / f"vendor/agx_arm_urdf/{arm_type}/urdf/{arm_type}_description.urdf").getroot()
    articulated = copy.deepcopy(reference)
    articulated.set("name", model + "_articulated")
    removed, entries, joint_positions, cad_fit_joint_positions = set(), [], {}, {}
    grippers = [c for c in records if c["product_name"].startswith("夹爪对外")]
    if arm_type == "piper" and len(grippers) != 2:
        raise ValueError("Expected two locked external Piper gripper definitions")
    assigned_grippers = set()
    work = []
    for side, assembly in zip(("left", "right"), arm_records):
        if arm_type == "piper_x":
            children = [c for c in records if c["parent"] == assembly["link"]]
            cad_arm = next(c for c in children if c["product_name"] == "PIPER-X简化模型")
            flange = next(c for c in children if c["product_name"] == "法兰")
            gripper = next(c for c in children if c["product_name"] == "夹爪简化装配")
            flange_pose = np.array(flange["world_transform_m"])
            target_info = {"method": "separately named CAD flange definition frame"}
            removed.update([assembly["link"], *[c["link"] for c in children]])
            attachments = [(flange, "flange"), (gripper, "gripper")]
        else:
            cad_arm = assembly
            gripper = min(grippers, key=lambda c: abs(c["world_transform_m"][0][3] - assembly["world_transform_m"][0][3]))
            if gripper["link"] in assigned_grippers:
                raise ValueError("Ambiguous left/right gripper pairing")
            assigned_grippers.add(gripper["link"])
            flange_pose, target_info = infer_piper_wrist(cad_arm, gripper, vtk, np, vtk_to_numpy)
            removed.update([cad_arm["link"], gripper["link"]])
            attachments = [(gripper, "gripper")]
        registration, alignment = align_base(ROOT / f"vendor/agx_arm_urdf/{arm_type}/meshes/base_link.stl",
                                             ROOT / cad_arm["mesh"], vtk, np, vtk_to_numpy)
        base_pose = np.array(cad_arm["world_transform_m"]) @ registration
        work.append({"side": side, "assembly": assembly, "cad_arm": cad_arm,
                     "flange": flange if arm_type == "piper_x" else None,
                     "gripper": gripper, "flange_pose": flange_pose,
                     "attachments": attachments, "base_pose": base_pose,
                     "alignment": alignment, "target_info": target_info})
    context = make_context(manifest, work, cameras, camera_info, np)
    raw = source_assembly(manifest, np)
    semantic_raw, raw_geometry = fixed_model(manifest, raw, context, "raw", np)
    semantic_reference, reference_geometry = fixed_model(manifest, reference, context, "reference", np)
    write_xml(urdf_dir / f"{model}_raw.urdf", semantic_raw)
    write_xml(urdf_dir / f"{model}_reference.urdf", semantic_reference)
    config_dir = ROOT / "config/open_piper"
    reference_report = {"model": model, "frame_schema_version": FRAME_SCHEMA_VERSION,
                        "status": "all-fixed semantic physical geometry reference",
                        "source_sha256": manifest["source_sha256"], "camera_type": camera_info["camera_type"],
                        "camera_geometry": camera_info, "camera_body_mesh": body_path.relative_to(ROOT).as_posix(),
                        "cad_to_base_m": context["cad_to_base"].tolist()}
    (config_dir / f"{model}_reference.json").write_text(json.dumps(reference_report, ensure_ascii=False, indent=2) + "\n")
    mapping = frame_report(manifest, context, {"raw": raw_geometry, "reference": reference_geometry})
    mapping_path = config_dir / f"{model}_frames.json"
    if args.reference_only and mapping_path.exists():
        previous = json.loads(mapping_path.read_text())
        if (previous.get("frame_schema_version") == FRAME_SCHEMA_VERSION and
                previous.get("source_sha256") == manifest["source_sha256"] and
                np.allclose(previous["cad_to_base_m"], context["cad_to_base"], atol=1e-12, rtol=0)):
            # A reference-only refresh must not erase migration information for
            # an already valid, unchanged articulated artifact.
            for key in ("legacy_link_mapping", "legacy_joint_mapping", "previous_world_to_base_m", "side_migration", "wrist_camera_mount_position", "wrist_accessory_mount_restoration"):
                if key in previous:
                    mapping[key] = previous[key]
            for mode in ("articulated", "static"):
                if mode in previous.get("geometry_mapping", {}):
                    mapping["geometry_mapping"][mode] = previous["geometry_mapping"][mode]
    mapping_path.write_text(json.dumps(mapping, ensure_ascii=False, indent=2) + "\n")
    if args.reference_only:
        print(f"Wrote semantic fixed reference/raw models for {model}; no IK or articulated output")
        return
    for item in work:
        side, assembly, cad_arm, gripper, flange_pose, attachments, base_pose, alignment, target_info = (
            item[k] for k in ("side", "assembly", "cad_arm", "gripper", "flange_pose", "attachments", "base_pose", "alignment", "target_info"))
        values, fit, wrist_in_base = solve_pose(arm, np.linalg.inv(base_pose) @ flange_pose, np, Rotation, least_squares)
        wrist_pose = base_pose @ wrist_in_base
        joint_positions.update({side + "_" + name: 0.0 for name in values})
        cad_fit_joint_positions.update({side + "_" + name: value for name, value in values.items()})
        entries.append({"side": side, "base_pose_cad_m": base_pose.tolist(),
                        "flange_pose_cad_m": flange_pose.tolist(), "wrist_pose_cad_m": wrist_pose.tolist(),
                        "alignment": alignment, "ik": fit, "cad_fit_joint_positions": values,
                        "wrist_frame_identification": target_info,
                        "locked_gripper_source": gripper["product_name"]})
        for node in arm_elements(arm, side + "_"):
            articulated.append(node)
        articulated.append(fixed_joint(side + "_base_mount", "cad_frame", side + "_base_link", base_pose))
        for component, role in attachments:
            link = copy.deepcopy(reference.find(f"link[@name='{component['link']}']"))
            link.set("name", side + "_cad_" + role)
            articulated.append(link)
            relative = np.linalg.inv(wrist_pose) @ np.array(component["world_transform_m"])
            articulated.append(fixed_joint(side + "_cad_" + role + "_mount", side + "_link6", link.get("name"), relative))
    for node in list(articulated):
        if (node.tag == "link" and node.get("name") in removed) or (
            node.tag == "joint" and node.find("child").get("link") in removed):
            articulated.remove(node)
    # Camera definition origins are NOT reliable attachment locations: Dabai
    # origins are far from their physical enclosures. Compare actual body centers.
    bracket_name = "M-D088-180006-A" if camera_info["camera_type"] == "d435" else "M-COMA-340012-B"
    brackets = [c for c in records if c["product_name"] == bracket_name]
    if len(brackets) != 2:
        raise ValueError(f"Expected two wrist brackets {bracket_name}, found {len(brackets)}")
    moved_attachments = []
    for component in cameras + brackets:
        if component in cameras:
            local_center = np.array(camera_info["physical_bounds_m"]).mean(axis=1)
            pose_world = np.array(component["world_transform_m"])
            center = pose_world[:3, :3] @ local_center + pose_world[:3, 3]
        else:
            center = np.array(component["world_bounds_m"]).mean(axis=0)
        distances = [np.linalg.norm(center - np.array(e["flange_pose_cad_m"])[:3, 3]) for e in entries]
        index = int(np.argmin(distances))
        if distances[index] > 0.18:
            continue
        entry = entries[index]
        joint = next(j for j in articulated.findall("joint") if j.find("child").get("link") == component["link"])
        relative = np.linalg.inv(np.array(entry["wrist_pose_cad_m"])) @ np.array(component["world_transform_m"])
        replacement = fixed_joint(joint.get("name"), entry["side"] + "_link6", component["link"], relative)
        articulated.remove(joint)
        articulated.append(replacement)
        moved_attachments.append({"component": component["link"], "parent": entry["side"] + "_link6",
                                  "physical_center_distance_m": float(distances[index])})
    if len(moved_attachments) != 4:
        raise ValueError(f"Expected two wrist cameras and two brackets, found {moved_attachments}")
    articulated.insert(0, ET.Comment("VISUALIZATION PROTOTYPE: 12 reused arm joints; CAD grippers locked. "
                                    "Mount/frame and wrist attachment assumptions require verification. "
                                    "Not a hardware calibration or validated dynamics model."))
    report = {"model": model, "arm_type": arm_type, "camera_type": camera_info["camera_type"],
              "status": "VISUALIZATION PROTOTYPE, NOT hardware/dynamics ready",
              "source_sha256": manifest["source_sha256"],
              "cad_to_ros_m": cad_to_ros.tolist(), "arms": entries,
              "joint_positions": joint_positions,
              "cad_fit_joint_positions": cad_fit_joint_positions,
              "joint_zero_definition": "Source Piper URDF joint coordinates; display defaults are zero and are NOT hardware calibration",
              "grippers": "locked CAD meshes; no inferred finger joints",
              "wrist_accessory_frame_alignment": ("Piper X: original CAD gripper/camera/bracket mounts restored, no axis alignment; J6 and zero joint coordinates unchanged" if arm_type == "piper_x" else "Piper: gripper/camera/bracket +Y aligned to link_6 +Y; gripper/J6 unchanged; rigid camera/bracket position restored from CAD gripper-relative mounts"),
              "camera_geometry": camera_info, "camera_body_mesh": body_path.relative_to(ROOT).as_posix(),
              "camera_frames": "CAD definition frames, NOT calibrated optical frames",
              "wrist_attachment_assumption": moved_attachments,
              "new_fixed_parts_inertias": "not provided; original arm inertias retained without revalidation"}
    semantic_articulated, geometry, link_map, joint_map, old_to_base = articulated_model(
        manifest, articulated, context, report, np)
    for key in ("wrist_camera_mount_position", "wrist_accessory_mount_restoration"):
        if key in report:
            mapping[key] = copy.deepcopy(report[key])
    mapping["geometry_mapping"]["articulated"] = geometry
    mapping["geometry_mapping"]["static"] = copy.deepcopy(geometry)
    def previous_name(name):
        # Prior models called the smaller CAD-X arm left. The right-handed body
        # convention calls the larger CAD-X arm left. Preserve explicit aliases.
        return "right_" + name[5:] if name.startswith("left_") else "left_" + name[6:] if name.startswith("right_") else name
    mapping["legacy_link_mapping"] = {"world": "base_link", "cad_frame": "base_link",
                                      **{previous_name(k): v for k, v in link_map.items()}}
    mapping["legacy_joint_mapping"] = {previous_name(k): v for k, v in joint_map.items()}
    mapping["side_migration"] = {"previous_left": "right", "previous_right": "left",
                                 "reason": "previous CAD-X ascending labels replaced by proper X-front/Y-left/Z-up body convention"}
    mapping["previous_world_to_base_m"] = old_to_base.tolist()
    report["legacy_joint_positions"] = {previous_name(k): v for k, v in joint_positions.items()}
    report["joint_positions"] = {joint_map[name]: value for name, value in joint_positions.items()}
    report["cad_fit_joint_positions"] = {
        joint_map[name]: value for name, value in cad_fit_joint_positions.items()}
    report["legacy_cad_to_ros_m"] = report.pop("cad_to_ros_m")
    report["frame_schema_version"] = FRAME_SCHEMA_VERSION
    report["cad_to_base_m"] = context["cad_to_base"].tolist()
    report["camera_frames"] = mapping["camera_frames"]
    for item in report["arms"]:
        item["base_pose_robot_m"] = (context["cad_to_base"] @ np.array(item["base_pose_cad_m"])).tolist()
    accessory_parents = {joint.find("child").get("link"): joint.find("parent").get("link")
                         for joint in semantic_articulated.findall("joint")}
    report["wrist_camera_bracket_frames"] = mapping["wrist_camera_bracket_frames"]
    report["wrist_attachment_assumption"] = [
        {**item, "source_component": item["component"], "component": link_map[item["component"]],
         "parent": accessory_parents[link_map[item["component"]]]} for item in moved_attachments]
    macro_names, macro_file = write_arm_macro(arm, model, urdf_dir, np)
    entry_xacro = copy.deepcopy(semantic_articulated)
    entry_xacro.insert(0, ET.Element(f"{{{XACRO}}}include", {"filename": macro_file}))
    arm_link_names = {side + "_arm_" + semantic_arm_name(n.get("name"))
                      for side in ("left", "right") for n in arm.findall("link") if n.get("name") != "world"}
    for node in list(entry_xacro):
        if (node.tag == "link" and node.get("name") in arm_link_names) or (
                node.tag == "joint" and node.find("child").get("link") in arm_link_names):
            entry_xacro.remove(node)
    # The link6 flange geometry must be retained when replacing arm links
    # with macros; express it as xacro insert_blocks on the arm macro.
    macro_root = ET.parse(urdf_dir / macro_file).getroot()
    for macro in macro_root.findall(f"{{{XACRO}}}macro"):
        macro.set("params", "prefix parent xyz rpy **wrist_geometry")
        macro.find("link[@name='${prefix}link_6']").append(
            ET.Element(f"{{{XACRO}}}insert_block", {"name": "wrist_geometry"}))
    write_xml(urdf_dir / macro_file, macro_root)
    for item in report["arms"]:
        side = item["side"]
        mount_origin = semantic_articulated.find(f"joint[@name='{side}_arm_base_link_mount_joint']/origin")
        invocation = ET.SubElement(entry_xacro, f"{{{XACRO}}}{macro_names[side]}", {
            "prefix": side + "_arm_", "parent": "base_link",
            "xyz": mount_origin.get("xyz"), "rpy": mount_origin.get("rpy")})
        block = ET.SubElement(invocation, "wrist_geometry")
        wrist = semantic_articulated.find(f"link[@name='{side}_arm_link_6']")
        original_wrist = arm.find("link[@name='link6']")
        for kind in ("visual", "collision"):
            for node in wrist.findall(kind)[len(original_wrist.findall(kind)):]:
                block.append(copy.deepcopy(node))
    yaml_lines = ["/**:", "  ros__parameters:", "    zeros:"]
    yaml_lines += [f"      {name}: {value:.12g}" for name, value in report["joint_positions"].items()]
    (config_dir / f"{model}_joint_defaults.yaml").write_text("\n".join(yaml_lines) + "\n")
    (config_dir / f"{model}_kinematics.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    (config_dir / f"{model}_frames.json").write_text(json.dumps(mapping, ensure_ascii=False, indent=2) + "\n")
    write_xml(urdf_dir / f"{model}_articulated.urdf.xacro", entry_xacro)
    write_xml(marker, semantic_articulated)

    # A fixed/static counterpart must depict the exact same q=0 pose as the
    # articulated model, not the original STEP arm assembly's fitted pose.
    semantic_static = copy.deepcopy(semantic_articulated)
    semantic_static.set("name", model + "_static")
    for joint in semantic_static.findall("joint"):
        if joint.get("type") != "revolute":
            continue
        joint.set("type", "fixed")
        for tag in ("axis", "limit", "dynamics", "calibration", "safety_controller", "mimic"):
            element = joint.find(tag)
            if element is not None:
                joint.remove(element)
    write_xml(urdf_dir / f"{model}_static.urdf", semantic_static)
    print(f"Wrote CAD reference, raw assembly, articulated and zero-pose static models for {model}")
    print(f"{arm_type} / {camera_info['camera_type']}: 12 revolute joints, locked CAD grippers")
    for entry in entries:
        print(entry["side"], "IK", entry["ik"], "base alignment", entry["alignment"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=ROOT / "config/open_piper/open_piper_x600_d435_assembly.json")
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--reference-only", action="store_true", help="Generate only the independent physical CAD reference")
    build(parser.parse_args())


if __name__ == "__main__":
    main()

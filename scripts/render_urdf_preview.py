#!/usr/bin/env python3
"""Render a URDF to a PNG without starting ROS/RViz (optional VTK dependency)."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from open_piper_common import rotation_from_rpy
ROOT = Path(__file__).resolve().parents[1]


def render(args):
    import numpy as np
    import vtk
    from scipy.spatial.transform import Rotation
    robot = ET.parse(args.urdf).getroot()
    positions = {}
    if args.kinematics:
        positions = json.loads(args.kinematics.read_text())["joint_positions"]
    for assignment in args.joint:
        name, value = assignment.split("=", 1)
        positions[name] = float(value)
    links = {link.get("name"): link for link in robot.findall("link")}
    children, child_names = {}, set()
    for joint in robot.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
        child_names.add(joint.find("child").get("link"))
    transforms = {}

    def origin(node):
        matrix = np.eye(4)
        if node is not None:
            matrix[:3, :3] = rotation_from_rpy([float(v) for v in node.get("rpy", "0 0 0").split()])
            matrix[:3, 3] = [float(v) for v in node.get("xyz", "0 0 0").split()]
        return matrix

    def visit(name, transform):
        transforms[name] = transform
        for joint in children.get(name, []):
            motion = np.eye(4)
            axis_node = joint.find("axis")
            axis = np.array([float(v) for v in axis_node.get("xyz", "1 0 0").split()]) if axis_node is not None else np.array([1., 0, 0])
            value = positions.get(joint.get("name"), 0.)
            if joint.get("type") in ("revolute", "continuous"):
                motion[:3, :3] = Rotation.from_rotvec(axis * value).as_matrix()
            elif joint.get("type") == "prismatic":
                motion[:3, 3] = axis * value
            visit(joint.find("child").get("link"), transform @ origin(joint.find("origin")) @ motion)
    for name in set(links) - child_names:
        visit(name, np.eye(4))
    renderer = vtk.vtkRenderer()
    renderer.SetBackground(.95, .96, .98)
    for name, link in links.items():
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            uri = mesh.get("filename")
            if uri.startswith("package://"):
                package, relative = uri[10:].split("/", 1)
                base = ROOT if package == "open_piper_description" else ROOT.parent / package
                path = base / relative
            elif uri.startswith("file://"):
                path = Path(uri[7:])
            else:
                path = args.urdf.parent / uri
            if path.suffix.lower() == ".dae":
                # Existing DAE visuals have matching STL collision assets.
                alternative = path.parent.parent / (path.stem + ".stl")
                if not alternative.exists():
                    raise FileNotFoundError(f"No STL counterpart for preview: {path}")
                path = alternative
            if path.suffix.lower() != ".stl" or not path.exists():
                raise ValueError(f"Preview requires an existing STL: {path}")
            reader = vtk.vtkSTLReader(); reader.SetFileName(str(path)); reader.Update()
            mapper = vtk.vtkPolyDataMapper(); mapper.SetInputConnection(reader.GetOutputPort())
            actor = vtk.vtkActor(); actor.SetMapper(mapper)
            matrix = transforms[name] @ origin(visual.find("origin"))
            scale = np.array([float(v) for v in mesh.get("scale", "1 1 1").split()])
            matrix[:3, :3] = matrix[:3, :3] @ np.diag(scale)
            vtk_matrix = vtk.vtkMatrix4x4()
            for i in range(4):
                for j in range(4): vtk_matrix.SetElement(i, j, matrix[i, j])
            actor.SetUserMatrix(vtk_matrix)
            color = visual.find("material/color")
            rgba = [float(v) for v in color.get("rgba").split()] if color is not None else [.7, .72, .75, 1]
            actor.GetProperty().SetColor(*rgba[:3]); actor.GetProperty().SetOpacity(rgba[3])
            renderer.AddActor(actor)
    bounds = np.array(renderer.ComputeVisiblePropBounds()).reshape(3, 2)
    center = bounds.mean(axis=1)
    size = float(np.ptp(bounds, axis=1).max())
    camera = renderer.GetActiveCamera()
    camera.SetFocalPoint(*center)
    camera.SetPosition(*(center + size * np.array([1.25, -1.5, 1.0] if args.up == "z" else [1.25, 1.0, 1.5])))
    camera.SetViewUp(*([0, 0, 1] if args.up == "z" else [0, 1, 0]))
    renderer.ResetCamera()
    window = vtk.vtkRenderWindow(); window.SetOffScreenRendering(1); window.SetSize(1200, 900); window.AddRenderer(renderer)
    window.Render()
    capture = vtk.vtkWindowToImageFilter(); capture.SetInput(window); capture.ReadFrontBufferOff(); capture.Update()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    writer = vtk.vtkPNGWriter(); writer.SetFileName(str(args.output)); writer.SetInputConnection(capture.GetOutputPort()); writer.Write()
    window.Finalize()
    print(args.output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--kinematics", type=Path)
    parser.add_argument("--joint", action="append", default=[], help="Override a joint: left_arm_joint_2=0.4")
    parser.add_argument("--up", choices=["y", "z"], default="z")
    render(parser.parse_args())


if __name__ == "__main__":
    main()

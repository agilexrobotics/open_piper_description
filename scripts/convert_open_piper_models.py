#!/usr/bin/env python3
"""Resumable, sequential conversion of all eight Open Piper STEP configurations.

Run using the isolated CAD Python. Existing outputs are reused only when their
source SHA256 matches. Every model gets checked and listed in a catalog. Errors
are reported per stage, never silently relabelled as successful conversions.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
from pathlib import Path
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from open_piper_frames import FRAME_SCHEMA_VERSION, PIPER_WRIST_MOUNT_POSITION_VERSION, PIPER_X_WRIST_MOUNT_VERSION

ROOT = Path(__file__).resolve().parents[1]


def model_id(path):
    match = re.fullmatch(r"Open Piper-?([Xx]?)(600|612)-(D435|Dabai)", path.stem)
    if not match:
        raise ValueError(f"Unrecognized configuration name: {path.name}")
    family, spacing, camera = match.groups()
    return f"open_piper{'_x' if family else ''}{spacing}_{camera.lower()}"


def validate_urdf(path, root=ROOT):
    robot = ET.parse(path).getroot()
    links = [n.get("name") for n in robot.findall("link")]
    joints = robot.findall("joint")
    if len(links) != len(set(links)) or len(joints) != len({j.get('name') for j in joints}):
        raise ValueError(f"Duplicate link/joint names: {path}")
    parents, children = {}, []
    for joint in joints:
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        if parent not in links or child not in links:
            raise ValueError(f"Unknown parent/child link: {path}")
        parents.setdefault(parent, []).append(child)
        children.append(child)
    roots = set(links) - set(children)
    if roots not in ({"world"}, {"base_link"}) or len(children) != len(set(children)):
        raise ValueError(f"Invalid URDF roots or multiple parents: {path}")
    reached, stack = set(), list(roots)
    while stack:
        node = stack.pop()
        if node in reached:
            raise ValueError(f"Cycle in {path}")
        reached.add(node)
        stack.extend(parents.get(node, []))
    if reached != set(links):
        raise ValueError(f"Disconnected robot: {path}")
    for mesh in robot.iter("mesh"):
        prefix = "package://open_piper_description/"
        uri = mesh.get("filename")
        if not uri.startswith(prefix) or not (root / uri[len(prefix):]).is_file():
            raise FileNotFoundError(f"Unresolved mesh: {uri}")
    movable = sum(j.get("type") != "fixed" for j in joints)
    return {"links": len(links), "joints": len(joints), "movable_joints": movable,
            "path": path.relative_to(root).as_posix(), "root_frame": next(iter(roots)),
            "tree_and_mesh_validation": "passed"}


def run_stage(command, log, env):
    print("RUN", " ".join(map(str, command)), flush=True)
    with log.open("w") as stream:
        result = subprocess.run(list(map(str, command)), stdout=stream, stderr=subprocess.STDOUT, env=env)
    if result.returncode:
        raise RuntimeError(f"exit {result.returncode}; {log}\n{log.read_text()[-2500:]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, default=Path("/home/shvei/Open Piper"))
    parser.add_argument("--force", action="store_true", help="Regenerate raw and assembled outputs")
    parser.add_argument("--rebuild-workcell", action="store_true", help="Rebuild frames and assembly, reusing STEP meshes")
    parser.add_argument("--preview", action="store_true", help="Render PNGs of reference and motion prototypes")
    parser.add_argument("--only", nargs="+", help="Convert selected model IDs instead of all eight")
    args = parser.parse_args()
    source_files = sorted(args.source_dir.glob("*.STEP"))
    if not source_files:
        parser.error("No STEP files in source-dir")
    sources = {model_id(path): path for path in source_files}
    selected = args.only or sorted(sources)
    if set(selected) - set(sources):
        parser.error(f"Unknown model IDs: {set(selected) - set(sources)}")
    catalog_path = ROOT / "config/open_piper/models.json"
    previous = json.loads(catalog_path.read_text()) if catalog_path.exists() else {"models": []}
    catalog = {m['id']: m for m in previous['models']}
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    logs = ROOT / "config/open_piper/conversion_logs"
    logs.mkdir(parents=True, exist_ok=True)
    errors = []
    for name in selected:
        source = sources[name]
        entry = {"id": name, "source_file": source.name, "models": {}, "errors": [], "previews": []}
        catalog[name] = entry
        start = time.monotonic()
        print(f"\n=== {name} ===", flush=True)
        manifest_path = ROOT / "config/open_piper" / f"{name}_assembly.json"
        try:
            raw_args = [sys.executable, ROOT / "scripts/step_to_urdf.py", "--input", source, "--name", name]
            if args.force:
                raw_args.append("--force")
            if not manifest_path.exists() or args.force:
                run_stage(raw_args, logs / f"{name}_step.log", env)
            else:
                manifest = json.loads(manifest_path.read_text())
                sha = hashlib.sha256(source.read_bytes()).hexdigest()
                if sha != manifest['source_sha256']:
                    raise ValueError("Source STEP changed: use --force after reviewing the input")
            manifest = json.loads(manifest_path.read_text())
            entry.update({"source_sha256": manifest['source_sha256'],
                          "removed_nul_prefix_bytes": manifest['removed_nul_prefix_bytes'],
                          "cad_components": len(manifest['components']),
                          "shared_raw_meshes": len(manifest['meshes'])})
            reference = ROOT / "urdf/open_piper" / f"{name}_reference.urdf"
            articulated = ROOT / "urdf/open_piper" / f"{name}_articulated.urdf"
            static = ROOT / "urdf/open_piper" / f"{name}_static.urdf"
            frames_path = ROOT / "config/open_piper" / f"{name}_frames.json"
            schema = json.loads(frames_path.read_text()).get('frame_schema_version') if frames_path.exists() else None
            kinematics_path = ROOT / "config/open_piper" / f"{name}_kinematics.json"
            prior_kinematics = json.loads(kinematics_path.read_text()) if kinematics_path.exists() else {}
            articulation_current = (prior_kinematics.get('frame_schema_version') == FRAME_SCHEMA_VERSION and
                                    prior_kinematics.get('source_sha256') == manifest['source_sha256'])
            if prior_kinematics.get('arm_type') == 'piper':
                articulation_current = (articulation_current and
                    prior_kinematics.get('wrist_camera_mount_position', {}).get('version') ==
                    PIPER_WRIST_MOUNT_POSITION_VERSION)
            if prior_kinematics.get('arm_type') == 'piper_x':
                articulation_current = (articulation_current and
                    prior_kinematics.get('wrist_accessory_mount_restoration', {}).get('version') ==
                    PIPER_X_WRIST_MOUNT_VERSION)
            entry['frame_schema_version'] = FRAME_SCHEMA_VERSION
            articulation_ok = True
            if (args.force or args.rebuild_workcell or schema != FRAME_SCHEMA_VERSION or
                    not articulation_current or not reference.exists() or
                    not articulated.exists() or not static.exists()):
                builder = [sys.executable, ROOT / "scripts/build_open_piper_workcell.py",
                           "--manifest", manifest_path, "--force"]
                try:
                    run_stage(builder, logs / f"{name}_workcell.log", env)
                except RuntimeError as exc:
                    # A failed kinematic fit must not block exact CAD reference
                    # conversion, nor be presented as an articulated success.
                    articulation_ok = False
                    entry['errors'].append({"stage": "articulation", "message": str(exc)})
            entry['models']['raw'] = validate_urdf(ROOT / manifest['urdf'])
            entry['models']['reference'] = validate_urdf(reference)
            if articulation_ok and articulated.exists():
                entry['models']['articulated'] = validate_urdf(articulated)
                if not static.exists():
                    raise FileNotFoundError(f"Zero-pose static model was not generated: {static}")
                entry['models']['static'] = validate_urdf(static)
                if entry['models']['static']['movable_joints'] != 0:
                    raise ValueError("Static zero-pose model must contain only fixed joints")
                xacro = shutil.which('xacro')
                check = shutil.which('check_urdf')
                if xacro:
                    expanded = subprocess.run([xacro, str(articulated.with_suffix('.urdf.xacro'))],
                                              check=True, capture_output=True, text=True, env=env)
                    ET.fromstring(expanded.stdout)
                    entry['models']['articulated']['xacro_validation'] = 'passed'
                if check:
                    subprocess.run([check, str(articulated)], check=True,
                                   capture_output=True, text=True, env=env)
                    entry['models']['articulated']['check_urdf'] = 'passed'
                if entry['models']['articulated']['movable_joints'] != 12:
                    raise ValueError("Articulated prototype must have exactly 12 arm joints")
            for mode, record in entry['models'].items():
                tree = ET.parse(ROOT / record['path']).getroot()
                if record['root_frame'] != 'base_link' or any(
                        n.get('name', '').startswith('cad_') for n in tree.findall('link') + tree.findall('joint')):
                    raise ValueError(f'Non-semantic frame in public {mode} model')
                check = shutil.which('check_urdf')
                if check:
                    subprocess.run([check, str(ROOT / record['path'])], check=True,
                                   capture_output=True, text=True, env=env)
                    record['check_urdf'] = 'passed'
            if args.preview:
                for mode in ('reference', 'articulated', 'static'):
                    if mode not in entry['models']:
                        continue
                    target = ROOT / "img" / f"{name}_{mode}.png"
                    render = [sys.executable, ROOT / "scripts/render_urdf_preview.py",
                              ROOT / entry['models'][mode]['path'], '--output', target]
                    if mode == 'articulated':
                        render.extend(['--kinematics', ROOT / "config/open_piper" / f"{name}_kinematics.json"])
                    run_stage(render, logs / f"{name}_{mode}_preview.log", env)
                    entry['previews'].append(target.relative_to(ROOT).as_posix())
            if not args.preview:
                entry['previews'] = [f"img/{name}_{mode}.png" for mode in ('reference', 'articulated', 'static')
                                     if (ROOT / f"img/{name}_{mode}.png").exists()]
            entry['status'] = 'all_models_validated' if 'static' in entry['models'] else 'reference_only'
        except Exception as exc:
            entry['errors'].append({"stage": "conversion", "message": str(exc)})
            entry['status'] = 'failed'
        entry['elapsed_seconds'] = round(time.monotonic() - start, 2)
        errors.extend(entry['errors'])
        print(entry['status'], f"{entry['elapsed_seconds']}s", flush=True)
        catalog_path.write_text(json.dumps({"schema_version": 1, "source_directory": str(args.source_dir.resolve()),
                                            "description": "CAD references, zero-pose static models, and non-calibrated 12-axis visualization prototypes",
                                            "models": [catalog[k] for k in sorted(catalog)]},
                                           ensure_ascii=False, indent=2) + "\n")
    print(f"\nCatalog: {catalog_path}\nModels: {len(catalog)}; stage errors this run: {len(errors)}", flush=True)
    if errors:
        sys.exit(1)


if __name__ == "__main__":
    main()

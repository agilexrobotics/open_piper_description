"""Semantic Open Piper frames; CAD definition frames are provenance, not TF.

All transforms are homogeneous column-vector transforms, in metres. The body
convention is CAD +Z -> robot +X (front), CAD +X -> robot +Y (left), CAD +Y ->
robot +Z (up). This is an explicit model convention, not hardware calibration.
"""
from __future__ import annotations

import copy
import re
import xml.etree.ElementTree as ET

from open_piper_common import rotation_from_rpy, rpy_from_rotation, vector_text
from step_to_urdf import component_color

FRAME_SCHEMA_VERSION = 3
# Installation transform revision; the public TF topology/schema is unchanged.
PIPER_WRIST_MOUNT_POSITION_VERSION = 1
PIPER_X_WRIST_MOUNT_VERSION = 1


def origin_pose(node, np):
    result = np.eye(4)
    if node is not None:
        result[:3, :3] = rotation_from_rpy([float(v) for v in node.get('rpy', '0 0 0').split()])
        result[:3, 3] = [float(v) for v in node.get('xyz', '0 0 0').split()]
    return result


def set_origin(node, transform):
    origin = node.find('origin')
    if origin is None:
        origin = ET.SubElement(node, 'origin')
    origin.set('xyz', vector_text(transform[:3, 3]))
    origin.set('rpy', vector_text(rpy_from_rotation(transform[:3, :3])))


def fixed_joint(parent, child, transform):
    result = ET.Element('joint', name=f'{child}_mount_joint', type='fixed')
    ET.SubElement(result, 'parent', link=parent)
    ET.SubElement(result, 'child', link=child)
    set_origin(result, transform)
    return result


def align_child_y_with_parent_y(transform, np):
    """Rotate a wrist accessory frame so +Y follows the parent frame's +Y.

    Preserve the child origin and keep its current +X direction as close as
    possible: project +X onto the plane perpendicular to the target +Y, then
    rebuild the right-handed frame. This is the small geometric correction
    needed to make the requested Y-axis alignment exact when CAD axes are not
    perfectly orthogonal. It does not alter the parent/J6 frame.
    """
    result = np.array(transform, dtype=float, copy=True)
    target_y = np.array([0.0, 1.0, 0.0])
    current_x = result[:3, 0]
    corrected_x = current_x - target_y * np.dot(current_x, target_y)
    norm = np.linalg.norm(corrected_x)
    if norm < 1e-10:
        raise ValueError('Cannot align gripper +Y: child +X is parallel to parent +Y')
    corrected_x /= norm
    corrected_z = np.cross(corrected_x, target_y)
    result[:3, :3] = np.column_stack((corrected_x, target_y, corrected_z))
    return result


def source_assembly(manifest, np):
    """Reconstruct the original assembly from JSON, never from a normalized URDF."""
    robot = ET.Element('robot', name=manifest['model'] + '_source_assembly')
    ET.SubElement(robot, 'link', name='world')
    for component in manifest['components']:
        name = component['link']
        link = ET.SubElement(robot, 'link', name=name)
        local = np.eye(4)
        local[:3, :3] = rotation_from_rpy(component['rpy_rad'])
        local[:3, 3] = component['xyz_m']
        robot.append(fixed_joint(component['parent'], name, local))
        if 'mesh' not in component:
            continue
        for kind in ('visual', 'collision') if manifest.get('collision_meshes') else ('visual',):
            geometry = ET.SubElement(ET.SubElement(link, kind), 'geometry')
            ET.SubElement(geometry, 'mesh', filename='package://open_piper_description/' + component['mesh'])
            if kind == 'visual':
                material = ET.SubElement(link.find('visual'), 'material', name=name + '_material')
                ET.SubElement(material, 'color', rgba=component_color(component['product_name']))
    return robot


def semantic_arm_name(name):
    # Keep axis/origin/limits/inertia untouched; change only interface names.
    return re.sub(r'^(link|joint)([1-6])$', r'\1_\2', name)


def semantic_arm_elements(arm, prefix):
    result = []
    for source in arm:
        if source.tag == 'link' and source.get('name') == 'world':
            continue
        if source.tag == 'joint' and source.find('parent').get('link') == 'world':
            continue
        node = copy.deepcopy(source)
        for element in node.iter():
            if element.tag in ('link', 'joint', 'material') and element.get('name'):
                element.set('name', prefix + semantic_arm_name(element.get('name')))
            if element.tag in ('parent', 'child'):
                element.set('link', prefix + semantic_arm_name(element.get('link')))
            if element.tag == 'mimic':
                element.set('joint', prefix + semantic_arm_name(element.get('joint')))
        result.append(node)
    return result


def camera_center(component, info, np):
    pose = np.array(component['world_transform_m'])
    local = np.array(info['physical_bounds_m']).mean(axis=1)
    return pose[:3, :3] @ local + pose[:3, 3]


def component_center(component, np):
    return np.array(component['world_bounds_m']).mean(axis=0)


def make_context(manifest, work, cameras, camera_info, np):
    bases = [np.array(w['base_pose']) for w in work]
    midpoint = np.mean([p[:3, 3] for p in bases], axis=0)
    cad_to_base = np.eye(4)
    cad_to_base[:3, :3] = [[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]]
    if not np.isclose(np.linalg.det(cad_to_base[:3, :3]), 1.):
        raise ValueError("Body frame must be a proper right-handed rotation, never a reflection")
    cad_to_base[:3, 3] = -cad_to_base[:3, :3] @ midpoint
    # Validate actual spatial left/right, not just a historical prefix.
    if not (cad_to_base @ bases[0])[1, 3] > 0 > (cad_to_base @ bases[1])[1, 3]:
        raise ValueError('Arm side assignment disagrees with the declared +Y-left convention')
    frames = {'base_link': np.eye(4)}
    roles = {}
    for w in work:
        side = w['side']
        frames[f'{side}_arm_base_link'] = cad_to_base @ np.array(w['base_pose'])
        grip = np.eye(4)
        grip[:3, 3] = (cad_to_base @ np.r_[component_center(w['gripper'], np), 1.])[:3]
        frames[f'{side}_gripper_link'] = grip
        roles[w['cad_arm']['link']] = f'{side}_arm_base_link'
        roles[w['gripper']['link']] = f'{side}_gripper_link'
        if w['flange'] is not None:
            roles[w['flange']['link']] = f'{side}_arm_link_6'
    for component in cameras:
        center = camera_center(component, camera_info, np)
        distances = [float(np.linalg.norm(center - component_center(w['gripper'], np))) for w in work]
        index = int(np.argmin(distances))
        name = f"{work[index]['side']}_wrist_camera_link" if distances[index] < .18 else 'mast_camera_link'
        if name in frames:
            raise ValueError(f'Ambiguous camera assignment: {name}')
        camera = np.eye(4)
        camera[:3, 3] = (cad_to_base @ np.r_[center, 1.])[:3]
        frames[name] = camera
        roles[component['link']] = name
    if not all(name in frames for name in ('left_wrist_camera_link', 'right_wrist_camera_link', 'mast_camera_link')):
        raise ValueError('Expected two wrist cameras and one mast camera')
    pole = next(c for c in manifest['components'] if c['product_name'].startswith('型材'))
    pole_bounds = np.array(pole['world_bounds_m'])
    bottom = pole_bounds.mean(axis=0)
    bottom[1] = pole_bounds[0, 1]  # CAD vertical axis is +Y.
    mast = np.eye(4)
    mast[:3, 3] = (cad_to_base @ np.r_[bottom, 1.])[:3]
    frames['mast_link'] = mast
    for c in manifest['components']:
        if c['link'] in roles or 'mesh' not in c:
            continue
        product = c['product_name']
        if product.startswith('型材') or product in ('M-D088-180005-A', 'M-D088-180007-B'):
            roles[c['link']] = 'mast_link'
        elif product == 'M-D088-180003-A' or product.startswith('两臂间距'):
            roles[c['link']] = 'base_link'
        elif product in ('M-D088-180006-A', 'M-COMA-340012-B'):
            center = component_center(c, np)
            index = int(np.argmin([np.linalg.norm(center-component_center(w['gripper'], np)) for w in work]))
            name = work[index]['side'] + '_wrist_camera_bracket_link'
            if name in frames:
                raise ValueError(f'Ambiguous wrist camera bracket assignment: {name}')
            bracket = np.eye(4)
            bracket[:3, 3] = (cad_to_base @ np.r_[center, 1.])[:3]
            frames[name] = bracket
            roles[c['link']] = name
        else:
            raise ValueError(f'Unmapped physical CAD part: {c["link"]}: {product}')
    if not all(f'{side}_wrist_camera_bracket_link' in frames for side in ('left', 'right')):
        raise ValueError('Expected one camera bracket on each wrist')
    return {'frames': frames, 'roles': roles, 'cad_to_base': cad_to_base, 'midpoint': midpoint}


def add_geometry(target, source, relative, np, provenance, source_name):
    """Bake removed definition frames into visual/collision origins, not vertices."""
    for kind in ('visual', 'collision'):
        for source_geometry in source.findall(kind):
            node = copy.deepcopy(source_geometry)
            index = len(target.findall(kind))
            node.set('name', f'{target.get("name")}_{kind}_{index}')
            set_origin(node, relative @ origin_pose(node.find('origin'), np))
            material = node.find('material')
            if material is not None:
                material.set('name', f'{target.get("name")}_material_{index}')
            target.append(node)
            if kind == 'visual':
                provenance.append({'source_link': source_name, 'target_link': target.get('name'),
                                   'visual_name': node.get('name'), 'mesh': node.find('geometry/mesh').get('filename')})


def fixed_model(manifest, source, context, mode, np):
    frames, roles, cad_to_base = (context[k] for k in ('frames', 'roles', 'cad_to_base'))
    robot = ET.Element('robot', name=f'{manifest["model"]}_{mode}')
    robot.append(ET.Comment('Semantic body frames; all joints fixed. No optical calibration or dynamics inferred.'))
    for name in frames:
        ET.SubElement(robot, 'link', name=name)
    for name, transform in frames.items():
        if name == 'base_link':
            continue
        if name == 'mast_camera_link':
            parent = 'mast_link'
        elif name.endswith('_wrist_camera_link'):
            parent = name.split('_')[0] + '_wrist_camera_bracket_link'
        elif name.endswith(('_gripper_link', '_wrist_camera_bracket_link')):
            parent = name.split('_')[0] + '_arm_base_link'
        else:
            parent = 'base_link'
        robot.append(fixed_joint(parent, name, np.linalg.inv(frames[parent]) @ transform))
    sources = {n.get('name'): n for n in source.findall('link')}
    provenance = []
    for c in manifest['components']:
        if 'mesh' not in c:
            continue
        target_name = roles[c['link']]
        if target_name.endswith('_arm_link_6'):
            # Whole CAD arm is a fixed mesh in reference/raw modes.
            target_name = target_name.split('_')[0] + '_arm_base_link'
        target = robot.find(f"link[@name='{target_name}']")
        relative = np.linalg.inv(frames[target_name]) @ cad_to_base @ np.array(c['world_transform_m'])
        add_geometry(target, sources[c['link']], relative, np, provenance, c['link'])
    return robot, provenance


def articulated_model(manifest, legacy, context, report, np):
    frames = {name: value.copy() for name, value in context['frames'].items()}
    old_cad_to_ros = np.array(report['cad_to_ros_m'])
    old_world_to_base = context['cad_to_base'] @ np.linalg.inv(old_cad_to_ros)
    # Reconstruct the CAD-fitted arm transforms only to retain the measured CAD
    # accessory mounts. The exported joint frames and display defaults remain
    # those of the source URDF, with q=0 as the initial pose.
    from scipy.spatial.transform import Rotation
    fit_positions = report.get('cad_fit_joint_positions', report['joint_positions'])
    old_frames = {'world': np.eye(4)}
    joints = list(legacy.findall('joint'))
    while joints:
        progressed = False
        for joint in joints[:]:
            parent = joint.find('parent').get('link')
            if parent not in old_frames:
                continue
            motion = np.eye(4)
            if joint.get('type') == 'revolute':
                axis = np.array([float(v) for v in joint.find('axis').get('xyz').split()])
                motion[:3, :3] = Rotation.from_rotvec(axis*fit_positions[joint.get('name')]).as_matrix()
            old_frames[joint.find('child').get('link')] = old_frames[parent] @ origin_pose(joint.find('origin'), np) @ motion
            joints.remove(joint)
            progressed = True
        if not progressed:
            raise ValueError('Disconnected legacy model')
    robot = ET.Element('robot', name=manifest['model'] + '_articulated')
    robot.append(ET.Comment('VISUALIZATION PROTOTYPE: semantic frames, 12 arm joints, locked grippers. Not calibrated hardware/dynamics.'))
    link_mapping, joint_mapping = {}, {}
    for source in legacy.findall('link'):
        old_name = source.get('name')
        match = re.fullmatch(r'(left|right)_(base_link|link[1-6])', old_name)
        if not match:
            continue
        side, name = match.groups()
        new_name = side + '_arm_' + semantic_arm_name(name)
        link_mapping[old_name] = new_name
        frames[new_name] = old_world_to_base @ old_frames[old_name]
        node = copy.deepcopy(source)
        node.set('name', new_name)
        robot.append(node)
    for name in ('base_link', 'mast_link', 'mast_camera_link', 'left_gripper_link', 'right_gripper_link',
                 'left_wrist_camera_link', 'right_wrist_camera_link',
                 'left_wrist_camera_bracket_link', 'right_wrist_camera_bracket_link'):
        ET.SubElement(robot, 'link', name=name)
    for source in legacy.findall('joint'):
        if source.get('type') != 'revolute':
            continue
        node = copy.deepcopy(source)
        old_name = source.get('name')
        side, number = re.fullmatch(r'(left|right)_joint([1-6])', old_name).groups()
        new_name = f'{side}_arm_joint_{number}'
        node.set('name', new_name)
        joint_mapping[old_name] = new_name
        for tag in ('parent', 'child'):
            node.find(tag).set('link', link_mapping[node.find(tag).get('link')])
        robot.append(node)
    # Keep the original CAD frames for mesh-origin compensation. Apply the
    # existing camera correction to its complete rigid bracket/camera assembly.
    # Never correct the parts independently: that breaks their mounting fit.
    # Ordinary Piper also needs its source CAD gripper-relative position restored;
    # retaining the camera center during alignment incorrectly leaves it beside
    # the gripper. Piper X instead retains the original CAD accessory mounts.
    local_mounts = {}
    if report['arm_type'] == 'piper':
        report['wrist_camera_mount_position'] = {
            'version': PIPER_WRIST_MOUNT_POSITION_VERSION,
            'source': 'source STEP assembly camera/bracket poses relative to the CAD gripper frame',
            'method': 'translate the rigid camera/bracket assembly to its CAD gripper-relative mount; preserve aligned orientations and J6/gripper transforms',
            'arms': {}}
    else:
        report['wrist_accessory_mount_restoration'] = {
            'version': PIPER_X_WRIST_MOUNT_VERSION,
            'source': 'original STEP/CAD gripper, wrist-camera and bracket installation transforms',
            'method': 'retain original CAD mounts without Y-axis alignment; independent bracket TF retained; arm joints stay at zero'}
    for side in ('left', 'right'):
        wrist = frames[f'{side}_arm_link_6']
        gripper_name = f'{side}_gripper_link'
        camera_name = f'{side}_wrist_camera_link'
        bracket_name = f'{side}_wrist_camera_bracket_link'
        gripper_mount = np.linalg.inv(wrist) @ frames[gripper_name]
        old_camera = np.linalg.inv(wrist) @ frames[camera_name]
        new_camera = old_camera.copy()
        if report['arm_type'] == 'piper':
            gripper_mount = align_child_y_with_parent_y(gripper_mount, np)
            new_camera = align_child_y_with_parent_y(old_camera, np)
        if report['arm_type'] == 'piper':
            cad_camera_in_gripper = np.linalg.inv(frames[gripper_name]) @ frames[camera_name]
            # Change translation ONLY. The existing aligned rotation stays
            # untouched, and the bracket follows through its rigid camera mount.
            new_camera[:3, 3] = (gripper_mount @ cad_camera_in_gripper)[:3, 3]
            report['wrist_camera_mount_position']['arms'][side] = {
                'reference_frame': gripper_name,
                'cad_camera_in_gripper_m': cad_camera_in_gripper.tolist(),
                'cad_bracket_in_gripper_m': (np.linalg.inv(frames[gripper_name]) @ frames[bracket_name]).tolist(),
                'translation_delta_in_j6_m': (new_camera[:3, 3] - old_camera[:3, 3]).tolist()}
        # Compute in parent coordinates directly: unnecessary world/local
        # round trips amplify numerical noise near Euler-angle singularities.
        camera_to_bracket = np.linalg.inv(frames[camera_name]) @ frames[bracket_name]
        local_mounts[bracket_name] = (new_camera @ camera_to_bracket if report['arm_type'] == 'piper'
                                     else np.linalg.inv(wrist) @ frames[bracket_name])
        local_mounts[camera_name] = np.linalg.inv(frames[bracket_name]) @ frames[camera_name]
        local_mounts[gripper_name] = gripper_mount
    for name in ('left_arm_base_link', 'right_arm_base_link', 'mast_link', 'mast_camera_link',
                 'left_gripper_link', 'right_gripper_link',
                 'left_wrist_camera_bracket_link', 'right_wrist_camera_bracket_link',
                 'left_wrist_camera_link', 'right_wrist_camera_link'):
        if name == 'mast_camera_link':
            parent = 'mast_link'
        elif name.endswith('_wrist_camera_link'):
            parent = name.split('_')[0] + '_wrist_camera_bracket_link'
        elif name.endswith(('_gripper_link', '_wrist_camera_bracket_link')):
            parent = name.split('_')[0] + '_arm_link_6'
        else:
            parent = 'base_link'
        mount = local_mounts[name] if name in local_mounts else np.linalg.inv(frames[parent]) @ frames[name]
        robot.append(fixed_joint(parent, name, mount))
    # Legacy arm geometries are already carried by their renamed arm links.
    provenance = []
    for source in legacy.findall('link'):
        old_name = source.get('name')
        if old_name in link_mapping or not source.findall('visual'):
            continue
        if old_name in context['roles']:
            target_name = context['roles'][old_name]
        else:
            match = re.fullmatch(r'(left|right)_cad_(gripper|flange)', old_name)
            if not match:
                raise ValueError(f'Unmapped legacy accessory: {old_name}')
            side, role = match.groups()
            target_name = f'{side}_gripper_link' if role == 'gripper' else f'{side}_arm_link_6'
        target = robot.find(f"link[@name='{target_name}']")
        relative = np.linalg.inv(frames[target_name]) @ old_world_to_base @ old_frames[old_name]
        add_geometry(target, source, relative, np, provenance, old_name)
        link_mapping[old_name] = target_name
    return robot, provenance, link_mapping, joint_mapping, old_world_to_base


def frame_report(manifest, context, geometries):
    return {'frame_schema_version': FRAME_SCHEMA_VERSION, 'model': manifest['model'],
            'source_sha256': manifest['source_sha256'], 'root_frame': 'base_link',
            'body_axes': {'x': 'front: CAD +Z, mast behind arms', 'y': 'left: CAD +X', 'z': 'up: CAD +Y'},
            'base_origin': 'midpoint of the two geometrically registered arm base-frame origins',
            'base_origin_in_source_cad_m': context['midpoint'].tolist(),
            'cad_to_base_m': context['cad_to_base'].tolist(),
            'camera_frames': ('physical enclosure bounding-box centers; original CAD body axes/mounts retained; NOT optical frames or calibration' if '_x' in manifest['model'] else 'physical enclosure bounding-box centers; raw/reference axes aligned to base; articulated/static wrist +Y aligned to link_6 +Y; NOT optical frames or calibration'),
            'wrist_camera_bracket_frames': ('CAD bracket bounding-box centers; camera fixed to bracket; original CAD mounts retained without axis alignment' if '_x' in manifest['model'] else 'CAD bracket bounding-box centers; camera fixed to bracket; articulated/static bracket +Y aligned to link_6 +Y; Piper placement preserves source CAD gripper-relative mount'),
            'gripper_frames': ('CAD gripper bounding-box centers; original CAD mounting orientation retained; locked, NOT TCP' if '_x' in manifest['model'] else 'CAD gripper bounding-box centers; raw/reference axes aligned to base; articulated/static +Y aligned to link_6 +Y; locked, NOT TCP'),
            'world_frame': 'optional identity placeholder, configurable in launch; NOT measured lab extrinsics',
            'components': [{'source_link': c['link'], 'source_product': c['product_name'],
                            'semantic_role': context['roles'].get(c['link']),
                            'source_pose_cad_m': c['world_transform_m']} for c in manifest['components']],
            'geometry_mapping': geometries}

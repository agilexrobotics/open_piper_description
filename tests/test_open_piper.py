"""Run with: python3 -m unittest discover -s tests -v"""
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from open_piper_common import read_step, rotation_from_rpy, rpy_from_rotation


class StepEnvelopeTests(unittest.TestCase):
    def read(self, data):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "model.STEP"
            path.write_bytes(data)
            result = read_step(path)
            self.assertEqual(path.read_bytes(), data, "Source file must never be modified")
            return result

    def test_plain_and_zero_padded(self):
        body = b"ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n"
        for padding in (0, 8192):
            cleaned, info = self.read(b"\0" * padding + body)
            self.assertEqual(cleaned, body)
            self.assertEqual(info["removed_nul_prefix_bytes"], padding)

    def test_rejects_bad_envelopes(self):
        for data in (
            b"not STEP",
            b"unexpectedISO-10303-21;END-ISO-10303-21;",
            b"ISO-10303-21;\0END-ISO-10303-21;",
            b"ISO-10303-21;unfinished",
            b"ISO-10303-21;ISO-10303-21;END-ISO-10303-21;",
        ):
            with self.subTest(data=data), self.assertRaises(ValueError):
                self.read(data)


class RotationTests(unittest.TestCase):
    def test_round_trip_including_gimbal_lock(self):
        for angles in (
            (0, 0, 0), (0.2, -0.4, 1.3), (math.pi, 0, -math.pi),
            (0.3, math.pi / 2, -0.8), (0.3, -math.pi / 2, -0.8),
        ):
            rotation = rotation_from_rpy(angles)
            recovered = rotation_from_rpy(rpy_from_rotation(rotation))
            for row_a, row_b in zip(rotation, recovered):
                for a, b in zip(row_a, row_b):
                    self.assertAlmostEqual(a, b, places=9)

class PrefixedArmTests(unittest.TestCase):
    def test_prefixes_references_and_does_not_mutate_source(self):
        import xml.etree.ElementTree as ET
        from build_open_piper_workcell import arm_elements
        source = ET.fromstring('''<robot name="sample">
          <link name="world"/><link name="base"/><link name="tip"/>
          <joint name="root" type="fixed"><parent link="world"/><child link="base"/></joint>
          <joint name="j" type="revolute"><parent link="base"/><child link="tip"/>
            <origin xyz="1 2 3" rpy="0 0 0"/><mimic joint="other"/></joint>
        </robot>''')
        before = ET.tostring(source)
        cloned = arm_elements(source, "left_")
        self.assertEqual(before, ET.tostring(source))
        self.assertEqual([n.get("name") for n in cloned], ["left_base", "left_tip", "left_j"])
        joint = cloned[-1]
        self.assertEqual(joint.find("parent").get("link"), "left_base")
        self.assertEqual(joint.find("child").get("link"), "left_tip")
        self.assertEqual(joint.find("mimic").get("joint"), "left_other")
        self.assertEqual(joint.find("origin").get("xyz"), "1 2 3")


class GeneratedSampleTests(unittest.TestCase):
    ROOT = Path(__file__).resolve().parents[1]
    MODEL = "open_piper_x600_d435"

    def setUp(self):
        import xml.etree.ElementTree as ET
        self.path = self.ROOT / "urdf/open_piper" / f"{self.MODEL}_articulated.urdf"
        if not self.path.exists():
            self.skipTest("Generated sample is not present")
        self.robot = ET.parse(self.path).getroot()

    def test_single_connected_root_and_twelve_revolute_joints(self):
        links = [n.get("name") for n in self.robot.findall("link")]
        joints = self.robot.findall("joint")
        self.assertEqual(len(links), len(set(links)))
        self.assertEqual(len(joints), len({j.get("name") for j in joints}))
        child_names = [j.find("child").get("link") for j in joints]
        self.assertEqual(len(child_names), len(set(child_names)))
        self.assertEqual(set(links) - set(child_names), {"base_link"})
        self.assertEqual(len(joints), len(links) - 1)
        reached = {"base_link"}
        for _ in links:
            for joint in joints:
                if joint.find("parent").get("link") in reached:
                    reached.add(joint.find("child").get("link"))
        self.assertEqual(reached, set(links))
        movable = [j for j in joints if j.get("type") != "fixed"]
        self.assertEqual(len(movable), 12)
        self.assertTrue(all(j.get("type") == "revolute" for j in movable))
        for side in ("left", "right"):
            self.assertEqual(sum(j.get("name").startswith(side + "_") for j in movable), 6)

    def test_meshes_exist_and_defaults_respect_limits(self):
        import json
        for mesh in self.robot.iter("mesh"):
            prefix = "package://open_piper_description/"
            self.assertTrue(mesh.get("filename").startswith(prefix))
            self.assertTrue((self.ROOT / mesh.get("filename")[len(prefix):]).is_file())
        report = json.loads((self.ROOT / "config/open_piper" / f"{self.MODEL}_kinematics.json").read_text())
        for joint in self.robot.findall("joint"):
            if joint.get("type") == "revolute":
                value = report["joint_positions"][joint.get("name")]
                self.assertGreaterEqual(value + 1e-10, float(joint.find("limit").get("lower")))
                self.assertLessEqual(value - 1e-10, float(joint.find("limit").get("upper")))
        for entry in report["arms"]:
            self.assertLess(entry["ik"]["position_error_m"], 0.002)
            self.assertLess(entry["ik"]["normal_angle_error_rad"], 0.035)
        self.assertEqual(len(report["wrist_attachment_assumption"]), 4)

    def test_camera_body_excludes_metre_sized_field_of_view(self):
        import json
        import struct
        report = json.loads((self.ROOT / "config/open_piper" / f"{self.MODEL}_kinematics.json").read_text())
        info = report["camera_geometry"]
        self.assertTrue(info["fov_regions_excluded"])
        lower, upper = zip(*info["physical_bounds_m"])
        self.assertLess(max(b - a for a, b in zip(lower, upper)), 0.15)
        data = (self.ROOT / report["camera_body_mesh"]).read_bytes()
        count = struct.unpack_from("<I", data, 80)[0]
        self.assertEqual(len(data), 84 + 50 * count)
        self.assertEqual(count, info["physical_triangles"])

    def test_xacro_and_expanded_artifact_are_equivalent(self):
        import shutil
        import subprocess
        import xml.etree.ElementTree as ET
        if not shutil.which("xacro"):
            self.skipTest("ROS xacro is not installed")
        result = subprocess.run(["xacro", str(self.path.with_suffix(".urdf.xacro"))],
                                check=True, capture_output=True, text=True)
        expanded = ET.fromstring(result.stdout)
        def canonical(root):
            for node in root.iter():
                node.text = node.tail = None
                attributes = sorted(node.attrib.items())
                node.attrib.clear()
                node.attrib.update(attributes)
            return { (n.tag, n.get("name")): ET.tostring(n) for n in root }
        self.assertEqual(canonical(self.robot), canonical(expanded))

class AllConfigurationTests(unittest.TestCase):
    ROOT = Path(__file__).resolve().parents[1]
    EXPECTED = {
        'open_piper600_d435', 'open_piper612_d435',
        'open_piper600_dabai', 'open_piper612_dabai',
        'open_piper_x600_d435', 'open_piper_x612_d435',
        'open_piper_x600_dabai', 'open_piper_x612_dabai',
    }

    def setUp(self):
        import json
        path = self.ROOT / 'config/open_piper/models.json'
        if not path.exists():
            self.skipTest('Batch conversion catalog is not present')
        self.entries = json.loads(path.read_text())['models']

    def test_catalog_and_all_three_model_trees(self):
        from convert_open_piper_models import validate_urdf
        self.assertEqual({m['id'] for m in self.entries}, self.EXPECTED)
        for entry in self.entries:
            with self.subTest(model=entry['id']):
                self.assertEqual(entry['status'], 'reference_and_articulated')
                self.assertFalse(entry['errors'])
                self.assertEqual(set(entry['models']), {'raw', 'reference', 'articulated'})
                for mode, model in entry['models'].items():
                    result = validate_urdf(self.ROOT / model['path'])
                    self.assertEqual(result['movable_joints'], 12 if mode == 'articulated' else 0)

    def test_spacing_and_camera_physical_dimensions(self):
        import json
        import math
        for entry in self.entries:
            name = entry['id']
            with self.subTest(model=name):
                report = json.loads((self.ROOT / 'config/open_piper' / f'{name}_kinematics.json').read_text())
                left, right = report['arms']
                pos = lambda arm: [arm['base_pose_cad_m'][i][3] for i in range(3)]
                distance = math.dist(pos(left), pos(right))
                self.assertAlmostEqual(distance, 0.612 if '612' in name else 0.600, places=6)
                self.assertEqual(report['camera_type'], 'dabai' if 'dabai' in name else 'd435')
                self.assertEqual(report['arm_type'], 'piper_x' if '_x' in name else 'piper')
                dims = [b-a for a,b in report['camera_geometry']['physical_bounds_m']]
                self.assertLess(max(dims), 0.15)
                self.assertGreater(max(dims), 0.06)
                self.assertEqual(len(report['joint_positions']), 12)
                self.assertEqual(len(report['wrist_attachment_assumption']), 4)
                self.assertEqual({a['parent'] for a in report['wrist_attachment_assumption']},
                                 {'left_arm_link_6', 'right_arm_link_6'})

    def test_all_xacros_equivalent_to_standalone_urdf(self):
        import shutil
        import subprocess
        import xml.etree.ElementTree as ET
        if not shutil.which('xacro'):
            self.skipTest('xacro is not installed')
        def canonical(root):
            for node in root.iter():
                node.text = node.tail = None
                attributes = sorted(node.attrib.items())
                node.attrib.clear()
                node.attrib.update(attributes)
            return {(n.tag,n.get('name')): ET.tostring(n) for n in root}
        for entry in self.entries:
            name = entry['id']
            with self.subTest(model=name):
                urdf = self.ROOT / entry['models']['articulated']['path']
                result = subprocess.run(['xacro',str(urdf.with_suffix('.urdf.xacro'))],
                                        check=True,capture_output=True,text=True)
                self.assertEqual(canonical(ET.parse(urdf).getroot()), canonical(ET.fromstring(result.stdout)))

    @staticmethod
    def transforms(robot, positions):
        import math
        from open_piper_common import rotation_from_rpy
        identity = [[1.,0,0,0],[0,1.,0,0],[0,0,1.,0],[0,0,0,1.]]
        def multiply(a,b):
            return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
        parents = {}
        for joint in robot.findall('joint'):
            parents.setdefault(joint.find('parent').get('link'),[]).append(joint)
        root = (set(n.get('name') for n in robot.findall('link')) - set(j.find('child').get('link') for j in robot.findall('joint'))).pop()
        poses = {root: identity}
        stack = [root]
        while stack:
            parent = stack.pop()
            for joint in parents.get(parent,[]):
                o = joint.find('origin')
                xyz = [float(v) for v in o.get('xyz','0 0 0').split()] if o is not None else [0.,0,0]
                rpy = [float(v) for v in o.get('rpy','0 0 0').split()] if o is not None else [0.,0,0]
                rotation = rotation_from_rpy(rpy)
                local = [rotation[i]+[xyz[i]] for i in range(3)] + [[0,0,0,1.]]
                motion = [row[:] for row in identity]
                if joint.get('type') == 'revolute':
                    axis = [float(v) for v in joint.find('axis').get('xyz').split()]
                    length = math.sqrt(sum(v*v for v in axis));axis=[v/length for v in axis]
                    angle = positions.get(joint.get('name'),0.)
                    cos,sin = math.cos(angle),math.sin(angle)
                    x,y,z=axis
                    cross=[[0,-z,y],[z,0,-x],[-y,x,0]]
                    for i in range(3):
                        for j in range(3):
                            motion[i][j]=cos*(1. if i==j else 0.)+(1-cos)*axis[i]*axis[j]+sin*cross[i][j]
                child = joint.find('child').get('link')
                poses[child] = multiply(poses[parent],multiply(local,motion));stack.append(child)
        return poses

    def test_initial_fixed_accessories_match_cad_and_follow_wrists(self):
        import json
        import xml.etree.ElementTree as ET
        for entry in self.entries:
            name=entry['id']
            with self.subTest(model=name):
                report=json.loads((self.ROOT/'config/open_piper'/f'{name}_kinematics.json').read_text())
                raw=ET.parse(self.ROOT/entry['models']['reference']['path']).getroot()
                articulated=ET.parse(self.ROOT/entry['models']['articulated']['path']).getroot()
                reference_poses=self.transforms(raw,{})
                nominal=self.transforms(articulated,report['joint_positions'])
                for link in reference_poses.keys() & nominal.keys():
                    error=max(abs(a-b) for row_a,row_b in zip(reference_poses[link],nominal[link]) for a,b in zip(row_a,row_b))
                    self.assertLess(error,1e-8,link)
                moved_positions=dict(report['joint_positions']);moved_positions['left_arm_joint_2']+=0.4
                moved=self.transforms(articulated,moved_positions)
                left_attachments=[a['component'] for a in report['wrist_attachment_assumption'] if a['parent']=='left_arm_link_6']
                for link in left_attachments:
                    difference=sum(abs(moved[link][i][3]-nominal[link][i][3]) for i in range(3))
                    self.assertGreater(difference,0.01,link)
                right_attachments=[a['component'] for a in report['wrist_attachment_assumption'] if a['parent']=='right_arm_link_6']
                for link in right_attachments:
                    self.assertEqual(moved[link],nominal[link])

    def test_all_stls_have_valid_finite_metre_vertices(self):
        import math
        import struct
        for directory in sorted((self.ROOT/'meshes/open_piper').iterdir()):
            for path in directory.glob('*.stl'):
                with self.subTest(mesh=path.name,model=directory.name):
                    data=path.read_bytes()
                    self.assertGreaterEqual(len(data),84)
                    count=struct.unpack_from('<I',data,80)[0]
                    self.assertGreater(count,0)
                    self.assertEqual(len(data),84+50*count)
                    for record in struct.iter_unpack('<12fH',data[84:]):
                        self.assertTrue(all(math.isfinite(v) for v in record[:12]))
                        self.assertLess(max(abs(v) for v in record[3:12]),3.)


class SemanticFrameTests(unittest.TestCase):
    ROOT = AllConfigurationTests.ROOT
    setUp = AllConfigurationTests.setUp
    transforms = staticmethod(AllConfigurationTests.transforms)
    def test_uniform_names_no_cad_frames_and_declared_side_convention(self):
        import json
        import numpy as np
        import xml.etree.ElementTree as ET
        expected_fixed = {'base_link', 'mast_link', 'mast_camera_link'} | {
            f'{side}_{suffix}' for side in ('left', 'right')
            for suffix in ('arm_base_link', 'gripper_link', 'wrist_camera_link')}
        expected_art = expected_fixed | {f'{side}_arm_link_{i}' for side in ('left', 'right') for i in range(1, 7)}
        for entry in self.entries:
            name = entry['id']
            with self.subTest(model=name):
                mapping = json.loads((self.ROOT/'config/open_piper'/f'{name}_frames.json').read_text())
                self.assertEqual(mapping['frame_schema_version'], 2)
                rotation = np.array(mapping['cad_to_base_m'])[:3, :3]
                np.testing.assert_allclose(rotation @ rotation.T, np.eye(3), atol=1e-12)
                self.assertAlmostEqual(np.linalg.det(rotation), 1.)
                np.testing.assert_allclose(rotation @ [0, 0, 1], [1, 0, 0])
                np.testing.assert_allclose(rotation @ [1, 0, 0], [0, 1, 0])
                np.testing.assert_allclose(rotation @ [0, 1, 0], [0, 0, 1])
                for mode, model in entry['models'].items():
                    robot = ET.parse(self.ROOT/model['path']).getroot()
                    links = {n.get('name') for n in robot.findall('link')}
                    self.assertEqual(links, expected_art if mode=='articulated' else expected_fixed)
                    self.assertFalse(any('cad_' in n or 'optical' in n or 'tool0' in n or 'flange' in n for n in links))
                    report = json.loads((self.ROOT/'config/open_piper'/f'{name}_kinematics.json').read_text())
                    poses = self.transforms(robot, report['joint_positions'] if mode=='articulated' else {})
                    spacing = .612 if '612' in name else .600
                    np.testing.assert_allclose(np.array(poses['left_arm_base_link'])[:3,3], [0,spacing/2,0], atol=1e-10)
                    np.testing.assert_allclose(np.array(poses['right_arm_base_link'])[:3,3], [0,-spacing/2,0], atol=1e-10)

    def test_fixed_geometry_is_source_cad_with_compensated_mesh_origins(self):
        import json
        import numpy as np
        import xml.etree.ElementTree as ET
        from open_piper_frames import origin_pose
        for entry in self.entries:
            name = entry['id']
            manifest = json.loads((self.ROOT/'config/open_piper'/f'{name}_assembly.json').read_text())
            mapping = json.loads((self.ROOT/'config/open_piper'/f'{name}_frames.json').read_text())
            components = {c['link']: c for c in manifest['components'] if 'mesh' in c}
            transform = np.array(mapping['cad_to_base_m'])
            for mode in ('raw', 'reference'):
                with self.subTest(model=name, mode=mode):
                    robot = ET.parse(self.ROOT/entry['models'][mode]['path']).getroot()
                    poses = self.transforms(robot, {})
                    records = mapping['geometry_mapping'][mode]
                    self.assertEqual({g['source_link'] for g in records}, set(components))
                    self.assertEqual(len(records), len(components))
                    self.assertEqual(sum(len(link.findall('visual')) for link in robot.findall('link')), len(records))
                    for record in records:
                        link = record['target_link']
                        visual = robot.find(f"link[@name='{link}']/visual[@name='{record['visual_name']}']")
                        actual = np.array(poses[link]) @ origin_pose(visual.find('origin'), np)
                        expected = transform @ np.array(components[record['source_link']]['world_transform_m'])
                        np.testing.assert_allclose(actual, expected, atol=2e-10)

    def test_articulated_accessory_geometry_preserves_source_positions(self):
        import json
        import numpy as np
        import xml.etree.ElementTree as ET
        from open_piper_frames import origin_pose
        for entry in self.entries:
            name = entry['id']
            with self.subTest(model=name):
                manifest = json.loads((self.ROOT/'config/open_piper'/f'{name}_assembly.json').read_text())
                mapping = json.loads((self.ROOT/'config/open_piper'/f'{name}_frames.json').read_text())
                report = json.loads((self.ROOT/'config/open_piper'/f'{name}_kinematics.json').read_text())
                components = {c['link']: c for c in manifest['components'] if 'mesh' in c}
                robot = ET.parse(self.ROOT/entry['models']['articulated']['path']).getroot()
                poses = self.transforms(robot, report['joint_positions'])
                for record in mapping['geometry_mapping']['articulated']:
                    source = record['source_link']
                    if source not in components:
                        side, _, role = source.split('_', 2)
                        semantic = f'{side}_gripper_link' if role=='gripper' else f'{side}_arm_link_6'
                        candidates = [c['source_link'] for c in mapping['components']
                                      if c['semantic_role']==semantic and
                                      ('夹爪' in c['source_product'] if role=='gripper' else c['source_product']=='法兰')]
                        self.assertEqual(len(candidates), 1)
                        source = candidates[0]
                    link = record['target_link']
                    visual = robot.find(f"link[@name='{link}']/visual[@name='{record['visual_name']}']")
                    actual = np.array(poses[link]) @ origin_pose(visual.find('origin'), np)
                    expected = np.array(mapping['cad_to_base_m']) @ np.array(components[source]['world_transform_m'])
                    np.testing.assert_allclose(actual, expected, atol=3e-10)

    def test_camera_frames_center_physical_mesh_not_definition_origin(self):
        import json
        import numpy as np
        import xml.etree.ElementTree as ET
        from open_piper_frames import origin_pose
        for entry in self.entries:
            name = entry['id']
            report = json.loads((self.ROOT/'config/open_piper'/f'{name}_kinematics.json').read_text())
            robot = ET.parse(self.ROOT/entry['models']['articulated']['path']).getroot()
            poses = self.transforms(robot, report['joint_positions'])
            local_center = np.r_[np.array(report['camera_geometry']['physical_bounds_m']).mean(axis=1), 1.]
            for frame in ('mast_camera_link', 'left_wrist_camera_link', 'right_wrist_camera_link'):
                with self.subTest(model=name, frame=frame):
                    visual = robot.find(f"link[@name='{frame}']/visual")
                    np.testing.assert_allclose((origin_pose(visual.find('origin'), np) @ local_center)[:3], [0,0,0], atol=3e-10)
                    np.testing.assert_allclose(np.array(poses[frame])[:3,:3], np.eye(3), atol=3e-10)

    def test_original_joint_axes_limits_and_inertias_unchanged(self):
        import json
        import xml.etree.ElementTree as ET
        for entry in self.entries:
            name = entry['id']
            report = json.loads((self.ROOT/'config/open_piper'/f'{name}_kinematics.json').read_text())
            robot = ET.parse(self.ROOT/entry['models']['articulated']['path']).getroot()
            arm = ET.parse(self.ROOT/f"vendor/agx_arm_urdf/{report['arm_type']}/urdf/{report['arm_type']}_description.urdf").getroot()
            for side in ('left', 'right'):
                for index in range(1,7):
                    with self.subTest(model=name, side=side, joint=index):
                        original = arm.find(f"joint[@name='joint{index}']")
                        current = robot.find(f"joint[@name='{side}_arm_joint_{index}']")
                        for tag in ('origin','axis','limit'):
                            self.assertEqual(original.find(tag).attrib, current.find(tag).attrib)
                        previous_side = 'right' if side=='left' else 'left'
                        old_q = report['legacy_joint_positions'][f'{previous_side}_joint{index}']
                        self.assertEqual(old_q, report['joint_positions'][f'{side}_arm_joint_{index}'])
                for old_name,new_name in [('base_link','base_link')]+[(f'link{i}',f'link_{i}') for i in range(1,7)]:
                    a=arm.find(f"link[@name='{old_name}']/inertial")
                    b=robot.find(f"link[@name='{side}_arm_{new_name}']/inertial")
                    for x,y in zip(a.iter(),b.iter()):
                        self.assertEqual((x.tag,x.attrib),(y.tag,y.attrib))


class StandalonePackageTests(unittest.TestCase):
    ROOT = Path(__file__).resolve().parents[1]

    def test_model_resources_resolve_inside_standalone_package(self):
        import xml.etree.ElementTree as ET
        root = self.ROOT.resolve()
        package = ET.parse(root/'package.xml').getroot()
        self.assertEqual(package.findtext('name'), 'open_piper_description')
        self.assertNotIn('agx_arm_description', [node.text for node in package if 'depend' in node.tag])
        paths = list((root/'urdf').rglob('*.urdf')) + list((root/'urdf').rglob('*.xacro'))
        paths += list((root/'vendor').rglob('*.urdf'))
        self.assertGreater(len(paths), 24)
        for path in paths:
            with self.subTest(model=path.name):
                for mesh in ET.parse(path).getroot().iter('mesh'):
                    prefix = 'package://open_piper_description/'
                    uri = mesh.get('filename')
                    self.assertTrue(uri.startswith(prefix), uri)
                    asset = (root/uri[len(prefix):]).resolve()
                    self.assertTrue(asset.is_relative_to(root), asset)
                    self.assertTrue(asset.is_file(), asset)
        self.assertFalse(any(p.is_symlink() for p in root.rglob('*')))

    def test_mesh_bytes_and_vendored_source_hashes_preserved(self):
        import hashlib
        import json
        extraction = json.loads((self.ROOT/'config/open_piper/extraction.json').read_text())
        for relative, expected in extraction['pre_extraction_sha256'].items():
            if relative.endswith('.stl'):
                with self.subTest(mesh=relative):
                    self.assertEqual(hashlib.sha256((self.ROOT/relative).read_bytes()).hexdigest(), expected)
        vendor = self.ROOT/'vendor/agx_arm_urdf'
        provenance = json.loads((vendor/'provenance.json').read_text())
        for relative, record in provenance['files'].items():
            with self.subTest(vendored=relative):
                actual = hashlib.sha256((vendor/relative).read_bytes()).hexdigest()
                self.assertEqual(actual, record['bundled_sha256'])
                if relative.endswith(('.stl', '.dae')):
                    self.assertEqual(actual, record['source_sha256'])
        self.assertTrue((vendor/'LICENSE').is_file())


if __name__ == "__main__":
    unittest.main()

"""Headless installed-package smoke test. Starts only isolated visualization nodes."""
import argparse
import json
import tempfile
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from ament_index_python.packages import get_package_share_directory



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, help='Directory for logs and results.json; default: new temporary directory')
    parser.add_argument('--configuration', help='Run only cases for one generated model ID')
    parser.add_argument('--domain-base', type=int, default=194, help='First isolated ROS domain; uses 13 consecutive domains')
    args = parser.parse_args()
    if not 0 <= args.domain_base <= 219:
        parser.error('domain-base must be in 0..219')
    output = args.output_dir or Path(tempfile.mkdtemp(prefix='open_piper_ros_qa_'))
    output.mkdir(parents=True, exist_ok=True)
    print(f'Runtime validation logs: {output}', flush=True)
    share = Path(get_package_share_directory('open_piper_description'))
    catalog = json.loads((share/'config/open_piper/models.json').read_text())
    results = []
    cases = [(m['id'], 'articulated', False) for m in catalog['models']]
    cases += [(name, mode, False) for name in ('open_piper612_dabai', 'open_piper_x612_d435')
              for mode in ('reference', 'raw', 'static')]
    cases += [('open_piper_x612_dabai', 'articulated', True)]
    if args.configuration:
        known = {m['id'] for m in catalog['models']}
        if args.configuration not in known:
            parser.error(f'Unknown configuration: {args.configuration}')
        cases = [case for case in cases if case[0] == args.configuration]
    for index, (name, mode, with_world) in enumerate(cases):
        expected = json.loads((share/f'config/open_piper/{name}_kinematics.json').read_text())['joint_positions']
        suffix = {'raw':'raw','reference':'reference','static':'static','articulated':'articulated'}[mode]
        robot = ET.parse(share/f'urdf/open_piper/{name}_{suffix}.urdf').getroot()
        fixed = {j.find('child').get('link') for j in robot.findall('joint') if j.get('type') == 'fixed'}
        if with_world:
            fixed.add('base_link')
        moving = {j.find('child').get('link') for j in robot.findall('joint') if j.get('type') != 'fixed'}
        env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain_base + index), ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1')
        os.environ['ROS_DOMAIN_ID'] = env['ROS_DOMAIN_ID']
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        log_path = output / f'{name}_{mode}_world{int(with_world)}_runtime_qa.log'
        received = {'joint_state': None, 'fixed': set(), 'moving': set(), 'static_messages': {}}
        context = Context()
        rclpy.init(context=context)
        node = rclpy.create_node('open_piper_runtime_qa', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        node.create_subscription(JointState, '/joint_states', lambda msg: received.update(joint_state=msg), 10)
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        def on_static(msg):
            received['fixed'].update(t.child_frame_id for t in msg.transforms)
            received['static_messages'].update({t.child_frame_id:t for t in msg.transforms})
        node.create_subscription(TFMessage, '/tf_static', on_static, static_qos)
        node.create_subscription(TFMessage, '/tf', lambda msg: received['moving'].update(t.child_frame_id for t in msg.transforms), 10)
        proc = None
        try:
            with log_path.open('w') as log:
                proc = subprocess.Popen(['ros2','launch','open_piper_description','display_open_piper.launch.py',
                                         f'configuration:={name}', f'mode:={mode}',
                                         f'with_world:={str(with_world).lower()}', 'world_xyz:=1 0.2 0.8', 'world_rpy:=0.1 0.2 0.3',
                                         'use_gui:=false','with_rviz:=false'], env=env,
                                         stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    if proc.poll() is not None:
                        raise RuntimeError(f'{name}: launch exited early ({proc.returncode}), see {log_path}')
                    executor.spin_once(timeout_sec=0.15)
                    msg = received['joint_state']
                    if (mode!='articulated' or msg) and fixed <= received['fixed'] and moving <= received['moving']:
                        break
                msg = received['joint_state']
                if mode=='articulated' and msg is None:
                    raise RuntimeError(f'{name}: no joint_states, see {log_path}')
                positions = dict(zip(msg.name, msg.position)) if msg else {}
                if mode!='articulated':
                    expected = {}
                assert set(positions) == set(expected), (name, positions.keys(), expected.keys())
                assert all(math.isclose(positions[j], q, abs_tol=1e-8) for j, q in expected.items()), (name, positions, expected)
                assert fixed <= received['fixed'], (name, 'missing static TF', fixed-received['fixed'])
                assert moving <= received['moving'], (name, 'missing dynamic TF', moving-received['moving'])
                assert fixed == received['fixed'], (name, 'extra static TF', received['fixed']-fixed)
                assert moving == received['moving'], (name, 'extra moving TF', received['moving']-moving)
                assert not any('cad_' in frame for frame in received['fixed']|received['moving'])
                import numpy as np
                from scipy.spatial.transform import Rotation
                sys.path.insert(0, str(share/'scripts'))
                from open_piper_frames import origin_pose
                for joint in robot.findall('joint'):
                    if joint.get('type') != 'fixed':
                        continue
                    child = joint.find('child').get('link')
                    transform = received['static_messages'][child]
                    assert transform.header.frame_id == joint.find('parent').get('link'), (name, child)
                    actual = np.eye(4)
                    t = transform.transform.translation
                    q = transform.transform.rotation
                    actual[:3, 3] = [t.x, t.y, t.z]
                    actual[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                    np.testing.assert_allclose(actual, origin_pose(joint.find('origin'), np), atol=1e-9)
                if with_world:
                    transform = received['static_messages']['base_link']
                    assert transform.header.frame_id=='world'
                    actual = transform.transform.translation
                    assert all(math.isclose(a,b,abs_tol=1e-9) for a,b in zip((actual.x,actual.y,actual.z),(1.,.2,.8)))
                    from sys import path as python_path
                    python_path.insert(0,str(share/'scripts'))
                    from open_piper_common import rotation_from_rpy
                    import numpy as np
                    q=transform.transform.rotation; x,y,z,w=q.x,q.y,q.z,q.w
                    rotation=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                              [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                              [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
                    np.testing.assert_allclose(rotation,rotation_from_rpy([.1,.2,.3]),atol=1e-9)
                result = {'model': name, 'mode':mode, 'with_world':with_world, 'status': 'passed', 'joint_positions': len(positions),
                          'fixed_tf': len(fixed), 'moving_tf': len(moving), 'log': str(log_path)}
                results.append(result)
                print(json.dumps(result), flush=True)
        finally:
            if proc is not None and proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
        (output/'results.json').write_text(json.dumps(results, indent=2)+'\n')
    print(f'All {len(results)} semantic model/mode cases passed headless ROS runtime checks.', flush=True)


if __name__ == '__main__':
    main()

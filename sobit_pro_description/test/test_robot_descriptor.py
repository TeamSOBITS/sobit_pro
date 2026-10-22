"""Checks config/sobit_pro.robot.yaml against the merged URDF, controller YAML and gz sensors."""
from pathlib import Path

import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config' / 'sobit_pro.robot.yaml'
XACRO = PKG / 'robots' / 'sobit_pro_robot.urdf.xacro'
CTRL_TYPES = {
    ('trajectory', 'position'): 'joint_trajectory_controller/JointTrajectoryController',
    ('group', 'position'): 'position_controllers/JointGroupPositionController',
    ('group', 'velocity'): 'velocity_controllers/JointGroupVelocityController',
}
# gz models only the head camera and the lidar; the hand and plate cameras are real/Isaac only.
GZ_CAMERAS = {'head_camera'}

try:
    import sobits_robot_descriptor as srd
except ImportError:
    sys.path.insert(0, str(PKG.parents[1] / 'sobits_robot_descriptor'))
    try:
        import sobits_robot_descriptor as srd
    except ImportError:
        pytest.skip('sobits_robot_descriptor not available', allow_module_level=True)


def _render():
    """Return the merged-servo URDF text (the descriptor's urdf.args); skip if deps are missing."""
    mappings = {'enable_gz': 'True', 'merge_dual_servos': 'True'}
    try:
        import xacro
        return xacro.process_file(str(XACRO), mappings=mappings).toxml()
    except Exception as exc:  # no xacro, or urg_node / realsense2_description missing
        pytest.skip(f'cannot render the URDF: {exc!r}')


def _controllers_yaml(name):
    try:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('sobit_pro_control')) / 'config' / name
    except Exception:
        path = PKG.parent / 'sobit_pro_control' / 'config' / name
    if not path.is_file():
        pytest.skip('sobit_pro_control not installed and not found in the source tree')
    return yaml.safe_load(path.read_text())


def _joints(urdf):
    return {j.get('name'): j for j in urdf.findall('joint')}


def _links(urdf):
    return {link.get('name') for link in urdf.findall('link')}


@pytest.fixture
def desc():
    return srd.load_file(str(CONFIG))


@pytest.fixture(scope='module')
def urdf():
    return ET.fromstring(_render().encode())


def test_validate_clean():
    data = yaml.safe_load(CONFIG.read_text())
    assert srd.validate(data) == []


def test_group_joints_movable(desc, urdf):
    joints = _joints(urdf)
    for g in desc.groups:
        for name in g.joints:
            assert name in joints, f'{g.name}: {name} not in URDF'
            assert joints[name].get('type') != 'fixed', f'{g.name}: {name} is fixed'


def test_uncommanded_joints_mimic(desc, urdf):
    joints = _joints(urdf)
    for g in desc.groups:
        for name in g.uncommanded_joints:
            assert name in joints, f'{g.name}: {name} not in URDF'
            mimic = joints[name].find('mimic')
            assert mimic is not None, f'{name} has no <mimic>'
            assert mimic.get('joint') in g.joints, f'{name} mimics a joint outside {g.name}'


def test_every_moving_joint_is_accounted_for(desc, urdf):
    known = set(desc.joints(include_uncommanded=True)) | set(desc.all_excluded_joints)
    known |= {j for c in desc.mobile_base.controllers for j in c.joints}
    moving = {n for n, j in _joints(urdf).items() if j.get('type') != 'fixed'}
    assert moving == known, f'unlisted: {sorted(moving - known)}, stale: {sorted(known - moving)}'


def test_frames_are_links(desc, urdf):
    links = _links(urdf)
    frames = {desc.base_frame}
    frames |= {e.ee_link for e in desc.ee} | {e.reference_frame for e in desc.ee}
    for cam in desc.cameras:
        frames.add(cam.frame)
        frames |= {s.frame for s in (cam.color, cam.depth) if s}
    frames |= {lidar.frame for lidar in desc.lidars} | {i.frame for i in desc.imus}
    assert not frames - links, f'frames missing from URDF: {sorted(frames - links)}'


def test_controllers_match_descriptor(desc):
    ctrl = _controllers_yaml('controllers_merged.yaml')
    manager = ctrl['/**/controller_manager']['ros__parameters']
    entries = [(g.controller, g.joints, g.interface, g.kind) for g in desc.groups]
    entries += [(c.controller, c.joints, c.interface, c.kind)
                for c in desc.mobile_base.controllers]
    for name, joints, interface, kind in entries:
        assert set(ctrl[f'/**/{name}']['ros__parameters']['joints']) == set(joints), name
        assert manager[name]['type'] == CTRL_TYPES[(interface, kind)], name
    spawned = {k for k, v in manager.items() if isinstance(v, dict)}
    expected = {e[0] for e in entries} | {'joint_state_broadcaster'}
    assert spawned == expected, f'controllers not described: {sorted(spawned ^ expected)}'


def test_gz_sensors_match_descriptor(desc, urdf):
    ns = desc.namespace
    # The bridge keeps the gz names (<ns>/<cam>/color|depth, <ns>/scan); the descriptor renames them.
    color = {f'{ns}/{c.color.raw_topic.rsplit("/", 1)[0]}': c.color.frame
             for c in desc.cameras if c.name in GZ_CAMERAS}
    depth = {f'{ns}/{c.depth.raw_topic.rsplit("/", 1)[0]}': c.depth.frame
             for c in desc.cameras if c.name in GZ_CAMERAS}
    scans = {f'{ns}/{lidar.scan_topic}': lidar.frame for lidar in desc.lidars}
    # The urg_node mount adds a second gz lidar on the same frame, <ns>/lidar/scan (not bridged).
    extra_scans = {f'{ns}/{lidar.name}/scan': lidar.frame for lidar in desc.lidars}
    links = _links(urdf)
    seen = set()
    for s in urdf.iter('sensor'):
        topic = s.findtext('topic')
        frame = s.findtext('gz_frame_id').removeprefix(f'{ns}/')
        assert frame in links, f'{s.get("name")}: gz_frame_id {frame} is not a link'
        kind = s.get('type')
        if kind == 'camera':
            assert topic in color, f'{s.get("name")}: {topic}'
            assert frame == next(c.frame for c in desc.cameras if c.name in GZ_CAMERAS), topic
        elif kind == 'depth':
            assert topic in depth, f'{s.get("name")}: {topic}'
            assert frame == next(c.frame for c in desc.cameras if c.name in GZ_CAMERAS), topic
        elif kind == 'gpu_lidar':
            known = {**extra_scans, **scans}
            assert known.get(topic) == frame, f'{s.get("name")}: {topic} / {frame}'
        else:
            continue
        seen.add(topic)
    wanted = set(color) | set(depth) | set(scans)
    assert wanted <= seen, f'streams without a gz sensor: {sorted(wanted - seen)}'

from pathlib import Path
import math
import time
import pytest
import yaml
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from physical_car.localization import HardwareLocalization
from physical_car.validation import valid_pose

ROOT = Path(__file__).resolve().parents[1]


def test_reference_geometry_servo_and_sim_defaults():
    config = yaml.safe_load((ROOT/'config/reference.yaml').read_text())
    p = config['/**']['ros__parameters']
    servo = config['vesc_driver']['ros__parameters']
    for angle in (-p['max_steering_angle'], p['max_steering_angle']):
        value = p['steering_angle_to_servo_offset'] + p['steering_angle_to_servo_gain']*angle
        assert servo['servo_min'] <= value <= servo['servo_max']
    assert p['wheelbase'] == 0.25 and p['speed_limit'] == 0.5
    sim = yaml.safe_load((ROOT.parent/'control/config/vehicle.yaml').read_text())['/**']['ros__parameters']
    assert sim == {'wheelbase': 0.33, 'max_steering_angle': 0.524}
    assert 'use_imu_data = false' in (ROOT/'config/mapping.lua').read_text()
    assert 'use_imu_data = true' in (ROOT.parent/'perception/config/mapping.lua').read_text()


@pytest.fixture
def node():
    rclpy.init(domain_id=68)
    n = HardwareLocalization()
    yield n
    n.destroy_node()
    rclpy.try_shutdown()


def initial(n):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = n.get_clock().now().to_msg()
    msg.pose.pose.orientation.w = 1.0
    return msg


def sensors(n):
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
    odom.header.stamp = n.get_clock().now().to_msg()
    n.odom_cb(odom)
    scan = LaserScan()
    scan.header.frame_id = 'laser'
    scan.header.stamp = n.get_clock().now().to_msg()
    scan.range_max = 10.0
    scan.ranges = [1.0]*10
    n.scan_cb(scan)
    n.still_since = time.monotonic()-1


def test_initialization_reinit_and_service_failure_close_gate(node):
    topics = [s.topic_name for s in node.subscriptions]
    assert not any('ground_truth' in t or 'sim_reset' in t for t in topics)
    assert not node.localized and node.pending is None
    node.initialpose_cb(initial(node))
    node.reinitialize()  # no physical sensor inputs: cannot start
    assert node.pending is not None
    sensors(node)
    node.states = lambda: {}
    def start(pose):
        node.localized = False
        node.tid = 1
        assert node.pending is not None
    node.start = start
    node.reinitialize()
    assert node.pending is None and not node.localized
    node.localized = True
    node.initialpose_cb(initial(node))
    assert not node.localized
    def fail(pose):
        raise RuntimeError('service timed out')
    node.start = fail
    node.reinitialize()
    assert node.failed and not node.localized
    node.start = lambda p: pytest.fail('must not retry ambiguous service')
    node.reinitialize()


@pytest.mark.parametrize('bad', ['frame', 'nan', 'quaternion', 'stale'])
def test_invalid_initialpose(node, bad):
    msg = initial(node)
    if bad == 'frame': msg.header.frame_id = 'world'
    if bad == 'nan': msg.pose.pose.position.x = math.nan
    if bad == 'quaternion': msg.pose.pose.orientation.w = 0.0
    if bad == 'stale': msg.header.stamp.sec -= 3
    node.localized = True
    node.initialpose_cb(msg)
    assert not node.localized and node.pending is None


def test_fresh_pose_requires_physical_sensors(node):
    node.localized = True
    published = []
    node.pub.publish = published.append
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.orientation.w = 1.0
    node.pose_cb(msg)
    assert not published
    sensors(node)
    node.pose_cb(msg)
    assert published == [msg]
    node.scan = (time.monotonic()-1, node.now()-1)
    node.pose_cb(msg)
    assert len(published) == 1


def test_reinitialization_during_service_cannot_accept_old_constraints(node):
    node.initialpose_cb(initial(node))
    sensors(node)
    node.states = lambda: {}
    def start(p):
        bad = initial(node)
        bad.header.frame_id = 'world'
        node.initialpose_cb(bad)
        node.tid, node.min_count = 1, 0
    node.start = start
    node.reinitialize()
    assert not node.accept_constraints
    assert not node.localized


def test_profile_rejects_unsafe_servo_and_planner_geometry(tmp_path):
    from physical_car.profile import validate_profile
    from physical_car.plan import validate_config
    config = yaml.safe_load((ROOT/'config/reference.yaml').read_text())
    validate_profile(config)
    config['/**']['ros__parameters']['max_steering_angle'] = 0.34
    with pytest.raises(ValueError, match='servo'):
        validate_profile(config)
    config['/**']['ros__parameters']['max_steering_angle'] = 0.21
    with pytest.raises(ValueError, match='measurement_reviewed'):
        validate_config(str(ROOT.parent/'planning/config/racecar.ini'), config['/**']['ros__parameters'])


def test_moving_odometry_keeps_relay_fresh_but_prevents_restart(node):
    sensors(node)
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.twist.twist.linear.x = 0.4
    node.odom_cb(msg)
    assert node.sensors_fresh() and node.still_since is None


def test_strict_old_trajectory_deletion(node):
    from cartographer_ros_msgs.msg import TrajectoryStates
    node.frozen, node.tid = 0, 1
    node.timeout = 0.0
    node.call = lambda *a: None
    node.states = lambda: {0: TrajectoryStates.FROZEN, 1: TrajectoryStates.FINISHED}
    with pytest.raises(RuntimeError, match='not deleted'):
        node.start((0, 0, 0))
    assert node.tid == 1 and not node.localized


def test_missing_trajectory_fails_before_planner_touches_outputs(monkeypatch, tmp_path):
    from physical_car import plan
    monkeypatch.setenv('TRACKS_DIR', str(tmp_path))
    d = tmp_path/'missing_poses'
    d.mkdir()
    existing = d/'raceline.csv'
    existing.write_text('preserve generated output')
    monkeypatch.setattr(plan, 'validate_config', lambda *args: None)
    monkeypatch.setattr('sys.argv', ['build_raceline', 'missing_poses', '--config', 'test.ini',
                                   '--profile', str(ROOT/'config/reference.yaml')])
    with pytest.raises(SystemExit, match='Missing trajectory.csv'):
        plan.main()
    assert existing.read_text() == 'preserve generated output'


def test_profile_requires_driver_watchdog_and_no_auxiliary_actuation():
    from physical_car.profile import validate_profile
    config = yaml.safe_load((ROOT/'config/reference.yaml').read_text())
    driver = config['vesc_driver']['ros__parameters']
    assert driver['speed_only'] is True and driver['command_timeout'] == 0.2
    driver['speed_only'] = False
    with pytest.raises(ValueError, match='speed_only'):
        validate_profile(config)
    driver['speed_only'], driver['command_timeout'] = True, 0.0
    with pytest.raises(ValueError, match='command_timeout'):
        validate_profile(config)


def test_imported_vesc_license_preserved():
    import hashlib
    import json
    root = ROOT.parent/'vesc'
    manifest = json.loads((root/'UPSTREAM_MANIFEST.json').read_text())
    assert hashlib.sha256((root/'LICENSE').read_bytes()).hexdigest() == manifest['upstream_files_sha256']['LICENSE']

"""Real DDS on localhost domain 75, fake telemetry, no hardware/serial drivers."""
from pathlib import Path
import time

import pytest
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped

from physical_car.command_gate import CommandGate
from physical_car.low_speed_node import LowSpeedNode

PROFILE = Path(__file__).resolve().parents[1]/'config/reference.yaml'


class Harness:
    def __init__(self, tmp_path, overrides=None):
        self.gate = CommandGate()
        self.peer = Node('low_speed_test_peer')
        self.converter = Node('ackermann_to_vesc')
        self.converter.declare_parameter('speed_to_erpm_gain', -4614.0)
        self.converter.declare_parameter('speed_to_erpm_offset', 0.0)
        self.motor_pub = self.converter.create_publisher(Float64, '/commands/motor/speed', 1)
        self.servo_pub = self.converter.create_publisher(Float64, '/commands/servo/position', 1)
        self.driver = Node('vesc_driver')  # fake ROS peer only, no serial interface
        self.driver.declare_parameter('speed_only', True)
        self.driver.declare_parameter('command_timeout', 0.2)
        self.core = self.driver.create_publisher(VescStateStamped, '/sensors/core', 10)
        self.joy = self.peer.create_publisher(Joy, '/joy', 10)
        self.scan = self.peer.create_publisher(LaserScan, '/scan', 10)
        values = dict(profile=str(PROFILE), output_root=str(tmp_path), speeds=[.1], repeats=1,
                      observe_s=.3, rest_s=.10, rest_timeout_s=1.0)
        values.update(overrides or {})
        self.node = LowSpeedNode(parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
        self.output, self.requested = [], []
        self.peer.create_subscription(AckermannDriveStamped, '/ackermann_cmd', self.output.append, 10)
        self.peer.create_subscription(AckermannDriveStamped, '/drive', self.requested.append, 10)
        self.executor = SingleThreadedExecutor()
        for n in (self.gate, self.peer, self.converter, self.driver, self.node):
            self.executor.add_node(n)
        self.send_core = self.send_scan = self.authorized = True
        self.fault, self.current, self.temp, self.speed_override = 0, 0., 25., None
        self.ray = 3.0
        self.peer.create_timer(.02, self.sensors)

    def sensors(self):
        stamp = self.peer.get_clock().now().to_msg()
        j = Joy()
        j.header.stamp, j.axes, j.buttons = stamp, [0.0]*4, [0]*8
        j.buttons[5] = int(self.authorized)
        self.joy.publish(j)
        if self.send_scan:
            s = LaserScan()
            s.header.stamp, s.header.frame_id = stamp, 'laser'
            s.angle_min, s.angle_max, s.angle_increment = -.3, .3, .1
            s.range_min, s.range_max, s.ranges = .05, 10., [self.ray]*7
            self.scan.publish(s)
        if self.send_core:
            c = VescStateStamped()
            c.header.stamp = stamp
            c.state.speed = -4614.*(self.output[-1].drive.speed if self.output else 0.)
            if self.speed_override is not None:
                c.state.speed = -4614.*self.speed_override
            c.state.voltage_input, c.state.temp_fet, c.state.temp_motor = 12., self.temp, self.temp
            c.state.current_motor, c.state.fault_code = self.current, self.fault
            self.core.publish(c)

    def spin(self, duration):
        end = time.monotonic()+duration
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=.005)

    def until(self, condition, timeout=3.):
        end = time.monotonic()+timeout
        while not condition() and time.monotonic() < end:
            self.spin(.01)
        assert condition(), (self.node.experiment.state, self.node.experiment.reason,
                             self.node.graph_error, self.node.invalid)

    def start(self):
        self.until(lambda: self.node.health_error(time.monotonic()) is None)
        ok, message = self.node.request_start()
        assert ok, message

    def close(self):
        self.node.close()
        self.executor.shutdown()
        for n in (self.node, self.gate, self.peer, self.converter, self.driver):
            n.destroy_node()


@pytest.fixture
def harness(tmp_path, monkeypatch, request):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init(domain_id=75)
    h = None
    try:
        h = Harness(tmp_path, getattr(request, 'param', None))
        yield h
    finally:
        if h is not None:
            h.close()
        rclpy.try_shutdown()


def test_complete_trial_observer_grade_and_no_automatic_next_motion(harness):
    h = harness
    h.start()
    h.until(lambda: h.node.experiment.state == 'feedback')
    assert any(m.drive.speed == pytest.approx(.1) for m in h.output)
    assert h.output[-1].drive.speed == 0
    assert h.node.experiment.results[0]['grade'] is None
    h.node.line('no_movement wheels spun on surface')
    assert h.node.experiment.state == 'done'
    assert h.node.experiment.summary()['lowest_all_successful_tested_command_mps'] is None
    h.spin(.1)
    assert all(m.drive.speed == 0 for m in h.requested[-4:])
    assert (h.node.output/'summary.json').exists()


@pytest.mark.parametrize('failure', ['core', 'scan', 'deadman', 'obstacle', 'invalid', 'competing',
                                    'fault', 'current', 'temperature', 'overspeed', 'nonfinite', 'gate_clamp'])
def test_required_input_loss_or_conflict_latches_stop(harness, failure):
    h = harness
    h.start()
    h.until(lambda: h.node.experiment.state == 'running')
    other = None
    if failure == 'core': h.send_core = False
    elif failure == 'scan': h.send_scan = False
    elif failure == 'deadman': h.authorized = False
    elif failure == 'obstacle': h.ray = .4
    elif failure == 'invalid': h.ray = float('nan')
    elif failure == 'competing':
        other = h.peer.create_publisher(AckermannDriveStamped, '/drive', 1)
    elif failure == 'fault': h.fault = 4
    elif failure == 'current': h.current = 20.
    elif failure == 'temperature': h.temp = 70.
    elif failure == 'overspeed': h.speed_override = .4
    elif failure == 'nonfinite': h.speed_override = float('nan')
    elif failure == 'gate_clamp': h.gate.logic.speed_limit = .05
    h.until(lambda: h.node.experiment.state in ('aborting', 'aborted'))
    h.spin(.1)
    assert h.node.experiment.command == 0 and h.output[-1].drive.speed == 0
    if other:
        h.peer.destroy_publisher(other)
    h.send_core = h.send_scan = h.authorized = True
    h.ray = 3.
    h.fault, h.current, h.temp, h.speed_override = 0, 0., 25., None
    h.until(lambda: h.node.experiment.state == 'aborted')
    assert not h.node.request_start()[0]


def test_applied_converter_mismatch_refuses_motion(harness):
    h = harness
    h.converter.set_parameters([Parameter('speed_to_erpm_gain', value=-4000.)])
    h.start()
    h.until(lambda: not h.node.pending_start)
    assert h.node.experiment.state == 'ready'
    h.spin(.1)
    assert not any(m.drive.speed for m in h.requested)


@pytest.mark.parametrize('kind', ['duplicate', 'regressed', 'future'])
def test_bad_source_stamp_aborts_even_if_next_sample_is_good(harness, kind):
    h = harness
    h.start()
    h.until(lambda: h.node.experiment.state == 'running')
    stamp = h.node.stamps['core']
    stamp += {'duplicate': 0, 'regressed': -1_000_000, 'future': 10_000_000_000}[kind]
    msg = VescStateStamped()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    h.node.core_cb(msg)
    assert h.node.experiment.state == 'aborting'
    h.spin(.06)
    assert h.node.experiment.command == 0
    assert h.output[-1].drive.speed == 0


@pytest.mark.parametrize('harness', [dict(mode='smooth', speeds=[.1], start_speed=.2,
                                        settle_s=.1, hold_s=.2)], indirect=True)
def test_ros_sweep_keeps_motion_between_holds_then_collects_feedback(harness):
    h = harness
    h.start()
    h.until(lambda: h.node.experiment.state == 'feedback')
    speeds = [m.drive.speed for m in h.output]
    first = next(i for i, v in enumerate(speeds) if v == pytest.approx(.2))
    last = max(i for i, v in enumerate(speeds) if v == pytest.approx(.1))
    assert all(v > .09 for v in speeds[first:last+1])
    assert speeds[-1] == 0 and len(h.node.experiment.pending) == 2
    h.node.line('smooth baseline visibly continuous')
    h.node.line('intermittent repeated stops seen by observer')
    assert h.node.experiment.state == 'done'
    assert h.node.experiment.summary()['smooth_transitions'][0]['first_loss']['grade'] == 'intermittent'

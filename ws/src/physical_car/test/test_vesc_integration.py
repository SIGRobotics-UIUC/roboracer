"""Real VESC nodes against a newly allocated PTY, never a hardware serial device.

All ROS traffic stays on localhost domain 74. No joystick or LiDAR drivers run.
"""
import binascii
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import threading
import time

import pytest
import yaml
import rclpy
from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Joy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from physical_car.command_gate import CommandGate

PROFILE = Path(__file__).resolve().parents[1]/'config/reference.yaml'


class FakeVesc:
    """Minimal deterministic serial peer: firmware handshake, ERPM and telemetry."""
    def __init__(self):
        self.master, self.slave = os.openpty()
        self.port = os.ttyname(self.slave)
        assert self.port.startswith('/dev/pts/')  # refuse any physical serial path
        self.rpm = 0
        self.commands = []
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def reply(self, payload):
        crc = binascii.crc_hqx(payload, 0)
        os.write(self.master, bytes([2, len(payload)]) + payload + struct.pack('>H', crc) + b'\x03')

    def run(self):
        buffer = bytearray()
        while self.running:
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            buffer.extend(os.read(self.master, 4096))
            while len(buffer) >= 2:
                if buffer[0] != 2:
                    del buffer[0]
                    continue
                size = buffer[1]
                if len(buffer) < size+5:
                    break
                frame = bytes(buffer[:size+5])
                del buffer[:size+5]
                payload = frame[2:2+size]
                if binascii.crc_hqx(payload, 0) != int.from_bytes(frame[-3:-1], 'big'):
                    continue
                command = payload[0]
                if command == 0:  # COMM_FW_VERSION; bounded, null-terminated fake hardware name
                    self.reply(bytes([0, 6, 0])+b'TEST\0'+bytes(16))
                elif command == 4:  # COMM_GET_VALUES, complete layout used by this snapshot
                    state = bytearray(73)
                    state[0] = 4
                    state[23:27] = struct.pack('>i', self.rpm)
                    self.reply(bytes(state))
                elif command == 8:  # COMM_SET_RPM
                    self.rpm = struct.unpack('>i', payload[1:5])[0]
                    self.commands.append((time.monotonic(), self.rpm))

    def close(self):
        self.running = False
        self.thread.join(timeout=2)
        os.close(self.master)
        os.close(self.slave)


class Harness:
    def __init__(self, tmp_path):
        self.fake = FakeVesc()
        self.tmp_path = tmp_path
        # ROS node-specific YAML wins over wildcard command-line -p values: replace
        # the actual node-specific port before the process can be created.
        config = yaml.safe_load(PROFILE.read_text())
        config['vesc_driver']['ros__parameters']['port'] = self.fake.port
        self.profile = tmp_path/'fake-only.yaml'
        self.profile.write_text(yaml.safe_dump(config))
        self.processes = []
        self.logs = []
        rclpy.init(domain_id=74)
        self.peer = Node('vesc_test_peer')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.peer)
        self.gate = None
        self.driver = self.start('vesc_driver', 'vesc_driver_node', 'vesc_driver')

    def start(self, package, executable, name, extra=()):
        path = Path(get_package_prefix(package))/'lib'/package/executable
        log = (self.tmp_path/(name+'.log')).open('w')
        self.logs.append(log)
        process = subprocess.Popen([str(path), '--ros-args', '-r', '__node:='+name,
                                    '--params-file', str(self.profile), *extra], stdout=log, stderr=subprocess.STDOUT,
                                   env=dict(os.environ, ROS_DOMAIN_ID='74', ROS_LOCALHOST_ONLY='1'))
        self.processes.append(process)
        return process

    def spin(self, seconds, callback=None):
        end = time.monotonic()+seconds
        next_send = 0.0
        while time.monotonic() < end:
            if callback is not None and time.monotonic() >= next_send:
                callback()
                next_send = time.monotonic()+0.025
            self.executor.spin_once(timeout_sec=0.005)

    def close(self):
        # Keep the fake firmware alive during driver teardown (the snapshot wakes its reader).
        for process in reversed(self.processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        self.executor.shutdown()
        if self.gate:
            self.gate.destroy_node()
        self.peer.destroy_node()
        rclpy.try_shutdown()
        self.fake.close()
        for log in self.logs:
            log.close()


@pytest.fixture
def harness(tmp_path, monkeypatch):
    # Never reuse an outer live domain, including for this in-process gate.
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    for package in ('vesc_driver', 'vesc_ackermann'):
        try:
            get_package_prefix(package)
        except PackageNotFoundError:
            pytest.skip(f'{package} not built/sourced')
    h = Harness(tmp_path)
    try:
        h.spin(0.6)
        assert h.driver.poll() is None, (tmp_path/'vesc_driver.log').read_text()
        yield h
    finally:
        h.close()


def test_gate_converter_driver_odometry_and_converter_loss(harness):
    h = harness
    assert len(h.fake.commands) >= 3
    assert all(rpm == 0 for _, rpm in h.fake.commands)  # driver startup stops before converter
    subscriptions = dict(h.peer.get_subscriber_names_and_types_by_node('vesc_driver', '/'))
    for auxiliary in ('duty_cycle', 'current', 'brake', 'position'):
        assert '/commands/motor/'+auxiliary not in subscriptions
    h.gate = CommandGate()
    h.executor.add_node(h.gate)
    converter = h.start('vesc_ackermann', 'ackermann_to_vesc_node', 'ackermann_to_vesc')
    h.start('vesc_ackermann', 'vesc_to_odom_node', 'vesc_to_odom')
    odometry, transforms = [], []
    h.peer.create_subscription(Odometry, '/odom', odometry.append, 10)
    h.peer.create_subscription(TFMessage, '/tf', lambda m: transforms.extend(m.transforms), 10)
    joystick = h.peer.create_publisher(Joy, '/joy', 10)
    autonomous = h.peer.create_publisher(AckermannDriveStamped, '/drive', 10)
    def send(button=5, stale=False, joy=True):
        if joy:
            msg = Joy()
            msg.header.stamp = h.peer.get_clock().now().to_msg()
            msg.axes, msg.buttons = [0.0, 0.1, 0.0, 0.1], [0]*8
            msg.buttons[button] = 1
            joystick.publish(msg)
        msg = AckermannDriveStamped()
        msg.header.stamp = h.peer.get_clock().now().to_msg()
        if stale:
            msg.header.stamp.sec -= 2
        msg.drive.speed, msg.drive.steering_angle = 0.4, 0.1
        autonomous.publish(msg)
    h.spin(0.6)
    h.spin(0.4, send)
    assert h.fake.commands[-1][1] == int(-4614*0.4)
    assert odometry and transforms, 'odom='+str(len(odometry))+' tf='+str(len(transforms))
    assert odometry[-1].header.frame_id == 'odom' and odometry[-1].child_frame_id == 'base_link'
    stamps = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in odometry}
    assert any((t.header.stamp.sec, t.header.stamp.nanosec) in stamps for t in transforms
               if t.header.frame_id == 'odom' and t.child_frame_id == 'base_link')
    h.spin(0.15, lambda: send(button=4))
    assert h.fake.commands[-1][1] == int(-4614*-0.5)  # manual reverse overrides autonomy
    h.spin(0.1, lambda: send(button=0))
    assert h.fake.commands[-1][1] == 0
    h.spin(0.1, lambda: send(stale=True))
    assert h.fake.commands[-1][1] == 0
    h.spin(0.15, send)
    h.spin(0.35, lambda: send(joy=False))
    assert all(rpm == 0 for _, rpm in h.fake.commands[-3:])
    h.spin(0.15, send)
    assert h.fake.commands[-1][1] != 0
    converter.send_signal(signal.SIGINT)
    converter.wait(timeout=5)
    h.spin(0.4, send)  # authorization remains fresh but the converter no longer supplies raw commands
    assert all(rpm == 0 for _, rpm in h.fake.commands[-5:])


def test_driver_invalid_commands_and_either_input_loss(harness):
    h = harness
    speed = h.peer.create_publisher(Float64, '/commands/motor/speed', 10)
    servo = h.peer.create_publisher(Float64, '/commands/servo/position', 10)
    def send(value=1000.0, angle=0.5854):
        speed.publish(Float64(data=value))
        servo.publish(Float64(data=angle))
    h.spin(0.3, send)
    assert h.fake.commands[-1][1] == 1000
    h.spin(0.1, lambda: send(float('nan')))
    assert h.fake.commands[-1][1] == 0
    h.spin(0.3, send)
    h.spin(0.3, lambda: speed.publish(Float64(data=1000.0)))
    assert all(rpm == 0 for _, rpm in h.fake.commands[-3:])
    h.spin(0.3, send)
    h.spin(0.3, lambda: servo.publish(Float64(data=0.5854)))
    assert all(rpm == 0 for _, rpm in h.fake.commands[-3:])
    h.spin(0.2, lambda: send(angle=float('inf')))
    assert h.fake.commands[-1][1] == 0


def test_driver_shutdown_stop_burst(harness):
    h = harness
    speed = h.peer.create_publisher(Float64, '/commands/motor/speed', 10)
    servo = h.peer.create_publisher(Float64, '/commands/servo/position', 10)
    def send():
        speed.publish(Float64(data=1000.0))
        servo.publish(Float64(data=0.5854))
    h.spin(0.3, send)
    assert h.fake.commands[-1][1] == 1000
    count = len(h.fake.commands)
    h.driver.send_signal(signal.SIGINT)
    assert h.driver.wait(timeout=5) == 0
    h.spin(0.05)
    after = h.fake.commands[count:]
    assert len(after) >= 3 and all(rpm == 0 for _, rpm in after[-3:])

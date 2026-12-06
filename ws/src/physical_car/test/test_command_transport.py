"""Real DDS command-gate checks, localhost domain 68; no hardware drivers started."""
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Joy
from ackermann_msgs.msg import AckermannDriveStamped
from physical_car.command_gate import CommandGate


def test_transport_release_stale_sender_and_repeated_stops():
    rclpy.init(domain_id=68)
    gate, peer = CommandGate(), Node('physical_test_peer')
    executor = SingleThreadedExecutor()
    executor.add_node(gate)
    executor.add_node(peer)
    received = []
    peer.create_subscription(AckermannDriveStamped, '/ackermann_cmd', received.append, 10)
    joy = peer.create_publisher(Joy, '/joy', 10)
    drive = peer.create_publisher(AckermannDriveStamped, '/drive', 10)
    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
    def send(button=None, age=0):
        j = Joy()
        j.header.stamp = peer.get_clock().now().to_msg()
        j.axes, j.buttons = [0.0]*4, [0]*8
        if button is not None:
            j.buttons[button] = 1
        joy.publish(j)
        d = AckermannDriveStamped()
        d.header.stamp = peer.get_clock().now().to_msg()
        d.header.stamp.sec -= age
        d.drive.speed = 0.4
        drive.publish(d)
    try:
        spin(0.4)
        assert received and all(m.drive.speed == 0 for m in received)
        for _ in range(3):
            send(5)
            spin(0.03)
        assert any(m.drive.speed > 0 for m in received)
        send(None)
        spin(0.05)
        assert received[-1].drive.speed == 0
        send(5, age=2)
        spin(0.05)
        assert received[-1].drive.speed == 0
        send(5)
        spin(0.05)
        assert received[-1].drive.speed > 0
        spin(0.3)
        assert all(m.drive.speed == 0 for m in received[-4:])
        gate.logic.stop()
        gate.tick()
        spin(0.03)
        assert received[-1].drive.speed == 0
    finally:
        executor.shutdown()
        peer.destroy_node()
        gate.destroy_node()
        rclpy.try_shutdown()


def test_process_shutdown_repeats_zero_commands():
    import os
    import signal
    import subprocess
    import sys
    rclpy.init(domain_id=68)
    peer = Node('shutdown_test_peer')
    received = []
    peer.create_subscription(AckermannDriveStamped, '/ackermann_cmd', received.append, 20)
    joy = peer.create_publisher(Joy, '/joy', 10)
    env = dict(os.environ, ROS_DOMAIN_ID='68', ROS_LOCALHOST_ONLY='1')
    process = subprocess.Popen([sys.executable, '-c', 'from physical_car.command_gate import main; main()'], env=env)
    def spin(seconds, send=False):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if send:
                j = Joy()
                j.header.stamp = peer.get_clock().now().to_msg()
                j.axes, j.buttons = [0.0, -0.04, 0.0, 0.0], [0, 0, 0, 0, 1, 0]
                joy.publish(j)
            rclpy.spin_once(peer, timeout_sec=0.01)
    try:
        spin(1.0, True)
        assert any(m.drive.speed > 0 for m in received)
        received.clear()
        process.send_signal(signal.SIGINT)
        spin(0.5)
        assert process.wait(timeout=3) == 0
        assert sum(m.drive.speed == 0 for m in received) >= 5
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
        peer.destroy_node()
        rclpy.try_shutdown()

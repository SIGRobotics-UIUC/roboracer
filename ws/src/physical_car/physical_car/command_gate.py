"""Sole /ackermann_cmd owner: joystick deadman plus post-arbitration 50 Hz watchdog."""
import math
import time
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from ackermann_msgs.msg import AckermannDriveStamped
from physical_car.authorization import Authorization


class CommandGate(Node):
    def __init__(self):
        super().__init__('physical_command_gate')
        p = self.declare_parameter
        self.logic = Authorization(p('speed_limit', 0.5).value,
                                   p('max_steering_angle', 0.21).value,
                                   p('joy_timeout', 0.2).value,
                                   p('command_timeout', 0.2).value)
        self.pub = self.create_publisher(AckermannDriveStamped, '/ackermann_cmd', 1)
        self.create_subscription(Joy, '/joy', self.joy_cb, qos_profile_sensor_data)
        self.create_subscription(AckermannDriveStamped, '/drive', self.drive_cb, 1)
        self.create_timer(0.02, self.tick)

    def joy_cb(self, msg):
        age = self.get_clock().now().nanoseconds * 1e-9 - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9
        if 0 <= age < self.logic.joy_timeout:
            self.logic.joystick(msg.axes, msg.buttons, time.monotonic() - age)
        else:
            self.logic.joy = None
        self.tick()

    def drive_cb(self, msg):
        age = (self.get_clock().now().nanoseconds * 1e-9 -
               msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9)
        d = msg.drive
        valid = (0 <= age < self.logic.command_timeout and all(math.isfinite(v) for v in
                 (d.speed, d.steering_angle, d.acceleration, d.jerk, d.steering_angle_velocity)))
        self.logic.autonomous(d.speed, d.steering_angle, time.monotonic() - age, valid)

    def tick(self):
        # Reject incompatible benchmark stacks and parallel actuator publishers.
        conflict = (self.count_publishers('/ackermann_cmd') != 1 or
                    self.count_publishers('/drive') > 1 or
                    self.count_publishers('/localized_pose') > 1 or
                    self.count_publishers('/odom') > 1 or
                    self.count_publishers('/scan') > 1 or
                    any('benchmark' in n for n in self.get_node_names()) or
                    self.count_publishers('/commands/motor/speed') > 1 or
                    self.count_publishers('/commands/servo/position') > 1)
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        if not conflict:
            msg.drive.speed, msg.drive.steering_angle = self.logic.output(time.monotonic())
        self.pub.publish(msg)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    node = CommandGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.logic.stop()
        if rclpy.ok():
            for _ in range(10):
                node.tick()
                time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()

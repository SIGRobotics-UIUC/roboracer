"""Hardware-only Cartographer gate. No reset, world-origin or ground-truth inputs."""
import math
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import MarkerArray
from perception.localization_gate import LocalizationGate
from perception.map_origin import pose2d
from physical_car.validation import valid_pose


class HardwareLocalization(LocalizationGate):
    def __init__(self):
        Node.__init__(self, 'physical_localization_gate')
        self.config_dir = os.path.join(get_package_share_directory('physical_car'), 'config')
        self.config_basename = 'localization.lua'
        self.timeout = 5.0
        self.strict_deletion = True
        self.frozen = self.tid = self.min_count = None
        self.localized = self.rose = False
        self.pending = None
        self.failed = False
        self.generation = 0
        self.accept_constraints = False
        self.odom = self.scan = None
        self.still_since = None
        self.pub = self.create_publisher(PoseStamped, '/localized_pose', 1)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initialpose_cb, 1)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 1)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/tracked_pose', self.pose_cb, 1)
        self.create_subscription(MarkerArray, '/constraint_list', self.constraints_cb, 1)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def initialpose_cb(self, msg):
        self.generation += 1
        self.accept_constraints = False
        # Any request closes the gate, even a malformed one.
        self.localized = False
        self.pending = None
        if (not valid_pose(msg, self.now()) or
                not all(math.isfinite(v) for v in msg.pose.covariance) or
                not all(math.isfinite(v) and v >= 0 for v in
                        (msg.pose.covariance[i] for i in (0, 7, 35)))):
            self.get_logger().error('initialpose rejected: fresh finite planar map pose required')
            return
        self.pending = pose2d(msg.pose.pose)

    def odom_cb(self, msg):
        v = msg.twist.twist
        speed = math.hypot(v.linear.x, v.linear.y)
        valid = (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link' and
                math.isfinite(speed) and math.isfinite(v.angular.z) and
                math.isfinite(v.linear.x) and math.isfinite(v.linear.y))
        good = valid and speed < 0.05 and abs(v.angular.z) < 0.05
        if self.odom is None or time.monotonic() - self.odom[0] > 0.3:
            self.still_since = None
        self.odom = ((time.monotonic(), msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
                     if valid else None)
        if not good:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = time.monotonic()

    def scan_cb(self, msg):
        self.scan = None
        if (msg.header.frame_id == 'laser' and
                sum(math.isfinite(v) and msg.range_min <= v <= msg.range_max for v in msg.ranges) >= 6):
            self.scan = (time.monotonic(), msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def sensors_fresh(self):
        return all(v is not None and 0 <= time.monotonic()-v[0] < 0.3 and
                   0 <= self.now()-v[1] < 0.3 for v in (self.odom, self.scan))

    def pose_cb(self, msg):
        if (self.localized and not self.failed and self.pending is None and
                self.sensors_fresh() and valid_pose(msg, self.now(), 0.2) and
                msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 <= self.odom[1] + 0.06):
            self.pub.publish(msg)

    def constraints_cb(self, msg):
        if self.accept_constraints and not self.failed:
            super().constraints_cb(msg)

    def reinitialize(self):
        if (self.failed or self.pending is None or not self.sensors_fresh() or
                self.still_since is None or time.monotonic()-self.still_since < 0.5):
            return
        requested = self.pending
        generation = self.generation
        # Keep pending set throughout blocking services: no constraint callback can open the gate.
        try:
            states = self.states()
            from cartographer_ros_msgs.msg import TrajectoryStates
            if any(s == TrajectoryStates.ACTIVE and i != self.tid for i, s in states.items()):
                raise RuntimeError('unexpected active trajectory; stop competing localizers')
            self.start(requested)
            if self.generation == generation:
                self.pending = None
                self.accept_constraints = True
        except Exception as exc:
            # A timed-out start may have succeeded remotely. Never blindly start another trajectory.
            self.failed = True
            self.localized = False
            self.get_logger().error(f'{exc}; gate latched closed. Stop/restart localization launch.')


def main():
    rclpy.init()
    node = HardwareLocalization()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            node.reinitialize()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

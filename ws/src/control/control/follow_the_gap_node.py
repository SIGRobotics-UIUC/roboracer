#!/usr/bin/env python3

# From Roboracer Lab 4: https://github.com/f1tenth/f1tenth_lab4_template/tree/68bda6b1346b741e3d10da68736ae47dbe7c6743

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
import time

from control.command_filter import CommandFilter
from control.deadman import Deadman
from control.lidar_processing import LidarProcessor
from copy import deepcopy
import numpy as np
from sensor_msgs.msg import Joy, LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive

class ReactiveFollowGap(Node):
    """ 
    Follow the gap
    """
    def __init__(self, parameter_overrides=None):
        super().__init__('reactive_node', parameter_overrides=parameter_overrides)
        # Topics & Subs, Pubs
        lidarscan_topic = '/scan'
        drive_topic = '/drive'

        params = self.declare_parameters(
            namespace='',
            parameters=[
                ('max_range', 5.0, ParameterDescriptor()),            # cap for lidar reading
                ('disparity_threshold', 2.0, ParameterDescriptor()),  # diff necessary for disparity
                ('alpha', 0.7, ParameterDescriptor()),                # exp moving average: weight of new data
                ('speed', 1., ParameterDescriptor()),                 # speed to drive at
                ('car_width', 0.27, ParameterDescriptor()),           # car width for collision bubble
            ],
        )

        self.MAX_RANGE, self.DISPARITY_THRESHOLD, self.ALPHA, self.SPEED, self.CAR_WIDTH = (
            p.get_parameter_value().double_value for p in params
        )
        # Steering lock (rad); default mirrors config/vehicle.yaml, which follow_the_gap.launch.py loads
        self.MAX_STEERING_ANGLE = self.declare_parameter('max_steering_angle', 0.524).value
        # Gaps are searched only within +-fov (rad) of straight ahead, not beside or behind the car
        self.FOV = self.declare_parameter('fov', np.pi / 2).value
        # The closest-point bubble is bubble_scale x the car's half width; wide (5) to keep the car off the walls
        self.BUBBLE_SCALE = float(self.declare_parameter('bubble_scale', 5.0).value)
        # Returns closer than this (m) are invalid, like those below range_min: they are the car itself (the Wi-Fi
        # antennas on ours read 0.07 m, above the driver's range_min), and a wall that close has been hit
        self.MIN_VALID_RANGE = float(self.declare_parameter('min_valid_range', 0.10).value)
        if not (np.isfinite(self.MIN_VALID_RANGE) and self.MIN_VALID_RANGE >= 0.0):
            self.get_logger().fatal(f'min_valid_range must be finite and >= 0, got {self.MIN_VALID_RANGE}')
            raise ValueError(f'min_valid_range {self.MIN_VALID_RANGE}')
        # Deadman: on the car /drive goes straight to the motors (the ackermann_mux has no lock), so the node drives
        # only while this /joy button is held (5: RB on a Logitech F710). Only the sim and the lap sim turn it off.
        self.REQUIRE_DEADMAN = bool(self.declare_parameter('require_deadman', True).value)
        try:
            self.deadman = Deadman(self.declare_parameter('deadman_button', 5).value)
        except ValueError as e:
            self.get_logger().fatal(str(e))
            raise
        # One noisy scan must not stop the car or swing its steering: the stop is debounced over
        # blocked_scans_to_stop scans (slowing meanwhile), and speed and steering are rate-limited per scan
        try:
            self.command_filter = CommandFilter(
                blocked_scans_to_stop=self.declare_parameter('blocked_scans_to_stop', 4).value,
                speed_step=float(self.declare_parameter('speed_step', 0.05).value),
                steering_alpha=float(self.declare_parameter('steering_alpha', 1.0).value),
                max_steering_step=float(self.declare_parameter('max_steering_step', 0.3).value),
            )
        except ValueError as e:
            self.get_logger().fatal(str(e))
            raise
        self.BLOCKED_SCANS_TO_STOP = self.command_filter.blocked_scans_to_stop
        self.MAX_STEERING_STEP = self.command_filter.max_steering_step

        self.lidar_processor = LidarProcessor(
            max_range=self.MAX_RANGE,
            disparity_threshold=self.DISPARITY_THRESHOLD,
            alpha=self.ALPHA,
            car_width=self.CAR_WIDTH,
            bubble_scale=self.BUBBLE_SCALE,
            min_valid_range=self.MIN_VALID_RANGE,
        )

        # Subscribe to LIDAR
        self.lidar_sub = self.create_subscription(LaserScan, lidarscan_topic, self.lidar_callback, 10)

        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)

        # Publish to drive
        self.drive_pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)

    def joy_callback(self, msg: Joy):
        self.deadman.update(msg.buttons)

    def gated_speed(self, speed):
        """speed while the deadman is held (or not required), else 0. The steering is published either way."""
        if not self.REQUIRE_DEADMAN:
            return speed
        why = self.deadman.why_not_held()
        if why is None:
            return speed
        self.get_logger().info(f"Deadman not held ({why}): speed 0", throttle_duration_sec=2.0)
        return 0.0

    def preprocess_lidar(self, ranges, range_min=0.0, range_max=np.inf):
        return self.lidar_processor.preprocess_lidar(ranges, range_min, range_max)

    def remove_obstacles(self, ranges, data: LaserScan, closest_idx: int, bubble_scale=None):
        self.lidar_processor.remove_obstacles(ranges, data, closest_idx, bubble_scale)

    def publish_drive(self, speed, steering_angle):
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = 'base_link'
        drive_msg.drive.speed = float(speed)
        drive_msg.drive.steering_angle = float(steering_angle)
        self.drive_pub.publish(drive_msg)

    def stop(self):
        """Send zero speed and steering a few times, so the car is left stopped when the node exits."""
        for _ in range(3):
            self.publish_drive(0.0, 0.0)
            time.sleep(0.05)

    def find_max_gap(self, free_space_ranges) -> tuple[int, int]:
        """ Return the start index & end index of the max gap in free_space_ranges
        """

        max_gap = 0
        i = np.argmax(free_space_ranges != 0)
        j = i + 1
        max_i, max_j = i, j

        while j <= len(free_space_ranges):
            if j < len(free_space_ranges) and free_space_ranges[j] != 0:
                j += 1
            else:
                gap = j - i
                if gap > max_gap:
                    max_gap = gap
                    max_i, max_j = i, j - 1
                try:
                    i = j + np.argmax(free_space_ranges[j:] != 0)
                except ValueError:
                    i = j
                j = i + 1

        return int(max_i), int(max_j)
    
    def find_best_point(self, start_i, end_i, ranges):
        """Start_i & end_i are start and end indicies of max-gap range, respectively
        Return index of best point in ranges
	    Naive: Choose the furthest point within ranges and go there
        """
        # choose center of gap
        # best_idx = (start_i + end_i) / 2

        # choose farthest distance within gap: the middle of the run of farthest beams, since
        # ranges are capped at max_range and argmax alone returns the run's first (rightmost) beam
        gap = ranges[start_i:end_i + 1]
        far = np.flatnonzero(gap == gap.max())
        run_end = far[0]
        while run_end + 1 < len(gap) and gap[run_end + 1] == gap[far[0]]:
            run_end += 1
        best_idx = start_i + (far[0] + run_end) // 2

        # TODO: idea - try to stay in midpoint

        return best_idx

    def lidar_callback(self, data: LaserScan):
        """ Process each LiDAR scan as per the Follow Gap algorithm & publish an AckermannDriveStamped Message
        """
        ranges = self.preprocess_lidar(data.ranges, data.range_min, data.range_max)
        if len(ranges) == 0:
            self.get_logger().warning("No ranges found from lidar scan")
            return
        angles = data.angle_min + np.arange(len(ranges)) * data.angle_increment
        outside_fov = np.abs(angles) > self.FOV
        max_speed = self.gated_speed(self.SPEED)

        if not np.any(ranges[~outside_fov]):   # no valid return ahead at all: blind, stop on this scan
            self.get_logger().warning("No valid LiDAR return ahead, stopping", throttle_duration_sec=1.0)
            self.publish_drive(*self.command_filter.update(None, 0.0))
            return

        proc_ranges = self.lidar_processor.remove_closest(ranges.copy(), data)
        proc_ranges[outside_fov] = 0.

        if not np.any(proc_ranges):   # the bubble blocks every direction ahead: slow down, stop if it lasts
            speed, steering = self.command_filter.update(None, max_speed)
            self.get_logger().warning(
                f"No free gap ahead for {self.command_filter.blocked} scan(s): "
                + ("stopping" if speed == 0.0 else f"slowing to {speed:.2f} m/s"), throttle_duration_sec=1.0)
            self.publish_drive(speed, steering)
            return

        # Find max length gap 
        max_start, max_end = self.find_max_gap(proc_ranges)

        # Find the best point in the gap 
        best_idx = self.find_best_point(max_start, max_end, proc_ranges)
        
        target = float(np.clip(self.get_angle(data, best_idx), -self.MAX_STEERING_ANGLE, self.MAX_STEERING_ANGLE))
        speed, steering = self.command_filter.update(target, max_speed)
        self.publish_drive(speed, steering)

        self.get_logger().debug(f"Steering angle: {np.degrees(steering):.2f} (target {np.degrees(target):.2f})")

    @staticmethod
    def get_angle(data: LaserScan, idx):
        return data.angle_min + idx * data.angle_increment

def main(args=None):
    # Handle Ctrl+C ourselves, as disparity_gap_node does: rclpy's default handler shuts ROS down first,
    # so the node could not publish a stop and the car would keep its last command until a timeout
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    reactive_node = ReactiveFollowGap()
    deadman = (f"while /joy button {reactive_node.deadman.button} is held" if reactive_node.REQUIRE_DEADMAN
               else "without a deadman (require_deadman false)")
    reactive_node.get_logger().info(
        f"Following the gap at {reactive_node.SPEED:.1f} m/s {deadman}, "
        f"ignoring returns closer than {reactive_node.MIN_VALID_RANGE:.2f} m")
    try:
        rclpy.spin(reactive_node)
    except KeyboardInterrupt:
        pass
    reactive_node.stop()       # always leave the car stopped
    reactive_node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
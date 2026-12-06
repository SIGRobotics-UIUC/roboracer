import os
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
import yaml
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy, LaserScan

from control.deadman import Deadman
from control.follow_the_gap_node import ReactiveFollowGap

HERE = os.path.dirname(os.path.abspath(__file__))
VEHICLE = os.path.join(HERE, '..', 'config', 'vehicle.yaml')


@pytest.fixture
def make_node():
    rclpy.init()
    nodes = []

    def create(**parameters):
        node = ReactiveFollowGap(
            parameter_overrides=[
                Parameter(name, value=value)
                for name, value in parameters.items()
            ]
        )
        nodes.append(node)
        return node

    try:
        yield create
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


def test_preprocess_caps_ranges(make_node):
    node = make_node(max_range=5.0)
    ranges = np.array([0.5, 2.0, 8.0], dtype=np.float32)

    result = node.preprocess_lidar(ranges)

    np.testing.assert_allclose(result, [0.5, 2.0, 5.0])

def test_params(make_node):
    node = make_node(max_range=5.0, alpha=0.2, speed=2.0, car_width=1.)
    assert node.MAX_RANGE == 5.0
    assert node.ALPHA == 0.2
    assert node.SPEED == 2.0
    assert node.CAR_WIDTH == 1.

def test_preprocess_smooths_previous_scan(make_node):
    node = make_node(alpha=0.6)
    node.preprocess_lidar(np.array([1.0], dtype=np.float32))

    result = node.preprocess_lidar(
        np.array([3.0], dtype=np.float32)
    )

    np.testing.assert_allclose(result, [2.2])

def test_max_gap(make_node):
    node = make_node()

    tests = [
        np.array([1., 2., 3., 0, 0, 0, 1., 2., 3., 4]),
        np.array([0, 0, 0, 1., 2., 3., 4]),
        np.array([1., 2., 3., 4, 0, 0, 0]),
        np.array([1., 2., 3., 4]),
    ]

    ans = np.array([
        [6, 9],
        [3, 6],
        [0, 3],
        [0, 3],
    ])

    for i in range(len(tests)):
        ranges = tests[i]
        result = node.find_max_gap(ranges)
        np.testing.assert_allclose(result, ans[i])

def make_scan(ranges):
    scan = LaserScan()
    scan.angle_min = -2.35619
    scan.angle_max = 2.35619
    scan.angle_increment = 0.004363323
    scan.range_min = 0.06
    scan.range_max = 10.0
    scan.ranges = [float(r) for r in ranges]
    return scan


# The command filter off: each scan's command is the gap algorithm's raw decision
NO_FILTERS = dict(speed_step=float('inf'), steering_alpha=1.0, max_steering_step=float('inf'))


def test_callback_clips_steering(make_node):
    node = make_node(require_deadman=False, **NO_FILTERS)
    msgs = []
    node.drive_pub = SimpleNamespace(publish=msgs.append)
    ranges = np.full(1081, 2.5)
    ranges[0] = 2.4      # closest point, far right
    ranges[700:] = 5.0   # only free space is far left (from 40 deg), past the steering lock

    node.lidar_callback(make_scan(ranges))

    proc = node.lidar_processor.process(make_scan(ranges))
    start, end = node.find_max_gap(proc)
    assert node.get_angle(make_scan(ranges), node.find_best_point(start, end, proc)) > 0.524
    assert msgs[0].drive.speed == node.SPEED
    assert msgs[0].drive.steering_angle == pytest.approx(0.524)


def test_best_point_is_middle_of_capped_run(make_node):
    node = make_node()
    ranges = np.array([1., 5., 5., 5., 5., 5., 2.])   # max_range cap: a run of equal farthest beams

    assert node.find_best_point(0, 6, ranges) == 3   # argmax alone gives 1, the run's edge


def test_callback_ignores_gaps_outside_fov(make_node):
    node = make_node()
    msgs = []
    node.drive_pub = SimpleNamespace(publish=msgs.append)
    ranges = np.full(1081, 1.0)
    ranges[1000] = 0.9        # closest point behind on the left
    ranges[:150] = 5.0        # farthest free space: behind on the right, past -90 deg
    ranges[600:680] = 3.0     # nearer free space ahead on the left

    node.lidar_callback(make_scan(ranges))

    assert msgs[0].drive.steering_angle > 0


def test_callback_stops_on_all_nan_scan(make_node):
    node = make_node()
    msgs = []
    node.drive_pub = SimpleNamespace(publish=msgs.append)

    node.lidar_callback(make_scan(np.full(1081, np.nan)))

    assert msgs[0].drive.speed == 0.0
    assert msgs[0].drive.steering_angle == 0.0


def test_max_steering_angle_default_matches_vehicle_yaml(make_node):
    with open(VEHICLE) as f:
        lock = yaml.safe_load(f)['/**']['ros__parameters']['max_steering_angle']
    assert make_node().MAX_STEERING_ANGLE == pytest.approx(lock)


def corridor_scan(half_width=1.0, max_range=10.0):
    """A straight corridor along x, the car in its middle: walls at y = +-half_width."""
    scan = make_scan(np.zeros(1081))
    angles = scan.angle_min + np.arange(1081) * scan.angle_increment
    with np.errstate(divide='ignore'):
        ranges = np.minimum(half_width / np.abs(np.sin(angles)), max_range)
    return scan, ranges


def test_returns_below_range_min_are_ignored(make_node):
    # The car's own chassis at the edges of the scan reads below range_min (and error codes do, too).
    # Taken as the closest point, it made a bubble that blanked the whole scan, and the car stopped.
    node = make_node(require_deadman=False, **NO_FILTERS)
    msgs = []
    node.drive_pub = SimpleNamespace(publish=msgs.append)
    scan, ranges = corridor_scan()
    ranges[:12] = 0.04
    ranges[-12:] = 0.04
    scan.ranges = [float(r) for r in ranges]

    node.lidar_callback(scan)

    assert msgs[-1].drive.speed == node.SPEED
    assert abs(msgs[-1].drive.steering_angle) < 0.1


def car_scan_with_self_returns():
    """The car's real scan with the room clear: the driver's range_min is 0.02 m, and its 8 closest returns,
    0.068-0.074 m at +107.2..+111.2 deg (0.25 deg beams, printed to one decimal), are part of the car itself."""
    scan, ranges = corridor_scan()
    scan.range_min = 0.02
    self_deg = np.linspace(107.25, 111.25, 8)
    self_idx = np.round((np.radians(self_deg) - scan.angle_min) / scan.angle_increment).astype(int)
    ranges[self_idx] = np.linspace(0.068, 0.074, 8)
    scan.ranges = [float(r) for r in ranges]
    return scan


def test_car_self_returns_above_range_min_are_ignored(make_node):
    # The car's Wi-Fi antennas read 7 cm, above the driver's range_min. Taken as the closest point,
    # its bubble covered every direction, and the car commanded speed 0.
    node = make_node(require_deadman=False, **NO_FILTERS)
    msgs = []
    node.drive_pub = SimpleNamespace(publish=msgs.append)

    node.lidar_callback(car_scan_with_self_returns())

    assert msgs[-1].drive.speed == node.SPEED
    assert abs(msgs[-1].drive.steering_angle) < 0.1


def test_min_valid_range_is_configurable(make_node):
    # Set below the 7 cm self-returns, they count as an obstacle again and the car stops.
    node = make_node(min_valid_range=0.05)
    msgs = []
    node.drive_pub = SimpleNamespace(publish=msgs.append)

    node.lidar_callback(car_scan_with_self_returns())

    assert node.MIN_VALID_RANGE == 0.05
    assert msgs[-1].drive.speed == 0.0


@pytest.mark.parametrize('bad', [-0.1, float('nan'), float('inf')])
def test_min_valid_range_must_be_finite_and_nonnegative(make_node, bad):
    with pytest.raises(ValueError):
        make_node(min_valid_range=bad)


NO_ECHO = 65.533   # the Hokuyo's no-echo code, as the car's driver publishes it: above its range_max of 30 m


def test_preprocess_no_echo_above_range_max_is_invalid(make_node):
    # Finite returns above range_max are sensor codes, not ranges (LaserScan: discard them): invalid, like NaN.
    # range_max itself is a real return, and +inf is REP 117's "no return, likely nothing in range": far.
    ranges = np.array([NO_ECHO, 30.0, 12.0, np.inf, 2.0], dtype=np.float32)

    result = make_node().preprocess_lidar(ranges, range_min=0.02, range_max=30.0)
    unset_max = make_node().preprocess_lidar(ranges, range_min=0.02, range_max=0.0)   # a driver left it 0

    np.testing.assert_allclose(result, [0.0, 5.0, 5.0, 5.0, 2.0])
    np.testing.assert_allclose(unset_max, [5.0, 5.0, 5.0, 5.0, 2.0])


def test_dark_obstacle_ahead_is_not_open_space(make_node):
    # A dark or glossy box 1.5 m ahead returns no echo. As open space it read as the farthest point, and the car
    # aimed straight at it; as invalid, the car steers for the open lane beside it. It gets no clearance bubble,
    # though: the car aims just past its edge, and in the lap sim (--junk dark) still clips it.
    node = make_node(require_deadman=False, **NO_FILTERS)
    msgs = []
    node.drive_pub = SimpleNamespace(publish=msgs.append)
    scan, ranges = corridor_scan(half_width=1.0)
    scan.range_max = 30.0
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    ranges[np.abs(angles) <= np.arctan2(0.5, 1.5)] = NO_ECHO   # its 1 m wide face, across the lane centre
    scan.ranges = [float(r) for r in ranges]

    node.lidar_callback(scan)

    assert msgs[-1].drive.speed == node.SPEED
    assert abs(msgs[-1].drive.steering_angle) > 0.2


def test_preprocess_marks_below_range_min_invalid(make_node):
    node = make_node()
    result = node.preprocess_lidar(np.array([0.01, 2.0, np.inf], dtype=np.float32), range_min=0.06)
    np.testing.assert_allclose(result, [0.0, 2.0, 5.0])


@pytest.fixture
def driver(make_node):
    """Gap following with the default command filter, no deadman and no range smoothing (alpha 1), so each
    scan is blocked or clear on its own."""
    node = make_node(require_deadman=False, alpha=1.0)
    node.msgs = []
    node.drive_pub = SimpleNamespace(publish=node.msgs.append)
    return node


def clear_scan():
    scan, ranges = corridor_scan()
    scan.ranges = [float(r) for r in ranges]
    return scan


def blocked_scan():
    return make_scan(np.full(1081, 0.2))   # a wall all around, closer than the car can turn


def cruise(node, scan=None, scans=40):
    """Drive on a clear scan until at full speed."""
    for _ in range(scans):
        node.lidar_callback(scan or clear_scan())
    assert node.msgs[-1].drive.speed == node.SPEED


def speeds(node, n):
    return [m.drive.speed for m in node.msgs[-n:]]


def test_close_obstacle_in_path_stops_instead_of_swerving(driver):
    # 0.4 m ahead the car cannot turn away in time: it stops rather than swerving into it.
    clear, ranges = corridor_scan(half_width=1.5)
    clear.ranges = [float(r) for r in ranges]
    cruise(driver, scan=clear)
    obstacle, ranges = corridor_scan(half_width=1.5)
    ranges[510:600] = 0.4
    obstacle.ranges = [float(r) for r in ranges]

    for _ in range(driver.BLOCKED_SCANS_TO_STOP):
        driver.lidar_callback(obstacle)

    assert driver.msgs[-1].drive.speed == 0.0


def test_persistently_blocked_path_stops_within_n_scans(driver):
    # Turning at full lock when the path closes: slow down, holding the steering, and stop on the n-th scan.
    cruise(driver, scan=turning_scan())
    steering = driver.msgs[-1].drive.steering_angle
    n = driver.BLOCKED_SCANS_TO_STOP

    for _ in range(n):
        driver.lidar_callback(blocked_scan())

    v = speeds(driver, n)
    assert v[-1] == 0.0
    assert all(a > b for a, b in zip(v, v[1:])) and v[0] < driver.SPEED   # slowing down, not a jump to 0
    assert all(m.drive.steering_angle == steering for m in driver.msgs[-n:])
    driver.lidar_callback(blocked_scan())
    assert driver.msgs[-1].drive.speed == 0.0                             # and it stays stopped


def test_alternating_blocked_and_clear_scans_give_steady_speed(driver):
    # Noise flips the forward view between blocked and clear on alternate scans: no spin-stop-spin.
    cruise(driver)

    for i in range(40):
        driver.lidar_callback(blocked_scan() if i % 2 == 0 else clear_scan())

    v = np.array(speeds(driver, 40))
    assert v.min() >= 0.5 * driver.SPEED            # it slows (the path is marginal) but never stops
    assert np.ptp(v[10:]) <= 0.1 * driver.SPEED     # and settles: ripple within 10 % of the speed


def test_stopped_for_a_blocked_path_it_restarts_only_after_n_clear_scans(driver):
    # Stopped in front of an obstacle, scans that clear on and off must not restart it (a slow spin-stop-spin
    # into the obstacle): it resumes only after blocked_scans_to_stop consecutive clear scans.
    cruise(driver)
    n = driver.BLOCKED_SCANS_TO_STOP
    for _ in range(n):
        driver.lidar_callback(blocked_scan())
    assert driver.msgs[-1].drive.speed == 0.0

    for i in range(20):
        driver.lidar_callback(clear_scan() if i % 2 == 0 else blocked_scan())
    assert speeds(driver, 20) == [0.0] * 20

    for _ in range(n - 1):
        driver.lidar_callback(clear_scan())
    assert speeds(driver, n - 1) == [0.0] * (n - 1)
    driver.lidar_callback(clear_scan())
    assert 0.0 < driver.msgs[-1].drive.speed <= driver.command_filter.speed_step   # then ramps up gently


def test_one_noisy_scan_cannot_swing_the_steering_to_full_lock(driver):
    cruise(driver)                                  # straight down the corridor
    before = driver.msgs[-1].drive.steering_angle

    driver.lidar_callback(turning_scan())           # one scan whose best gap is past full left lock

    after = driver.msgs[-1].drive.steering_angle
    assert abs(after - before) <= driver.MAX_STEERING_STEP + 1e-9
    assert abs(after) < driver.MAX_STEERING_ANGLE - 0.1   # well short of full lock


def test_blind_scan_stops_at_once(driver):
    # No valid return ahead at all (a sensor fault): no debounce, stop on this scan.
    cruise(driver)

    driver.lidar_callback(make_scan(np.full(1081, np.nan)))

    assert driver.msgs[-1].drive.speed == 0.0


@pytest.mark.parametrize('bad', [
    dict(blocked_scans_to_stop=0), dict(speed_step=0.0), dict(speed_step=float('nan')),
    dict(steering_alpha=0.0), dict(steering_alpha=1.5), dict(max_steering_step=-0.1),
])
def test_command_filter_parameters_are_validated(make_node, bad):
    with pytest.raises(ValueError):
        make_node(**bad)


def test_stop_publishes_zero(make_node):
    node = make_node()
    msgs = []
    node.drive_pub = SimpleNamespace(publish=msgs.append)
    node.stop()
    assert msgs and all(m.drive.speed == 0.0 and m.drive.steering_angle == 0.0 for m in msgs)
    assert msgs[0].header.frame_id == 'base_link'


def turning_scan():
    """Free space only far left: the node steers to full lock (0.524 rad), so the steering is visible."""
    ranges = np.full(1081, 2.5)
    ranges[0] = 2.4
    ranges[700:] = 5.0
    return make_scan(ranges)


def joy(held, button=5, n_buttons=11):
    msg = Joy()
    msg.buttons = [0] * n_buttons
    if button < n_buttons:
        msg.buttons[button] = int(held)
    return msg


@pytest.fixture
def car_node(make_node):
    """The car's defaults (deadman required, button 5), a clock the test sets, and the commands it publishes."""
    node = make_node(**NO_FILTERS)
    node.t = 100.0
    node.deadman.clock = lambda: node.t
    node.msgs = []
    node.drive_pub = SimpleNamespace(publish=node.msgs.append)
    return node


def test_deadman_is_required_on_button_5_by_default(car_node):
    assert car_node.REQUIRE_DEADMAN is True
    assert car_node.deadman.button == 5


def test_no_joy_commands_speed_zero_and_keeps_steering(car_node):
    car_node.lidar_callback(turning_scan())

    assert car_node.msgs[-1].drive.speed == 0.0
    assert car_node.msgs[-1].drive.steering_angle == pytest.approx(0.524)   # the stand test still shows it


def test_deadman_held_drives_at_speed(car_node):
    car_node.joy_callback(joy(held=True))
    car_node.lidar_callback(turning_scan())

    assert car_node.msgs[-1].drive.speed == car_node.SPEED
    assert car_node.msgs[-1].drive.steering_angle == pytest.approx(0.524)


def test_deadman_released_commands_speed_zero(car_node):
    car_node.joy_callback(joy(held=True))
    car_node.joy_callback(joy(held=False))
    car_node.lidar_callback(turning_scan())

    assert car_node.msgs[-1].drive.speed == 0.0
    assert car_node.msgs[-1].drive.steering_angle == pytest.approx(0.524)


def test_stale_joy_commands_speed_zero(car_node):
    # Held, then /joy stops (joystick out of range, joy_node died): released after 0.5 s.
    car_node.joy_callback(joy(held=True))
    car_node.t += 0.4
    car_node.lidar_callback(turning_scan())
    assert car_node.msgs[-1].drive.speed == car_node.SPEED

    car_node.t += 0.2
    car_node.lidar_callback(turning_scan())
    assert car_node.msgs[-1].drive.speed == 0.0


@pytest.mark.parametrize('scan', [clear_scan, blocked_scan])
def test_releasing_the_deadman_stops_at_once_through_the_command_filter(make_node, scan):
    # The stop debounce and the speed ramp must not delay the deadman: released while cruising, the very next
    # command is speed 0, whether the path is clear or blocked.
    node = make_node(alpha=1.0)
    node.t = 100.0
    node.deadman.clock = lambda: node.t
    node.msgs = []
    node.drive_pub = SimpleNamespace(publish=node.msgs.append)
    node.joy_callback(joy(held=True))
    cruise(node)

    node.joy_callback(joy(held=False))
    node.lidar_callback(scan())

    assert node.msgs[-1].drive.speed == 0.0


def test_deadman_button_missing_from_joystick_is_released(car_node):
    car_node.joy_callback(joy(held=True, button=5, n_buttons=4))   # another controller or mode: no button 5
    car_node.lidar_callback(turning_scan())

    assert car_node.msgs[-1].drive.speed == 0.0


def test_deadman_button_must_be_nonnegative(make_node):
    with pytest.raises(ValueError):
        make_node(deadman_button=-1)


@pytest.mark.parametrize('bad', [2.5, True, '5'])
def test_deadman_button_must_be_an_integer(bad):
    # Through ROS, rclpy already rejects a non-integer override of the integer parameter
    with pytest.raises(ValueError):
        Deadman(bad)

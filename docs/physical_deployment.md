# Physical RoboRacer deployment (provisional)

This profile implements local software integration against the supplied reference
contract. **No calibration, driver overlay, firmware timeout, IMU units, mount,
braking distance or driving behavior has been physically verified in this work.**
Nothing here installs unknown driver versions or commands a car during tests.
Simulator launch/config defaults remain unchanged.

## Prerequisites and ownership

Use ROS 2 Humble on the car computer. The supplied reference VESC packages are
now imported under `ws/src/vesc` (see its `IMPORTED_FROM.md`, original BSD license
and source-hash manifest). Build them with this workspace; the physical profile
requires our driver's speed-only and watchdog options. Install reviewed, compatible
packages or source a hardware overlay providing `joy/joy_node`
and `urg_node/urg_node_driver`. The imported source provides
`vesc_ackermann/ackermann_to_vesc_node`, `vesc_ackermann/vesc_to_odom_node` and
`vesc_driver/vesc_driver_node`. Install the reviewed ROS Humble dependencies
`ros-humble-serial-driver` and `ros-humble-asio-cmake-module` before building;
the latter is needed by the distribution serial transport's CMake exports. Install dependencies
through your approved ROS distribution/overlay procedure; record package versions
and firmware before deployment. No download/vendor automation is supplied.
Build/source this workspace **after** sourcing that overlay. `physical_car/package.xml`
declares the hardware dependencies. The Docker image includes the VESC source-build
prerequisites; rebuild it after this dependency change. It still does not install
or launch the physical joystick/LiDAR drivers or expose hardware devices.
Provide access/udev rules for `/dev/sensors/vesc` and the joystick, and route the
Hokuyo Ethernet interface to 192.168.0.10:10940. Confirm parameter names, topic names,
TF behavior and converter sign against the installed versions with motors disabled.

Run exactly one physical launch, with no other driver, mapper, localizer,
controller, bridge, adapter, wheel_odom, mux, joy_teleop or teleop_keyboard launch.
The authorization node replaces the reference joy_teleop and ackermann_mux; their
unsafe default-button behavior and silent expiry are deliberately not used.
Hardware/benchmark composition is unsupported: the gate refuses motion if it sees
benchmark nodes or multiple command publishers. Do not start a benchmark launch in
this domain. Graph checks are diagnostics and fail-closed arbitration, not ROS
security: an external publisher to actuator topics can still bypass any software
node. Use an isolated graph/network and audited launch set.

```
joy /joy ───────────────────────┐
pure pursuit /drive ────────────┴─> physical_command_gate /ackermann_cmd
    -> ackermann_to_vesc -> /commands/motor/speed, /commands/servo/position
    -> vesc_driver
```

There is no `/teleop` actuator path. The gate directly computes manual commands
(axis 1 × -5 m/s, axis 3 × 0.34 rad) and limits them with the hardware profile.
Exactly button 4 permits manual drive (including intentional reverse). Exactly
button 5 permits fresh autonomous drive. Both together, extra buttons, no buttons,
malformed input, stale joystick (0.2 s), stale autonomous input (0.2 s), negative
autonomous speed or nonfinite commands produce zero speed/steering. Input header
age and monotonic receipt age are checked; zeros repeat at 50 Hz from startup.
Normal SIGINT/SIGTERM gate shutdown attempts ten stops before closing the publisher.
The imported driver also uses a 0.2 s steady-clock watchdog after conversion:
both finite motor and servo inputs must remain fresh, or it repeatedly requests
zero ERPM. It attempts three zero-ERPM writes on normal teardown. Duty-cycle,
current, brake and motor-position subscriptions are absent in the required
`speed_only:=true` mode. Reference standalone driver defaults do not enable this
mode; use our physical launch, not the reference driver's standalone launch.
Manual input is evaluated immediately on receipt as well as on the watchdog tick.

A killed/hung process, broken link, converter failure or power loss cannot publish
stops. **Firmware timeout behavior is unknown.** Before physical driving, verify
or install an independent actuator/firmware timeout and physical emergency stop.
Zero ERPM is not a verified braking policy. Shutdown messages are best effort,
particularly if the driver exits at the same time. Validate joystick disconnect
behavior with this installed joy driver, not just button release.

TF owners: VESC odometry alone publishes `odom -> base_link`; the physical launch
publishes `base_link -> laser`; Cartographer OR MCL publishes `map -> odom`.
All nodes use wall time. No simulator processes, resets, map origin node or
privileged simulator inputs run in this profile. Existing simulator localization
and bridge ground-truth review debt documented in AGENTS.md remains unchanged.

## Calibration and planning

`physical_car/config/reference.yaml` is a **provisional reference**, not measured
calibration. Copy it to a reviewed profile and supply `profile:=/absolute/path.yaml`.
It consistently supplies the 0.25 m wheelbase, converter gains and limits to
odometry and control, and a 0.17 m provisional half-width to avoidance. The symmetric
steering bound is 0.21 rad: the reference servo gain -1.2135, center 0.5854 and
range [0.15, 0.85] allow only approximately 0.218 rad symmetrically, despite the
reference joystick scale 0.34. Do not apply simulator 0.33 m / 0.524 rad geometry.
The 0.5 m/s manual/autonomous cap is a conservative initial software limit,
**not a demonstrated safe physical speed**. Laser mount (0.27, 0, 0.11 m, zero
rotation), body envelope, odometry gain/sign and wheelbase all require measurement.
Mount values live in the same YAML. Geometry/servo consistency is checked at launch.

No physical minimum-time dynamics are supplied. Measure mass, CoG, dimensions,
tires/grip, steering dynamics, acceleration and braking; create a separate complete
TUM INI using `planning/config/racecar.ini` only as a schema, replacing its simulator
assumptions. Add `[PHYSICAL]` with `measurement_reviewed=true` to explicitly record
operator review. Planner wheelbase and steering must equal the hardware profile;
body width must equal twice its avoidance half-width. This acknowledgment is not
proof of calibration. The physical planner refuses the default simulator INI.

## Mapping and racing

With an appropriate isolated ROS domain and no competing stack, after building
and sourcing, these are the entry points (do not execute against hardware until
commissioning checks above are complete):

```bash
ros2 launch physical_car physical.launch.py mode:=mapping track:=car_trial_01
# Hold button 4 and drive mapping laps. Release joystick, park, then another shell:
scripts/physical_save_map.sh car_trial_01
# Stop the mapping launch with Ctrl-C; keep the saved artifacts.
ros2 run physical_car build_raceline car_trial_01 --config /path/measured-car.ini \
  --profile /path/reviewed-profile.yaml
# Inspect preview.png, provenance and planner warnings before starting racing:
ros2 launch physical_car physical.launch.py mode:=race track:=car_trial_01 \
  profile:=/path/reviewed-profile.yaml
# Or localizer:=mcl; optionally avoid:=true. Publish a fresh map-frame /initialpose.
# Hold only button 5 to permit autonomy; button 4 selects manual operation.
```

Use the same `profile:=` in mapping as racing if overriding the reference profile.
`mode:=bringup` starts only drivers/TF/authorization for commissioning, without an
autonomous controller. Stop with Ctrl-C/SIGINT to the entire process group; check
for leftover nodes before restarting. Any process exit requests shutdown of the
whole launch. No entry point issues simulator resets.

The saving script refuses existing destinations, uses our optimized
`/trajectory_query` exporter and disables ground-truth metadata subscriptions.
Saving errors retain partial artifacts for inspection: use a new name rather
than deleting validated files. A reference map-only save is insufficient:
`trajectory.csv` must contain optimized map-frame t,x,y,yaw poses. Missing data
produces an actionable error before the planner touches outputs; no waypoint
conversion, invented geometry, or inferred direction is substituted. Copy a
validated track before re-planning because planning replaces its generated outputs.
The physical planner preserves existing CSVs, JSON provenance, geometry checks,
preview and exit codes (0 clean, 2 fallback/unclean, 1 error). It adds a hash receipt
binding the raceline to the hardware profile and explicitly reviewed dynamics.
Racing requires that receipt; a simulator-generated raceline cannot silently run.

Cartographer racing requires `map.pbstream`; MCL requires `map.yaml` (and its image),
not a pbstream. SLAM Toolbox serialization is never a pbstream. Its existing mapper
may be used separately only with a deliberately configured hardware launch; this
entry point implements Cartographer mapping. The simulator `race.sh` pbstream/MCL
inconsistency is unchanged; do not use that script on hardware.

## Localization and IMU

Physical Cartographer uses LiDAR and encoder odometry with IMU disabled. Simulator
IMU defaults remain enabled. Before any future hardware IMU enablement: establish
a nonempty frame ID; verify gyro rad/s (packet comments suggest deg/s), acceleration
m/s², gravity inclusion and sign, timestamps, axis orientation and covariance;
measure mounting rotation and publish a matching transform. Cartographer requires
IMU translation at the base_link origin. Raw VESC packets are not validated SI
measurements and are intentionally unused.

Cartographer starts no active localization trajectory until a fresh (<0.5 s), finite,
normalized planar map-frame `/initialpose` arrives. Stationary fresh encoder odometry
and LiDAR are required for 0.5 s; it finishes/deletes the previous trajectory before
starting the next. All initialization requests immediately close the relay, even
invalid requests. Service errors latch it closed: stop/restart the localization
launch and resubmit a pose; do not retry ambiguous timed-out starts blindly.
Constraint growth followed by a later constraint message accepts localization.
Sensor age, pose age, quaternion, map frame and odometry lead checks guard the relay;
pure pursuit retains raceline distance/heading checks and its pose-loss stop burst.
MCL retains its cloud convergence and manual initialization, with strict hardware
initialpose validation and physical scan/odometry freshness before pose publication;
simulator reset subscription is remapped away. It also requires explicit initialpose.
Never feed `/tracked_pose` directly to the controller.

These checks are coarse, not complete collision protection or evidence of correct
physical localization. Confirm localization alignment and map compatibility while
stationary before permitting motion, then validate low-speed manual override,
button combinations, joystick unplug, sensor loss, stale autonomy, emergency stop,
firmware watchdog, reverse/steering sign and braking with the wheels raised first.
Record measured calibration, track, localizer, profile, laps/collisions and failures
for subsequent physical driving validation. Synthetic tests establish no
collision-free laps.

## Local validation

For observer-led breakaway and smooth-running trials, use the separate
[minimum speed experiment](low_speed_experiment.md) with `mode:=bringup`.
It preserves this profile's joystick gate and driver watchdog and uses raw VESC
telemetry alongside human movement grades.

From the repository root in the existing ROS environment (build outputs kept in
`/tmp`, existing workspace/artifacts preserved):

```bash
source /opt/ros/humble/setup.bash
source ws/install/setup.bash
colcon --log-base /tmp/physical-log build \
  --base-paths ws/src/physical_car ws/src/perception ws/src/vesc \
  --build-base /tmp/physical-build --install-base /tmp/physical-install
source /tmp/physical-install/setup.bash
export PYTHONPATH="$PWD/ws/src/physical_car:$PWD/ws/src/perception:$PWD/ws/src/planning:$PYTHONPATH"
ROS_DOMAIN_ID=69 ROS_LOCALHOST_ONLY=1 python3 -m pytest \
  ws/src/physical_car/test ws/src/perception/test/test_localization_gate.py \
  ws/src/perception/test/test_save_map.py -q
ROS_DOMAIN_ID=68 ROS_LOCALHOST_ONLY=1 python3 -m pytest \
  ws/src/perception/test/test_mcl_node.py ws/src/planning/test/test_vehicle_params.py \
  ws/src/planning/test/test_centerline.py -q
ROS_DOMAIN_ID=69 ROS_LOCALHOST_ONLY=1 python3 -m pytest \
  ws/src/perception/test/test_mcl_node.py -k hardware_initialpose -q
ros2 launch physical_car physical.launch.py --show-args
bash -n ws/scripts/physical_save_map.sh
git diff --check
```

New transport fixtures explicitly use localhost domain 68; Cartographer config
smoke tests use localhost domain 70. Neighboring MCL tests inherit the outer
domain and do not launch hardware. Inspect fixtures again before changing these
commands or running beside any live system. New tests exercise startup and real
SIGINT stop bursts, joystick release/loss, simultaneous/unrelated buttons, manual
reverse/override, invalid/stale autonomy, servo consistency, initialization and
service failures, sensor freshness, single-localizer launch wiring and missing
trajectory refusal. Config smoke tests load both Lua profiles in real Cartographer
processes with no sensors, then exit with SIGINT. This is not physical localization
or map-saving validation. The imported VESC packages now build locally. Full VESC/LiDAR bringup on actual
hardware was not performed. New VESC integration tests exercise the real binaries
against a freshly allocated pseudo-terminal, including converter loss, driver
shutdown, invalid commands and either raw input going stale; no physical serial
port or hardware device is used. The TUM optimizer and
simulator/on-car driving were not run; no optimizer or collision-free-lap claim is
made. The configuration contains reference values only.

Recorded local results: both packages built successfully; the focused command
above passed **57 tests** with no skips after the VESC import; the broader MCL/geometry/centerline command
passed **54 tests** with three dependency deprecation warnings and no skips. The
new hardware MCL initialization test passed separately (**1 passed, 41 deselected**).
Launch argument loading, shell syntax and whitespace checks passed. Hardware
bringup and optimizer/driving checks were not run, rather than counted as passes.


### Imported VESC validation commands

After sourcing ROS and the existing workspace as above:

```bash
colcon --log-base /tmp/vesc-log build \
  --base-paths ws/src/vesc ws/src/physical_car \
  --build-base /tmp/vesc-build --install-base /tmp/vesc-install \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source /tmp/vesc-install/setup.bash
ctest --test-dir /tmp/vesc-build/vesc_driver \
  -R '^test_command_watchdog$' --output-on-failure
ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 python3 -m pytest \
  ws/src/physical_car/test/test_vesc_integration.py -q
```

The new driver watchdog also guards loss of the converter or upstream authorization
node while the driver remains alive. Firmware timeout remains unknown; pseudo-terminal
success is not proof of electrical, mechanical or real-firmware safety. All existing
calibration values remain provisional reference settings.

Latest VESC validation: **five packages built** (`vesc_msgs`, `vesc_ackermann`,
`vesc_driver`, `vesc`, `physical_car`); the CTest watchdog target passed all **three
C++ cases**; all **three pseudo-terminal integration tests passed**; the complete
affected Python suite passed **57 tests with no skips**. Executable discovery,
launch argument loading and installed-license SHA-256 checks passed for all four
VESC packages. The Docker dependency list was updated, but the Docker image was
not rebuilt in this session. Full upstream lint suites and physical driving were
not run. Original Humble include-destination CMake notices are advisory.

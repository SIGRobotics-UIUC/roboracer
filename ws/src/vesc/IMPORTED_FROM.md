# Imported VESC source and local integration

Imported on `physical-deployment` from the user-supplied reference source, not an
unidentified network checkout. All four packages declare version **1.2.0**:
`vesc`, `vesc_msgs`, `vesc_ackermann`, `vesc_driver`. This is source-package metadata,
not a verified hardware firmware version. An upstream Git revision was not supplied.

The initial `robert_stack_vesc.tar.gz` archive had SHA-256
`4fc0fb736b3c04d54c81fd7fdfb569baf1407b254a4996c4a5e4d4bb4f2ed8c8`.
Its VESC files were compared against the later full-source archive and matched
before the documented patches below. The full archive and subtree, plus hashes of
all 42 original imported files, are recorded in `UPSTREAM_MANIFEST.json`. No other
reference controllers, mux, teleop, localization or launch files were imported.
Existing package names and destination files were checked before extraction.

The original BSD license is preserved verbatim in `LICENSE`, as are source-level
copyright notices (including the separately attributed CRC implementation).
Every imported package installs `LICENSE` into its package share directory for
binary redistribution. The reference `README.md` is retained as supplied;
**use `docs/physical_deployment.md` for this repository's bringup procedure**,
not the reference standalone driver launch or its broad device-permission example.

## Local patches

Seven inherited trailing-whitespace lines in converter/odometry source, the
lookup script and `VescState.msg` were normalized during commit preparation.
The manifest retains the original reference hashes; the license is unchanged.

- `vesc_driver`: optional `speed_only` (default false) removes duty-cycle, current,
  brake and motor-position subscribers entirely. The physical profile requires it.
- `vesc_driver`: optional `command_timeout` (default zero/off for reference launches)
  requires fresh finite speed AND servo inputs. The physical profile requires 0.2 s.
  A steady-clock watchdog sends repeated zero ERPM at 50 Hz during initialization
  and on expiry. Invalid raw speed/servo values invalidate eligibility and request
  zero ERPM. Shutdown attempts three zero-ERPM writes before serial teardown.
  This is a software stop request, not verified braking or a firmware watchdog.
- Speed and servo command subscriptions, and converter command queues, use depth
  one so old buffered commands are not deliberately replayed through long queues.
  Float64 motor/servo messages have no header: driver age is receipt age. The
  upstream authorization gate checks Ackermann source stamps and monotonic age.
- `vesc_to_odom`: TF uses the same telemetry timestamp as `/odom`, rather than a
  later callback-time stamp. It consumes `sensors/core` and the driver's clipped
  `sensors/servo_position_command` echo; that echo is **not measured steering**.
- CMake installs licenses, declares the `asio_cmake_module` build prerequisite,
  and adds focused C++ watchdog tests. Physical integration tests run against a
  newly allocated pseudo-terminal on localhost domain 74, never a hardware port.

Hardware topics remain `/ackermann_cmd` -> `/commands/motor/speed` and
`/commands/servo/position` -> VESC serial. These are wired explicitly in the
physical launch. No mux, smoother or second actuator command path is started.
ROS topic access is not authenticated by these checks: isolate the graph/network.

## Dependencies and limits

The source requires ROS Humble `serial_driver`, `io_context`, `asio_cmake_module`
and Asio development headers, in addition to declared ROS message/build packages.
Use reviewed distribution packages (for example `ros-humble-serial-driver` and
`ros-humble-asio-cmake-module`) or a reviewed compatible overlay; do not copy an
unknown transport implementation. No transport source was vendored here.

Local build used distribution `serial_driver` 1.2.0-2jammy.20261110.095915,
`io_context` 1.2.0-2jammy.20261110.094606 and `asio_cmake_module`
1.2.0-2jammy.20261031.174342. Serial configuration remains the reference 115200 baud,
hardware flow control, no parity, one stop bit. Confirm it on the car.

Firmware protocol compatibility, braking, hardware disconnect behavior, calibration
and physical driving remain unverified. The raw VESC IMU still copies packet
values into an empty-frame `sensor_msgs/Imu`; it is deliberately unused by physical
Cartographer. The watchdog cannot stop a vehicle if the driver, computer or serial
link dies. An independently verified firmware timeout and physical emergency stop
are still required before driving. Existing serial parser/threading behavior is
reference code, not a newly verified firmware/transport implementation.

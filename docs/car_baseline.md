# Car baseline

The most reliable, simplest-to-use version of each block, frozen in one launch file, to run in the AutoDRIVE sim
first and then on the car. Not the newest code: no avoidance, no overtaking, no planner or controller switches.

| Block | Baseline | Not in the baseline |
|---|---|---|
| Mapping | Cartographer (`mapping.launch.py`), `map_track.sh` | SLAM Toolbox (its one AutoDRIVE map failed, `slam_toolbox_failure.md`) |
| Localization | MCL on `map.yaml` (`localizer:=mcl`) | Cartographer localization (jitter, ground-truth reads in `localization_gate`) |
| Raceline | TUM mintime, accepted only when `race.sh` prints "clean TUM mintime line" | the fallback lines (exit 2) |
| Control | pure pursuit, adaptive lookahead on | MAP (needs the AutoDRIVE LUT) |
| Reactive fallback | `wall_follow` | `disparity_gap`, `follow_the_gap` |
| Safety | pose guards, pose-loss watchdog, MCL withholds the pose until localized, 3 s of stops at Ctrl-C | |

## Run

```bash
# sim (AutoDRIVE bridge running, track mapped):
ros2 launch control car_baseline.launch.py track:=<name> use_sim_time:=true
# car (wall clock):
ros2 launch control car_baseline.launch.py track:=<name>
```

Open arguments: `track`, `speed_scale` (0.5), `max_speed` (0.0 = no cap), `particles` (1000), `use_sim_time` (default
**false**: in the sim, pass `true`, or the wall-clock stamps make every pose look stale and the car stops).
Everything else is fixed in `car_baseline.launch.py` (`FROZEN`): `localizer:=mcl controller:=pure_pursuit avoid:=false
segments:=false adaptive_particles:=false adaptive_lookahead:=true slip_monitor:=false log_laps:=true`.
Start at `speed_scale:=0.5`. Stop with Ctrl-C: the controller sends zero-speed commands for 3 s.

`race.sh` still demands `map.pbstream` even for MCL (known inconsistency); launch the file directly. Mapping:
`scripts/map_track.sh <name> --wall-follow --laps 2` in the sim.

## Evidence (sim only; nothing here has run on the car)

- MCL vs Cartographer, Porto, 3 x 60 s per setting (`reports/localization_benchmark_20261108`): crashes at speed scale
  0.5 / 0.7 / 1.0: MCL 0 / 0 / 1, Cartographer 0 / 4 / 11.
- A two-car run on Porto (`porto_x1.0_20261203_145038`, car 1: `localizer:=mcl avoid:=false`): laps 7.22 / 7.00 s, 0
  collisions, raceline offset median 2.3 cm. Two cars were on the track.
- Pure pursuit with adaptive lookahead: Porto at 1.0, 0 collisions in 23 laps (adaptive off: 25 in 180 s); Berlin 0
  (`control/README.md`).
- Raceline: Porto lap 6.74 s, 27.2 m, minimum wall clearance 0.23 m (`map_porto_pr32.log`).
- No evidence: MCL on the car's computer, the car's speed, steering and grip limits, Cartographer mapping on the car's
  IMU, any run with `imu:=false`.

## Mapping on the car

1. **The first motion is by hand.** Map with the joystick (or teleop) and a person on the deadman, never an
   autonomous mapping lap. `wall_follow` is for the sim; `map_track.sh` only lowers its speed for SLAM Toolbox, so the
   default is 1.0 m/s. If a follower is ever used on the car: `speed:=0.5`, a person on the deadman.
2. **IMU.** Cartographer mapping runs with `use_imu_data = true`, which needs the IMU at the origin of `base_link` (the
   rear axle; a rotation is allowed). On an f1tenth_system car the IMU is the VESC's and sits wherever the VESC does.
   Either measure the mount and publish `base_link -> imu` correctly, or map with `imu:=false`
   (`mapping_no_imu.lua`; `USE_IMU=false scripts/map_track.sh ...`). The default stays `imu:=true`, the only setting run
   in the sim. `imu:=false` has no sim run yet: the tester should map Porto both ways and compare before the car uses it.
   MCL needs no IMU, so racing is not affected.
3. Set `USE_SIM_TIME=false` for `map_track.sh` and `race.sh` on the car (they default to the sim clock).

## Car pre-flight (record the values; none are known)

0. **First launch with the wheels off the ground.** Check the steering sign, the speed direction, and that Ctrl-C stops
   the wheels, before the car touches the floor.

1. **Lidar offset.** `base_link` is the rear axle. Measure rear axle to lidar (x, y, z) and make TF `base_link -> laser`
   match it (f1tenth_system's bringup publishes it; MCL and the obstacle planner read the TF). `wall_follow` does not
   use TF: pass the same x as `laser_x:=<m>` (default 0.2733, the sim mount).
2. **`odom -> base_link` TF.** MCL composes `map -> odom` with it. It comes from `vesc_to_odom` only when `publish_tf`
   is true in the car's VESC config: check it, and that `/odom` stamps are the same clock as `/scan`.
3. **Topics and frames.** `/scan` (frame `laser`), `/odom`, `/sensors/imu/raw` (frame `imu`, for mapping), `/drive`.
   On f1tenth_system `/drive` is the low-priority input of `ackermann_mux`; the joystick overrides it.
4. **Command timeouts.** The sim's bridge stops the car when `/drive` stops; on the car the `ackermann_mux` input
   timeout and the VESC firmware timeout do it. Record both. Record how autonomous mode is enabled (the deadman).
   Pure pursuit's watchdog publishes zeros for 1.5 s after the poses stop, then nothing: that is safe only if the mux
   and VESC hold the last (zero) command.
5. **Vehicle limits.** `control/config/vehicle.yaml` (wheelbase 0.33 m, steering 0.524 rad) and the planner's
   `racecar.ini` (grip) are the sim's: measure the car's, and keep `speed_scale` low and `max_speed` set until then.
6. **Compute.** MCL runs 1000 particles in numpy: check `/mcl/diagnostics` (update time) on the car's computer before a
   fast run. The image is built on the Mac; the car's computer may be aarch64: not checked. The TUM venv is not needed
   on the car: copy the mapped `tracks/<name>/` over.
7. **Fallback line.** A raceline with a WARNING block (exit 2) is not raced on the car.

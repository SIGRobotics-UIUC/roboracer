# Physical car minimum speed experiment

Measure two separate limits with the physical VESC car: the smallest tested command
that reliably starts it from rest, and the smallest tested command that keeps it
moving smoothly after a smooth start. **The observer's assessment is the primary
result.** Raw VESC telemetry supports interpretation; it does not override what
the observer sees. Cogging is the working explanation, not a cause established by
this test: drivetrain friction, ESC configuration, battery state and surface load
can also affect the outcome.

## Current observation and next step

The user reports that **with the wheels raised, a manual 0.5 m/s command barely
turned the wheel and produced jerking**. This is an unloaded wheel observation,
not a successful chassis start, a measured vehicle speed or a smooth-running
baseline. Keep it separate from ground-contact trial results. The original
0.04–0.20 m/s scouting grid and 0.25 m/s baseline below are illustrative values;
they are not a suitable starting prescription for this observation.

First check the command chain during a brief, bounded wheels-up diagnostic using
the existing manual controls and commissioning procedure. Record the observer's
wheel grade as `jerky` in session notes. Watch these signals together:

```bash
ros2 topic echo /ackermann_cmd --field drive.speed
ros2 topic echo /commands/motor/speed --field data
ros2 topic echo /sensors/core --field state
```

With the checked-in reference gain of -4614 ERPM per m/s and zero offset, a
steady +0.5 m/s gated command should produce a steady **-2307 ERPM command**.
Use the actual calibrated profile when calculating this expectation. ERPM is
electrical motor speed, not wheel RPM or measured chassis speed. If the gated
or converted command repeatedly falls to zero, first investigate joystick
freshness, authorization and the command watchdog. Such an attempt cannot
characterize the motor's minimum running speed. If commands are steady while
the wheel jerks, preserve that observation and the raw telemetry. Cogging,
motor/ESC configuration and drivetrain behavior remain possible explanations;
driver/serial delivery and the servo watchdog also need checking. Steady ROS
motor commands alone do not establish steady commands accepted by the actuator.

The existing reference hardware cap is **0.5 m/s**. It remains unchanged. Do not
start a descending smoothness sweep until a visibly smooth baseline has been
established. If the current bound prevents finding one, report the smooth
threshold as **unresolved within the reviewed command range**, review calibration
and ESC configuration, and choose any revised experiment bound deliberately.
Do not assume a larger m/s command equals that actual speed or silently raise the
hardware cap. A wheels-up smooth baseline would still need validation under the
normal ground load before measuring either car threshold.

Once the command chain and hardware are ready for ground-contact trials, test a
single bounded start candidate before choosing a wider grid. This example reaches
the existing reference cap without changing the hardware profile:

```bash
ros2 run physical_car low_speed_experiment --ros-args \
  --params-file "$(ros2 pkg prefix physical_car)/share/physical_car/config/low_speed.yaml" \
  -p profile:=/absolute/car.yaml -p mode:=breakaway \
  -p 'speeds:=[0.5]' -p max_speed:=0.5 -p repeats:=1 \
  -p condition_notes:='ground-contact trial; prior wheels-up manual 0.5 command barely spun, jerky'
```

The observer must grade actual chassis translation during this new trial. The
earlier raised-wheel observation is not entered as `no_movement` in this dataset.
If the grounded attempt does not move, record that command as unsuccessful
within the fixed window; the minimum starting command is still unbracketed.

## What the observer records

| Experiment | Required initial condition | Observer grades | Primary output |
| --- | --- | --- | --- |
| Start from rest | Stationary car before every command | `moved`, `no_movement`, `unsure` | Movement successes / eligible attempts at each command |
| Smooth running | Visibly smooth baseline, then descending holds without stopping | `smooth`, `jerky`, `intermittent`, `stalled`, `unsure` | Lowest consistently smooth tested command and first loss of smoothness in each sweep |

`moved` means visible chassis translation during the observation window. Wheel
twitching without translation is `no_movement`; describe it in the note. A slow,
jerky crawl still counts as `moved` in the first experiment. `smooth` means
continuous motion without visible repeated surging or hesitation; `jerky` means
motion continues but repeatedly surges; `intermittent` means observable stop/start
motion; `stalled` means sustained cessation. Use `unsure` when the observation is
ambiguous. Keep the same observer and viewing position throughout a comparison.

## Setup and bounds

Use [the physical deployment guide](physical_deployment.md), a reviewed hardware
profile, and `mode:=bringup`. Keep the existing joystick authorization and VESC
watchdog. The experiment is a standalone `/drive` source feeding
`physical_command_gate`; it does not run the benchmark manager, localization,
mapping or a race controller. No simulator reset or ground-truth topic is used.

Run on a level, clear straight with the car carrying its normal load and tires on
the intended surface. Center steering. Have an observer with a clear view of the
chassis and an operator holding **only joystick button 5**. Release it to inhibit
autonomy. A second person is useful for observing and entering grades. Keep the
physical emergency stop available. Complete the deployment guide's firmware
timeout and stopping checks first: zero ERPM is not a verified braking policy.

Record car/motor/ESC identity, firmware and motor-control mode, reviewed profile,
speed gain/sign, battery voltage/charge, motor temperature, tire/load/surface,
direction, lane length, observer and any repositioning in `condition_notes`.
Repeat in blocks at comparable battery state and temperature. Change one factor
at a time. Allow cooling after stalled attempts; do not increase current limits
or add a starting boost during this characterization.

The supplied values are **illustrative exploratory choices**, not measured motor
limits. Use the current-observation procedure above for the reported car:

| Parameter | Initial value | Purpose |
| --- | --- | --- |
| Start candidates | 0.04, 0.08, 0.12, 0.16, 0.20 m/s | Coarse scouting, shuffled with a recorded seed |
| Observation window | 3 s | Equal bounded attempts from rest |
| Smooth baseline | 0.25 m/s | Must be independently observed as smooth and below the cap |
| Smooth candidates | 0.20, 0.16, 0.12, 0.08, 0.04 m/s | Descending discrete commands, no stops between candidates |
| Each smooth hold | 1 s settling + 3 s measurement | Same timing at every speed, including baseline |
| Rest confirmation | Raw wheel speed at most 0.005 m/s for 1 s | Supports the operator's stationary-car confirmation |
| Rest timeout | 10 s | Abort if stationary state cannot be confirmed |
| Command cap | 0.30 m/s and no greater than hardware profile cap | Bounds the experiment independently of candidates |
| Travel budget | 5 m per run, integrated absolute wheel speed | Abort and reposition; never silently reset the budget |
| Front scan clearance | 1 m within plus/minus 30 degrees | Coarse obstruction guard, not body-clearance protection |
| Current / temperature abort | 15 A motor current / 60 C motor or FET | Review for the actual hardware; no firmware limit changes |

Plan lane length for the **entire** sequence plus measured stopping distance and
clearance margin. At commanded speed, one default start scouting block travels
up to 1.8 m during its five observation windows, and one default smooth sweep
travels about 3.4 m during its holds. Acceleration and stopping add travel.
The travel budget is a wheel-based guard, not proof of chassis position. Stop,
exit, reposition and use a new run if space is insufficient. Do not enlarge the
budget without checking the available lane. There is no automatic steering or
complete collision protection.

## Build and run

On the car computer, build/source the reviewed ROS 2 Humble hardware overlay and
workspace as in the deployment guide. Rebuild `physical_car` after these changes;
`vesc_msgs` must be built and sourced too. Do not run the commands below from a
simulator bridge session.

```bash
# Shell 1: existing physical bringup, using your calibrated profile.
ros2 launch physical_car physical.launch.py mode:=bringup profile:=/absolute/car.yaml

# Shell 2: from /root/ws (or your car workspace), same ROS domain and profile.
ros2 run physical_car low_speed_experiment --ros-args \
  --params-file "$(ros2 pkg prefix physical_car)/share/physical_car/config/low_speed.yaml" \
  -p profile:=/absolute/car.yaml \
  -p 'speeds:=[0.5]' -p max_speed:=0.5 -p repeats:=1 \
  -p condition_notes:='car A; level concrete; observer AB; battery/firmware recorded separately'
```

The node begins with repeated zero commands. Confirm that the car is stationary
and the lane is clear, hold only button 5, and enter `start`. It checks the live
gate speed limit, converter gain/zero offset and driver watchdog/speed-only mode
against the supplied profile before permitting a trial. An unavailable or
mismatched parameter prevents the start. This checks configuration agreement,
not the correctness of the physical calibration.

## Experiment 1 start from rest

1. Run one scouting block. The seeded schedule shuffles candidates to reduce
   association between speed and battery/temperature drift. Each trial requires
   a new `start`; it never automatically starts the next attempt after feedback.
2. Confirm rest and lane clearance. After 1 s of fresh stationary telemetry, the
   node applies one constant bounded candidate command for exactly the configured
   observation window, then repeatedly requests zero until rest is confirmed.
3. Observe actual chassis movement during the window. After the stop, confirm
   the car is stationary and enter `moved`, `no_movement` or `unsure`, optionally
   followed by a note, for example `no_movement wheels twitched but chassis stayed put`.
4. Reposition only after exiting the experiment and inhibiting motion. Restart
   under a new run ID; preserve all earlier files. Vary the resting wheel/rotor
   position between repeats rather than always using the same cogging position.
5. Bracket the transition with a finer grid, for example 0.01 m/s steps within
   the observed interval. Repeat each promising command at least five times as
   exploration, including a neighboring failure command. For a compact block,
   pass `-p 'speeds:=[0.10]' -p repeats:=5`, replacing 0.10 with the observed candidate.

Never push the car to help a start. An abort, stale signal, inhibited gate or
operator stop is an invalid/incomplete attempt, not a cogging failure. A command
that does not move within 3 s is only a failure within this observation window;
it does not establish that the car could never move at that command.

## Experiment 2 minimum smooth running speed

The following is a syntax example for a car already observed to run smoothly
at 0.25 m/s. **It does not fit the reported raised-wheel jerking at 0.5 m/s.**
Establish a suitable smooth baseline before selecting this mode.

```bash
ros2 run physical_car low_speed_experiment --ros-args \
  --params-file "$(ros2 pkg prefix physical_car)/share/physical_car/config/low_speed.yaml" \
  -p profile:=/absolute/car.yaml -p mode:=smooth \
  -p 'speeds:=[0.20,0.16,0.12,0.08,0.04]' -p start_speed:=0.25
```

1. Choose a baseline already observed as smooth. If 0.25 m/s does not start and
   sustain smooth motion, this example is unsuitable: end the run and select an
   appropriate baseline within reviewed bounds. The runner never adds a boost.
2. Enter `start` after confirming rest and clearance. Observe the baseline and
   each displayed candidate. Each receives a fixed 1 s settling interval and 3 s
   measurement interval. Commands step down without stopping between holds.
3. Remember or write down each observation. After the final hold the node stops
   and confirms rest **before** asking for grades. Enter a grade and optional
   note for the baseline, then for each candidate in the displayed order. No
   input prompt holds a moving car indefinitely. If you cannot recall a stage,
   use `unsure` and repeat it; video or a second observer helps.
4. If a candidate stalls or becomes unsafe, enter `stop` or release the deadman
   immediately. This abort is preserved with partial telemetry; record the
   observation with `note car became intermittent at 0.08 m/s` after the stop,
   then repeat a shorter sweep ending at that
   candidate. Do not classify unobserved lower commands. If a non-smooth baseline
   is graded afterward, the whole sweep is excluded from threshold selection.
5. Repeat at least three independent sweeps, returning to rest and a smooth
   baseline between sweeps. Reposition with the experiment stopped. Refine the
   last-smooth/first-jerky interval with smaller steps and unchanged hold times.

A descending sweep measures the ability to **maintain** motion. A stopped car
inside a sweep does not create another valid smooth-running test at a lower
command. Interpret later holds after a stall as diagnostic only, and end the
refined sweep at the first loss of continuous motion. Starting and sustaining
thresholds may differ; report them separately without assuming an ordering.

## Recording and interpretation

Each process creates a unique `benchmark_runs/runs/low-speed-<UTC>/` directory:

| File | Contents |
| --- | --- |
| `metadata.json` | Copied hardware profile, experiment settings, operator condition notes and guard values |
| `events.jsonl` | Explicit starts, applied parameter snapshots, timed holds, rest confirmations, feedback and aborts |
| `telemetry.csv` | Source/receipt stamps, raw ERPM, signed wheel speed, current, voltage, temperatures, duty, tachometer and faults |
| `commands.csv` | Requested `/drive` and observed gated `/ackermann_cmd` commands |
| `summary.json` | Observer grades and notes per hold, diagnostics, per-command counts and exploratory minimum |

Normal exit seals the raw directory read-only. Keep subsequent analysis outside
it. An interrupted process may leave an incomplete collection; preserve it and
use a new run. These are standalone physical experiment files, not inputs to
the simulator benchmark manager's `analyze` command. Source file hashes are
saved with the configuration.

The imported `vesc_to_odom` hard-clamps speeds below 0.05 m/s to zero. This runner
therefore derives **unclipped wheel speed** from raw `/sensors/core` ERPM using
the reviewed gain. Do not interpret `/odom == 0` as proof of rest near this limit.
ERPM can be an unreliable indicator of actual chassis motion at very low speed;
the human observation remains decisive.

For each measured window the diagnostics report time-weighted mean wheel speed,
tracking RMSE, speed standard deviation (oscillation amplitude), the fraction of
time below 0.01 m/s, and sample coverage. Breakaway diagnostics include startup;
smooth diagnostics exclude the fixed settling interval. They do not smooth away
stop/start behavior or interpolate across missing-data gaps. High ripple or
stopped fraction can support a `jerky`/`intermittent` observation but never set its
grade automatically. The runner requires fresh, advancing timestamps from raw
telemetry, LiDAR, joystick and the gate, and stops on invalid/stale inputs,
unexpected gate output, graph conflicts, electrical bounds or exhausted travel.
Driver firmware failures and obstacles outside the checked scan sector still
require the established physical safety measures.

Report a small table of tested command, valid repeats, movement successes,
smooth grades, uncertainties and notes. Preserve `unsure` separately and exclude
aborted trials. In each sweep, list the last smooth command and the first jerky,
intermittent or stalled command. Report non-monotonic observations rather than
forcing a single transition. The JSON minimum is the lowest tested command with
all requested repeats graded successful; **one scouting success is not reliable
threshold validation**. Confirm the selected command in independent runs under
representative conditions and keep a practical margin above the observed boundary.

Five successes out of five is an exploratory observation. For an optional formal
95% one-sided lower confidence bound of 95% start success, a preselected command
needs 59 independent successes with zero failures under a fixed condition
(`0.05**(1/59)` is about 0.9505). This calculation follows the binomial model;
reusing the speed-selection trials or strongly correlated repeats does not give
that assurance. See [NIST exact binomial confidence limits](https://itl.nist.gov/div898/software/dataplot/refman2/auxillar/exacbici.htm).
No such assurance is claimed by the runner.

## Validation boundary

Synthetic tests exercise state transitions, observer precedence, descending
holds, fresh-rest confirmation, invalid samples, travel limits and aborts.
ROS tests use an isolated localhost domain and fake sensors/converter peers.
They do not establish real motor thresholds, calibration, physical stopping
distance or safe operation. Collect and review physical-car observations before
using any resulting minimum in a driving controller. This change does not set a
minimum speed, add a launch boost or alter race defaults.

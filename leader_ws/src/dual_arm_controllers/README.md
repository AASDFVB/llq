# dual_arm_controllers (ROS 2 Jazzy)

Plugin: `dual_arm_controllers/GravityController` (`controller_interface::ControllerInterface`).
This package does not open CAN devices or run a hardware thread. Controller manager owns scheduling;
set its `update_rate: 200`. Do not add a controller-local timer.

## Interfaces and status authority

For each configured joint the controller claims five command interfaces
`JOINT/{position,velocity,kp,kd,effort}` (35 total) and reads
`JOINT/{position,velocity,effort,valid,feedback_age,error_code,temperature}` (49 total). Feedback age is seconds,
position radians, velocity rad/s, effort Nm, temperature degrees C. In default strict mode,
`valid` must equal 1 and
`error_code` must equal 1 (`DM ERR_ENABLED`; raw 0 means disabled and is rejected for control); all six samples and diagnostics must be finite, with
`0 <= feedback_age <= feedback_timeout`. A failed optional read is replaced with NaN, not cached.
Hardware must calculate age from actual receive time even when re-exporting unchanged position.

Default topics are `/leader/status` (`dual_arm_interfaces/msg/LeaderStatus`) and
`/leader/joint_states` (`sensor_msgs/msg/JointState`). Both messages represent this update's feedback,
not the commanded effort. They have identical header timestamps; both realtime-publisher slots must
be acquired with trylock before either is submitted. Congestion drops the pair, never waits. Fault
updates submit `fault=true` and every `valid=false` when slots are available. Consumers must ALSO
apply their own receive timeout: delivery of a final fault sample is best-effort. No timer republishes
old state as valid. A separate joint-state broadcaster, if desired, must use e.g.
`/leader/raw_joint_states`; mirrors should match only the controller's authoritative stamped pair.

## Configuration (read on configure, not live tuning)

- `joints`: six unique names, default `j0_joint` ... `j5_joint`.
- `model_path`: required URDF filesystem path, parsed by Pinocchio with a fixed base.
- `gravity_gains`: six nonnegative finite positive-position branch values, default all 1.
- `gravity_gains_negative`: optional six nonnegative finite negative-position branch values;
  default empty means copy `gravity_gains` at configure time (preserves old behavior).
- `gravity_phase`: six finite signed rad offsets, default all zero; only gravity model
  evaluation uses `q + gravity_phase`, not feedback publication, target latching or gain selection.
- `kp`: six nonnegative finite joint-space MIT position gains, default all 0.
- `kd`: six nonnegative finite joint-space MIT velocity gains, default all 0.2.
- `effort_limits`: **required** six positive finite joint-space Nm limits.
- `ramp_seconds`: finite, nonnegative, default 4. Zero disables ramp.
- `feedback_timeout`: positive finite seconds, default 0.1.
- `reference_runtime`: bool, default false. When true, activation and updates consume finite
  cached q/v/effort, including hardware's configure-time register position. `valid`, age (even
  infinity), ERR (including 0), and temperature do not gate control. A failed q/v/effort handle
  read becomes NaN and still faults: this is a necessary model/encoding representation constraint,
  not literal parity with every reference failure. Diagnostic field read failures alone do not
  stop control. Published `status.valid` still uses the complete strict health/freshness check;
  actual age/ERR are not rewritten and invalid published status does not stop reference control.
  See the reference command policy below. Seven-axis model/calibration/tuning are retained.
- `status_topic`: default `/leader/status`.
- `joint_states_topic`: default `/leader/joint_states`.

The model must have exactly six actuated scalar DoFs and the configured joint names; duplicate,
missing, extra, and multi-DoF joints are rejected. Fixed joints are allowed. q/v are mapped by name,
not by URDF traversal order. Continuous revolute joints use Pinocchio's `(cos(q), sin(q))` coordinates;
hardware is responsible for physical travel bounds.

There is exactly one mode: status `mode` is always `gravity`, including faults (check the separate
`fault` flag). No mode service or runtime mode switching exists. The following lifecycle/formula
and estimated-total admission describe **default strict mode**. Activation reads fresh healthy
feedback, latches actual joint positions once as `qtarget`, resets the ramp, and initializes position
to that target with velocity, kp, kd and FF all zero. Moving the arm does not relatch the target;
reactivation does. Default kp=0 makes the target inert while motor-side kd provides damping.

For axis i:

```
w        = clamp((q[i] + 0.1) / 0.2, 0, 1)
gain     = w * gravity_gains[i] + (1-w) * gravity_gains_negative[i]
ramp     = ramp_seconds == 0 ? 1 : clamp(elapsed / ramp_seconds, 0, 1)
position = qtarget[i]
velocity = 0
kp_cmd   = ramp * kp[i]
kd_cmd   = ramp * kd[i]
FF       = clamp(ramp * gain * g(q + gravity_phase)[i], -effort_limits[i], effort_limits[i])
total    = kp_cmd * (qtarget[i] - q[i]) - kd_cmd * v[i] + FF
```

The controller sends PD gains to the motor's built-in MIT loop; it does not add host-side PD or
damping into FF. Before writing any axis, the complete vector and estimated MIT **total** torque
are validated against effort limits using current actual q/v. An over-limit or nonfinite total is a
latched fault, **not** saturation disguised by reverse FF that cancels PD. Only gravity FF is clamped.
The motor's faster loop and later feedback can differ from this estimate, so hardware must enforce
its own defensive total-torque/range checks and motor limits. Joint/motor gain conversion, including
the transmission `a^2` factor for kp/kd, belongs exclusively to hardware, not this controller.
Hardware also checks total torque after MIT wire quantization/decoding. A command exactly at the
configured limit may therefore be conservatively rejected if quantization crosses that limit;
leave margin rather than widening the safety-check tolerance.

### Opt-in reference runtime command policy

`reference_runtime=true` follows the reference cached-state gravity/write flow, with explicit user
exceptions: the six-axis model, phase/gain/effort tuning, configured KP/KD, and **±6.28 rad**
soft-limit threshold are retained rather than copying the reference six-axis/zero-gain/±pi values.
Each update commands `position=q_current`, velocity zero, and the configured KP/KD **without** a
gain ramp. Only gravity FF ramps using real `std::chrono::steady_clock` elapsed time since activation
(not accumulated update periods); `ramp_seconds <= 1e-6` means immediate full gravity, as in reference.
Gravity uses the same sign blend/phase and is clamped to each `effort_limits[i]` first. Then add:

```
over = abs(q[i]) - 6.28 - 0.02
spring = over > 0 ? -sign(q[i]) * min(over * 8, 3) : 0
FF = gravity_clamped + spring
```

The spring is not ramped or re-clamped to joint gravity limits. There is no host-side estimated
PD+FF total-torque rejection in this mode; final motor MIT effort saturation and calibrated
joint-to-motor position conversion belong to hardware. This is not a physical torque guarantee.
The fixed ±6.28 threshold reflects this user's six-axis configuration; it is not inferred from
arbitrary future hardware bounds. Activation may use configure-time q with age infinity/ERR0.
Published health remains strict even when runtime intentionally uses an invalid-status cache.

This is **not complete equivalence for every reference failure**: llq still requires a valid model
and interfaces at configure/activation, whereas reference may continue without gravity if model
loading fails. Nonfinite physical values/model arithmetic, invalid update periods, and failed
command handle writes remain latched faults because they cannot be represented/computed/written
reliably. Failed diagnostic reads alone do not fault reference control.

In strict mode, any invalid/stale feedback or over-limit estimated total torque faults. In both
modes, bad model output, nonfinite arithmetic, invalid period, or failed write latches fault,
attempts zero velocity/kp/kd/FF on all axes,
publishes invalid status and returns `ERROR`. Deactivation also zeroes velocity/kp/kd/FF. Both paths
**retain the finite latched position target**; zeroing position could violate a hardware travel range
that excludes zero. Recovery requires lifecycle reactivation with usable feedback under the selected
policy (fresh healthy feedback in strict mode). Activation rejects invalid configuration/model/
interfaces or unusable physical feedback. Configure conservative effort limits and hardware bounds;
strict mode has no spring, and reference mode has the fixed ±6.28 soft-limit spring above.

## Motion services (strict mode only)

Created at configure only when `home_enabled` is true, which `dual_arm_bringup` sets for a real
launch with `enable_home:=true` (strict mode; `reference_runtime` must be false). All are
`std_srvs/srv/Trigger`; `success=true` means *queued*, never *completed*.

| Service | Effect |
|---|---|
| `/leader/home` | Move to the software zero (`0 rad` of the configured offsets) |
| `/leader/record_point` | Store the current pose as point A (in memory only) |
| `/leader/goto_point` | Move to the recorded point A |
| `/leader/cancel_home`, `/leader/cancel_point` | Cancel a queued/running motion and latch the current pose |

Shared motion rules: a request is dropped unless every axis has `|v| <= 0.05 rad/s`; the goal must
lie inside `home_lower`/`home_upper`; the trajectory is a quintic minimum-jerk blend from the current
pose with `T = max(1, 2*max|dq|/0.75)` (peak reference speed <= 0.703125 rad/s); `kp=30`/`kd=2.0`
during motion while gravity feedforward continues; after the trajectory the goal is held 1 s, then
`target = current pose` and the configured gains are restored. Arrival is **time-based, not
measured**, there is no obstacle avoidance and no straight-line guarantee. The recorded point is lost
on restart. Any fault sets the motion state inactive and zeroes commands.

## First-fault evidence (no control-policy change)

Each activation resets a per-instance first-fault latch. On the first update fault, the controller
copies fixed-size evidence **before** safe zeroing, attempts the existing zero-command policy, then
emits one `[gravity_first_fault]` summary and six `[gravity_first_fault_axis]` records. Later
faulted updates still zero/publish/return ERROR but never repeat these diagnostic logs. ROS logging
can block on its backend: the fault log is bounded in record count, not a hard-real-time guarantee.
There is no healthy-cycle string formatting or new dynamic diagnostic allocation.

The summary includes reason (`readfeedbackinvalid`, `periodinvalid`, `modelfinite`,
`commandexception`, `interfacewritefailed`, `unknownexception`), control phase, axis/joint and failed
command-interface name when known, period, elapsed ramp time and the original exception `what()`.
A math exception additionally contains axis, q/v, target, requested/actual kp/kd, raw/clamped FF,
estimated total, effort limit and ramp. Unknown non-std exceptions are explicitly labeled.
Each axis record includes q/v/effort feedback/valid/age/error/temperature, the last **fully successful**
command vector, and the attempted vector. `attempted_valid=0` means the attempted vector was not
completed this cycle and its numeric fields must not be treated as this cycle's command. On partial
write failure the attempted vector is valid, but it is not evidence that all writes succeeded.
The snapshot precedes zeroing; it is not a measurement of motor-side torque or wire acceptance.

`first_fault()` is a read-only, controller-thread/host-test observation seam, not a synchronized
cross-thread telemetry API. Host tests cover invalid feedback, invalid period, math exceptions,
activation reset/first-failure retention and real Jazzy command-handle contention/failed writes.
No hardware is opened or activated by these tests. These diagnostics do not establish the cause of
any historical drop; preserve the first summary and all six axis records on the next separately
approved, controlled reproduction. Do not change gains, limits or calibration merely to induce it.

## Hardware-free tests

```
source /opt/ros/jazzy/setup.bash
colcon build --packages-select dual_arm_controllers
source install/setup.bash
colcon test --packages-select dual_arm_controllers
colcon test-result --verbose
```

Build package dependencies first if they are not installed. Tests exercise 35/49 interface claiming,
activation-only target latching, name-based mapping, deactivation/fault zeroing with retained target,
full MIT total-torque faulting, pure control math, analytic single-pendulum gravity, continuous
coordinates, reversed-name q/v mapping, and model mismatch without starting controller manager or
opening hardware.

### V3.2 legacy numerical parity

The offline `test/gravity_probe.cpp` executable invokes the exact C++ `GravityModel` linked by the
controller. `test/validate_v32_reference.py` checks the legacy gravity module's top level before
executing only its definitions (no legacy test runner, no hardware, no reference-project pycache).
For the copied V3.2 leader model, 129 poses (zero, 28 single-axis poses, 100 deterministic random
poses in [-2,2] rad) match the reference `ArmModel.gravity_torque` to maximum absolute error
**1.7763568394002505e-15 Nm**, RMS **3.0766922206251098e-16 Nm**. Tolerance is 1e-10 Nm.
The complete report, per-axis errors, and source/model SHA256 hashes are in
`test/v32_reference_result.json`. This compares URDF-space gravity without motor signs, offsets,
or tuned compensation gains; it does not validate physical wiring or calibration.

Reproduce after building with tests enabled, from the workspace root:

```
python3 src/dual_arm_controllers/test/validate_v32_reference.py \
  --reference /path/to/read-only/leader_pc/gravity_comp.py \
  --model src/dual_arm_description/urdf/leader.urdf \
  --probe build/dual_arm_controllers/gravity_probe \
  --output /tmp/v32_reference_result.json
```

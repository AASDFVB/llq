# dual_arm_teleop: policy and verification scope

This ament_cmake_python package installs `mirror_node` in `lib/dual_arm_teleop`.
Default `mock=true` never discovers or opens hardware, and never auto-enables or
starts following. Production serial use requires an explicitly selected
`follower_port`. Default `follower_transport=usb_cdc` strictly requires USB
identity `cafe:4001`; opt-in `wireless_uart` supports an explicitly identified
USB radio UART. Both reject the leader USB `2e88:4603` before opening, use a
character-device `st_rdev` process lock (shared across aliases), and request
pyserial `exclusive=True`. No port is guessed. Do not use tests or project tools
to connect to real devices.

## Verification (no hardware required)

From this package directory:

```sh
PYTHONPATH=. python3 -m pytest -q tests
PYTHONPATH=. python3 -m pytest -q tests/test_dynamic_trajectory.py
```

The deterministic dynamic trajectory test drives the actual `MirrorCore`,
`SampleMatcher`, and `MockFollowerLink`, with seven distinct nonzero URDF leader
coordinates, independently permuted message names, mixed mapping signs and
nonzero offsets. It verifies:

- exact source-stamp matching and name-based ordering;
- axis 4/6 targets remain at the measured positions latched at follow start,
  despite moving leader coordinates;
- fresh but motionless actual feedback keeps ALIGNING even after the internal
  target reaches the mapped target; measured error must reach <=0.03 rad;
- an additional 400 samples (8 seconds at 50Hz) of asymmetric sinusoidal motion
  stay FOLLOWING, obey <=0.005 rad/cycle, and have simulated actual tracking
  error <0.03 rad under this mock's idealized response;
- a replayed leader stamp is rejected without refreshing accepted state and
  causes latched STOPPED.

Other tests cover NaN/limits, stale data, 30-second alignment timeout, actual-dt
rate limits, status fault flags, ACK matching and deadlines, SET_TARGET NACK,
real Linux PTY byte transport, and real ROS-node callbacks with an in-memory ROS
transport facade. The adapter facade is not DDS integration. The bringup mock
smoke test verifies actual ROS wiring independently.

**Neither static zero-pose ROS smoke nor synthetic dynamic tests establish real
robot precision.** A static zero-pose smoke only demonstrates lifecycle and
message/service wiring; it does not exercise asymmetric mapping or trajectory
accuracy. The dynamic test establishes the stated policy under a known simulated
response, not encoder calibration, motor feedback accuracy, physical following,
serial queue latency, or mechanics. Hardware precision needs separately approved
measured feedback experiments, never automatic connection by these tools.

## Follower STATUS freshness limitation

The preserved firmware STATUS frame has positions/state/flags but **no source
sample timestamp or monotonic generation counter**. `FollowerSample.received_at`
is the host monotonic time when a valid STATUS frame is parsed. Only actual
STATUS reception updates it: polling and GET_STATUS ACK do not. The 200ms rule is
therefore a **host reception-age check**, not a proof that the underlying encoder
sample was generated within 200ms.

A queued old STATUS byte stream may be received and stamped locally as new;
multiple STATUS frames in one read may have close reception times. CRC proves
frame integrity, not feedback generation age or anti-replay. Healthy state/flags
and position limits are still checked, but cannot resolve this protocol
limitation. Stronger end-to-end freshness requires a firmware protocol extension
with source timestamp/generation counter and a documented clock/sequence policy;
this migration deliberately does not modify firmware or claim that guarantee.

## ROS behavior

Subscriptions: `/leader/joint_states` and `/leader/status` must have exactly the
same header stamp and configured seven joint names. Leader coordinates are URDF
coordinates; only the cross-arm mapper applies signs and offsets. The only valid
leader mode is exactly `gravity`: gravity compensation plus motor-internal MIT
KP/KD. Legacy leader modes `passive` and `hold`, and all other mode values, are
rejected; an unhealthy status triggers ESTOP even before matching joint positions
arrive. `LeaderSample` also defaults to `gravity`. `fault` must be false, and raw
DM error codes 0/1 are accepted as normal. Each axis must have valid, finite,
sufficiently fresh feedback.

Follower `hold_joints=[4,6]` (zero-based indices) is independent of the leader
mode: those follower targets remain latched to measured positions at follow start.
This follower hold behavior and the ALIGNING/FOLLOWING safety interlocks remain
unchanged; it is not a leader `hold` mode.

Publishers: `/follower/joint_states`, `/teleop/state` (JSON including state,
reason, per-axis tracking_error, max_tracking_error, healthy, and target).

Private services:

- `~/enable` SetBool: explicit enable/disable, no auto-follow. `false` is an
  explicit torque disable and may not be gravity-safe.
- `~/follow` SetBool: `true` requests ALIGNING only with fresh healthy leader and
  enabled follower STATUS. `false` requests ESTOP freeze and latches STOPPED,
  **not** torque disable.
- `~/estop` Trigger: best-effort CMD_ESTOP and local STOPPED latch.
- `~/reset` Trigger: success means reset was submitted, not already completed.
  Matching RESET_STOP ACK and a newly received healthy STATUS are required to
  return to IDLE; reset never auto-follows. Observe `/teleop/state` for completion.

Any detected fault makes a best-effort explicit ESTOP attempt and latches locally.
Shutdown cancels the timer, freezes best effort, and closes the link.

## Parameters

| Parameter | Default |
|---|---|
| `mock` | `true` |
| `follower_port`, `follower_baud` | empty string, `115200` |
| `follower_transport` | `usb_cdc` (`wireless_uart` must be explicitly selected) |
| `follower_target_hz`, `follower_status_hz` | `50.0`, `20.0` |
| `joint_names`, `follower_joint_names` | `joint1` ... `joint7` |
| `mirror_sign`, `mirror_offset` | seven `1.0`, seven `0.0` |
| `hold_joints` | `[4,6]` (zero-based indices) |
| `leader_limit_lo` | `[-6.28,-4.712,-6.28,-6.28,-6.28,-6.28,-6.28]` |
| `leader_limit_hi` | `[6.28,0.0,6.28,6.28,6.28,6.28,6.28]` |
| `follower_limit_lo`, `follower_limit_hi` | seven `-6.3`, seven `6.3` |
| `leader_timeout`, `follower_timeout` | `0.2`, `0.2` seconds |
| `max_velocity`, `max_step` | `0.25` rad/s, `0.005` rad |
| `align_tolerance`, `align_timeout` | `0.03` rad, `30.0` seconds |

Follower timeout, velocity, step, alignment tolerance and alignment timeout are
hard-capped at the defaults (smaller positive configured values are allowed).
The safety timer remains fixed at 50Hz. Targets are computed only at the selected
`follower_target_hz` (positive, <=50), not computed at 50Hz and dropped: the latter
would accumulate unsafe wire steps. `follower_status_hz` is positive and <=20.
Supply parameters through standard ROS parameter files/launch; there is no custom
`config_file` parameter.

## Experimental wireless UART: identify first, budget before enabling

`wireless_uart` opens only the explicit `follower_port` at `follower_baud`
(default 115200). Before any control, including ESTOP, it sends **only one
read-only GET_STATUS probe**. An asynchronous 1-second handshake requires a CRC-valid
STATUS frame with exactly 66 payload bytes and the probe's matching sequence.
ACK alone, wrong sequence, corrupt frames and arbitrary serial data cannot unlock
control. State/reason/flag encoding is validated; informational flag `0x08`
(uncalibrated) is accepted, while all existing MirrorCore health interlocks remain.
Handshake timeout or malformed matched STATUS requires explicit close/reopen;
there is no mutating probe, auto-enable, auto-follow or automatic control retry.
CRC and sequence matching identify the compatible protocol, **not cryptographic
identity/authentication**; confirm the adapter and remote wiring yourself. A stopped
or fault STATUS can identify the protocol, but cannot make follow healthy. Reason 4
(hard firmware I/O fault) remains outside the reset-recoverable reasons 0..3.

The separate bringup `mirror.wireless.yaml` is an **experimental high-throughput
profile**, not support for the reference measured 680 B/s radio mode. It leaves the
existing `mirror.yaml` unchanged and requires explicit port override. It selects
10Hz target/STATUS, seven-axis 1:1 mapping (`hold_joints: []`), 0.05 rad/s and
0.005 rad maximum target step. At 100ms cadence, these limits agree; timer delays
remain capped to 0.005 rad, never catch-up bursts. The 50Hz host safety timer and
**200ms maximum follower reception age are not relaxed**. Firmware must emit
STATUS only on GET_STATUS (no additional periodic flood), echo request seq, and use
the coordinated 300ms target watchdog. Host feedback expiry is independent.

Application-byte budget (radio overhead/retransmissions excluded):

- Existing 20Hz STATUS + 50Hz TARGET: `72*20 + 35*50 = 3190 B/s`, before
  GET_STATUS requests and ACKs; with 6-byte GET and 8-byte target/GET ACKs,
  approximately **3870 B/s** aggregate.
- Wireless 10/10: `72*10 + 35*10 + 6*10 + 8*10 + 8*10 = 1290 B/s`
  aggregate (at least 1130 B/s even without ACKs).
- Just 10Hz full STATUS is **720 B/s**, already above 680 B/s; reducing both
  streams to fit 680 B/s approaches or exceeds the 200ms feedback safety window.

Recommended prerequisite: configure the radio's high-throughput operating mode
and **measure >=5 KB/s full-duplex application capacity with bounded latency**
before any approved enable/follow experiment; baud=115200 alone does not establish
radio capacity. Ensure feedback reception stays <200ms under interference and
control traffic. The 680 B/s mode is unsupported by this unchanged protocol and
safety policy. A compact status protocol would require a separately reviewed
firmware/host protocol change; this work deliberately does not change CRC or
silently weaken freshness. No hardware validation is claimed.

# robstride_ros2

An unofficial, community-maintained ROS 2 `ros2_control` hardware component for
RobStride actuators using the RobStride private CAN protocol.
CAN frames are exchanged through `can_msgs/msg/Frame` topics. The core packages
depend on `can_msgs` and do not require a specific SocketCAN bridge.

This project is not affiliated with or endorsed by RobStride. The protocol and
model profiles were checked against the English manuals in RobStride's official
[`Product_Information`](https://github.com/RobStride/Product_Information)
repository. A Japanese README is available as
[`doc/README.ja.md`](doc/README.ja.md).

## Features

- One `ros2_control` SystemInterface for multiple actuators on one CAN bus
- Per-joint MIT, PP, CSP, velocity and current modes
- Different command modes for different motors at the same time
- Model profiles for RS00, RS01, RS02, RS03, RS04, RS05, RS06, and EL05
- Motor feedback for position, velocity, torque, temperature, and faults
- Startup parameter readback and motor-enable confirmation
- Feedback timeout handling and repeated stop commands during shutdown
- Persistent transmit failure propagation to the `ros2_control` lifecycle
- A nonzero motor-side CAN watchdog configured on every activation
- CAN traffic, command-coalescing, and per-motor feedback diagnostics

## Upgrading from 0.3.x to 0.4.0

Rebuild the four packages and any C++ clients together. Existing MIT descriptions
keep their default behavior and plugin ID. Kilted has reached end of life and
is no longer tested. See [per-joint control modes](#per-joint-control-modes-experimental-beyond-mit)
before opting in to the experimental modes. The supplied example and Xacro
interface macro target MIT. Declare other joints directly, disable
`set_zero_on_activate` system-wide and verify firmware behavior and CAN load
on your hardware. The mixed-mode tests use simulated motors.

## Upgrading from 0.2.x to 0.3.0

Out-of-range commands now fail the complete multi-joint command batch instead
of being clamped. Correct the command and reactivate the hardware/controller;
position activation also requires fresh feedback within the operational limits.

The example now enables `set_zero_on_activate`, redefining mechanical zero at
each hardware activation. The driver's default remains `false`. Review this
setting before using the example on a robot with an existing calibrated reference.
The plugin identifier and automatic Run-mode recovery policy are unchanged.
See the [changelog](CHANGELOG.rst) for the full changes and remaining limitations.

## Package structure

The repository contains four ROS 2 packages:

| Package | Responsibility |
|---|---|
| `robstride_driver` | Private protocol and `can_msgs` topic transport |
| `robstride_ros2_control` | `ros2_control` Hardware Component |
| `robstride_examples` | Controller configuration and example launch |
| `robstride_ros2` | Installs the complete set of packages |

The plugin identifier `robstride_ros2/RobStrideSystem` remains compatible with
existing robot descriptions.

## CAN bridge compatibility

`robstride_driver` and `robstride_ros2_control` communicate only through
`can_msgs/msg/Frame` topics. They can be used with any CAN bridge that provides
compatible transmit and receive topics.

`robstride_examples` is the only package that directly depends on
[`ros2_socketcan`](https://github.com/autowarefoundation/ros2_socketcan), because
its example launch starts that bridge. The aggregate `robstride_ros2` package
installs the examples as well. To install only the bridge-independent Hardware
Component and driver, build through `robstride_ros2_control`:

```bash
colcon build --packages-up-to robstride_ros2_control --symlink-install
```

## Supported ROS 2 distributions

The same source branch targets all currently supported ROS 2 distributions.
CI is configured to build and test every row independently with its Tier 1
Ubuntu platform.

| ROS 2 distribution | Ubuntu |
|---|---|
| Humble | 22.04 (Jammy) |
| Jazzy | 24.04 (Noble) |
| Lyrical | 26.04 (Resolute) |
| Rolling | 26.04 (Resolute) |

No distribution-specific source branch is required.

Rolling follows current upstream development and can introduce incompatible
API changes before the next stable ROS 2 release. The Rolling CI job is the
compatibility signal for the exact source revision being tested.

## Protocol and firmware assumptions

This package uses the 29-bit extended-frame private protocol documented in the
official RobStride manuals. The motor must therefore be configured for the
private protocol, not CANopen or the separate 11-bit MIT protocol. The listed
EL05 and RS-series profiles use the common command and feedback formats defined
in those manuals.

The profile limits below are the ranges used to encode and decode CAN values,
not recommended mechanical operating limits. Apply tighter joint, velocity, and
effort limits in your robot description when required.

| Model | Position | Velocity | Torque | Kp | Kd |
|---|---:|---:|---:|---:|---:|
| RS00 | +/-4 pi rad | +/-33 rad/s | +/-14 Nm | 0..500 | 0..5 |
| RS01 | +/-4 pi rad | +/-44 rad/s | +/-17 Nm | 0..500 | 0..5 |
| RS02 | +/-4 pi rad | +/-44 rad/s | +/-17 Nm | 0..500 | 0..5 |
| RS03 | +/-4 pi rad | +/-20 rad/s | +/-60 Nm | 0..5000 | 0..100 |
| RS04 | +/-4 pi rad | +/-15 rad/s | +/-120 Nm | 0..5000 | 0..100 |
| RS05 | +/-4 pi rad | +/-50 rad/s | +/-5.5 Nm | 0..500 | 0..5 |
| RS06 | +/-4 pi rad | +/-50 rad/s | +/-36 Nm | 0..5000 | 0..100 |
| EL05 | +/-4 pi rad | +/-50 rad/s | +/-6 Nm | 0..500 | 0..5 |

## Installation

Install the package in the `src` directory of a workspace for one of the
supported distributions, then resolve dependencies and build it:

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to robstride_ros2 --symlink-install
source install/setup.bash
```

Bring up the SocketCAN interface before launching the example. RobStride's
private protocol uses 1 Mbit/s CAN and extended frames:

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 up
```

## Example launch

The example uses motor CAN ID 1 with the EL05 profile and starts the position
controller. The canonical package is `robstride_examples`:

```bash
ros2 launch robstride_examples robstride_example.launch.py interface:=can0
```

Inspect the loaded hardware and feedback:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /joint_states
```

Send a position command in radians:

```bash
ros2 topic pub --rate 20 \
  /robstride_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.2]}"
```

## Hardware parameters

Place these parameters inside the `<hardware>` element of the `ros2_control`
description.

| Parameter | Default | Description |
|---|---:|---|
| `host_can_id` | `253` | Host CAN ID in the range `0..255` |
| `can_tx_topic` | `to_can_bus` | Outgoing `can_msgs/msg/Frame` topic |
| `can_rx_topic` | `from_can_bus` | Incoming `can_msgs/msg/Frame` topic |
| `can_rx_qos_depth` | `32` | Reliable, volatile feedback QoS depth (`1`–`4096`); increase for large motor groups |
| `feedback_timeout_ms` | `3000` | Maximum time without motor feedback before returning ERROR |
| `fail_on_feedback_timeout` | `true` | Stop the hardware when feedback times out |
| `transmit_failure_timeout_ms` | `1000` | Grace period before a missing transmit endpoint or stalled sender returns ERROR |
| `run_mode_recovery_timeout_ms` | `500` | Time allowed for an active motor to recover to Run mode before returning ERROR |
| `run_mode_recovery_retry_interval_ms` | `100` | Minimum interval between automatic enable retries |
| `clear_faults_on_activate` | `true` | Clear motor faults during activation |
| `set_zero_on_activate` | `false` | Set the current motor position as mechanical zero |
| `shutdown_stop_repetitions` | `3` | Number of zero and stop commands sent at shutdown |
| `shutdown_stop_interval_ms` | `20` | Delay between repeated shutdown frames |
| `shutdown_confirmation_timeout_ms` | `300` | Wait for Reset mode feedback; `0` disables confirmation |
| `startup_connection_timeout_ms` | `3000` | Wait for the CAN bridge topic endpoints |
| `startup_confirmation_timeout_ms` | `500` | Per-attempt parameter and enable confirmation timeout |
| `startup_retries` | `3` | Number of startup parameter and enable attempts |

While active, the hardware monitors each motor's operating state. If an MIT motor
unexpectedly leaves Run mode, the component logs a warning and attempts to
enable it again. Commands resume after Run mode is confirmed. If recovery does
not complete within `run_mode_recovery_timeout_ms`, the hardware reports an
error and stops all motors.

The transmit path is also monitored while the hardware is active. A temporary
loss of the CAN bridge's transmit topic endpoint produces a throttled warning.
If the endpoint remains unavailable, or the transmit worker makes no progress,
for `transmit_failure_timeout_ms`, `write()` returns ERROR to `ros2_control`.
An unexpectedly stopped transmit worker returns ERROR immediately.

Minimal example using the default settings:

```xml
<hardware>
  <plugin>robstride_ros2/RobStrideSystem</plugin>
</hardware>
```

## Per-joint control modes (experimental beyond MIT)

Select `control_mode` at configuration time. MIT remains the default. Use a direct
joint declaration for other modes. Keep all three standard state interfaces.

| control_mode | Required command interfaces | Required mode parameters |
|---|---|---|
| `mit` | position, velocity, effort | `kp`, `kd` |
| `pp` | position | `limit_cur`, `vel_max`, `acc_set` |
| `csp` | position | `limit_cur`, `limit_spd` |
| `velocity` | velocity | `limit_cur`, `acc_rad` |
| `current` | current | `limit_cur` |

Speeds and accelerations use motor rad/s and rad/s². Positive `limit_cur` is in A.
For current control use a forward command controller with `interface_name: current`.
The driver applies direction and the current limit in software, without gearing
or torque conversion. Effort feedback remains in Nm.

PP and CSP read `mechPos` on activation and pair each transmitted target with
a Type 17 read. Account for the extra request and response in CAN bus sizing.
Specify both joint position limits for travel beyond the default Type 2 range.
Releasing the position controller holds the latest measurement. Other parameter
modes command zero when unclaimed. The numbers below illustrate the syntax only.

```xml
<joint name="lift">
  <param name="model">EL05</param>
  <param name="can_id">3</param>
  <param name="can_timeout_ticks">4000</param>
  <param name="control_mode">csp</param>
  <param name="limit_cur">2</param>
  <param name="limit_spd">3</param>
  <param name="command_position_min">-25</param>
  <param name="command_position_max">25</param>
  <command_interface name="position"/>
  <state_interface name="position"/>
  <state_interface name="velocity"/>
  <state_interface name="effort"/>
</joint>
```

Keep `set_zero_on_activate` false if any joint uses a parameter mode. Before
enabling, the driver requires Reset and readback of the initial target and
readable limits. Check firmware support for writes in Reset. PP speed and
acceleration and velocity acceleration are write-only on EL05. They are sent
after Enable and cannot be verified by readback. A mixed system makes one
enable attempt. Parameter modes require fresh feedback regardless of
`fail_on_feedback_timeout`. Faults, loss of Run or missing feedback require
reactivation. No automatic parameter save is sent.

## Joint parameters

Each `<joint>` requires its own motor settings.

| Parameter | Default | Description |
|---|---:|---|
| `can_id` | required | Unique motor CAN ID in the range `1..255` |
| `can_timeout_ticks` | required | Nonzero motor-side CAN watchdog; 20,000 ticks equals 1 second |
| `model` | custom | Known model name or `custom` (explicit numeric limits) |
| `position_min/max` | required for custom | CAN encoding range in radians |
| `velocity_min/max` | required for custom | CAN encoding range in rad/s |
| `effort_min/max` | required for custom | Motor-side effort command limits in Nm |
| `effort_wire_min/max` | effort limits | Motor-side CAN encoding range in Nm |
| `kp_max` / `kd_max` | required for custom | Gain encoding limits |
| `kp` / `kd` | MIT only | Gains used for position and velocity command interfaces |
| `direction` | `1` | Joint direction; either `1` or `-1` |
| `gear_ratio` | `1.0` | Additional protocol-side rotations per ROS joint rotation |
| `position_offset` | `0.0` | ROS joint position offset in radians |
| `command_position_min/max` | full position range | Operational position-command limits in ROS joint radians |
| `command_velocity_min/max` | full velocity range | Operational velocity-command limits in ROS joint rad/s |
| `command_effort_min/max` | derived from effort limits | Operational effort-command limits in ROS joint Nm |

`gear_ratio` is an additional transmission transform for the surrounding robot.
It is not the actuator's built-in reduction ratio. Leave it at `1.0` when the
private-protocol angle already represents the actuator output used as the ROS
joint position.

Effort follows the same ideal transmission convention: motor command effort is
ROS joint effort divided by `gear_ratio`, and ROS joint feedback effort is motor
feedback effort multiplied by `gear_ratio`. `direction` is applied to both
directions of the conversion. Transmission efficiency is not modeled.

Numeric parameters must contain a complete, finite value; trailing text and
embedded whitespace are rejected. Surrounding whitespace and a leading `+` are
accepted. Integer parameters reject a minus sign, including `-0`. CAN IDs and
`can_timeout_ticks` retain decimal, `0x` hexadecimal, and leading-zero octal
notation; other integer parameters are decimal. Timeouts and retry counts are
limited to `2147483647`; only the shutdown interval and shutdown confirmation
timeout permit zero. `can_timeout_ticks` must be `1`–`4294967295`.

Except for PP/CSP multi-turn position, the optional `command_*` limits let a robot use a narrower operating envelope
without changing the motor model's CAN encoding ranges. They are expressed in
ROS joint coordinates. Configuration fails if a limit is non-finite, reversed,
or falls outside the corresponding CAN range after applying `direction`,
`gear_ratio`, and `position_offset`.
Velocity and effort ranges (both operational limits and CAN ranges) must include
zero so neutral commands remain within the configured limits.
Zero may be either boundary. Position ranges do not have this requirement.

Position control activation requires recent, finite position feedback inside
`command_position_min/max`. This is checked both when preparing and when applying
the mode switch; a rejected switch leaves the previous mode unchanged. The
initial position target is the latest measured position, not a limit boundary.
The feedback must be newer than `feedback_timeout_ms` even if
`fail_on_feedback_timeout` is disabled. Position transforms use the same strict
joint-coordinate boundary checks during configuration, mode activation and
command submission. A forward-transform boundary overshoot may be snapped to
the motor endpoint only within eight adjacent `double` values; transforms that
need a larger correction or collapse the joint range are rejected. This does
not widen operational command limits or accept an adjacent outside joint value.
Once active, a position, velocity, or effort command outside its `command_*`
range (or the transformed motor range) is rejected, never clamped. The entire
multi-joint CAN command batch is withheld, queued motion commands are cleared,
and `write()` returns an error to ros2_control. Correct the command and
reactivate the hardware/controller; do not rely on a clipped target.

An MIT joint must export all three command interfaces and the three required
state interfaces. `temperature` and `fault` are optional state interfaces:

```xml
<command_interface name="position"/>
<command_interface name="velocity"/>
<command_interface name="effort"/>

<state_interface name="position"/>
<state_interface name="velocity"/>
<state_interface name="effort"/>
<state_interface name="temperature"/>
<state_interface name="fault"/>
```

## Model profile macros

Known models resolve their protocol ranges from `robstride_driver`. Set the joint
parameter `model` to `RS00`–`RS06`, `EL05`, or `EduLite05`; numeric protocol
limits can be omitted. Supplied numeric limits must exactly match that model.
Use `command_*` limits for tighter robot operating limits.

For custom hardware, set `model` to `custom` and supply the numeric protocol
limits listed above. Omitting `model` preserves the existing explicit-limit
configuration. Gains and watchdog settings remain required.

Existing macro names and arguments remain supported. The old include path in
`robstride_examples` forwards to the production package. Expanded Xacro now
contains `model` instead of numeric protocol ranges and requires this driver
version or newer.

The predefined macros are in
[`robstride_ros2_control/description/robstride_motor_profiles.xacro`](robstride_ros2_control/description/robstride_motor_profiles.xacro).

| Model | Macro | Default watchdog ticks |
|---|---|---:|
| RS00 | `robstride_rs00_params` | `4000` |
| RS01 | `robstride_rs01_params` | `4000` |
| RS02 | `robstride_rs02_params` | `4000` |
| RS03 | `robstride_rs03_params` | `4000` |
| RS04 | `robstride_rs04_params` | `4000` |
| RS05 | `robstride_rs05_params` | `4000` |
| RS06 | `robstride_rs06_params` | `4000` |
| EL05 | `robstride_edulite05_params` | `4000` |

Example:

```xml
<xacro:include filename="$(find robstride_ros2_control)/description/robstride_motor_profiles.xacro"/>

<joint name="wheel_joint_1">
  <xacro:robstride_edulite05_params
    can_id="1" direction="1" kp="20.0" kd="0.8"
    command_velocity_min="-5.0" command_velocity_max="5.0"
    command_effort_min="-2.0" command_effort_max="2.0"/>
  <xacro:robstride_joint_interfaces/>
</joint>
```

`kp` and `kd` are required macro arguments because they are active control
gains, not model defaults. Select and validate them for the robot mechanism and
load. The values above are examples only.

The common `4000` watchdog value is a package safety default, not a factory default.
The official manuals document `0` as the factory value, which disables the
watchdog, and `20000` ticks as 1 second. This package rejects zero so that loss
of host commands eventually forces the motor back to Reset mode.

## Controllers and command modes (MIT)

| Command interface | Controller type | Unit | Motor command behavior |
|---|---|---|---|
| position | `forward_command_controller/ForwardCommandController` (`interface_name: position`) | rad | position, Kp, and Kd |
| velocity | `forward_command_controller/ForwardCommandController` (`interface_name: velocity`) | rad/s | velocity and Kd; Kp is zero |
| effort | `forward_command_controller/ForwardCommandController` (`interface_name: effort`) | Nm | torque feed-forward; Kp and Kd are zero |

The hardware maps the active ROS command interface to the corresponding motor
command. A joint cannot claim more than one command interface at a time, but
separate joints may use different modes simultaneously.

Switch one joint group from position to velocity control:

```bash
ros2 run controller_manager spawner robstride_velocity_controller \
  --inactive --controller-manager /controller_manager

ros2 control switch_controllers \
  --deactivate robstride_position_controller \
  --activate robstride_velocity_controller \
  --controller-manager /controller_manager

ros2 topic pub --rate 20 \
  /robstride_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [1.0]}"
```

Use the same procedure with `robstride_effort_controller` for effort commands.

## CAN traffic diagnostics

While the Hardware Component is configured, the driver publishes standard
`diagnostic_msgs/msg/DiagnosticArray` messages on `/diagnostics` once per
second:

```bash
ros2 topic echo /diagnostics
```

The `robstride_driver/CAN traffic` entry reports transport health, transmitted
motion, recovery, and lifecycle/parameter transaction frames separately. It
also reports the number of motion commands replaced before transmission by the
latest-command-wins queue. Each `robstride_driver/<joint_name>` entry reports
motor mode, temperature, raw and decoded fault flags, recovery state and
attempt count, recognized feedback count, average feedback rate, current
feedback age, and maximum observed feedback age.

Diagnostic levels have the following meaning:

| Level | Motor entry | CAN traffic entry |
|---|---|---|
| `OK` | Feedback is current, no fault is set, and an active motor is in Run mode | Transport is healthy |
| `WARN` | No feedback yet, Run-mode recovery is active, or an active motor is outside Run mode | Endpoint loss is still within its grace period, or hardware is inactive |
| `ERROR` | Feedback is stale or a motor fault flag is set | A persistent transport failure affects active hardware |

Exceptions from receive callbacks, diagnostic providers/publication, and executor
work are contained at the transport thread boundary. A failure latches
`executor failed` health, disables active commands, wakes transaction waiters,
and makes active hardware reads and writes return `ERROR`. A one-shot transport
`ERROR` diagnostic is attempted without invoking the metrics provider; if ROS
publication is unavailable, health remains latched and stderr reports the failure.
Expected ROS context shutdown reports `ROS context shutdown` health and stops
transport service without reporting an executor exception (active hardware still
returns `ERROR` because service is unavailable). Transmit-thread exceptions likewise stop service, including
failures during worker setup before its first publication.

Lifecycle start/stop must be called serially by the owning thread, never from a
transport callback. Stop joins both threads before releasing ROS resources;
restart reaps any failed run before creating new threads. The executor uses a
finite idle wait rather than depending on cancellation during ROS shutdown.
This does not bound a callback or publisher that blocks indefinitely: stop still
waits for in-flight work, and no thread is detached. Transport failure cannot
guarantee that motor stop commands reach the CAN bridge.

The six fault flags in the normal motor feedback are decoded as undervoltage,
overcurrent, over-temperature, encoder fault, stall overload, and encoder
uncalibrated. The `fault_flags_raw` field remains available for firmware-level
troubleshooting. These names follow the private-protocol feedback definition in
the RobStride manuals linked below.

The rates are averages since the CAN transport was opened. They are measured
at the driver boundary, not inferred from the controller-manager update rate.
In particular, a requested controller rate is not necessarily the physical
per-motor CAN rate: when commands arrive faster than the transport sends them,
the pending command for that motor is replaced and the coalesced counter
increases.

For a multi-motor system, begin with a conservative update rate and observe the
diagnostics under representative load. A rising coalesced count, falling
per-motor feedback rate, or increasing feedback age indicates that the update
rate or other CAN traffic should be reduced. These values do not claim total
bus utilization: CAN bit stuffing, bitrate, motor response behavior, and
unrelated traffic are outside the driver's measured counters.

## Multiple motors

Give every motor a unique joint name and CAN ID, then group joints in controller
configuration. For example, IDs 1-4 can use velocity control while IDs 5-6 use
position control:

```yaml
wheel_velocity_controller:
  ros__parameters:
    joints: [joint_1, joint_2, joint_3, joint_4]

steering_position_controller:
  ros__parameters:
    joints: [joint_5, joint_6]
```

```bash
ros2 topic pub --rate 20 \
  /wheel_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [1.0, 1.0, 1.0, 1.0]}"

ros2 topic pub --rate 20 \
  /steering_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.2, -0.2]}"
```

## Timeout and shutdown behavior

| Setting | Behavior |
|---|---|
| `can_timeout_ticks` | The motor returns to Reset mode after host commands stop |
| `feedback_timeout_ms` | The hardware returns ERROR after motor feedback stops |
| `transmit_failure_timeout_ms` | Persistent transmit endpoint loss or a stalled sender returns ERROR |
| `shutdown_stop_repetitions` | Repeat the mode-specific shutdown sequence |
| `shutdown_confirmation_timeout_ms` | The hardware waits for Reset mode feedback |

On deactivation, shutdown, error, or destruction while active, the component
sends a stop command to every motor, preceded by a neutral frame only for MIT. If the ROS
transport cannot deliver those commands, the configured motor-side CAN
watchdog is the final fallback.

Command submission passes through several independently observable stages. A
controller update first replaces the latest value in the driver's local queue.
A successful ROS publication means the frame was handed to DDS while a bridge
subscriber was present; it does not by itself prove transmission on the
physical CAN bus or execution by the motor. Recognized motor feedback is the
end-to-end evidence available to this driver, and `feedback_timeout_ms` detects
its loss independently of transmit-path monitoring.

CI additionally exercises both directions of the topic transport through
`ros2_socketcan` and a Linux `vcan` interface. A simulated RobStride motor on
that bus verifies startup parameter confirmation, enable and motion feedback,
automatic Run-mode recovery, feedback timeout handling, and shutdown when stop
confirmation is missing. The fake keeps explicitly injected measured position
separate from captured commands: it does not model motion or teleport the shaft
when a zero-gain startup command arrives. Tests include startup outside operational
position limits and successful command activation after measured position returns
inside those limits.

The fake simulates the configured CAN watchdog using a monotonic clock and
50-microsecond ticks (20,000 ticks/second). Enable starts the deadline; addressed
motion commands refresh it. Parameter reads and traffic addressed to other motor
IDs do not. Expiry changes the fake to Reset and emits feedback if enabled.
Two-motor scenarios independently drop one motor's commands or feedback, verify
per-ID recovery routing, and check both settings of `fail_on_feedback_timeout`.
Polling has bounded deadlines; driver and worker-thread cleanup is RAII-managed,
including failed assertions. These software simulations are not hardware-in-the-loop
tests, a firmware-conformance claim, or evidence of physical safety. Real watchdog
timing, bus failures, motor dynamics, and safe mechanical behavior require hardware
validation.

Jazzy and Rolling CI also load the installed hardware plugin in a real
controller_manager and exercise forward command controllers through vcan.
These tests check position, velocity and effort commands at the fake motor,
independent feedback on `/joint_states`, mode switching, and hardware
deactivation/reactivation. See the [integration test instructions](robstride_examples/test/integration/README.md).

## License

[MIT](LICENSE)

## References

- [RobStride Product Information, revision `6ad12f5` (July 14, 2026)](https://github.com/RobStride/Product_Information/tree/6ad12f50006273b7ea4eea88980f927d97c22f0d)
- [`ros2_socketcan`](https://github.com/autowarefoundation/ros2_socketcan)

# robstride_driver

The motor profile registry in `src/motor_profile.cpp` owns the RS00–RS06 and
EL05 protocol ranges. `motor_profile()` exposes these to configuration clients;
unknown names are rejected. These ranges retain the values checked against the
RobStride English manuals dated July 13, 2026, linked in the source and repository
README. They describe CAN normalization, not recommended operating limits.

`robstride_driver` is the bridge-independent core library for RobStride
actuators using the documented 29-bit private CAN protocol. It provides frame
encoding and decoding, `can_msgs/msg/Frame` topic transport, motor lifecycle
commands, feedback monitoring, and Run-mode recovery.

The package does not open a SocketCAN interface and does not provide a
standalone ROS node. Applications configure the transmit and receive topics
through `robstride_ros2_control`, then connect any compatible CAN bridge. The
example package uses `ros2_socketcan`.

Public headers are installed under `robstride_driver/` and cover:

- protocol constants and command/feedback encoding;
- per-model and per-joint limits;
- CAN topic transport;
- motor activation, stop, watchdog, and feedback handling.
- lock-free snapshots of traffic counters and per-motor feedback timing.

`RobStrideDriver::metrics()` returns the measured transmit categories,
latest-command-wins motion-command replacement count, recognized receive
counts, transport health, and per-motor mode, temperature, decoded faults,
recovery activity, feedback rate, and age. The snapshot reads a consistent
atomic status sample per motor and does not acquire the transport worker or
driver state mutex. When the normal ROS topic transport is used, the same
information is published once per second as standard diagnostics on
`/diagnostics`.

While active, the driver distinguishes temporary topic endpoint loss from a
persistent transmit failure. Persistent endpoint loss, a stalled sender, or an
unexpectedly stopped worker is propagated through the Hardware Component's
`write()` result. Motor feedback timeout remains an independent end-to-end
check because DDS publication alone cannot prove physical CAN delivery or motor
execution.

Most users should integrate this library through the
[`robstride_ros2_control`](https://github.com/s2015-turtle/robstride_ros2/tree/main/robstride_ros2_control)
Hardware Component. See the
[repository README](https://github.com/s2015-turtle/robstride_ros2#readme) for
supported actuators, safety behavior, configuration parameters, and
installation instructions.

## Control mode implementation

- `include/robstride_driver/control_mode.hpp` defines run modes and command interfaces.
- `src/control_mode.cpp` dispatches validation and target construction. The driver
  owns the transport, locking, lifecycle, watchdog and startup confirmations.
- `src/control_modes/` holds the per-mode logic. PP and CSP share `position.cpp`.
  Settings in `before_enable` require readback. The write-only settings in
  `after_enable` are sent before the first active target.
- `test_mit`, `test_position`, `test_velocity` and `test_current` cover each mode
  family. `test_run_modes` exercises a mixed system using a ROS topic peer.

## Constructing control frames directly

The protocol helpers in `robstride_driver/protocol.hpp` follow the
[EL05 CAN 2.0 manual, section 4.3](https://github.com/RobStride/Product_Information/blob/main/Product%20Literature/CAN2.0/EL05/EL05User%20Manual260713.pdf).
Check model and firmware support before sending frames. For the high-level
driver set `JointData::run_mode` before initialization (default `RunMode::Mit`).
Set `current_limit` for every parameter mode, `speed_limit` for PP/CSP and
`acceleration` for PP/velocity. Set the joint operating limits independently.
Use `apply_command_modes()` to claim compatible interfaces. Stop the driver
if `update_state()` or `send_commands()` returns false.

| RunMode | Register 0x7005 | Target | Related parameters |
| --- | --- | --- | --- |
| Mit | 0 | Type 1 via `make_motion_command` | Per-frame gains |
| Pp | 1 | loc_ref (rad) | vel_max, acc_set |
| Velocity | 2 | spd_ref (rad/s) | limit_cur, acc_rad |
| Current | 3 | iq_ref (A) | Check motor current limits |
| Csp | 5 | loc_ref (rad) | limit_spd |

```cpp
namespace rs = robstride_driver;
const auto mode = rs::make_write_run_mode(7, 0xfd, rs::RunMode::Velocity);
const auto target = rs::make_parameter_target(7, 0xfd, rs::RunMode::Velocity, 1.5f);
```

These calls only build frames. The caller owns mode confirmation, enable,
limits, watchdog, feedback and shutdown. Use motor-side units and validate
limits before encoding. Current in amperes cannot directly substitute for
joint effort in Nm. Configure PP speed and acceleration before motion.
`make_parameter_target` returns an empty optional for MIT, unknown modes
or non-finite targets. A float position target does not extend the Type 2
feedback range. Verify multi-turn position separately, for example with a
Type 17 read of `kIndexMechPos` on supported firmware.

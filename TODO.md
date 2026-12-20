# TODO list

## Sabertooth 2x32 support and ros2_control integration

Goals:

- Read the Sabertooth 2x32 telemetry (battery voltage, motor currents, temperatures), apply
  its settings, and add an open-loop mode, without changing the Kangaroo control path.
- Provide a ros2_control hardware interface, so that the robot can be driven by the standard
  controllers (`diff_drive_controller`, `joint_state_broadcaster`) as well as by the existing
  lifecycle node.

Hardware setup (see [README](README.md#hardware-setup)):

- Link 1, control: Jetson UART 1 → ADuM1201 → Kangaroo `S1`/`S2` (unchanged).
- Link 2, telemetry and settings: Jetson UART 2 → ADuM1201 → Sabertooth `A1`/`A2`, configured
  as a serial port by a User Mode program (Dimension Engineering support: the 2x32 Get
  commands do not pass through the Kangaroo).

### Phase 0 – Bench validation (on the robot)

- [ ] Check each ADuM1201 module: no continuity between `GND1` and `GND2`, at most 3.3 V on
  side 1 with 5 V on side 2, loopback at 115200 baud.
- [ ] Write the Sabertooth User Mode program in DEScribe, starting from the Packet Serial
  User Mode example: `S1` keeps the Kangaroo commands at address 128, `A1` serial input,
  `A2` serial output. Save it in the repository (for example `docs/sabertooth/`).
- [ ] Confirm the `A1`/`A2` pin roles and the baud rate set by the program.
- [ ] Test script (Python, no ROS) on link 2: send a CRC-mode Get for battery, current and
  temperature, log the raw bytes and decode the replies (command 73).
- [ ] Compare the values with a multimeter and DEScribe, and settle the current unit
  (amps or tenths of an amp: the documents disagree).
- [ ] Check that the Kangaroo control on link 1 is not affected while link 2 is polled.

### Phase 1 – Libraries as ROS packages and `lib-sabertooth-2x32-cpp`

#### 1a – Convert the libraries to standalone packages (before the Sabertooth code lands)

Replace the git submodules with separate packages fetched by vcstool, so that a plain clone
works, each library has its own versions and releases, and bloom can package them.

- [ ] `lib-kangaroo-x2-cpp` and `lib-sabertooth-2x32-cpp`: add a `package.xml` with
  `<build_type>cmake</build_type>` (plain CMake, still usable without ROS), with
  `libserial-dev` as a dependency.
- [ ] Install and export rules in both `CMakeLists.txt`: namespaced targets
  (`kangaroo_x2_lib::kangaroo_x2_lib`, `sabertooth_2x32_lib::sabertooth_2x32_lib`), headers
  under a library-specific folder (`include/kangaroo_x2_lib/`, `include/sabertooth_2x32_lib/`),
  CMake package config and version files, so that `find_package()` works.
- [ ] Ship the `FindLibSerial.cmake` module with each package (or use `pkg-config`), so that
  consumers can resolve the LibSerial dependency.
- [ ] Tag a first version of each library.
- [ ] `kangaroo-x2-component`: replace `add_subdirectory(lib-kangaroo-x2-cpp)` with
  `find_package(kangaroo_x2_lib REQUIRED)` (and the Sabertooth library), and add both as
  `<depend>` in `package.xml`.
- [ ] Add `kangaroo_x2.repos` at the repository root, with both libraries pinned to a tag or
  branch, for `vcs import`.
- [ ] Remove both submodules (`git submodule deinit`, `git rm`, `.gitmodules`).
- [ ] README: new install steps (`vcs import < kangaroo_x2.repos`, `rosdep install`,
  `colcon build`).
- [ ] Check a clean build from scratch in a new workspace on Jazzy and Lyrical.

#### 1b – Port the Sabertooth library

Port of the Dimension Engineering "USB Sabertooth" Arduino library
(`USBSabertooth` in the [SyRen/Sabertooth library zip](https://www.dimensionengineering.com/software/SabertoothArduinoLibraries.zip)),
following the same pattern as `lib-kangaroo-x2-cpp`.

- [x] Create the GitHub repository (added as a submodule for now, replaced in 1a).
- [ ] Same layout as `lib-kangaroo-x2-cpp`: `include/`, `src/`, `examples/`, `docs/`,
  `cmake-modules/FindLibSerial.cmake`, `CMakeLists.txt`, `README.md`, `CHANGELOG.rst`, `LICENSE`.
- [ ] Keep the vendor copyright and permission notice in the ported files (the vendor
  license is permissive, like the Kangaroo library).
- [ ] Port the vendor classes:
  - `USBSabertoothCRC7`, `USBSabertoothCRC14`, `USBSabertoothChecksum`
  - `USBSabertoothCommandWriter` (Set 40, Get 41, CRC mode)
  - `USBSabertoothReplyReceiver` (reply 73)
  - `USBSabertoothTimeout` (steady clock, `int64_t`)
  - `USBSabertoothSerial` (on top of a LibSerial `Stream`)
  - `USBSabertooth`: `motor`, `drive`, `turn`, `power`, `freewheel`, `shutDown`, `set`,
    `setRamping`, `setTimeout`, `keepAlive`, `get`, `getBattery`, `getCurrent`,
    `getTemperature`
- [ ] Use its own namespace (for example `st2x32`), so that it can be linked together with
  `kx2` without name clashes. Each library keeps its own `Stream` class.
- [ ] Apply the fixes already made in `lib-kangaroo-x2-cpp`: all LibSerial exceptions caught,
  finite read timeouts, `TIOCNXCL` before closing the port, input validation.
- [ ] Unit tests for the CRC7/CRC14 and the frame encoding, with the vendor code as reference.
- [ ] Examples: read battery, currents and temperatures; set ramping and timeout.
- [ ] Use it from `kangaroo-x2-component` with `find_package()` (see 1a).

#### 1c – Kangaroo tuning tool

Replaces `examples/example_tune_mixed_model.cpp` in `lib-kangaroo-x2-cpp`, which never gave
good results. Known problems of the example:

- it starts a Teach tune (mode 1) without teaching a range, so the Kangaroo tunes on an
  almost empty range (error 2 "System Range" or poor gains);
- it sends `units()` before entering the tune mode;
- its final loop prints the speed and position of channels that are not started during the
  tune, so it never reports the real result (only the LED does);
- it never says that the Kangaroo must be power cycled to use the new tune;
- copy-pasted error messages.

Tasks:

- [ ] Command line tool `kangaroo_x2_tune` in `lib-kangaroo-x2-cpp` (installed with the
  library, no ROS dependency), with options for serial port, baud rate, address, mode
  (`independent`: channels `1`/`2`, or `mixed`: `D`/`T`), channels to tune, tune mode
  (Teach by default; Limit Switch and Mechanical Stop available) and start delay.
- [ ] Follow the Packet Serial reference sequence: Enter Mode (3), Set Disabled Channels (8),
  teach step, Go (4), then keep the link alive with Get commands until the end, as in the
  Dimension `ProgrammaticTune` example.
- [ ] Guided teach step for Teach tune: the motors are unpowered, the tool asks to push the
  robot to one end of the safe range, then to the other, then back to the centre, and waits
  for confirmation. Optional open-loop moves (Control Open Loop, 6) with keyboard control
  and a low power limit, for robots that are hard to push.
- [ ] Safety: checks before starting (DIP switches 2 and 4 in the final position, robot on
  the ground in a clear area, hardware E-stop reachable), countdown before Go, Ctrl+C and
  any error send Abort (5); the tune serial timeout stops the motors if the tool dies.
- [ ] End of the tune: ask the user for the LED state (solid = success, N blinks = error N),
  print the matching error description from the manual, and remind to power cycle the
  Kangaroo.
- [ ] After the power cycle: optional verification step that starts the channels, sets the
  units, runs short speed steps and prints the speed response (overshoot, settling), to
  compare tunes.
- [ ] Remove the old example and document the tool in the library README.
- [ ] Optional, later: a `~/tune` service in the lifecycle node, allowed only in the
  inactive state, reusing the same code.
- [ ] Use the tool to tune the robot in independent mode (needed by phase 5).

### Phase 2 – Telemetry in the component

- [ ] Parameters: `sabertooth.enabled`, `sabertooth.serial_port`, `sabertooth.baudrate`,
  `sabertooth.address`, `sabertooth.telemetry_freq`, `sabertooth.timeout_msec`, warning and
  error thresholds for battery voltage, current and temperature.
- [ ] Separate thread for link 2, so that a slow or missing Sabertooth never delays the
  Kangaroo control loop.
- [ ] Open and close link 2 with the lifecycle transitions. A link 2 failure is reported in
  the diagnostics and does not stop the control.
- [ ] Publish `sensor_msgs/BatteryState` on `~/battery`.
- [ ] Per-motor current and temperature in the diagnostics only (no custom message).
- [ ] Diagnostics: WARN/ERROR when a threshold is crossed or link 2 times out.

### Phase 3 – Settings

- [ ] Apply on activation from parameters: ramping `R1/R2`, current limit `T1/T2`,
  freewheel `Q1/Q2`, Sabertooth serial timeout.
- [ ] Set the **Kangaroo** serial timeout from a parameter as well (link 1), so that the
  motors stop if the process dies.
- [ ] Deadband and baud rate are not in the 2x32 command set: document them as DEScribe-only.

### Phase 4 – Open-loop mode

- [ ] `~/set_control_mode` service to switch between closed loop and open loop. The node
  always starts in closed loop.
- [ ] Open loop: `cmd_vel` mapped to power commands (−2047 … 2047) on `MD`/`MT`, scaled by a
  parameter, with the `cmd_vel` watchdog still active. The Kangaroo accepts
  Sabertooth-style commands on link 1 (enabled by default in DEScribe).
- [ ] Back to closed loop: run `start()` and `units()` again on the Kangaroo channels, and
  check on the bench that the speed loop resumes cleanly.

### Phase 5 – ros2_control integration

The existing lifecycle node and the new hardware interface are two alternative ways to run
the robot: only one of them can own the serial ports at a time.

- [ ] Move the Kangaroo and Sabertooth handling (open, start, units, set/get speed, power
  down, restart on timeout, telemetry polling) out of `KangarooX2Component` into a driver
  class without ROS dependencies, used by both the node and the hardware interface.
- [ ] New package `kangaroo-x2-hardware` with a `hardware_interface::SystemInterface` plugin
  (`kangaroo_x2_hardware/KangarooX2SystemHardware`, exported with pluginlib):
  - lifecycle: `on_init` reads the `<hardware>` parameters (ports, addresses, wheel
    geometry, encoder lines, timeouts), `on_configure` opens the links, `on_activate` starts
    the channels with zero speed, `on_deactivate`/`on_cleanup`/`on_shutdown`/`on_error`
    power down and close the links;
  - joints: left and right wheel, `velocity` command interface (rad/s), `position` (rad) and
    `velocity` (rad/s) state interfaces;
  - `write()`: one speed command per wheel; `read()`: position and speed per wheel;
  - Sabertooth telemetry exposed as state interfaces of a `<sensor>` or `<gpio>` element
    (battery voltage, current and temperature per motor), polled by a separate thread so
    that link 2 never delays the `read()`/`write()` cycle;
  - `read()`/`write()` return `ERROR` on a lost link, so that the controller manager stops
    the controllers.
- [ ] Kangaroo mode: switch the robot to independent mode (channels `1` and `2`, tuned per
  channel) instead of mixed mode (`D`/`T`). `diff_drive_controller` commands each wheel
  separately, and the mode is a hardware setting of the Kangaroo, so the lifecycle node must
  use the same mode: it converts `cmd_vel` to wheel speeds itself (to do before or with this
  phase). Re-tune the Kangaroo after the change with the tuning tool (1c).
- [ ] Units: set the Kangaroo units so that positions and speeds are in wheel radians, and
  check the integer resolution of the speed commands at the robot top speed.
- [ ] Timing: measure the serial round trip of one `read()` + `write()` (4 transactions at
  115200 baud) and choose the controller manager `update_rate` accordingly (for example
  50 Hz). Consider using the Kangaroo `get` with the `echo` code to batch requests if needed.
- [ ] Safety: rely on the `diff_drive_controller` `cmd_vel_timeout`, and keep the Kangaroo
  serial timeout from phase 3 as a backstop if the controller manager stops.
- [ ] Open loop stays in the lifecycle node only (tuning and test tool): no power command
  interface in the hardware plugin.
- [ ] Description and launch (in `kangaroo-x2-bringup` or a `kangaroo-x2-description`
  package): xacro with the `<ros2_control>` tag, controllers YAML (`joint_state_broadcaster`,
  `diff_drive_controller` with wheel separation and radius), launch file with
  `ros2_control_node`, `robot_state_publisher` and the controller spawners.
- [ ] `diff_drive_controller` publishes the odometry and the TF, which also covers the
  missing odometry in ros2_control mode.
- [ ] Target distros: Jazzy and Lyrical. Check the `hardware_interface` API differences
  between them (for example the `on_init` signature) and keep one code base, with version
  checks where needed. Build both in CI.
- [ ] Mock hardware test: run the controllers with `mock_components/GenericSystem` first,
  then with the plugin on the emulators.

### Phase 6 – Safety and convenience features

Uses the Sabertooth link (phase 2) and the Kangaroo status.

- [ ] Software emergency stop: `~/emergency_stop` service (and an optional latched topic)
  that sends the Sabertooth shutdown command (Set 32) on link 2 and powers down the Kangaroo
  channels on link 1. Motion resumes only after an explicit `~/reset_emergency_stop`. It is
  an independent second stop path, and does not replace the hardware E-stop.
- [ ] Low battery protection: above the warning threshold the speed is limited, below the
  error threshold the motors are stopped. Thresholds as parameters, state in the
  diagnostics.
- [ ] Thermal and current derating: limit the speed when a motor temperature or current
  gets close to its limit, before the Sabertooth thermal protection cuts in.
- [ ] Freewheel service: `~/set_freewheel` (Sabertooth `Q1/Q2`) to push the robot by hand
  when it is inactive or stopped. Refused while the robot is driven.
- [ ] Speed and acceleration limits in the lifecycle node (linear and angular), as
  parameters, applied before the commands reach the Kangaroo. In ros2_control mode the
  `diff_drive_controller` limits are used instead.
- [ ] `joint_states` publishing (wheel positions and speeds) in the lifecycle node, so that
  `robot_state_publisher` works in both modes.
- [ ] Kangaroo error reporting: decode the Kangaroo status errors (not started, not homed,
  control error, wrong mode, serial timeout) into clear diagnostic messages.
- [ ] Optional: Sabertooth power outputs `P1/P2` (for example lights or a brake) exposed as a
  service, and as `<gpio>` command interfaces in ros2_control, only if they are wired.
- [ ] In ros2_control mode, expose the emergency stop and the low battery state as `<gpio>`
  state interfaces, and stop the controllers on an emergency stop.

### Phase 7 – Tests and documentation

- [ ] Extend the Kangaroo emulator with a Sabertooth emulator on a second pty and run the
  lifecycle tests with both links.
- [ ] Hardware interface tests: load the plugin with the emulators, check the lifecycle
  transitions, the command and state values, and the behaviour on a lost link.
- [ ] Hardware checklist: telemetry against a multimeter, current limit, open loop and back,
  link 2 cable unplugged while driving, `diff_drive_controller` odometry against a measured
  distance and rotation, software emergency stop and reset, low battery and
  derating thresholds (simulated with lowered thresholds), freewheel.
- [ ] Update the README (both ways to run the robot), the parameter YAML comments and the
  CHANGELOG files.

### Decisions

- Per-motor current and temperature: diagnostics only, plus `BatteryState` for the battery.
- Target distros: Jazzy and Lyrical.
- Kangaroo in independent mode for both the lifecycle node and ros2_control.
- Open loop in the lifecycle node only.
- "Something else" in the requirements: the safety and convenience features of phase 6.

### Open questions

- Kangaroo x2 or STM32 controller (see the alternative path).
- Jetson model and carrier board: exact pins and `/dev/ttyTHS*` names for the two UARTs.

## Alternative path: STM32 controller instead of the Kangaroo x2

Under evaluation, not decided. Replace the Kangaroo x2 with an STM32G4 board that reads the
encoders, runs the wheel speed loop and drives the Sabertooth 2x32 in Packet Serial mode.

Why: the 2x32 answers Get commands on `S2` when driven over TTL serial (USB Sabertooth
library documentation), so the STM32 reads the telemetry directly: no User Mode program, no
`A1`/`A2` link, a single link to the Jetson. Full control of the speed loop, limits and
safety features, and encoder-rate odometry.

Cost: firmware to write and maintain, speed loop tuning without the Kangaroo autotune, and
the motion safety becomes our responsibility.

### Hardware options

| Board | MCU | Memory | Debug | Use |
| --- | --- | --- | --- | --- |
| NUCLEO-G474RE | STM32G474RE, 64 pins | 512 KB flash, 128 KB RAM | On-board ST-LINK, or the ST-LINK/V2 | Bench and first robot prototype: same MCU as the target, all pins available, mounting holes |
| NUCLEO-G431KB | STM32G431KB, 32 pins | 128 KB flash, 32 KB RAM | On-board ST-LINK | Small bench board, few spare pins |
| WeAct STM32G4 core board (G474CEU6) | STM32G474CE, 48 pins | 512 KB flash, 128 KB RAM | ST-LINK/V2 on the SWD header, or USB DFU | Robot: 36 × 28 mm, to mount on a carrier |

- The ST-LINK/V2 we already have is enough to program and debug the STM32G4 boards (SWD),
  so the STLINK-V3MINIE is not needed.
- The Nucleo-G474RE and the WeAct G474CEU6 use the same MCU: the firmware moves from one to
  the other by changing only the pin mapping.

### S0 – Bench test (before any other work)

- [ ] Sabertooth 2x32 in Packet Serial mode with CRC (DIP switches as in the 2x32 manual).
- [ ] STM32 TX → Sabertooth `S1` (3.3 V logic accepted), Sabertooth `S2` → STM32 RX on a
  5 V tolerant pin (the 2x32 output goes up to 3.5 V), common `0V`.
- [ ] Send motor commands and read battery, current and temperature with Get commands.
  First test with the Arduino core for STM32 and the vendor USBSabertooth library.
- [ ] Measure the command and reply rate that the 2x32 sustains at 115200 baud.

### S1 – Firmware

- [ ] Repository and toolchain: separate repository (to decide), STM32Cube HAL with FreeRTOS
  or Zephyr (to decide), CMake build, CI build.
- [ ] Pin mapping for the Nucleo-G474RE and the WeAct G474CEU6, checked in STM32CubeMX:
  two encoders on hardware timers in encoder mode, one UART to the Jetson, one UART to the
  Sabertooth, optional FDCAN, E-stop input, status LED.
- [ ] Sabertooth driver: port of the USBSabertooth classes (shared with
  `lib-sabertooth-2x32-cpp` where possible), command and telemetry scheduling on the 2x32
  serial line.
- [ ] Wheel speed loop: PI with feedforward, acceleration limits, at a fixed rate
  (200–500 Hz, limited by the 2x32 serial bandwidth).
- [ ] Host protocol: small binary protocol with CRC (setpoints in, wheel positions, speeds,
  timestamps, telemetry and status out), versioned. No micro-ROS.
- [ ] Parameters (gains, limits, geometry) stored in flash and settable from the host.
- [ ] Safety: independent watchdog, host command timeout, Sabertooth serial timeout set at
  startup, E-stop input, low battery and thermal limits, motors stopped on any fault.
- [ ] Firmware update over USB DFU or the host link.

### S2 – Host side

- [ ] Jetson link: UART through an ADuM1201 (current design), or CAN-FD with a transceiver
  if the carrier board exposes the Jetson CAN controller (to decide).
- [ ] ros2_control hardware plugin for the STM32 protocol (same joints and interfaces as in
  phase 5), lifecycle node only if still needed.
- [ ] Update the README and the wiring diagram for the new setup.

### Impact on the main plan if chosen

- No longer needed: Kangaroo tuning tool (1c), independent mode re-tune, Sabertooth User
  Mode program and `A1`/`A2` link, second Jetson UART and isolator.
- Still valid: Sabertooth library port (1b, also as firmware reference), ros2_control
  integration (phase 5, with a different hardware plugin), safety features (phase 6),
  tests and documentation (phase 7).

## Other open items

- [ ] Odometry is not implemented yet in the lifecycle node (`odometry.hpp`/`odometry.cpp`
  are stubs). In ros2_control mode it comes from `diff_drive_controller`.
- [ ] The launch file has no lifecycle manager: the node must be configured and activated
  by hand or by an external manager.

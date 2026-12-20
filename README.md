# kangaroo-x2-ros2
ROS 2 package to interface with the Kangaroo x2 Motion Controller by Dimension Engineering

# *** THIS PACKAGE IS STILL A WORK IN PROGRESS ***

## Hardware setup

The driver controls a differential drive robot with a **Kangaroo x2** mounted on a
**Sabertooth 2x32** motor driver. An **NVIDIA Jetson** uses two of its native UARTs,
each through a 3.3 V ↔ 5 V level shifter, with no USB connection in the control path:

| Link | Host side | Device side | Protocol | Used for | Status |
| --- | --- | --- | --- | --- | --- |
| 1 – Control | Jetson UART 1 (`/dev/ttyTHS*`) | Kangaroo x2 `S1`/`S2` signal terminal | Kangaroo Packet Serial, address 128 | Closed-loop speed control, speed feedback, open-loop commands | Supported |
| 2 – Telemetry | Jetson UART 2 (`/dev/ttyTHS*`) | Sabertooth 2x32 `A1`/`A2` terminals | Sabertooth 2x32 Packet Serial with CRC (same protocol as its USB port) | Battery voltage, motor currents and temperatures | Planned, to be validated |

Why two links: the Kangaroo only relays 8-bit Sabertooth commands, and the 2x32 Get
commands needed for telemetry do not pass through it (Dimension Engineering support,
March 2024). The 2x32 answers Get commands on its USB port, or on `A1`/`A2` when they are
configured as a serial port in a User Mode program.

### Wiring diagram

![Wiring diagram: Jetson UARTs, Kangaroo x2, Sabertooth 2x32, encoders, motors and battery](docs/wiring_diagram.svg)

### Connections

| From | To | Notes |
| --- | --- | --- |
| Jetson UART 1 TX (via level shifter) | Kangaroo `S1` | Kangaroo manual: "Connect TTL serial, TX to S1 and RX to S2" |
| Jetson UART 1 RX (via level shifter) | Kangaroo `S2` | |
| Jetson GND | Kangaroo `0V` | |
| Jetson UART 2 TX (via level shifter) | Sabertooth `A1` | Pin roles are set in the User Mode program: verify on the bench |
| Jetson UART 2 RX (via level shifter) | Sabertooth `A2` | Same as above |
| Jetson GND | Sabertooth `0V` | |
| Kangaroo tabs `0V 5V S1 S2` | Sabertooth terminal `0V 5V S1 S2` | Kangaroo plugged directly into the terminal block, as in the Kangaroo manual |
| Encoders | Kangaroo `Feedback 1` / `Feedback 2` | Channel 1 is the motor on `M1`, channel 2 the motor on `M2` |
| Motors | Sabertooth `M1A M1B` / `M2A M2B` | |
| Battery | Sabertooth `B+ B-` | Through a fuse and an emergency stop switch |

### Configuration

#### Kangaroo x2

- DIP switch 1 ON (digital input: TTL serial), DIP switch 2 ON (quadrature feedback).
- Packet Serial address 128 (default). Set `comm.kx2_address` to the same value.
- Mixed mode (`D`/`T` channels), tuned with a Teach or Limit Switch tune as described in the
  Kangaroo manual.

#### Sabertooth 2x32 (configured once with DEScribe)

- DIP switch 4 OFF selects User Mode; DIP switch 5 selects User Mode program 1 (ON) or 2 (OFF).
- Start from the Packet Serial User Mode example in DEScribe (File menu, examples) so that `S1`
  keeps receiving the Kangaroo commands at address 128, then configure `A1` as serial input
  and `A2` as serial output for the host.
- Dimension Engineering support confirmed that `A1`/`A2` can be used as a serial port only
  through a User Mode program, which must also configure every other input and output.

### Wiring recommendations

- **Logic levels**: the Jetson UART pins are 3.3 V and **not 5 V tolerant**, while the Kangaroo
  and the Sabertooth use 5 V TTL serial. Use a level shifter on every TX and RX line, powered
  from the Jetson 3.3 V on the low side and from the motor driver 5V terminal on the high side.
- **Ground**: connect each link ground to the `0V` terminal next to the signal pins, and keep a
  single ground reference between the host and the motor driver.
- **Cables**: keep the serial cables short, twist each TX/RX wire with its ground, and route
  them away from the motor and battery leads.
- **Jetson UARTs**: the UART on the 40-pin header (pins 8 TX and 10 RX) is the usual choice for
  link 1. The `/dev/ttyTHS*` name and the availability of a second UART depend on the Jetson
  model and carrier board: check its pinout. Make sure no serial console is running on the
  UARTs used, and add the user to the `dialout` group.
- **Fallback**: if the carrier board exposes only one free UART, keep the native UART for link 1
  (control) and use a USB-to-TTL adapter for link 2 (telemetry only), so that a USB problem
  can never affect the motor control.
- **Emergency stop**: use a hardware emergency stop on the battery line. The software
  `cmd_vel` timeout of the driver does not replace it.

### References

- [Kangaroo x2 manual](docs/KangarooManual.pdf) and
  [Packet Serial reference](docs/KangarooPacketSerialReference.pdf)
- [Sabertooth 2x32 manual](https://www.dimensionengineering.com/datasheets/Sabertooth2x32.pdf):
  Serial mode, Get commands, User Mode
- [Dimension Engineering Arduino libraries](https://www.dimensionengineering.com/info/arduino):
  Kangaroo and USB Sabertooth Packet Serial libraries

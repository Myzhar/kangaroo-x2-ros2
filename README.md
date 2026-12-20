# kangaroo-x2-ros2
ROS 2 package to interface with the Kangaroo x2 Motion Controller by Dimension Engineering

# *** THIS PACKAGE IS STILL A WORK IN PROGRESS ***

## Hardware setup

The driver controls a differential drive robot with a **Kangaroo x2** mounted on a
**Sabertooth 2x32** motor driver. An **NVIDIA Jetson** uses two of its native UARTs,
each through an ADuM1201 digital isolator (3.3 V ↔ 5 V), with no USB connection in the control
path:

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
| Jetson UART 1 TX (via isolator 1) | Kangaroo `S1` | Kangaroo manual: "Connect TTL serial, TX to S1 and RX to S2" |
| Jetson UART 1 RX (via isolator 1) | Kangaroo `S2` | |
| Isolator 1 `GND2` | Kangaroo `0V` | The Jetson GND only goes to `GND1`, see [Isolators](#isolators) |
| Jetson UART 2 TX (via isolator 2) | Sabertooth `A1` | Pin roles are set in the User Mode program: verify on the bench |
| Jetson UART 2 RX (via isolator 2) | Sabertooth `A2` | Same as above |
| Isolator 2 `GND2` | Sabertooth `0V` | |
| Kangaroo tabs `0V 5V S1 S2` | Sabertooth terminal `0V 5V S1 S2` | Kangaroo plugged directly into the terminal block, as in the Kangaroo manual |
| Encoders | Kangaroo `Feedback 1` / `Feedback 2` | Channel 1 is the motor on `M1`, channel 2 the motor on `M2` |
| Motors | Sabertooth `M1A M1B` / `M2A M2B` | |
| Battery | Sabertooth `B+ B-` | Through a fuse and an emergency stop switch |

### Isolators

Each link goes through an ADuM1201 module (one per link), for example the common purple
breakout with two 4-pin rows `VDD1 VOA VIB GND1` and `VDD2 VIA VOB GND2`. The ADuM1201 has one
channel in each direction: channel B goes from side 1 to side 2, channel A from side 2 to
side 1.

| Isolator pin | Link 1 (Kangaroo) | Link 2 (Sabertooth) |
| --- | --- | --- |
| `VDD1` | Jetson 3.3 V (40-pin header pin 1 or 17) | Jetson 3.3 V |
| `GND1` | Jetson GND | Jetson GND |
| `VIB` | Jetson UART 1 TX | Jetson UART 2 TX |
| `VOA` | Jetson UART 1 RX | Jetson UART 2 RX |
| `VDD2` | Kangaroo `5V` | Sabertooth `5V` |
| `GND2` | Kangaroo `0V` | Sabertooth `0V` |
| `VOB` | Kangaroo `S1` | Sabertooth `A1` |
| `VIA` | Kangaroo `S2` | Sabertooth `A2` |

- The Jetson side is powered at 3.3 V, so nothing above 3.3 V can reach the Jetson UART pins,
  whatever the level of the Kangaroo or Sabertooth outputs.
- `GND1` and `GND2` must stay separate: check that there is no continuity between them on the
  module, and do not add any other ground wire between the Jetson and the motor drivers.
- The Jetson DC-DC converter is not isolated, so the two grounds still meet at the battery
  negative through the power wiring. The isolators keep the motor return currents and
  transients off the signal cables and the Jetson pins.
- Any ADuM1201 grade works at 115200 baud (A: 1 Mbps, B: 10 Mbps, C: 25 Mbps).
- Before connecting the Jetson, power each module from two bench supplies (3.3 V and 5 V),
  check that a 5 V input on side 2 gives at most 3.3 V on side 1, and run a loopback test at
  115200 baud with a USB-to-TTL adapter.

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
  and the Sabertooth use 5 V logic. Never connect them directly: always go through the
  isolators (see [Isolators](#isolators)).
- **Ground**: connect each isolator `GND2` to the `0V` terminal next to the signal pins. The
  Jetson and the motor drivers share ground only through the battery negative.
- **Cables**: keep the serial cables short, twist each TX/RX wire with its ground, and route
  them away from the motor and battery leads.
- **Jetson UARTs**: the UART on the 40-pin header (pins 8 TX and 10 RX) is the usual choice for
  link 1. The `/dev/ttyTHS*` name and the availability of a second UART depend on the Jetson
  model and carrier board: check its pinout. Make sure no serial console is running on the
  UARTs used, and add the user to the `dialout` group.
- **Fallback**: if the carrier board exposes only one free UART, keep the native UART for link 1
  (control) and use a USB-to-TTL adapter for link 2 (telemetry only), so that a USB problem
  can never affect the motor control. Keep the isolator between the adapter and the
  Sabertooth.
- **Emergency stop**: use a hardware emergency stop on the battery line. The software
  `cmd_vel` timeout of the driver does not replace it.

### References

- [Kangaroo x2 manual](docs/KangarooManual.pdf) and
  [Packet Serial reference](docs/KangarooPacketSerialReference.pdf)
- [Sabertooth 2x32 manual](https://www.dimensionengineering.com/datasheets/Sabertooth2x32.pdf):
  Serial mode, Get commands, User Mode
- [ADuM1200/ADuM1201 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/ADUM1200_1201.pdf)
- [Dimension Engineering Arduino libraries](https://www.dimensionengineering.com/info/arduino):
  Kangaroo and USB Sabertooth Packet Serial libraries

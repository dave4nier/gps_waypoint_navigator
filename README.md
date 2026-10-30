# GPS Waypoint Navigator

Independent firmware project for the existing STM32F439ZI / NUCLEO-F439ZI
two-motor platform. The project keeps the GoBILDA 1x20A PWM outputs and adds
front-range stopping, GPS waypoint following, and a compass heading source.

The SparkFun GPS board is assumed to be the **GPS-21834 SAM-M8Q Qwiic**. It
communicates through the u-blox DDC/I2C interface and provides NMEA sentences;
this project reads those sentences directly rather than depending on SparkFun's
Arduino-only GNSS wrapper.

## Hardware connections

| Function | NUCLEO-F439ZI pin | Notes |
| --- | --- | --- |
| Motor 1 controller signal (left) | PA6 / TIM3_CH1 | 50 Hz PWM output |
| Motor 2 controller signal (right) | PA5 / TIM2_CH1 | 50 Hz PWM output; PA7 is no longer used |
| Qwiic SDA | PB9 / I2C1_SDA | VL53L1X, SAM-M8Q, and ICM-20948 share the bus |
| Qwiic SCL | PB8 / I2C1_SCL | 100 kHz; use 3.3 V logic and a common ground |
| DFR0154 LCD SDA/SCL | PB9 / PB8 | 20x4 I2C LCD, address `0x20` |
| CN1 USB serial TX | PD8 / USART3_TX | ST-LINK virtual COM port |
| CN1 USB serial RX | PD9 / USART3_RX | ST-LINK virtual COM port |
| MCU USART1_TX | PA9 | Connect to BlueSMiRF RXI; 115200 baud |
| MCU USART1_RX | PA10 | Connect to BlueSMiRF TXO; 115200 baud |
| BlueSMiRF v2 power/GND | 3.3–5 V and GND | Common ground; keep this UART separate from CN1 |
| Navigation start | PC13 / B1 user button | Active high; press once after entering the route |
| 4x4 keypad rows 1-4 | PG9, PG14, PF15, PE13 | Jameco 27899-JVP row pins in order |
| 4x4 keypad columns 1-4 | PF14, PE11, PE9, PF13 | Jameco 27899-JVP column pins in order; internal pull-ups enabled |
| GPS indicator | LD3 / PB14 | Blinks without a current GPS fix; solid with a current fix |
| Navigation-ready indicator | LD2 / PB7 | Solid when GPS/range are valid and clear, calibration is complete (real or TEST CAL), and a waypoint is entered |
| Existing manual controls | PC0, PC3, PF3, PF5 | Retained while navigation is idle |

Connect each sensor breakout's Qwiic connector to the same SDA/SCL/power/GND
bus, and verify the breakouts are configured for 3.3 V. Expected I2C addresses
are DFR0154 LCD `0x20`, VL53L1X `0x29`, SAM-M8Q `0x42`, and ICM-20948 `0x69`.
The LCD mirrors serial output on its 20x4 display, showing the most recent
four lines. Do not connect a motor battery supply to the Nucleo's 3.3 V rail.
The motor controller signal grounds and Nucleo ground must be common.

The firmware uses the STM32F439 reset clock (16 MHz HSI, APB1 prescaler /1)
for its timer and I2C timing calculations. TIM5 provides the microsecond
timebase; TIM2_CH1 on PA5 and TIM3_CH1 on PA6 provide the motor PWM outputs.
I2C1 is configured in standard mode at 100 kHz. If startup code or a bootloader
changes the clock tree, the timer and I2C timing register values must be
recalculated for the resulting APB1 clock.

The VL53L1X is used as a **stop-and-wait collision guard**: the robot stops at
1000 mm or closer and resumes only after the path reads at least 1300 mm clear
for two seconds. With one forward-facing ranging sensor, this firmware does
not plan a route around an obstacle. A valid measurement reporting no target
or out-of-bounds is treated as clear to the sensor's 4 m limit; poor reflectors
and strong sunlight can still hide obstacles.

## Waypoint entry and operation

1. Build and flash `gps_waypoint_navigator.elf`.
2. In VS Code, install the recommended **Serial Monitor** extension if needed.
   Open **Terminal > New Terminal** to show Serial Monitor, select the ST-LINK
   virtual COM port for the board's CN1 USB connection, and set **115200 baud,
   8 data bits, no parity, 1 stop bit**. Select a **C
   RLF** line ending when
   sending commands.
3. Enter up to five decimal-degree coordinates, one per line in the Serial
   Monitor input:

   ```text
   ADD 37.421999,-122.084057
   ADD 37.422200,-122.083900
   LIST
   ```

   `STATUS` prints four compact lines (`Cal`, `GPS`, `Hdg`, `Rng`) sized to fit
   the 20x4 LCD and Serial Monitor; raw magnetometer values are omitted.
   `GUIDE` prints the current GPS fix, compass heading, selected waypoint,
   calculated bearing to it, and signed heading error. During an active route
   it reports the current waypoint; otherwise it reports the first waypoint.
   The bearing is marked unavailable if there is no fresh GPS fix.
   On the 4x4 keypad, **A** prints the same status, **B** starts IMU
   calibration (and advances/finishes compass calibration), **C** starts keypad
   waypoint entry, and **D** starts navigation when not entering coordinates.
   The `CALIBRATE` and `START` commands perform the same actions as **B** and
   **D**, respectively; they are accepted from the USB serial terminal and BLE.
   Press **1** outside coordinate entry to stop navigation. Enter latitude
   using digits, `*` for the decimal point, and **D** to toggle the sign; press
   `#` to accept it. Enter longitude the same way and press `#` to save the
   waypoint. During entry, **A** prints status and returns to the coordinate
   prompt; **C** cancels. Pressing **B** cancels coordinate entry and starts
   calibration. The digit **1** remains available while entering coordinates.
   A completed coordinate must be within latitude/longitude limits; invalid
   input is cleared for re-entry. Up to five waypoints can be stored, just as
   with the serial `ADD` command.
   Invalid range readings include the sensor status code (`sXX`) so a poor
   measurement can be distinguished from an I2C transfer/restart failure.
   A stale GPS fix (>2500 ms) or loss of another sensor stops the motors.
   Navigation enters sensor recovery after GPS remains lost for 5000 ms, or
   another sensor remains lost for 1000 ms. A sensor that recovers before its
   delay expires does not pause the route. Once paused, if all required sensor
   data returns within 60 seconds, the route resumes at the current waypoint.
   If the affected sensor does not recover within 60 seconds, navigation
   faults and identifies the sensor; after recovery, press B1 or keypad D to
   restart from the first waypoint.
   `SCAN` checks I2C addresses `0x08` through
   `0x77` and prints each address that acknowledges; do not run it while
   navigation is active. `LIST` prints the stored route; `CLEAR` removes it;
   `STOP` aborts navigation and returns to idle; `HELP` prints the commands.
   Waypoints cannot be edited while the route is running or paused.
   For indoor testing, type `TEST`, enter the prompted simulated GPS position
   as `latitude,longitude`, then read the wheel-lift warning and type `ACK`.
   Navigation still requires real IMU calibration. Use `TEST CAL` instead of
   `TEST` to simulate a positive calibration status; IMU/compass readings
   remain live, but calibration itself is not performed. Route start requires
   real calibration or this test override, plus the normal live range and
   compass data. Test mode caps all motor commands at 10% and uses the entered
   position as a fixed GPS position. It does not simulate movement; a waypoint
   within the arrival radius may still be considered reached immediately. Use
   `TEST OFF` to restore live GPS and the normal motor limit; stop navigation
   first.
4. To calibrate the IMU, with sensors initialized and navigation idle, point
   the rover's front toward true north and keep it level. Press keypad **B** or
   hold **B1** for three seconds. Keep the rover still and level for the
   five-second gyro/accelerometer capture. When **LD1** turns solid, press
   keypad **B** to capture the north reference and begin compass calibration.
   Keep the rover level and slowly rotate it clockwise a full 360 degrees
   around the vertical axis; the heading calculation uses the horizontal
   magnetometer axes and does not compensate for tilt. LD1 flashes during
   compass capture; press keypad **B** after a complete level rotation to
   finish. B1 is not used to advance compass calibration.
   Successful calibration leaves LD1 solid and reports the raw offsets and
   scale factors over serial. Calibrate away from magnetic materials and
   current-carrying wires, with motors stopped, and repeat in the same physical
   setup used for navigation. Heading is reported clockwise from the captured
   north reference. Calibrating with the rover aimed at true north aligns the
   compass with GPS waypoint bearings at that location. Calibration values are held in RAM
   only and must be recalculated after reset. The accelerometer capture assumes
   the rover is level with the sensor's +Z axis pointing up.
5. Wait outdoors for a valid GPS fix and valid range/compass readings. Press
   the NUCLEO **B1** button or keypad **D** to start.
6. The rover proceeds in order, treating a waypoint as reached within 4 m.
   On reaching the last waypoint it immediately writes 1500 us neutral pulses
   to both motor controllers and enters the completed state.

## BLE control

Connect the BlueSMiRF v2 UART pins as shown above and use the iPhone app
**BLE Controller – Arduino ESP32** to scan for the BlueSMiRF and connect. The
firmware configures the module for BLE with `AT-BluetoothType=1`, saves the
setting, and shortens its command-mode delay for later starts. The module
blocks AT command mode for 60 seconds after power-on by default, so configuring
a factory-default module can take just over a minute; the USB serial terminal
remains usable during setup. The BLE command interface becomes active after
setup succeeds, or after the initial AT attempt falls back to the module's
current mode. During first-time setup, the USB serial terminal reports module
replies or AT-command timeouts. The firmware makes one `$$$` attempt after
the 60-second lockout and does not retry if there is no `OK`; it then uses the
module's current mode and enables BLE command handling. Resend any command
entered during setup. If BLE commands still do not work, check crossed TX/RX
wires, common ground, and 115200 baud. If those are correct, the BlueSMiRF may
be stuck in its bootloader; upload the BlueSMiRF v2 application firmware, then
power-cycle it and retry BLE setup.

BLE does not use classic Bluetooth pairing; SparkFun documents pairing as
available only in SPP mode. In the iPhone app, use its BLE scan/connect flow
instead of the iOS Bluetooth Settings pairing screen or the BlueSMiRF's
pairing-button procedure. See the [BlueSMiRF v2 AT command guide](https://docs.sparkfun.com/SparkFun_BlueSMiRF-v2/at_commands/)
for protocol details.

The app's custom buttons can send the same commands as the USB serial terminal.
Commands can end with a newline or be sent as a complete BLE write. For
example, configure buttons to send `FORWARD`, `REVERSE`, `LEFT`, `RIGHT`,
`FASTER`, `SLOWER`, `CALIBRATE`, `START`, and `STOP`. `CALIBRATE` follows
keypad **B**'s staged IMU calibration flow, and `START` follows keypad **D**'s
navigation start checks. The direction commands default to 100%; an
optional percentage can limit speed, such as `FORWARD 50`. `FASTER` and
`SLOWER` adjust the active manual command's nonzero motor speeds by 5
percentage points, up to 100% or down to 0%. At 0%, send a direction or `DRIVE`
command again before increasing speed. `DRIVE <left>,<right>` provides
independent signed control for both motors, e.g. `DRIVE 100,-100`. Motor
commands are accepted only while navigation is idle, honor the TEST-mode speed
limit, and remain active until another drive command or `STOP`; provide a STOP
button in the app. `STOP` aborts navigation and neutralizes both motors. All
existing terminal commands (`ADD`, `LIST`, `STATUS`, `GUIDE`, `SCAN`, `CLEAR`,
`STOP`, `START`, `CALIBRATE`, `TEST [CAL]`, `ACK`, `TEST OFF`, and `HELP`) are
also accepted over BLE, with their output returned to the app and USB terminal.

Straight `FORWARD`, `REVERSE`, equal-wheel `DRIVE`, and straight physical
button commands hold the compass heading measured when the command begins.
The controller adjusts the left/right motor speeds to correct drift, up to a
20-point differential; if the compass heading is unavailable or stale, it
continues open loop. While a forward/reverse command is active, `LEFT` or
`RIGHT` changes the held heading by 5 degrees and keeps the current drive
speed. At neutral, `LEFT` and `RIGHT` retain their in-place pivot behavior;
their optional percentage sets pivot speed.

The BLE connection uses the BlueSMiRF v2's UART bridge, not the board's CN1
virtual COM port. Do not connect its UART pins to PD8/PD9.

The existing four direction buttons remain available in idle mode. They are
disabled after a route is started or completed; `STOP` returns to manual/idle
mode. GPS loss beyond the 2500 ms fix-age limit, stale/invalid range readings,
or loss of IMU/compass data stops the motors immediately. The route pauses only
after GPS remains lost for 5000 ms, or another sensor remains lost for 1000 ms.
Recovery within 60 seconds after pausing resumes the route automatically.
Otherwise the fault is latched and displayed; after restoring sensor data,
press B1 or keypad D to restart the route from its first waypoint.
Serial input is buffered by the USART interrupt while the firmware is busy
servicing sensors; if the receive buffer fills, the partial command is discarded
and the firmware reports that the command should be retried.

See [NAVIGATION.md](./NAVIGATION.md) for how waypoint guidance calculates
steering and motor commands, and a complete list of motor-stop conditions.

## Heading setup and safety

The compass calculation assumes the IMU's +X axis faces the rover's front and
+Y points to the rover's left. Heading is calculated clockwise from the
orientation recorded at the start of compass calibration. Aim the rover at
true north before calibration to align it with GPS waypoint bearings. Heading
uses the horizontal X/Y magnetometer readings, so the rover must stay level;
tilt compensation is not implemented. The compass calibration applies
hard-iron offsets and X/Y scale factors and should be performed level through
a complete 360-degree turn.
Its stationary stage records gyro and accelerometer biases for diagnostics;
this firmware's navigation does not currently use gyro/accelerometer fusion.
Calibration is RAM-only, so it must be repeated after reset. Validate the
indicated heading against a known direction before enabling motors.

Test with the wheels lifted and at low speed first. GNSS accuracy is meter
scale and worsens near buildings, trees, and indoors; the 4 m arrival radius
reflects this. The VL53L1X is not a safety-rated sensor and can miss targets
in direct sunlight or on poorly reflecting surfaces. Use only in an open,
controlled test area with an independent emergency stop and supervision.

## Build

This uses the project's STM32Cube for VS Code ST Arm Clang toolchain and Ninja
presets:

```text
cmake --preset Debug
cmake --build --preset Debug
```

The generated `.elf` and `.bin` files are in `build/Debug`. The Release preset
is also available. The original `2motor_pwm_buttons` project is not modified.

## External source

- [SparkFun ICM-20948 Arduino Library](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary) — its portable C driver is compiled directly.
- [Pololu VL53L1X ST API port](https://github.com/pololu/vl53l1x-st-api-arduino) — the ST C ranging API is compiled with this project's I2C/timing platform layer.
- [SparkFun u-blox GNSS v3](https://github.com/sparkfun/SparkFun_u-blox_GNSS_v3) — reference for the SAM-M8Q; the firmware reads its standard NMEA DDC stream directly.

The two compiled libraries are checked out under `lib/`; see `lib/README.md`
for their exact revisions and license locations.

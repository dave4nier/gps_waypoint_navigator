# Navigation and motor control

This document describes the behavior implemented in `Src/main.c`,
`Src/navigation.c`, and `Src/board.c`.

## Route guidance

The rover follows stored waypoints in order. At each navigation update
(nominally every 100 ms), firmware:

1. Checks that GPS, range, and compass data are available and fresh.
2. Stops or pauses if the range sensor reports an obstacle or invalid data.
3. Calculates the distance and bearing from the current GPS position to the
   current waypoint.
4. Advances to the next waypoint once it is within 4 m.
5. Otherwise compares the bearing with the compass heading and commands the
   two motors to turn toward the waypoint.

Distance uses the haversine formula on the latitude/longitude coordinates.
Bearing is the initial great-circle bearing. Heading error is wrapped to the
shortest signed difference in the range -180 to +180 degrees.

The serial `GUIDE` command reports the current GPS fix, compass heading,
selected waypoint, calculated bearing, and signed heading error. While a route
is active it reports the current waypoint; otherwise it reports the first
waypoint. Bearing is unavailable unless the GPS fix is fresh.

This is a simple heading controller, not a path planner or full PID controller.
It does not plan around obstacles or compensate for GPS noise beyond the
waypoint arrival radius.

## Steering and motor commands

Motor 1 is the left output on PA6/TIM3_CH1; motor 2 is the right output on
PA5/TIM2_CH1. Each receives a 50 Hz servo-style PWM command. A motor command
of 0% corresponds to a 1500 us neutral pulse. Positive and negative commands
move the pulse above and below neutral respectively:

```text
pulse width in microseconds = 1500 + (command percent * 5)
```

The output is bounded to 1000–2000 us. The board layer reverses the PWM
polarity on the right motor (motor 2) so positive logical commands represent
forward travel for both sides despite their mirrored installation.

Navigation steering uses these commands:

| Heading error | Motor 1 (left) | Motor 2 (right) | Effect |
| --- | ---: | ---: | --- |
| Greater than +30 degrees | +24% | 0% | Turn clockwise toward the positive-error direction using forward drive only |
| Less than -30 degrees | 0% | +24% | Turn counter-clockwise toward the negative-error direction using forward drive only |
| Between -30 and +30 degrees | `28 + correction` | `28 - correction` | Move forward with a differential turn |

Navigation never commands a negative motor percentage: when the heading error
is large, it drives only the forward wheel on the side that turns the rover
toward the waypoint, leaving the other wheel neutral. This creates a forward
arc rather than a counter-rotating pivot; it may take more distance to align.
For the aligned forward case, `correction` is the integer result of
`heading_error * 0.8`. Thus zero error commands +28% to both motors; a positive
(clockwise) error speeds up the left motor (motor 1) and slows the right
(motor 2), while a negative error speeds up the right motor and slows the left.
Check the physical motor orientation with the drive wheels
raised: if the rover steers the wrong way, correct motor polarity or the
heading/mounting convention before running it on the ground.

Motor speed changes are ramped by 2 percentage points per motor update
(nominally every 20 ms). When changing direction, the command first ramps to
zero, holds neutral for 250 ms, and then ramps in the new direction.
Safety-stop calls bypass this ramp and immediately write neutral pulses.

When navigation is idle (`NAV_READY`), the four manual controls command each
motor independently at +100%, -100%, or 0%. With no direction button pressed,
the target for each motor is 0%.

The USB serial and BLE command interfaces also support direct manual control
while navigation is idle:

| Command | Motor 1 (left) | Motor 2 (right) |
| --- | ---: | ---: |
| `FORWARD [percent]` | `+percent` | `+percent` |
| `REVERSE [percent]` | `-percent` | `-percent` |
| `LEFT [percent]` while neutral | `-percent` | `+percent` |
| `RIGHT [percent]` while neutral | `+percent` | `-percent` |
| `DRIVE <left>,<right>` | Signed value -100..100 | Signed value -100..100 |

Omitted direction-command percentages default to 100. A remote motor command
stays active until another drive command or `STOP`. `FASTER` and `SLOWER`
adjust each nonzero motor's magnitude by 5 percentage points while preserving
its direction, bounded to 0–100%; for example, `FORWARD 50` followed by
`FASTER` sets both motors to +55%. These adjustments require a nonzero active
remote drive command. The physical direction buttons take priority and cancel
the remote command. Motor commands are rejected while navigation, calibration,
or waypoint entry is active, and they continue to honor the 10% TEST-mode
limit. `STOP` immediately neutralizes the motors and returns navigation to
idle. If speed is reduced to 0%, send a direction or `DRIVE` command again
before increasing speed.

Straight `FORWARD`, `REVERSE`, equal-wheel `DRIVE`, and straight physical
button input capture the current compass heading and hold it while driving.
Every 20 ms, the controller applies a proportional left/right speed
differential (`0.8` percentage points per degree of heading error), capped at
20 points and further limited so it cannot reverse either commanded motor.
Heading correction is suspended when the compass reading is unavailable or
older than one second; the requested motor speeds continue open loop.

While a remote forward/reverse command is active, `LEFT` and `RIGHT` change
the held compass target by 5 degrees counterclockwise or clockwise,
respectively, while retaining the current drive speed. The optional percentage
on those commands is only used for pivot speed while neutral. If the motors
are neutral, `LEFT` and `RIGHT` pivot in place at the selected percentage
(default 100%) until another command is issued.

`CALIBRATE` starts or advances the staged IMU calibration just like keypad
**B**: keep the rover still for the stationary capture, press/send it again
when prompted to capture north, then press/send it after a full compass sweep
to finish. `START` starts the route just like keypad **D**, including waypoint,
calibration, GPS, compass, and range checks. Both commands are available over
USB serial and BLE. `START` is refused while waypoint entry is in progress.

## Range behavior

- At 1000 mm or closer, navigation immediately stops both motors and enters
  obstacle-wait mode.
- In obstacle-wait mode, motors stay stopped until range is at least 1300 mm
  continuously for 2 seconds. A reading below 1300 mm resets that clear timer.
- Any invalid range result (including VL53L1X status `0x07`) or a range reading
  older than 500 ms immediately stops the motors. If it persists for 1000 ms,
  navigation enters sensor recovery. GPS and IMU/compass data are checked
  during recovery as well.
- A GPS fix older than 2500 ms is no longer used for navigation and immediately
  stops the motors. Navigation enters sensor recovery only if the GPS remains
  lost for another 5000 ms; a restored fix resumes guidance without entering
  the recovery state.
- Loss of IMU or compass data immediately stops the motors; if it persists for
  1000 ms, navigation enters sensor recovery.
- Navigation resumes automatically at the current waypoint when all required
  sensor data is valid and fresh again, provided recovery occurs within 60
  seconds. If a sensor remains unavailable for 60 seconds, navigation latches
  a fault and displays the sensor name. Restore the data, then press B1 or
  keypad D to restart the route from the first waypoint.
- The firmware treats valid `SIGNAL_FAIL` and `OUTOFBOUNDS_FAIL` results as no
  detected target at the sensor's 4 m limit. This is not proof that the path is
  clear; target reflectivity, size, and ambient infrared light can affect
  detection.

## Conditions that stop the motors

“Stop” here means the controller is commanded to neutral, normally with a
1500 us pulse. Some stops are temporary holds; others change the navigation
state or require an explicit restart.

| Condition | Motor behavior | What resumes operation |
| --- | --- | --- |
| Power-up/board initialization | Immediate neutral on both outputs | Manual input or start navigation when ready |
| `STOP` command or keypad **1** outside coordinate entry | Immediate neutral; route returns to idle and waypoint index resets | Manual controls, or press B1/keypad D to start again |
| `CLEAR` command | Immediate neutral; waypoints are erased and state returns to idle | Enter waypoints again |
| IMU calibration active | Immediate neutral; calibration can only start from idle | Finish calibration; then use manual controls or start a route |
| No manual direction button pressed in idle | Motor targets ramp toward neutral | Press a manual direction button |
| Route start | Immediate neutral while initializing the route | Guidance commands are applied by the next navigation update |
| Range at or below 1000 mm | Immediate neutral; obstacle-wait mode | Range stays at least 1300 mm for 2 seconds |
| Any invalid range data or data older than 500 ms | Immediate neutral; enters recovery if loss persists for 1000 ms | Data returns before delay or all sensors recover within 60 seconds after pause |
| GPS fix older than 2500 ms | Immediate neutral; enters recovery if GPS remains lost for 5000 ms | GPS recovers before delay or all sensors recover within 60 seconds after pause |
| ICM-20948 IMU read fails | Immediate neutral; enters recovery if loss persists for 1000 ms | Data returns before delay or all sensors recover within 60 seconds after pause |
| AK09916 compass data is unavailable or heading is older than 1000 ms | Immediate neutral; enters recovery if loss persists for 1000 ms | Data returns before delay or all sensors recover within 60 seconds after pause |
| Any sensor remains unavailable for 60 seconds | Immediate neutral; fault is latched and sensor name displayed | Restore sensor data, then press B1 or keypad D to restart from waypoint 1 |
| Current waypoint reached | Immediate neutral while advancing the route | Next waypoint guidance runs on the next update |
| Final waypoint reached within 4 m | Immediate neutral; navigation enters complete state | Start a route again with B1 or keypad D |
| Navigation is complete or faulted | Motor targets remain at zero | Start again when permitted, or use `STOP`/keypad 1 to return to idle |

A route start requires at least one waypoint, a current GPS fix, a valid compass
heading, and fresh valid range data. During navigation, GPS must remain current
within 2500 ms, range within 500 ms, and compass heading within 1000 ms. Failed
ICM-20948 reads are reported separately from unavailable AK09916 compass data.
When any sensor exceeds its freshness limit or reports invalid data, the motors
are stopped immediately. Navigation enters recovery only after GPS remains
lost for 5000 ms, or another sensor remains lost for 1000 ms. If a sensor
recovers before that delay, guidance continues without entering recovery. Once
paused, readings are retried for up to 60 seconds; recovery resumes at the
current waypoint, otherwise a sensor-specific fault is latched.

Press B1 or keypad D to start a route. Press keypad **1** outside coordinate
entry for the same action as the `STOP` command. During waypoint entry, `1`
remains a coordinate digit and D toggles the coordinate sign. To restart after
a latched sensor fault, first restore the sensor and then press B1 or keypad D;
the route starts again at its first waypoint rather than continuing where the
fault occurred.

## Indoor GPS test mode

Type `TEST` in the serial monitor while navigation is idle. Enter a simulated
GPS coordinate as `latitude,longitude` when prompted. Use `TEST CAL` instead
if you also want the firmware to simulate a positive IMU calibration status.
This override affects calibration status only: live IMU and compass data
continue to be read, and no calibration values are created or changed. Route
start requires either completed real calibration or the `TEST CAL` override,
as well as the normal live range and compass data. After the firmware
displays the warning to lift the drive wheels and notes the 10% motor limit,
type `ACK` to acknowledge it. Until the acknowledgement is received, B1/keypad D
cannot start navigation. The same start interlocks remain in effect: at least
one waypoint and valid live range and compass data are still required.

Test mode continuously reports the entered coordinate as the current GPS fix
and does not poll the live GPS receiver. The coordinate is fixed; this allows
steering commands to be tested against the entered waypoint but does not
simulate rover movement. A waypoint within the arrival radius may still be
considered reached immediately. `TEST OFF` exits test mode
when navigation is not running or paused, restores live GPS polling, and
restores the normal motor command limit. The 10% cap applies to manual and
navigation motor commands while test mode is active.

For calibration, point the rover toward true north and keep it level before
starting with keypad **B** or a three-second B1 hold. After the stationary
capture, press keypad **B** to record that direction as the heading reference,
then keep the rover level through a slow clockwise 360-degree turn. Press **B**
again after the turn. Heading is reported clockwise from the recorded
reference; the horizontal-only compass calculation has no tilt compensation.
B1 does not begin or complete the compass-capture stage.

The firmware also neutralizes outputs during active calibration and uses
immediate neutral on explicit stop, faults, obstacles, and waypoint arrivals.
Do initial drive tests with the wheels raised and have an independent emergency
stop available.

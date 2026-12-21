# arips_base_arduino_firmware
Firmware for Arips battery and motor control base board

## Serial drive control (Arduino Due)

Use the native USB port for the newline-delimited protocol. After each boot
or reconnect:

1. Send `timestamp <sec> <nanosec>` using the same clock as ROS. Refresh this
   periodically to compensate for drift. Before sync, telemetry uses uptime.
2. Publish `base_battery_enable_for_sec` (`std_msgs/msg/UInt32`) with a
   finite duration. Zero switches power off immediately. Renewing the
   duration while powered does not interrupt motion.
3. Publish `cmd_vel` (`geometry_msgs/msg/TwistStamped`) regularly, e.g. at
   20 Hz. Send a new command after enabling power; commands received while
   off are discarded. A missing sync or a stamp more than 500 ms old or
   100 ms ahead causes an immediate stop.

Each wheel is limited to 1.5 m/s and ramps at 2 m/s². For a controlled
stop, continue streaming zero velocity until the ramp finishes. The drivers
hold for about one second after reaching zero. Loss of commands for 500 ms
while moving or loss of power overrides the ramp and stops step pulses.
This does not guarantee an instantaneous mechanical stop.

TC6/TC7 generate and count step pulses. TC8 runs the ramp and timeouts at
1 kHz independently of serial processing. If the foreground stalls, the
hardware watchdog resets the board (nominally 1 s). Reconnect and resync
after a reset. The optional `-DENABLE_IMU` build allows 3 s for the watchdog
and accepts calibration only with a successfully initialized MPU9250 and
motor power off.

`wheel_odom` estimates travel from step pulses, not encoders. Its covariance
is a starting estimate, not a measurement of slip or missed motor steps.
Tune it against independent measurements before relying on it for fusion.

## Checks

Build with `pio run -e serial`. Run the hardware-independent tests with
`g++ -std=c++11 -Iinclude test/drive_control.cpp -o /tmp/drive-test && /tmp/drive-test`.

## Drive soak test (Linux)

Raise the wheels clear, secure the base, and stop any serial bridge first.
Run `python3 test/drive_soak.py drive.csv` with a new output filename.
The test uses the Due native USB port directly. Override it with
`--port /dev/ttyACM1` after checking the device identity. The default
360-second run cycles through arcs, straight travel, rotation and reverse
at up to 0.2 m/s linear and 0.8 rad/s angular. Use `--seconds` to change the duration.
Add `--fast` for up to 0.4 m/s linear and 1.5 rad/s angular.
Use `--pauses` to stream zero velocity for 1–5 seconds every two arcs
while continuing to renew base power.

The CSV records host elapsed time, commands, odometry and device timestamps.
After allowing 750 ms for each ramp, the test flags errors exceeding
0.05 m/s or 0.2 rad/s for 250 ms and stops the test.
A 300 ms odometry gap or USB error ends the run. All three conditions
produce a nonzero exit status. On exit it attempts a ramped stop and powers
off the base. A disconnected port prevents those writes. The test renews
a three-second power lease and never automatically reconnects.

## ROS 2 drive soak test

With the wheels clear, start the normal `arips_serial_bridge` serial node
on the native Due port and ensure no other node commands motion or power.
In a sourced ROS 2 workspace run `python3 test/ros_drive_soak.py ros.csv`
with a new filename. Keep both test scripts in the same directory.

The node waits for bridge subscriptions and synchronized `wheel_odom`,
then publishes `TwistStamped` on `cmd_vel` at about 25 Hz. It runs the
slower profile for six minutes and the faster profile with pauses for
four minutes, renewing power throughout. Angular velocity varies with every moving command. The test models the
2 m/s² wheel ramps and checks linear, angular and individual wheel speeds
even during transitions. It uses the same gap and linear/angular error
thresholds as the direct test. The CSV includes the host arrival time
relative to the start, odometry header stamp and message age in seconds.
The node sends zero velocity and requests power off on exit.

## Passive ROS 2 drive monitor

Run `python3 test/ros_drive_soak.py --monitor drive_incidents` in the
same sourced ROS environment as the controller and bridge. **Keep
`--monitor` in the command.** The mode without that flag actively drives.
The monitor only subscribes to `cmd_vel` and `wheel_odom` for drive data.
It never opens the serial port, commands motion or switches power.
Start the normal bridge and controller separately. Stop monitoring with Ctrl+C.

Each incident JSONL file contains the previous 10 seconds available,
the incident and 10 seconds after it clears. Overlapping windows share
one file. Each message includes its full ROS fields, monotonic receipt
time in seconds and wall time in nanoseconds. Odometry records include
expected and reported wheel speeds in m/s. These are estimates from
commands and step pulses, respectively. Neither measures physical slip.

Look for `detected`, `cleared` and `timeout` events. The monitor flags
a 300 ms odometry gap while commands are recent, a 300 ms command gap
after a nonzero command, invalid feedback, or a mismatch lasting 250 ms
(over 0.05 m/s linear, 0.2 rad/s angular or 0.06 m/s on either wheel).
After 500 ms without commands the monitor stops comparing velocities
until commands resume. A timeout ends a check without confirming recovery.
Intentional command silence or driving with power off may trigger captures.
Run `python3 test/test_ros_monitor.py` to test capture without driving.

## Queued arc motion

Build `arips_base_msgs` and `arips_serial_bridge` in the ROS 2 workspace,
source the overlay and restart the bridge after flashing the Due. Use the
same clock sync and power lease as for `cmd_vel`. The bridge discovers
`gseg` (arips_base_msgs/msg/GeoSegment) at connection time. For example,
these messages describe a 0.15 m arc followed by a turn in place. Queue
both before the cut becomes too close to brake.

```yaml
{linear: 0.2, rot: 0.4, duration: {sec: 1}, id: 1}
---
{linear: 0.0, rot: -0.5, duration: {nanosec: 500000000}, id: 2, after_id: 1, after_completion_fraction: 0.75}
```

- The 50 slots include the executing segment. New unlinked commands append.
  A nonnegative ID can replace a queued command, discarding its successors.
  Linking to a previous ID sets its end fraction and replaces its successors.
  A full queue ignores extra appends. Durations over one second are ignored.
- Nominal speed times duration defines travel and heading change. Ramps may
  extend wall time. Both speeds zero means dwell. Zero duration schedules
  a stop at the specified cut, or cancels immediately without a reference.
- An active ID collision, missing parent, passed cut or infeasible cut clears
  the queue and starts maximum braking. Allow for both communication delay
  and braking distance. A stop request cannot undo motion already made.
- The 1 kHz controller plans from wheel pulse counts. At a join it may
  change each wheel speed by up to 10 mm/s in one tick (classic jerk,
  `Trajectory::junctionDelta` in `include/geo_segment.h`). Larger changes
  require slowing before the boundary. Reversals pass through zero.
- The 500 ms streaming timeout applies to `cmd_vel`. Queued motion can run
  without new commands while power is leased. Any `cmd_vel` clears the
  queue. Power loss clears it too. Starting a queue during velocity control
  first ramps the wheels to rest.
- `gseg_progress` (arips_base_msgs/msg/GeoSegmentProgress) shares a timestamp
  with `wheel_odom`. Fraction is the projection of signed wheel displacement
  onto the full planned wheel travel, or elapsed fraction during a dwell.
  Remaining time is nominal to the planned cut. Idle reports (-1, 1, 0).
  Anonymous segments also have ID -1. Short segments may fall between samples.

Run `g++ -std=c++11 -Iinclude test/geo_segment.cpp -o /tmp/geo-test && /tmp/geo-test`.
For hardware tests secure the base with wheels clear. Use ROS_DOMAIN_ID=42
in two shells with the overlay sourced. Run the bridge on the native port
in one shell and `python3 test/ros_geo_segment.py` in the other. The test
node commands motion and switches motor power off on exit. It compares
pulse odometry with integrated reference arcs, not ground truth.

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

"""Drive for ten minutes, or observe existing traffic with --monitor."""
import argparse
import json
import csv
import math
from collections import deque
from pathlib import Path
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt32

from drive_soak import FAST_ARCS, SLOW_ARCS, clock


def profile():
    for index in range(90):
        yield 4, SLOW_ARCS[index % len(SLOW_ARCS)]
    phase = 0
    while True:
        yield 4, FAST_ARCS[phase % len(FAST_ARCS)]
        phase += 1
        if phase % 2 == 0:
            yield 1 + (phase // 2 - 1) % 5, (0, 0)


def ramp(state, now):
    # The firmware limits each wheel to 2 m/s², including through zero.
    when, speeds, targets = state
    delta = max(0, now - when) * 2
    return tuple(x + max(-delta, min(delta, y-x)) for x, y in zip(speeds, targets))


def wheels(v, w):
    return v - .162*w, v + .162*w


def expected(history, now):
    # Each reading averages about 41 ms of step pulses. Estimate the
    # wheel speeds at the midpoint, allowing for ROS/USB delivery.
    midpoint = now - .026
    state = next((h for h in reversed(history) if h[0] <= midpoint), history[0])
    return ramp(state, midpoint)


def deviates(x, z, left, right):
    actual_l, actual_r = wheels(x, z)
    return (abs(x-(left+right)/2) > .05 or abs(z-(right-left)/.324) > .2
            or max(abs(actual_l-left), abs(actual_r-right)) > .06)


class Monitor:
    """Observe commands and feedback without controlling the robot."""

    def __init__(self, directory):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True)
        self.buffer = deque()
        self.output = None
        self.until = 0
        self.active = set()
        self.history = deque([(clock(), (0, 0), (0, 0))], maxlen=128)
        self.last_cmd = self.last_odom = self.first_cmd = None
        self.bad_since = None
        self.moving = False

    def close(self):
        if self.output:
            self.output.close()
            self.output = None

    def record(self, now, **fields):
        line = json.dumps(dict(monotonic=now, received_ns=time.time_ns(), **fields)) + '\n'
        self.buffer.append((now, line))
        while self.buffer[0][0] < now - 10:
            self.buffer.popleft()
        if self.output:
            self.output.write(line)

    def condition(self, now, name, present, ended='cleared'):
        if present == (name in self.active):
            return
        if present:
            self.active.add(name)
            if not self.output:
                path = self.directory / f'incident-{time.time_ns()}.jsonl'
                self.output = path.open('x', buffering=1)
                self.output.writelines(line for t, line in self.buffer if now-t <= 10)
        else:
            self.active.remove(name)
        self.until = now + 10
        event = 'detected' if present else ended
        self.record(now, event=event, reason=name)
        print(event, name, self.output.name, flush=True)

    def tick(self):
        now = clock()
        if self.last_cmd is None:
            return
        silence = now - self.last_cmd
        self.condition(now, 'cmd_gap', self.moving and .3 < silence < .5, 'timeout')
        self.condition(now, 'odom_gap', silence < .5 and
                       now - max(self.last_odom or 0, self.first_cmd) > .3, 'timeout')
        if silence >= .5 or now - max(self.last_odom or 0, self.first_cmd) > .3:
            self.bad_since = None
            self.condition(now, 'mismatch', False, 'timeout')
            self.condition(now, 'invalid', False, 'timeout')
        if self.output and not self.active and now >= self.until:
            self.close()

    def command(self, msg):
        now = clock()
        if self.last_cmd is None:
            print('Receiving cmd_vel', flush=True)
        if self.last_cmd is None or now - self.last_cmd >= .5:
            self.first_cmd = now
            self.history.clear()
            self.history.append((now, (0, 0), (0, 0)))
        self.last_cmd = now
        target = wheels(msg.twist.linear.x, msg.twist.angular.z)
        self.moving = any(target)
        scale = max(1., max(map(abs, target)) / 1.5)
        target = tuple(x/scale for x in target)
        self.history.append((now, ramp(self.history[-1], now), target))
        self.record(now, topic='cmd_vel', msg=message_to_ordereddict(msg))
        self.condition(now, 'cmd_gap', False)

    def odom(self, msg):
        now = clock()
        if self.last_odom is None:
            print('Receiving wheel_odom', flush=True)
        self.last_odom = now
        x, z = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        left, right = expected(self.history, now)
        actual_l, actual_r = wheels(x, z)
        self.record(now, topic='wheel_odom', msg=message_to_ordereddict(msg),
                    expected_left=left, expected_right=right,
                    actual_left=actual_l, actual_right=actual_r)
        self.condition(now, 'odom_gap', False)
        if self.last_cmd is None or now - self.last_cmd >= .5:
            return
        invalid = not all(map(math.isfinite, (x, z))) or max(abs(actual_l), abs(actual_r)) > 1.55
        self.condition(now, 'invalid', invalid)
        if deviates(x, z, left, right):
            self.bad_since = self.bad_since or now
        else:
            self.bad_since = None
        self.condition(now, 'mismatch', self.bad_since is not None and now-self.bad_since >= .25)


def monitor(node, directory):
    recorder = Monitor(directory)
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(TwistStamped, 'cmd_vel', recorder.command, qos)
    node.create_subscription(Odometry, 'wheel_odom', recorder.odom, qos)
    node.create_timer(.025, recorder.tick)
    print('Passive monitor ready', directory, flush=True)
    try:
        rclpy.spin(node)
    finally:
        recorder.close()


def run(node, log):
    cmd = node.create_publisher(TwistStamped, 'cmd_vel', 10)
    power = node.create_publisher(UInt32, 'base_battery_enable_for_sec', 10)
    start = None
    last = 0
    bad = None
    v = w = 0.0
    history = deque([(clock(), (0, 0), (0, 0))], maxlen=16)
    log.writerow(['elapsed', 'event', 'cmd_v', 'cmd_w', 'odom_v', 'odom_w', 'stamp', 'age', 'expected_v', 'expected_w', 'left_error', 'right_error'])

    def send(v, w):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        cmd.publish(msg)

    def receive(msg):
        nonlocal last, bad
        now = clock()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = time.time() - stamp
        if start is None:
            if abs(age) < .1:
                last = now
            return
        x, z = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        left, right = expected(history, now)
        expected_v, expected_w = (left+right)/2, (right-left)/.324
        actual_l, actual_r = wheels(x, z)
        dl, dr = actual_l-left, actual_r-right
        event = 'odom'
        if now - last > .3:
            event = 'gap'
        elif not all(map(math.isfinite, (x, z))) or max(abs(actual_l), abs(actual_r)) > .70:
            event = 'invalid'
        elif deviates(x, z, left, right):
            bad = bad or now
            if now - bad >= .25:
                event = 'mismatch'
        else:
            bad = None
        last = now
        log.writerow([now-start, event, v, w, x, z, stamp, age, expected_v, expected_w, dl, dr])
        if event != 'odom':
            raise SystemExit(f'{now-start:.3f}s {event}: target {v}, {w}, odom {x}, {z}')

    node.create_subscription(Odometry, 'wheel_odom', receive, 10)
    deadline = clock() + 10
    while not (cmd.get_subscription_count() and power.get_subscription_count()
               and clock() - last < .1):
        if clock() > deadline:
            raise SystemExit('Bridge subscriptions or synchronized odometry missing')
        rclpy.spin_once(node, timeout_sec=.05)
    if node.count_publishers('cmd_vel') != 1:
        raise SystemExit('Unexpected cmd_vel publisher count')
    phases = profile()
    start = clock()
    next_cmd = renew = next_phase = 0
    print('ROS drive started', flush=True)
    try:
        while clock() - start < 600:
            now = clock()
            t = now - start
            if now - last > .3:
                log.writerow([t, 'gap', v, w])
                raise SystemExit(f'{t:.3f}s missing wheel_odom')
            if now >= next_cmd:
                if now >= renew:
                    power.publish(UInt32(data=3))
                    renew = now + 1
                if t >= next_phase:
                    length, (v, base_w) = next(phases)
                    next_phase += length
                # Keep the peak within the selected profile, including turns.
                w = 0.0
                if v or base_w:
                    w = .9*base_w + (.08 if t < 360 else .15)*math.sin(2.3*t)
                history.append((now, ramp(history[-1], now), wheels(v, w)))
                send(v, w)
                log.writerow([t, 'cmd', v, w])
                next_cmd = now + .04
            rclpy.spin_once(node, timeout_sec=max(0., next_cmd-clock()))
    finally:
        try:
            for _ in range(10):
                send(0, 0)
                time.sleep(.05)
        finally:
            power.publish(UInt32(data=0))
            time.sleep(.15)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--monitor', action='store_true',
                        help='only subscribe and save incidents to OUTPUT directory')
    parser.add_argument('output', type=Path, help='new drive CSV or monitor directory')
    args = parser.parse_args()
    with rclpy.init(signal_handler_options=SignalHandlerOptions.NO):
        node = rclpy.create_node('drive_monitor' if args.monitor else 'drive_soak')
        try:
            if args.monitor:
                monitor(node, args.output)
            else:
                with args.output.open('x', buffering=1) as output:
                    run(node, csv.writer(output))
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()

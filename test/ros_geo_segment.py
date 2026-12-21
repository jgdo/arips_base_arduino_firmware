"""Run only with the wheels raised and an isolated ARIPS serial bridge."""
import math
import time

import rclpy
from arips_base_msgs.msg import GeoSegment, GeoSegmentProgress
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt32


def arc(i, v=0., w=0., ms=1000, after=-1, fraction=1.):
    a = GeoSegment(id=i, linear=float(v), rot=float(w), after_id=after,
                   after_completion_fraction=float(fraction))
    a.duration.sec, a.duration.nanosec = divmod(ms * 1000000, 1000000000)
    return a


def integrate(pose, a, f=1.):
    x, y, yaw = pose
    t = (a.duration.sec + a.duration.nanosec * 1e-9) * f
    turn = t * a.rot
    d = a.linear * t if not turn else 2 * a.linear * math.sin(turn/2) / a.rot
    return x + d*math.cos(yaw+turn/2), y + d*math.sin(yaw+turn/2), yaw + turn


def error(actual, expected):
    dx, dy, da = (x-y for x, y in zip(actual, expected))
    mm = 1000*math.hypot(dx, dy)
    deg = abs(math.degrees(math.remainder(da, 2*math.pi)))
    return mm, deg


def check(label, actual, expected):
    mm, deg = error(actual, expected)
    print(f'{label}: {mm:.4f} mm, {deg:.5f} deg', flush=True)
    assert mm <= 1 and deg <= .1, (actual, expected)


class TestDrive:
    def __init__(self, node):
        self.node = node
        self.power = node.create_publisher(UInt32, 'base_battery_enable_for_sec', 10)
        self.cmd = node.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.gseg = node.create_publisher(GeoSegment, 'gseg', 64)
        self.pose = self.p = None
        self.still = False
        self.seen = set()
        self.samples = {}
        self.positions = {}
        self.renew = False
        node.create_subscription(Odometry, 'wheel_odom', self.odom, 50)
        node.create_subscription(GeoSegmentProgress, 'gseg_progress', self.progress, 50)
        node.create_timer(.5, self.lease)

    def lease(self):
        if self.renew:
            self.power.publish(UInt32(data=2))

    def odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y,
                     2*math.atan2(p.orientation.z, p.orientation.w))
        stamp = msg.header.stamp
        self.positions[stamp.sec, stamp.nanosec] = self.pose
        self.still = not (msg.twist.twist.linear.x or msg.twist.twist.angular.z)

    def progress(self, p):
        self.p = p
        assert 0 <= p.progress_fraction <= 1
        stamp = p.header.stamp
        self.samples[stamp.sec, stamp.nanosec] = (p.id, p.progress_fraction)
        self.seen.add(p.id)

    def verify_motion(self, references):
        errors = []
        observed = set()
        for stamp, (i, fraction) in self.samples.items():
            if stamp in self.positions and i in references:
                start, cmd = references[i]
                errors.append(error(self.positions[stamp], integrate(start, cmd, fraction)))
                observed.add(i)
        assert observed == set(references), observed
        mm, deg = map(max, zip(*errors))
        print(f'{len(errors)} paired samples: peak {mm:.4f} mm, {deg:.5f} deg')
        assert mm <= 1 and deg <= .1

    def wait(self, condition, timeout=5.):
        end = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > end:
                raise TimeoutError((self.p, self.pose, self.seen))
            rclpy.spin_once(self.node, timeout_sec=.02)

    def delay(self, seconds):
        end = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= end)

    def idle(self):
        self.wait(lambda: self.p.id == -1 and self.p.progress_fraction == 1 and self.still)
        self.delay(.12)
        assert self.still and self.p.id == -1
        assert not (self.p.remaining_duration.sec or self.p.remaining_duration.nanosec)

    def send(self, *commands):
        for a in commands:
            self.gseg.publish(a)

    def run(self):
        self.wait(lambda: all(pub.get_subscription_count() == 1 for pub in
                              (self.power, self.cmd, self.gseg)) and self.p and self.pose)
        self.idle()
        self.renew = True
        self.lease()
        self.delay(.2)
        a = arc(1, .18, .4)
        b = arc(2, .18, .45, 800, 1)
        c = arc(3, .12, -.6, 700, 2)
        start = self.pose
        self.send(a, b, c)
        for i in [1, 2, 3]:
            self.wait(lambda: self.p.id == i)
        self.idle()
        check('full arcs', self.pose, integrate(integrate(integrate(start, a), b), c))

        end_a = integrate(start, a)
        self.verify_motion({1: (start, a), 2: (end_a, b), 3: (integrate(end_a, b), c)})

        # Revise a moving arc without inserting a pause. The original
        # successor must disappear and the replacement starts at 65%.
        start = self.pose
        first = arc(10, .2, .5)
        follow = arc(11, .16, -.25, 800, 10, .65)
        self.send(first, arc(12, -.1, after=10))
        self.wait(lambda: self.p.id == 10 and self.p.progress_fraction >= .2)
        assert self.p.progress_fraction <= .5
        print('moving cut sent at', self.p.progress_fraction)
        self.send(follow)
        self.wait(lambda: self.p.id == 11)
        self.idle()
        assert 12 not in self.seen
        cut = integrate(start, first, .65)
        self.verify_motion({10: (start, first), 11: (cut, follow)})
        check('moving cut endpoint', self.pose, integrate(cut, follow))

        for stop in (True, False):
            start = self.pose
            self.send(a, b)
            self.wait(lambda: self.p.id == 1 and self.p.progress_fraction >= .25)
            assert self.p.progress_fraction < .6
            print('injecting at', self.p.progress_fraction, flush=True)
            # Pause makes the cut pose observable across several odometry frames.
            self.send(arc(4, ms=0 if stop else 250, after=1, fraction=.75))
            target = integrate(start, a, .75)
            if not stop:
                spin = arc(5, 0, -.5, 600, 4)
                self.send(spin)
                self.wait(lambda: self.p.id == 4 and self.still)
                check('cut', self.pose, target)
                self.wait(lambda: self.p.id == 5)
                target = integrate(target, spin)
            self.idle()
            check('scheduled stop' if stop else 'cut then spin', self.pose, target)

        start = self.pose
        self.send(a, b, c, arc(2, -.1, 0, 500, 1), arc(6, .2, ms=1001))
        self.wait(lambda: self.p.id == 2)
        self.idle()
        check('replace and reverse', self.pose, integrate(integrate(start, a), arc(2, -.1, ms=500)))

        for name, bad in [('late', arc(9, after=1, fraction=.1)),
                          ('missing', arc(9, after=123)), ('active', a),
                          ('stop', arc(-1, ms=0)), ('cmd_vel', None)]:
            self.send(a, b)
            self.wait(lambda: self.p.id == 1 and self.p.progress_fraction > .3)
            if bad:
                self.send(bad)
            else:
                cmd = TwistStamped()
                cmd.header.stamp = self.node.get_clock().now().to_msg()
                self.cmd.publish(cmd)
            self.wait(lambda: self.p.id == -1, .35)
            self.idle()
            print(name, 'stopped', flush=True)

        # At cruise the new stop is 15 mm away and braking needs 22.5 mm.
        # The host also checks this case without transport latency.
        self.send(arc(20, .3), arc(21, .1, after=20))
        self.wait(lambda: self.p.id == 20 and self.p.progress_fraction > .3)
        self.send(arc(-1, ms=0, after=20, fraction=self.p.progress_fraction+.05))
        self.wait(lambda: self.p.id == -1, .35)
        self.idle()
        assert 21 not in self.seen

        self.seen.clear()
        self.send(*(arc(i, ms=750 if i == 100 else 70) for i in range(100, 150)))
        self.wait(lambda: self.p.id == 100)
        assert self.p.progress_fraction < .5
        self.send(arc(150, ms=300))
        self.idle()
        assert set(range(100, 150)) <= self.seen and 150 not in self.seen, self.seen
        print('50-slot burst and overflow passed')

        expected = self.pose
        commands = [arc(200+i, .15, (i % 7 - 3)*.04, 150,
                        199+i if i else -1) for i in range(50)]
        references = {}
        for command in commands:
            references[command.id] = (expected, command)
            expected = integrate(expected, command)
        self.send(*commands)
        self.wait(lambda: self.p.id == 200)
        self.wait(lambda: self.p.id == 249, 18)
        self.idle()
        self.verify_motion(references)
        check('50 moving arcs', self.pose, expected)

    def close(self):
        self.renew = False
        self.power.publish(UInt32(data=0))
        self.delay(.15)


def main():
    with rclpy.init():
        test = TestDrive(rclpy.create_node('geo_segment_test'))
        try:
            test.run()
        finally:
            test.close()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass

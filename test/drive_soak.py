"""Linux Arduino Due motor test. Run only with wheels clear."""
import argparse
import csv
import fcntl
import json
import os
import select
import termios
import time
import tty

PORT = '/dev/serial/by-id/usb-Arduino_Arduino_Due-if00'
SLOW_ARCS = [(.16, .45), (.2, 0), (.14, -.65), (.08, .8),
        (.175, -.35), (0, -.8), (-.125, .3), (.15, -.5)]
FAST_ARCS = [(.32, .9), (.4, 0), (.28, -1.3), (.16, 1.5),
             (.35, -.7), (0, -1.5), (-.25, .6), (.3, -1)]
clock = time.monotonic


def command(v, w):
    sec, ns = divmod(time.time_ns(), 10**9)
    body = dict(header=dict(stamp=dict(sec=sec, nanosec=ns)),
                twist=dict(linear=dict(x=v), angular=dict(z=w)))
    return 'pub cmd_vel geometry_msgs/msg/TwistStamped ' + json.dumps(body) + '\n'


def monitor(fd, log, duration, arcs, pauses):
    def send(line):
        data = line.encode()
        if os.write(fd, data) != len(data):
            raise IOError('short USB write')

    def power(seconds):
        send('pub base_battery_enable_for_sec std_msgs/msg/UInt32 '
             + json.dumps(dict(data=seconds)) + '\n')

    def stop():
        try:
            for _ in range(10):
                send(command(0, 0))
                time.sleep(.05)
        finally:
            power(0)

    log.writerow(['elapsed', 'event', 'cmd_v', 'cmd_w', 'odom_v', 'odom_w', 'stamp', 'detail'])
    start = last = clock()
    next_cmd = renew = 0
    sync_sent = 0
    buf = b''
    bad = None
    active = failed = False
    v = w = 0
    phase = 0
    next_phase = 0
    paused = False
    try:
        while True:
            now = clock()
            t = now - start
            if now - last > (.3 if active else 3):
                log.writerow([t, 'gap', v, w])
                raise SystemExit(f'{t:.3f}s missing synchronized wheel_odom')
            if failed or (active and t >= duration):
                return failed
            if active and now >= next_cmd:
                if now >= renew:
                    sec, ns = divmod(time.time_ns(), 10**9)
                    send(f'timestamp {sec} {ns}\n')
                    power(3)
                    renew = now + 1
                if t >= next_phase:
                    if pauses and phase and phase % 2 == 0 and not paused:
                        paused = True
                        v, w = 0, 0
                        next_phase = t + 1 + (phase // 2 - 1) % 5
                    else:
                        paused = False
                        v, w = arcs[phase % len(arcs)]
                        phase += 1
                        next_phase = t + 4
                    changed = now
                    bad = None
                send(command(v, w))
                log.writerow([t, 'cmd', v, w])
                next_cmd = now + .05
            if not select.select([fd], [], [], .005)[0]:
                continue
            data = os.read(fd, 8192)
            if not data:
                raise IOError('USB disconnected')
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                if not line.startswith(b'pub wheel_odom '):
                    continue
                try:
                    msg = json.loads(line.split(b' ', 3)[3])
                    twist = msg['twist']['twist']
                    x, z = twist['linear']['x'], twist['angular']['z']
                    stamp = msg['header']['stamp']
                except (ValueError, KeyError, IndexError, TypeError):
                    log.writerow([t, 'invalid', v, w])
                    continue
                stamp_s = stamp['sec'] + stamp['nanosec'] * 1e-9
                if not active:
                    if not sync_sent or abs(time.time() - stamp_s) > .1:
                        if clock() - sync_sent > .2:
                            sec, ns = divmod(time.time_ns(), 10**9)
                            send(f'timestamp {sec} {ns}\n')
                            sync_sent = clock()
                        continue
                    last = clock()
                    start = last
                    active = True
                    print('Odometry online', flush=True)
                    break
                last = clock()
                event = 'odom'
                if last - changed > .75 and (abs(x-v) > .05 or abs(z-w) > .2):
                    if bad is None:
                        bad = last
                    if last - bad >= .25:
                        event = 'mismatch'
                        if not failed:
                            print(t, event, v, w, x, z, flush=True)
                        failed = True
                else:
                    bad = None
                log.writerow([last-start, event, v, w, x, z,
                              stamp_s])
    except OSError as error:
        log.writerow([clock()-start, 'usb_error', v, w, '', '', '', str(error)])
        raise SystemExit(f'{clock()-start:.3f}s USB failure: {error}') from None
    finally:
        if active:
            try:
                stop()
            except OSError as error:
                log.writerow([clock()-start, 'stop_error', 0, 0, '', '', '', str(error)])
                raise SystemExit(f'{clock()-start:.3f}s stop transmission failed: {error}') from None


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=360)
    parser.add_argument('--pauses', action='store_true',
                        help='stream zero for 1-5 seconds every two arcs')
    parser.add_argument('--fast', action='store_true',
                        help='increase limits to 0.4 m/s and 1.5 rad/s')
    parser.add_argument('--port', default=PORT)
    parser.add_argument('csv')
    args = parser.parse_args()
    with open(args.csv, 'x', buffering=1) as output:
        fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        try:
            tty.setraw(fd)
            attrs = termios.tcgetattr(fd)
            attrs[4:6] = [termios.B1000000] * 2
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIFLUSH)
            arcs = FAST_ARCS if args.fast else SLOW_ARCS
            raise SystemExit(int(monitor(fd, csv.writer(output), args.seconds, arcs, args.pauses)))
        finally:
            try:
                fcntl.ioctl(fd, termios.TIOCNXCL)
            except OSError:
                pass
            os.close(fd)

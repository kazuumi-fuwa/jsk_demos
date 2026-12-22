#!/usr/bin/env python3
"""Open-loop G1 walking through GEAR Sonic /cmd_vel (time x speed), like the
reference base_control.py (Nyomonyomo6543/jsk_demos, scripts/wada/refactoring).

Distance is NOT measured: the robot is commanded at a constant speed for
distance/speed seconds, then zero velocity is sent. Always measure where it
actually stopped. GEAR Sonic control must already be enabled by the operator:
  ros2 service call /gear_sonic_interface/enable_control std_srvs/srv/SetBool "{data: true}"

Standalone test (PLAN ONLY without --execute):
  python3 motion/g1_base_walk.py --distance-m 0.10 --speed-m-s 0.10 --execute
"""
import argparse
import math
import signal
import sys
import time

# Reference limits (BaseRobotConfig): walk_speed_max 1.2 m/s, rotate_speed_max 0.5 rad/s.
# Holding cloth, pass a much lower speed (e.g. 0.10 m/s, cap 0.20) from the caller.
WALK_SPEED_MAX = 1.2
ROTATE_SPEED_MAX = 0.5
MAX_DISTANCE_M = 1.0
RATE_HZ = 20.0


def walk_plan(distance_m, speed_m_s, max_speed_m_s=WALK_SPEED_MAX):
    """Signed distance -> (vx, seconds). Raises on unsafe or meaningless requests."""
    for value, label in ((distance_m, 'distance'), (speed_m_s, 'speed')):
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{label} must be a finite number')
    if speed_m_s <= 0 or speed_m_s > min(max_speed_m_s, WALK_SPEED_MAX):
        raise ValueError(f'speed {speed_m_s} m/s outside (0, {min(max_speed_m_s, WALK_SPEED_MAX)}]')
    if abs(distance_m) > MAX_DISTANCE_M:
        raise ValueError(f'distance {distance_m:.3f} m exceeds {MAX_DISTANCE_M} m per command')
    if abs(distance_m) < 1e-3:
        return 0., 0.
    return math.copysign(speed_m_s, distance_m), abs(distance_m) / speed_m_s


def turn_plan(angle_rad, speed_rad_s):
    """Signed left turn -> (wz, seconds). Raises on unsafe or meaningless requests."""
    for value, label in ((angle_rad, 'angle'), (speed_rad_s, 'turn speed')):
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f'{label} must be a finite number')
    if not 0 < speed_rad_s <= ROTATE_SPEED_MAX:
        raise ValueError(f'turn speed {speed_rad_s} rad/s outside (0, {ROTATE_SPEED_MAX}]')
    if abs(angle_rad) > math.pi:
        raise ValueError(f'angle {angle_rad:.3f} rad exceeds half a turn per command')
    return (math.copysign(speed_rad_s, angle_rad), abs(angle_rad) / speed_rad_s) if abs(angle_rad) > 1e-3 else (0., 0.)


class BaseWalker:
    """Publishes /cmd_vel on an existing rclpy node. Stops on any exit path."""

    def __init__(self, node, topic='/cmd_vel'):
        from geometry_msgs.msg import Twist
        self.node, self.topic, self.Twist = node, topic, Twist
        self.publisher = node.create_publisher(Twist, topic, 10)
        self.discovered = False

    def subscribers(self):
        return self.publisher.get_subscription_count()

    def stop(self, repeats=5):
        import rclpy
        for _ in range(repeats):
            self.publisher.publish(self.Twist())
            rclpy.spin_once(self.node, timeout_sec=1. / RATE_HZ)

    def walk(self, distance_m, speed_m_s, max_speed_m_s=WALK_SPEED_MAX, require_subscriber=True,
             settle_s=1.0):
        """Command forward (negative = backward) walking; returns the commanded (vx, seconds)."""
        vx, seconds = walk_plan(distance_m, speed_m_s, max_speed_m_s)
        self._drive(vx, 0., seconds, require_subscriber, settle_s)
        return vx, seconds

    def turn(self, angle_rad, speed_rad_s, require_subscriber=True, settle_s=1.0):
        """Command a turn on the spot (positive = left); returns the commanded (wz, seconds)."""
        wz, seconds = turn_plan(angle_rad, speed_rad_s)
        self._drive(0., wz, seconds, require_subscriber, settle_s)
        return wz, seconds

    def sidestep(self, distance_m, speed_m_s, max_speed_m_s=WALK_SPEED_MAX, require_subscriber=True,
                 settle_s=1.0):
        """Command a step sideways (positive = left), facing the same way; returns the commanded (vy, seconds)."""
        vy, seconds = walk_plan(distance_m, speed_m_s, max_speed_m_s)
        self._drive(0., 0., seconds, require_subscriber, settle_s, vy)
        return vy, seconds

    def _drive(self, vx, wz, seconds, require_subscriber, settle_s, vy=0.):
        import rclpy
        from short_words import SafeRequested, typed_safe
        # A new publisher is not connected at once, and commands sent before that are lost: the first
        # walk or turn would fall short.
        end = time.monotonic() + (0. if self.discovered else 2.)
        while self.subscribers() == 0 and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.discovered = True
        if require_subscriber and self.subscribers() == 0:
            raise RuntimeError(f'No subscriber on {self.topic}; is GEAR Sonic running and enabled?')
        msg = self.Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        print(f'WALK {self.topic}: vx {vx:+.3f} m/s, vy {vy:+.3f} m/s, wz {wz:+.3f} rad/s for {seconds:.2f} s (Ctrl+C or safe stops)', flush=True)
        # rclpy's SIGINT handler shuts the context down, after which no stop could be
        # published. While walking, Ctrl+C only sets a flag; zero velocity is sent first.
        interrupted = []
        previous = signal.getsignal(signal.SIGINT)
        signal.signal(signal.SIGINT, lambda *_: interrupted.append(True))
        try:
            end = time.monotonic() + seconds
            tick = time.monotonic()
            while time.monotonic() < end and not interrupted:
                if typed_safe():
                    interrupted.append('safe')
                    break
                if not rclpy.ok():
                    raise RuntimeError('ROS shut down while walking')
                if time.monotonic() >= tick:  # fixed RATE_HZ; spin_once returns early on traffic
                    self.publisher.publish(msg)
                    tick += 1. / RATE_HZ
                rclpy.spin_once(self.node, timeout_sec=max(0., min(tick, end) - time.monotonic()))
        finally:
            self.stop()
            signal.signal(signal.SIGINT, previous if callable(previous) or previous in
                          (signal.SIG_DFL, signal.SIG_IGN) else signal.default_int_handler)
        if 'safe' in interrupted:
            raise SafeRequested()       # zero velocity was sent above
        if interrupted:
            raise KeyboardInterrupt('Walking interrupted; zero velocity sent')
        print(f'WALK stopped; waiting {settle_s:.1f} s for the robot to settle', flush=True)
        end = time.monotonic() + settle_s
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--distance-m', type=float, required=True, help='Forward distance (negative = backward)')
    p.add_argument('--speed-m-s', type=float, default=0.10)
    p.add_argument('--topic', default='/cmd_vel')
    p.add_argument('--execute', action='store_true', help='Send /cmd_vel after typing the confirmation')
    args = p.parse_args()
    vx, seconds = walk_plan(args.distance_m, args.speed_m_s)
    print(f'PLAN: vx {vx:+.3f} m/s for {seconds:.2f} s on {args.topic} (open loop)', flush=True)
    if not args.execute:
        return
    if not sys.stdin.isatty():
        raise RuntimeError('Execution requires an interactive terminal')
    import rclpy
    rclpy.init()
    node = rclpy.create_node('g1_base_walk')
    try:
        walker = BaseWalker(node, args.topic)
        phrase = f'WALK {args.distance_m:.3f}'
        if input(f'Type {phrase!r} to walk, anything else cancels: ').strip() != phrase:
            print('Cancelled')
            return
        walker.walk(args.distance_m, args.speed_m_s)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (ValueError, RuntimeError) as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(1)

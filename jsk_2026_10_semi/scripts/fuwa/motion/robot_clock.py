"""The robot's clock as seen from this PC.

/joint_states and the images carry the time of the machine that runs the bringup, which may be
seconds away from this PC's. The difference is measured from the messages themselves: a message
cannot arrive before it was sent, so the largest (stamp - arrival) seen is the offset, less the
shortest delay. Ages are then real ages: when messages stop or lag, they still grow old.
A difference of more than MAX_AHEAD_S is not a clock that is a little off (an old rosbag?) and
is not corrected, so those messages are refused as before.
"""
MAX_AHEAD_S = 60.
NOTICE_S = 0.1


class RobotClock:
    def __init__(self):
        self.ahead_ns, self.told = None, False

    def observe(self, stamp_ns, now_ns):
        ahead = stamp_ns - now_ns
        if stamp_ns > 0 and abs(ahead) <= MAX_AHEAD_S * 1e9 and (self.ahead_ns is None or ahead > self.ahead_ns):
            self.ahead_ns = ahead

    @property
    def ahead_s(self):
        return (self.ahead_ns or 0) / 1e9

    def now_ns(self, now_ns):
        """This PC's time -> the robot's time."""
        return now_ns + (self.ahead_ns or 0)


def clock_of(node):
    if not hasattr(node, 'robot_clock'):
        node.robot_clock = RobotClock()
    return node.robot_clock


def observe(node, stamp_ns):
    clock_of(node).observe(stamp_ns, node.get_clock().now().nanoseconds)


def robot_now_ns(node):
    clock = clock_of(node)
    if abs(clock.ahead_s) > NOTICE_S and not clock.told:
        clock.told = True
        print(f'The robot\'s clock is {abs(clock.ahead_s):.2f} s {"ahead of" if clock.ahead_s > 0 else "behind"} '
              'this PC\'s; corrected for.', flush=True)
    return clock.now_ns(node.get_clock().now().nanoseconds)

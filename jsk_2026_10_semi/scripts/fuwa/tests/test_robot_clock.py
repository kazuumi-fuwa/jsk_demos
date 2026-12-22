"""The robot's clock may be seconds off; old or stopped messages must still be refused."""
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'motion'))
from cloth_reach_checks import check_start_state
from robot_clock import RobotClock, observe, robot_now_ns

S = 10**9
T = 1_797_000_000 * S


class FakeNode:
    def __init__(self):
        self.t = T

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.t))


@pytest.mark.parametrize('ahead', [8.68, -8.68, 0.])
def test_offset_is_removed_but_a_stopped_topic_is_still_refused(ahead):
    node = FakeNode()
    stamp = 0
    for i, delay in enumerate((.3, .01, .2)):        # the first ones waited in the queue
        node.t = T + i * S
        stamp = node.t + int((ahead - delay) * S)
        observe(node, stamp)
    assert robot_now_ns(node) - stamp == pytest.approx(.19 * S, abs=1000)
    check_start_state({'a': 0.}, {'a': (0., stamp)}, robot_now_ns(node))
    node.t += 2 * S                                  # nothing new for 2 s
    with pytest.raises(ValueError, match='Stale'):
        check_start_state({'a': 0.}, {'a': (0., stamp)}, robot_now_ns(node))


def test_a_repeated_old_stamp_grows_old():
    node = FakeNode()
    stamp = T + 8 * S
    for i in range(3):
        node.t = T + i * S
        observe(node, stamp)
    with pytest.raises(ValueError, match='Stale'):
        check_start_state({'a': 0.}, {'a': (0., stamp)}, robot_now_ns(node))


def test_an_old_recording_is_not_corrected():
    clock = RobotClock()
    clock.observe(T - 3600 * S, T)
    clock.observe(0, T)
    assert clock.ahead_ns is None and clock.now_ns(T) == T

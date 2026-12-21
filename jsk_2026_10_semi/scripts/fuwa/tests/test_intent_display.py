"""Offline tests for the RViz intent overlay (no ROS graph; fake node and publishers)."""
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))
import intent_display as idp
from intent_display import IntentDisplay, STATES, arm_specs, status_text, tracking_error, walk_specs


def test_states_and_status_text():
    assert set(STATES) == {'PLANNED', 'WAITING', 'EXECUTING', 'CHECKING', 'WALKING', 'DONE', 'ABORTED', 'IDLE'}
    assert status_text('LIFT 1/1', 'WAITING', 'type: EXECUTE HARDWARE LIFT 1/1') == \
        'LIFT 1/1 | WAITING | type: EXECUTE HARDWARE LIFT 1/1'
    assert status_text('', 'IDLE') == 'IDLE'


def test_arm_specs():
    specs = arm_specs('LIFT', {'left': [0, 1, 0], 'right': [0, -1, 0]},
                      {'left': [1, 1, 0], 'right': [1, -1, 0]},
                      {'left': [[0, 1, 0], [.5, 1, 0], [1, 1, 0]], 'right': [[0, -1, 0], [1, -1, 0]]})
    assert {s['ns'] for s in specs} == {'intent/arm'}
    assert len({(s['ns'], s['id']) for s in specs}) == len(specs) == 6
    lines = [s for s in specs if s['type'] == 'line']
    assert len(lines) == 2 and lines[0]['color'] != lines[1]['color']
    assert [s for s in specs if s['type'] == 'sphere' and s['points'] == [[1, 1, 0]]]
    # no path -> spheres only
    assert all(s['type'] == 'sphere' for s in arm_specs('X', {'left': [0, 0, 0]}, {'left': [1, 0, 0]}, {}))


def test_walk_specs_forward_and_backward():
    fwd = walk_specs('W', 0.25, 0.60, 0.35, (-0.02, 0.03), 0.3, -0.8)
    back = walk_specs('W', -0.10, 0.30, 0.40, (-0.02, 0.03), 0.3, -0.8)
    arrow = lambda specs: next(s for s in specs if s['type'] == 'arrow')['points']
    assert arrow(fwd) == [[0, 0, -0.8], [0.25, 0, -0.8]]
    assert arrow(back)[1][0] < 0
    xs = sorted(s['points'][0][0] for s in fwd if s['type'] == 'line')
    assert xs == pytest.approx([0.33, 0.35, 0.38, 0.60])
    nominal = next(s for s in fwd if s['text'] == 'near edge after walk')
    assert nominal['points'] == [[0.35, -0.3, -0.8], [0.35, 0.3, -0.8]]
    window = [s for s in fwd if s['text'].startswith('allowed')]
    assert window[0]['color'] != nominal['color']
    assert [s['points'][0][0] for s in window] == pytest.approx([0.33, 0.38])


def test_tracking_error():
    pts = [(0., [0., 0.]), (2., [1., 0.5]), (4., [1., 0.5])]
    err, name = tracking_error(['a', 'b'], pts, 1., {'a': 0.2, 'b': 0.25})
    assert (err, name) == (pytest.approx(0.3), 'a')
    assert tracking_error(['a', 'b'], pts, 99., {'a': 1., 'b': 0.})[1] == 'b'     # past the end: final point
    assert tracking_error(['a', 'b'], pts, -1., {'a': 0.1, 'b': 0.})[0] == pytest.approx(0.1)
    assert tracking_error(['a', 'b'], pts, 1., {'b': 0.25}) == (pytest.approx(0.0), 'b')  # missing joint ignored
    assert tracking_error(['a', 'b'], pts, 1., {'zzz': 1.}) is None
    assert tracking_error(['a'], [], 1., {'a': 0.}) is None
    assert tracking_error(['a'], pts, 1., {}) is None


class Pub:
    def __init__(self, fail=False): self.sent, self.fail = [], fail
    def publish(self, msg):
        if self.fail: raise RuntimeError('publish failed')
        self.sent.append(msg)


class Clock:
    def now(self):
        from builtin_interfaces.msg import Time
        return type('T', (), {'to_msg': lambda self: Time()})()


class Logger:
    def __init__(self): self.warnings = []
    def warn(self, text): self.warnings.append(text)


class Node:
    def __init__(self, fail=False):
        self.pubs, self.fail, self.log = {}, fail, Logger()
        self.timers = []
    def create_publisher(self, kind, topic, qos): self.pubs[topic] = Pub(self.fail); return self.pubs[topic]
    def get_clock(self): return Clock()
    def get_logger(self): return self.log
    def create_timer(self, period, cb): self.timers.append(cb); return cb
    def destroy_timer(self, timer): self.timers.remove(timer)


@pytest.fixture
def msgs():
    pytest.importorskip('visualization_msgs')
    pytest.importorskip('std_msgs')


def test_public_methods_swallow_publisher_errors(msgs):
    node = Node(fail=True)
    d = IntentDisplay(node, 'pelvis')
    d.status('S', 'PLANNED')
    d.arm('S', {'left': [0, 0, 0]}, {'left': [1, 0, 0]}, {})
    d.walk('S', .1, .5, .4, (-.02, .02), .3, -.8)
    d.clear(); d.clear('intent/walk'); d.close('S', 'DONE')
    d.begin_execution('S', object(), dict)   # bad plan: must not raise either
    d.end_execution(True, 'S')
    assert len(node.log.warnings) == 1       # warned once only


def test_methods_swallow_bad_arguments_and_missing_msgs(msgs):
    d = IntentDisplay(Node(), 'pelvis')
    d.arm('S', None, None, None)
    d.walk('S', 'x', None, None, None, None, None)
    d2 = IntentDisplay(Node(), 'pelvis')
    d2.markers_pub = d2.status_pub = None
    d2.status('S', 'DONE')


def test_close_leaves_only_grey_idle_text(msgs):
    from visualization_msgs.msg import Marker
    node = Node()
    d = IntentDisplay(node, 'pelvis')
    d.arm('S', {'left': [0, 0, 0], 'right': [0, 1, 0]}, {'left': [1, 0, 0]}, {'left': [[0, 0, 0], [1, 0, 0]]})
    d.walk('S', .1, .5, .4, (-.02, .02), .3, -.8)
    d.status('S', 'EXECUTING')
    assert len(node.pubs['/fuwa/intent/markers'].sent[-1].markers) > 5
    d.close('S', 'ABORTED')
    last = node.pubs['/fuwa/intent/markers'].sent[-1].markers
    assert last[0].action == Marker.DELETEALL
    rest = last[1:]
    assert len(rest) == 1 and rest[0].type == Marker.TEXT_VIEW_FACING
    assert rest[0].text.startswith('IDLE_|_last_run:_ABORTED_at_S_')
    assert (rest[0].color.r, rest[0].color.g, rest[0].color.b) == pytest.approx(STATES['IDLE'][:3])
    assert rest[0].header.frame_id == 'pelvis' and rest[0].lifetime.sec == 0
    import json
    assert json.loads(node.pubs['/fuwa/intent/status'].sent[-1].data)['state'] == 'IDLE'


def test_clear_namespace_keeps_others(msgs):
    node = Node()
    d = IntentDisplay(node, 'pelvis')
    d.status('S', 'WALKING')
    d.walk('S', .1, .5, .4, (-.02, .02), .3, -.8)
    d.clear('intent/walk')
    assert {m.ns for m in node.pubs['/fuwa/intent/markers'].sent[-1].markers[1:]} == {'intent/status'}
    d.clear()
    assert len(node.pubs['/fuwa/intent/markers'].sent[-1].markers) == 1  # DELETEALL only


def test_execution_timer_reports_lag_and_is_removed(msgs):
    import json
    from types import SimpleNamespace as NS
    node = Node()
    d = IntentDisplay(node, 'pelvis')
    pt = lambda t, p: NS(time_from_start=NS(sec=int(t), nanosec=0), positions=p)
    plan = NS(planned_trajectory=NS(joint_trajectory=NS(joint_names=['j'], points=[pt(0, [0.]), pt(10, [1.])])))
    d.begin_execution('LIFT 1/1', plan, lambda: {'j': 0.0})
    assert len(node.timers) == 1
    node.timers[0]()
    detail = json.loads(node.pubs['/fuwa/intent/status'].sent[-1].data)['detail']
    assert detail.startswith('t=') and '/10.0 s | lag ' in detail and '(j)' in detail
    d.end_execution(True, 'LIFT 1/1')
    assert node.timers == []
    assert json.loads(node.pubs['/fuwa/intent/status'].sent[-1].data)['state'] == 'CHECKING'


def test_walk_overlay_labels_the_walk_confirmation():
    """The walk confirmation that follows must show the walk stage, not the last arm stage."""
    from types import SimpleNamespace
    from g1_measured_spread import WalkSession
    calls = []
    intent = SimpleNamespace(walk=lambda *a: calls.append(('walk',) + a),
                             status=lambda *a: calls.append(('status',) + a))
    session = object.__new__(WalkSession)
    session.node = SimpleNamespace(stage='LIFT 1/1', intent=intent)
    session.cfg = {'measured_table': {'table_front_width_m': 1.2, 'table_rear_width_m': 1.0,
                                      'pelvis_height_m': .8}}
    session.show_walk({'name': 'APPROACH'}, .96, .39, (-.03, .01))
    assert session.node.stage == 'APPROACH'
    assert calls[0][:2] == ('walk', 'APPROACH') and calls[1][1:3] == ('APPROACH', 'WALKING')
    # Display problems never reach the walk itself.
    session.node.intent = SimpleNamespace(walk=None, status=None)
    session.show_walk({'name': 'DRAW'}, .39, .11, (-.03, .01))


def test_marker_text_and_accepted_status():
    from intent_display import accepted_status, marker_text
    assert marker_text('LIFT 1/1 | WAITING | type: EXECUTE HARDWARE LIFT 1/1') == \
        'LIFT_1/1_|_WAITING\ntype:_EXECUTE_HARDWARE_LIFT_1/1'
    assert marker_text('LIFT 1/1 | PLANNED') == 'LIFT_1/1_|_PLANNED'
    assert accepted_status('WALK APPROACH 0.570 m') == ('WALKING', 'walking: APPROACH 0.570 m')
    assert accepted_status('SAFE POSE')[0] == 'EXECUTING'
    assert accepted_status('EXECUTE HARDWARE LIFT 1/1') == ('EXECUTING', 'starting')
    assert accepted_status('HANDS OPEN') == ('DONE', 'accepted: HANDS OPEN')

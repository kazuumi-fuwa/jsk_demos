"""Display-only RViz overlay: what the robot is about to do / is doing.

Nothing here is read back by the motion code. Every public method of IntentDisplay
swallows its own exceptions (one warning) so a display fault can never change control
flow, and a successful display is never a substitute for a check or a confirmation.
The pure functions at the top do not import rclpy or any msg package.
"""
import json
import time
from functools import wraps

FRAME_TEXT_Z = 0.75  # status text height above the pelvis [m] (just above the head)

# state -> RGBA
STATES = {
    'PLANNED': (0.2, 0.6, 1.0, 1.0),
    'WAITING': (1.0, 0.85, 0.1, 1.0),
    'EXECUTING': (0.2, 0.9, 0.3, 1.0),
    'CHECKING': (0.3, 0.9, 0.9, 1.0),
    'WALKING': (1.0, 0.55, 0.1, 1.0),
    'DONE': (0.4, 1.0, 0.4, 1.0),
    'ABORTED': (1.0, 0.2, 0.2, 1.0),
    'IDLE': (0.6, 0.6, 0.6, 1.0),
}
SIDE_COLORS = {'left': (0.2, 0.5, 1.0, 1.0), 'right': (1.0, 0.5, 0.1, 1.0)}
WALK_COLORS = {'arrow': (1.0, 0.55, 0.1, 1.0), 'nominal': (0.2, 0.9, 0.3, 1.0),
               'window': (1.0, 0.9, 0.2, 1.0), 'now': (0.8, 0.8, 0.8, 1.0)}


def status_text(stage, state, detail=''):
    return ' | '.join(p for p in (str(stage), str(state), str(detail)) if p)


def marker_text(text):
    """RViz text markers draw a space very wide: put stage | state on line 1, the rest on
    line 2, and show spaces as '_'. The exact text stays on /fuwa/intent/status."""
    parts = text.split(' | ')
    lines = [' | '.join(parts[:2])] + ([' | '.join(parts[2:])] if len(parts) > 2 else [])
    return '\n'.join(line.replace(' ', '_') for line in lines)


def accepted_status(phrase):
    """(state, detail) to show after the operator typed `phrase` correctly.
    EXECUTE ... is replaced right away by the execution display."""
    if phrase.startswith('WALK '):
        return 'WALKING', 'walking: ' + phrase[5:]
    if phrase.startswith('TURN '):
        return 'WALKING', 'turning: ' + phrase[5:]
    if phrase.startswith('EXECUTE '):
        return 'EXECUTING', 'starting'
    if phrase == 'SAFE POSE':
        return 'EXECUTING', 'moving to the safe pose'
    return 'DONE', 'accepted: ' + phrase


def arm_specs(label, start, goals, paths):
    """Grasp-point start/goal spheres and path lines for both hands."""
    specs = []
    for i, side in enumerate(('left', 'right')):
        color = SIDE_COLORS[side]
        dim = color[:3] + (0.5,)
        if side in start:
            specs.append({'ns': 'intent/arm', 'id': 10 * i, 'type': 'sphere', 'color': dim,
                          'scale': 0.03, 'points': [list(start[side])], 'text': f'{label} {side} start'})
        if side in goals:
            specs.append({'ns': 'intent/arm', 'id': 10 * i + 1, 'type': 'sphere', 'color': color,
                          'scale': 0.05, 'points': [list(goals[side])], 'text': f'{label} {side} goal'})
        if len(paths.get(side, ())) >= 2:
            specs.append({'ns': 'intent/arm', 'id': 10 * i + 2, 'type': 'line', 'color': color,
                          'scale': 0.008, 'points': [list(p) for p in paths[side]],
                          'text': f'{label} {side} path'})
    return specs


def walk_specs(label, distance_m, near_now_m, nominal_m, window, table_half_width_m, floor_z_m):
    """pelvis-frame walk arrow (negative distance = backward) and table-edge lines."""
    z, h = floor_z_m, table_half_width_m

    def edge(i, x, kind, text):
        return {'ns': 'intent/walk', 'id': i, 'type': 'line', 'color': WALK_COLORS[kind], 'scale': 0.01,
                'points': [[x, -h, z], [x, h, z]], 'text': text}
    return [
        {'ns': 'intent/walk', 'id': 0, 'type': 'arrow', 'color': WALK_COLORS['arrow'], 'scale': 0.03,
         'points': [[0., 0., z], [distance_m, 0., z]], 'text': f'{label} walk {distance_m:+.3f} m'},
        edge(1, nominal_m, 'nominal', 'near edge after walk'),
        edge(2, nominal_m + window[0], 'window', 'allowed min'),
        edge(3, nominal_m + window[1], 'window', 'allowed max'),
        edge(4, near_now_m, 'now', 'near edge now'),
    ]


def tracking_error(joint_names, points, elapsed_s, joints):
    """Max |planned(elapsed_s) - actual| [rad] and its joint, or None. points: [(t_s, positions)]."""
    if not points:
        return None
    if elapsed_s <= points[0][0]:
        target = list(points[0][1])
    elif elapsed_s >= points[-1][0]:
        target = list(points[-1][1])
    else:
        target = list(points[-1][1])
        for (t0, p0), (t1, p1) in zip(points, points[1:]):
            if t0 <= elapsed_s <= t1:
                a = 0. if t1 == t0 else (elapsed_s - t0) / (t1 - t0)
                target = [x + (y - x) * a for x, y in zip(p0, p1)]
                break
    worst = None
    for name, want in zip(joint_names, target):
        if name in joints:
            err = abs(want - joints[name])
            if worst is None or err > worst[0]:
                worst = (err, name)
    return worst


def trajectory_points(plan):
    traj = plan.planned_trajectory.joint_trajectory
    pts = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, list(p.positions)) for p in traj.points]
    return list(traj.joint_names), pts


def guarded(method):
    """Public methods never raise: warn once, then do nothing."""
    @wraps(method)
    def run(self, *args, **kwargs):
        try:
            return method(self, *args, **kwargs)
        except Exception as exc:  # noqa: BLE001 - display must never reach the motion logic
            self._warn(f'{method.__name__}: {exc!r}')
            return None
    return run


class IntentDisplay:
    """Publishes the overlay. The full set of live markers is re-sent each time so a late RViz sees all of it."""

    def __init__(self, node, frame_id):
        self.node, self.frame_id = node, frame_id
        self.warned = False
        self.live = {}      # ns -> [spec]
        self.timer = None
        self.markers_pub = self.status_pub = None
        try:
            from rclpy.qos import QoSProfile, DurabilityPolicy
            from std_msgs.msg import String
            from visualization_msgs.msg import MarkerArray
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.markers_pub = node.create_publisher(MarkerArray, '/fuwa/intent/markers', qos)
            self.status_pub = node.create_publisher(String, '/fuwa/intent/status', qos)
        except Exception as exc:  # noqa: BLE001
            self._warn(f'init: {exc!r}')

    def _warn(self, text):
        if self.warned:
            return
        self.warned = True
        try:
            self.node.get_logger().warn(f'Intent display disabled after error (motion unaffected): {text}')
        except Exception:  # noqa: BLE001
            print(f'WARNING: intent display error (motion unaffected): {text}', flush=True)

    def _marker(self, spec):
        from visualization_msgs.msg import Marker
        from geometry_msgs.msg import Point
        m = Marker()
        m.header.frame_id = self.frame_id
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.ns, m.id, m.action, m.pose.orientation.w = spec['ns'], spec['id'], Marker.ADD, 1.
        m.color.r, m.color.g, m.color.b, m.color.a = spec['color']
        kind, s = spec['type'], spec['scale']
        if kind == 'text':
            m.type, m.text = Marker.TEXT_VIEW_FACING, spec['text']
            m.pose.position.x, m.pose.position.y, m.pose.position.z = spec['points'][0]
            m.scale.z = s
        elif kind == 'sphere':
            m.type = Marker.SPHERE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = spec['points'][0]
            m.scale.x = m.scale.y = m.scale.z = s
        else:
            m.type = Marker.ARROW if kind == 'arrow' else Marker.LINE_STRIP
            m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in spec['points']]
            m.scale.x = s
            if kind == 'arrow':
                m.scale.y, m.scale.z = 2 * s, 3 * s
        m.lifetime.sec = m.lifetime.nanosec = 0  # stays until cleared
        return m

    def _send(self):
        from visualization_msgs.msg import Marker, MarkerArray
        arr = MarkerArray()
        wipe = Marker()
        wipe.action = Marker.DELETEALL
        arr.markers.append(wipe)
        arr.markers.extend(self._marker(s) for specs in self.live.values() for s in specs)
        self.markers_pub.publish(arr)

    def _text_spec(self, text, state):
        return {'ns': 'intent/status', 'id': 0, 'type': 'text', 'color': STATES.get(state, STATES['IDLE']),
                'scale': 0.07, 'points': [[0., 0., FRAME_TEXT_Z]], 'text': marker_text(text)}

    def _status(self, stage, state, detail):
        from std_msgs.msg import String
        text = status_text(stage, state, detail)
        self.live['intent/status'] = [self._text_spec(text, state)]
        self._send()
        msg = String()
        msg.data = json.dumps({'stage': stage, 'state': state, 'detail': detail, 'stamp': time.time()})
        self.status_pub.publish(msg)

    @guarded
    def status(self, stage, state, detail=''):
        self._status(stage, state, detail)

    @guarded
    def arm(self, label, start, goals, paths):
        self.live['intent/arm'] = arm_specs(label, start, goals, paths)
        self._send()

    @guarded
    def walk(self, label, distance_m, near_now_m, nominal_m, window, table_half_width_m, floor_z_m):
        self.live['intent/walk'] = walk_specs(label, distance_m, near_now_m, nominal_m, window,
                                              table_half_width_m, floor_z_m)
        self._send()

    @guarded
    def clear(self, ns=None):
        if ns is None:
            self.live.clear()
        else:
            self.live.pop(ns, None)
        self._send()

    @guarded
    def close(self, stage, state):
        """Remove every plan/path; leave only a grey IDLE text so nothing stale stays on screen."""
        self.end_execution(False)
        self.live.clear()
        self._status_idle(stage, state)

    def _status_idle(self, stage, state):
        from std_msgs.msg import String
        text = f'IDLE | last run: {state} at {stage} {time.strftime("%H:%M:%S")}'
        self.live['intent/status'] = [self._text_spec(text, 'IDLE')]
        self._send()
        msg = String()
        msg.data = json.dumps({'stage': stage, 'state': 'IDLE', 'detail': text, 'stamp': time.time()})
        self.status_pub.publish(msg)

    @guarded
    def begin_execution(self, stage, plan, get_joints):
        """EXECUTING status plus a 5 Hz lag readout (joint values already received; no service calls)."""
        self.end_execution(False)
        names, points = trajectory_points(plan)
        total = points[-1][0] if points else 0.
        t0 = time.monotonic()
        self._status(stage, 'EXECUTING', '')

        def tick():
            try:
                elapsed = time.monotonic() - t0
                worst = tracking_error(names, points, elapsed, get_joints())
                lag = f' | lag {worst[0]:.2f} rad ({worst[1]})' if worst else ''
                self._status(stage, 'EXECUTING', f't={min(elapsed, total):.1f}/{total:.1f} s{lag}')
            except Exception as exc:  # noqa: BLE001
                self._warn(f'tick: {exc!r}')
        self.timer = self.node.create_timer(0.2, tick)

    @guarded
    def end_execution(self, ok, stage=''):
        if self.timer is not None:
            timer, self.timer = self.timer, None
            self.node.destroy_timer(timer)
        if ok:
            self._status(stage, 'CHECKING', '')

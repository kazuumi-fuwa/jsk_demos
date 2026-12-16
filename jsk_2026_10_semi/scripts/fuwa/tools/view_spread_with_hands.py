#!/usr/bin/env python3
"""Real-time RViz replay of a saved walk-spread run, with hand close/open. Display only.

Animates a private robot (namespace/TF prefix "fuwa_hands") from a saved run
directory (config.yaml, measured.yaml, sequence.json, trajectory.cdr): arms and
waist follow the planned stages, the pelvis moves forward during the walks, and
the Inspire fingers close before PREPARE and open after FINISH. Publishes only
/fuwa_hands/* topics and TF; never the controller's joint_states, never commands.
Run from the fuwa directory (uses motion/g1_spread_cloth.py for the table mesh).
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml

NS = 'fuwa_hands'
FINGERS = ['thumb_proximal_yaw', 'thumb_proximal_pitch', 'index_proximal',
           'middle_proximal', 'ring_proximal', 'pinky_proximal']
HAND_JOINTS = [f'{side}_{name}_joint' for side in 'LR' for name in FINGERS]
OPEN = np.zeros(12)
CLOSED = np.array([0.3, 0.6, 1.7, 1.7, 1.7, 1.7] * 2)  # same as motion/g1_hand_control.py

RVIZ = f"""Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Enabled: true
  Global Options:
    Background Color: 39; 48; 61
    Fixed Frame: world
    Frame Rate: 30
  Displays:
    - Class: rviz_default_plugins/Grid
      Enabled: true
      Name: Floor
      Cell Size: 0.25
      Plane Cell Count: 16
      Alpha: 0.35
    - Class: rviz_default_plugins/RobotModel
      Name: G1 with hands
      Enabled: true
      Description Source: Topic
      Description Topic:
        Value: /{NS}/robot_description
        Durability Policy: Transient Local
        Reliability Policy: Reliable
        Depth: 1
      TF Prefix: {NS}
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: Table, grasp points, label
      Topic:
        Value: /{NS}/markers
        Depth: 5
  Tools:
    - Class: rviz_default_plugins/Interact
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 2.45
      Focal Point: {{X: 0.79, Y: 0, Z: 0.78}}
      Pitch: 0.33
      Yaw: 5.16
      Target Frame: <Fixed Frame>
Window Geometry:
  Width: 1250
  Height: 790
"""


# safety.py target: jsk_2026_10_semi/scripts/wada/refactoring/module/config.py alltarget[0]
# (hands close first, then arms+waist move in ArmRobotConfig.arm_move_time = 3.0 s).
STABLE = {
    'waist_yaw_joint': 0.00, 'waist_roll_joint': 0.00, 'waist_pitch_joint': 0.00,
    'left_shoulder_pitch_joint': 0.15, 'left_shoulder_roll_joint': 0.42, 'left_shoulder_yaw_joint': -0.49,
    'left_elbow_joint': 1.14, 'left_wrist_roll_joint': -0.54, 'left_wrist_pitch_joint': 0.11,
    'left_wrist_yaw_joint': -0.21,
    'right_shoulder_pitch_joint': 0.14, 'right_shoulder_roll_joint': -0.24, 'right_shoulder_yaw_joint': -0.37,
    'right_elbow_joint': 1.25, 'right_wrist_roll_joint': -0.37, 'right_wrist_pitch_joint': 0.14,
    'right_wrist_yaw_joint': 0.36,
}


def add_hand_rows(rows, hand_s):
    """GRASP after START, RELEASE after FINISH; every row records the hand pose."""
    out, hands = [], OPEN
    for row in rows:
        out.append(dict(row, hands=(hands, hands)))
        if row['name'] == 'START':
            out.append(dict(row, name='GRASP (close hands)', duration_s=hand_s, hands=(OPEN, CLOSED)))
            out[-1].pop('index', None)
            hands = CLOSED
        elif row['name'] == 'FINISH':
            out.append(dict(row, name='RELEASE (open hands, cloth removed)', duration_s=hand_s,
                            hands=(CLOSED, OPEN)))
            out[-1].pop('index', None)
            hands = OPEN
    return out


def new_return_rows(rows, spread_end, raised, back_near, hand_s, walk_speed, safety_s):
    """Up to FINISH, then release -> raise hands -> walk back -> safety.py (close, stable pose)."""
    out = add_hand_rows(rows[:[r['name'] for r in rows].index('FINISH') + 1], hand_s)  # ends with RELEASE
    near = out[-1]['near_m']
    out.append(dict(name='RAISE hands straight up', duration_s=2.0, near_m=near, hands=(OPEN, OPEN),
                    arms=(spread_end, raised)))
    out.append(dict(name='WALK BACK (hands raised, operator)', duration_s=abs(back_near - near) / walk_speed,
                    near_m=back_near, hands=(OPEN, OPEN)))
    out.append(dict(name='safety.py: close hands', duration_s=hand_s, near_m=back_near, hands=(OPEN, CLOSED)))
    out.append(dict(name='safety.py: stable pose 0', duration_s=safety_s, near_m=back_near,
                    hands=(CLOSED, CLOSED), arms=(raised, STABLE)))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('input', nargs='?', default='results/g1_walk_spread', type=Path, help='Saved run directory')
    p.add_argument('--speed', type=float, default=1.0)
    p.add_argument('--hand-s', type=float, default=1.5, help='Hand close/open duration [s]')
    p.add_argument('--raise-m', type=float, default=0.12, help='Lift hands above the SPREAD end [m]')
    p.add_argument('--back-to-m', type=float, default=0.80,
                   help='Walk back until the table near edge is this far ahead of the pelvis [m]')
    p.add_argument('--walk-speed', type=float, default=0.15, help='Displayed walk-back speed [m/s]')
    p.add_argument('--safety-s', type=float, default=3.0, help='safety.py arm move time [s]')
    p.add_argument('--old-return', action='store_true', help='Show the planned RETURN_1..7 instead')
    p.add_argument('--once', action='store_true')
    p.add_argument('--rviz', action='store_true', help='Also open an RViz window for this replay')
    args = p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') == '164':
        p.error('Display tool: use the local domain, not the hardware domain 164')
    if not args.speed > 0:
        p.error('--speed must be positive')
    sys.path.insert(0, str(Path.cwd() / 'motion'))
    from g1_spread_cloth import table_mesh

    import rclpy
    from rclpy.serialization import deserialize_message
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import Point, TransformStamped
    from moveit_msgs.msg import DisplayTrajectory
    from sensor_msgs.msg import JointState
    from tf2_ros import TransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray

    d = args.input
    opt = yaml.safe_load((d / 'config.yaml').read_text())
    spec = yaml.safe_load((d / 'measured.yaml').read_text())
    saved = json.loads((d / 'sequence.json').read_text())
    msg = deserialize_message((d / 'trajectory.cdr').read_bytes(), DisplayTrajectory)
    if args.old_return:
        rows = add_hand_rows(saved, args.hand_s)
    else:
        from g1_measured_spread import load_walk, walk_solver
        spread = next(r for r in saved if r['name'] == 'SPREAD')
        jt = msg.trajectory[spread['index']].joint_trajectory
        spread_end = dict(zip(jt.joint_names, jt.points[-1].positions))
        # Current sequence configs (the saved run's copies predate execution_check).
        cfg, walk_opt, _ = load_walk('config/spread_measured.yaml', 'config/spread_walk.yaml', spread['near_m'],
                                     None, 0., 'simulation', None, fixed_pelvis=True)
        target = next(s['target'] for s in walk_opt['sequence'] if s['name'] == 'SPREAD')
        raised, _ = walk_solver(cfg, walk_opt)(spread_end, [target[0], target[1] + args.raise_m, target[2]])
        if args.back_to_m <= max(spread['grasp_pelvis_m'][s][0] for s in ('left', 'right')):
            p.error('--back-to-m must bring the hands behind the table near edge')
        rows = new_return_rows(saved, spread_end, raised, args.back_to_m, args.hand_s,
                               args.walk_speed, args.safety_s)
    near0 = rows[0]['near_m']
    table = dict(spec['measured'], id=spec['table_collision_id'], near_edge_distance_m=near0)
    height = table['pelvis_height_m']
    mesh = table_mesh(dict(frame_id='world', measured_table=table)).meshes[0]

    markers = MarkerArray()

    def marker(kind, color, size, frame='world'):
        m = Marker()
        m.header.frame_id, m.frame_locked, m.id, m.type = frame, True, len(markers.markers), kind
        m.pose.orientation.w = 1.
        m.color.r, m.color.g, m.color.b, m.color.a = color
        m.scale.x, m.scale.y, m.scale.z = size
        markers.markers.append(m)
        return m

    top = marker(Marker.TRIANGLE_LIST, (.70, .47, .25, 1.), (1., 1., 1.))
    top.pose.position.z = height
    top.points = [mesh.vertices[i] for tri in mesh.triangles for i in reversed(tri.vertex_indices)]
    h = table['table_height_m'] - table['table_thickness_m']
    inset, w = opt['leg_inset_m'], opt['leg_width_m']
    for dx, width in [(inset, table['table_front_width_m']), (table['table_depth_m'] - inset, table['table_rear_width_m'])]:
        for sign in (-1, 1):
            leg = marker(Marker.CUBE, (.50, .34, .22, 1.), (w, w, h))
            leg.pose.position = Point(x=near0 + dx, y=sign * (width / 2 - inset), z=h / 2)
    label = marker(Marker.TEXT_VIEW_FACING, (1., 1., 1., 1.), (.06, .06, .06))
    label.pose.position = Point(x=.85, y=0., z=1.53)
    dots = {}
    for side, color in [('left', (.12, .95, .85, 1.)), ('right', (1., .58, .13, 1.))]:
        dots[side] = marker(Marker.SPHERE, color, (.037,) * 3, f'{NS}/{side}_wrist_yaw_link')
        dots[side].pose.position = Point(**dict(zip('xyz', opt['offsets'][side])))

    rclpy.init()
    node = rclpy.create_node('g1_spread_hands_replay')
    tf = TransformBroadcaster(node)
    joints = node.create_publisher(JointState, f'/{NS}/joint_states', 5)
    scene = node.create_publisher(MarkerArray, f'/{NS}/markers', 5)
    base = TransformStamped()
    base.header.frame_id, base.child_frame_id = 'world', f'{NS}/pelvis_lift_base'
    base.transform.rotation.w, base.transform.translation.z = 1., height
    model = Path(spec['planning']['joint_limits_urdf']).expanduser()
    rsp_exe = Path(get_package_prefix('robot_state_publisher')) / 'lib/robot_state_publisher/robot_state_publisher'
    procs = [subprocess.Popen([str(rsp_exe), str(model), '--ros-args', '-r', f'__ns:=/{NS}',
                               '-p', f'frame_prefix:={NS}/'])]
    if args.rviz:
        cfg = Path(tempfile.mkdtemp(prefix='fuwa_hands_')) / 'hands.rviz'
        cfg.write_text(RVIZ)
        procs.append(subprocess.Popen(['rviz2', '-d', str(cfg)]))
    try:
        while rclpy.ok():
            js = msg.trajectory_start.joint_state
            positions = dict(zip(js.name, js.position))
            previous = near0
            for row in rows:
                duration = row.get('duration_s') or 2.
                if 'index' in row:
                    traj = msg.trajectory[row['index']].joint_trajectory
                    times = [q.time_from_start.sec + q.time_from_start.nanosec * 1e-9 for q in traj.points]
                    data = np.array([q.positions for q in traj.points]).T
                hand_from, hand_to = row['hands']
                start = time.monotonic()
                print(row['name'], flush=True)
                while rclpy.ok():
                    if procs[0].poll() is not None:
                        raise RuntimeError('robot_state_publisher exited')
                    elapsed = min(duration, (time.monotonic() - start) * args.speed)
                    s = elapsed / duration
                    if 'index' in row:
                        for joint, values in zip(traj.joint_names, data):
                            positions[joint] = float(np.interp(elapsed, times, values))
                    elif 'arms' in row:
                        a, b = row['arms']
                        for joint in b:
                            positions[joint] = a.get(joint, positions[joint]) * (1 - s) + b[joint] * s
                    positions.update(zip(HAND_JOINTS, (hand_from + (hand_to - hand_from) * s).tolist()))
                    near = previous + (row['near_m'] - previous) * s
                    base.transform.translation.x = near0 - near
                    base.header.stamp = node.get_clock().now().to_msg()
                    tf.sendTransform(base)
                    frame = JointState()
                    frame.header.stamp = base.header.stamp
                    frame.name, frame.position = list(positions), list(positions.values())
                    joints.publish(frame)
                    closed = hand_to is CLOSED if s > .5 else hand_from is CLOSED
                    for dot in dots.values():
                        dot.color.a = 1. if closed else .3
                    label.text = (f"{row['name']}  |  hands {'CLOSED' if closed else 'open'}  |  "
                                  f"walked +{base.transform.translation.x:.2f} m")
                    scene.publish(markers)
                    if elapsed >= duration:
                        break
                    rclpy.spin_once(node, timeout_sec=.032)
                previous = row['near_m']
            if args.once:
                break
    except KeyboardInterrupt:
        pass
    finally:
        for proc in procs:
            proc.terminate()
            proc.wait(timeout=5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

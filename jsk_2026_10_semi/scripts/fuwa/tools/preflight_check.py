#!/usr/bin/env python3
"""READ-ONLY preflight: is everything the next run needs available and sane?

Sends no motion, hand, walk or scene-update command. Run it from scripts/fuwa
right before each phase, in the same environment as the run itself:

  python3 tools/preflight_check.py --mode hardware --phase pick   [--grasp-mode attached]
  python3 tools/preflight_check.py --mode hardware --phase spread
  python3 tools/preflight_check.py --mode hardware --phase full
  python3 tools/preflight_check.py --mode hardware --phase fetch    # --fetch: the cloth is not in view yet
  python3 tools/preflight_check.py --mode hardware --phase safe
  python3 tools/preflight_check.py --mode hardware --phase pick --offline   # configs only, no ROS

Checks everything in every phase (what the phase does not need gives WARN instead of FAIL; safe checks
less): configs and URDF; ROS environment; /joint_states (single
publisher, fresh, all joints, clock offset); MoveIt actions/services and the
registered controller; current state collision-free; required collision
objects; hand controllers; /cmd_vel subscriber (GEAR Sonic); camera topics,
depth format and TF to pelvis; fresh /cloth/corners_3d that yields valid grasp
points. Prints PASS/WARN/FAIL, saves results/preflight/<time>-<phase>.json and
exits 1 if anything FAILs. A PASS is not a guarantee that a motion is safe.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))

PHASES = ('pick', 'spread', 'full', 'fetch', 'safe')
PASS, WARN, FAIL, SKIP = 'PASS', 'WARN', 'FAIL', 'SKIP'
CAMERA = {
    'color': '/head_camera/d435/color/image_raw/compressed',
    'depth': '/head_camera/d435/depth/image_rect_raw/compressedDepth',
    'color_info': '/head_camera/d435/color/camera_info',
    'depth_info': '/head_camera/d435/depth/camera_info',
}
HAND_ACTIONS = ('/right_hand_controller/follow_joint_trajectory', '/left_hand_controller/follow_joint_trajectory')


# ------------------------------------------------------------ pure decisions
def needs(phase):
    """Which groups of checks a phase requires."""
    return {
        'perception': phase in ('pick', 'full', 'fetch'),
        'walk': phase in ('spread', 'full', 'fetch'),
        'planning': phase in ('pick', 'spread', 'full', 'fetch'),
        'pick_config': phase in ('pick', 'full', 'fetch'),
    }


def env_result(mode, env):
    from g1_spread_cloth import validate_simulation_environment
    try:
        if mode == 'simulation':
            validate_simulation_environment(env)
        elif env.get('ROS_DOMAIN_ID') != '164' or env.get('ROS_LOCALHOST_ONLY') == '1':
            raise ValueError('hardware needs ROS_DOMAIN_ID=164 and ROS_LOCALHOST_ONLY unset '
                             '(source tools/setup_environment.bash hardware ...)')
    except ValueError as exc:
        return FAIL, str(exc)
    return PASS, f'ROS_DOMAIN_ID={env.get("ROS_DOMAIN_ID")}'


def joint_result(names, required, hands, hands_required):
    missing = [n for n in required if n not in names]
    if missing:
        return FAIL, f'missing {missing[:6]}{"..." if len(missing) > 6 else ""}'
    missing_hands = [n for n in hands if n not in names]
    if missing_hands:
        return (FAIL if hands_required else WARN), f'hand joints missing {missing_hands[:3]}...'
    return PASS, f'{len(names)} joints'


def publisher_result(count, topic, expected=1):
    if count == 0:
        return FAIL, f'no publisher on {topic}'
    if count > expected:
        return WARN, f'{count} publishers on {topic} (rosbag or mock mixed in?)'
    return PASS, f'{count} publisher{"s" if count > 1 else ""}'


def scene_objects_result(ids, required, created_by_sequence, phase):
    """Collision objects in the Planning Scene before the run.

    The pick/spread sequence adds or replaces its own objects (floor, spread table, estimated pick
    surface) at its first scene update (UPDATE HARDWARE SCENE), so before the first run they are
    normally absent: WARN. Anything else that is required must already be there: FAIL.
    """
    missing = [i for i in required if i not in ids]
    if not missing:
        return PASS, f'objects {sorted(ids)}'
    external = [i for i in missing if i not in created_by_sequence]
    if external:
        return FAIL, f'missing {external} (not created by the sequence; add them first); present {sorted(ids)}'
    if phase == 'safe':
        return WARN, (f'missing {missing}; the safe-pose collision check will not see them '
                      f'(run the sequence once, or keep the arms clear of the table)')
    return WARN, f'missing {missing}; the sequence adds them at its first scene update (UPDATE HARDWARE SCENE)'


def sequence_object_ids(spec, walk):
    """IDs that g1_spread_sequence adds or replaces itself (g1_spread_scene.scene_objects, pick surface)."""
    ids = {'floor', 'spread_assumed_legs', spec.get('table_collision_id', 'measured_spread_table')}
    surface = walk.get('pick', {}).get('surface', {})
    if surface.get('estimate'):
        ids.add(surface.get('id', 'pick_surface_estimated'))
    return ids


def wait_publishers(count, spin, seconds, step=.05):
    """Poll count() while spinning: right after node start DDS discovery has not run, so the count reads 0."""
    end = time.monotonic() + seconds
    n = count()
    while n == 0 and time.monotonic() < end:
        spin(step)
        n = count()
    return n


JOINT_FUTURE_S = 0.1    # check_start_state (motion/cloth_reach_checks.py) refuses joint states newer than this


def age_result(age_s, limit_s, what, future_s=None):
    if age_s is None:
        return FAIL, f'no {what} received'
    if future_s is not None and age_s < -future_s:
        return FAIL, (f'{what} stamp is {-age_s:.2f} s in the FUTURE (limit {future_s}): the clock of the machine that '
                      'runs the bringup is ahead of this PC; see the clock section of LAB_PROCEDURE.md')
    if abs(age_s) > limit_s:
        return FAIL, f'{what} stamp {age_s:+.2f} s from now (limit {limit_s}); clock sync or use_sim_time?'
    return PASS, f'{what} age {age_s:+.3f} s'


def depth_format_result(fmt):
    if 'compressedDepth' not in fmt or '16UC1' not in fmt:
        return FAIL, f'depth format {fmt!r}; need "16UC1; compressedDepth[ png]"'
    if 'rvl' in fmt.lower():
        return FAIL, 'RVL depth is not supported'
    return PASS, fmt


def corners_result(points, frame, spec, walk):
    """/cloth/corners_3d content -> grasp points the pick would use."""
    from cloth_pick_targets import check_pair, limits_from_config, near_pair
    from cloth_pick_stages import check_grasp_geometry, grasp_points, lift_height, load_pick_config, pick_targets
    if frame != 'pelvis':
        return FAIL, f'frame {frame!r} is not pelvis'
    pick = load_pick_config(walk)
    try:
        pair = near_pair(points)
        check_pair(pair, limits_from_config(spec, pick['live']['spacing_tolerance_m']))
        grasp = grasp_points({k: list(map(float, v)) for k, v in pair.items()}, pick)
        spacing = check_grasp_geometry(grasp, spec['hand_distance'], spec['measured']['cloth_width_m'])
        pick_targets(grasp, pick, lift_height(walk), spec['measured']['pelvis_height_m'])
    except ValueError as exc:
        return FAIL, str(exc)
    return PASS, f'grasp L {[round(v, 3) for v in grasp["left"]]} R {[round(v, 3) for v in grasp["right"]]} ' \
                 f'spacing {spacing:.3f} m'


def unseen_cloth_result(publishers):
    """--fetch starts facing the table: the cloth is seen only after the turn, but its detection must run."""
    if not publishers:
        return FAIL, 'nobody publishes /cloth/corners_3d: start the perception'
    return WARN, 'cloth not in view (normal before the turn of --fetch)'


def summarize(results):
    counts = {s: sum(r['status'] == s for r in results) for s in (PASS, WARN, FAIL, SKIP)}
    return counts, counts[FAIL] == 0


class Report:
    def __init__(self):
        self.results = []

    def add(self, group, name, status, detail=''):
        self.results.append({'group': group, 'check': name, 'status': status, 'detail': detail})
        print(f'[{status}] {group:11s} {name:34s} {detail}', flush=True)

    optional = False    # set while checking what this phase does not need: FAIL becomes WARN

    def run(self, group, name, fn):
        """fn() -> (status, detail); any exception is a FAIL with its message."""
        try:
            status, detail = fn()
        except Exception as exc:  # report, never crash the whole preflight
            status, detail = FAIL, f'{type(exc).__name__}: {exc}'
        if self.optional and status == FAIL:
            status, detail = WARN, f'{detail} (this phase can go on without it)'
        self.add(group, name, status, detail)


# ------------------------------------------------------------ offline checks
def offline_checks(report, args, phase):
    import yaml
    need = needs(phase)
    spec = yaml.safe_load(Path(args.config).read_text())
    walk = yaml.safe_load(Path(args.walk).read_text())
    urdf = Path(spec['planning']['joint_limits_urdf']).expanduser()
    report.run('config', 'URDF (joint limits, IK)', lambda: (PASS, str(urdf)) if urdf.is_file()
               else (FAIL, f'{urdf} not found'))
    if need['planning']:
        from g1_measured_spread import load_walk

        def walk_cfg():
            load_walk(args.config, args.walk, walk['initial_near_m'], None, 0., None, None)
            return PASS, f'{args.walk} + {args.config}'
        report.run('config', 'spread configs load', walk_cfg)
    if need['pick_config'] or args.grasp_mode:
        from cloth_pick_stages import load_pick_config

        def pick_cfg():
            p = load_pick_config(walk)
            from scoop_pick import load_scoop
            load_scoop(walk['pick'])
            if p['surface']['estimate']:
                return PASS, f'pick surface estimated from perception as {p["surface"]["id"]!r}'
            if p['surface_object_id']:
                return PASS, f'manual pick surface {p["surface_object_id"]!r} (not with --approach)'
            return WARN, 'no pick surface in the scene (neither estimate nor surface_object_id)'
        report.run('config', 'pick config', pick_cfg)
    from g1_safe_pose import load_safe_pose
    report.run('config', 'safe pose (within URDF limits)',
               lambda: (load_safe_pose(args.safe_pose, str(urdf)),
                        (PASS, args.safe_pose) if urdf.is_file()
                        else (WARN, 'loaded, but URDF missing: joint limits NOT checked'))[1])
    report.run('env', 'ROS environment', lambda: env_result(args.mode, os.environ))
    return spec, walk


# ------------------------------------------------------------ ROS checks
def ros_checks(report, args, phase, spec, walk):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from g1_safe_pose import HAND_JOINTS, JOINTS
    from robot_clock import RobotClock
    need = needs(phase)
    hardware = args.mode == 'hardware'
    controller = 'gear_sonic_controller' if hardware else 'upper_body_controller'
    hands_needed = phase in ('pick', 'full', 'fetch') and (args.grasp_mode or 'hands') == 'hands' and hardware

    rclpy.init()
    node = rclpy.create_node('fuwa_preflight_check')
    latest, clock = {}, RobotClock()

    def wait_for(key, seconds):
        end = time.monotonic() + seconds
        while key not in latest and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        return latest.get(key)

    def age(stamp):
        return (clock.now_ns(node.get_clock().now().nanoseconds) - (stamp.sec * 10**9 + stamp.nanosec)) / 1e9

    try:
        # -- joint states
        # On the robot two nodes publish: all real joints, and gear_sonic_controller the pelvis height alone.
        names = {}

        def on_joints(m):
            latest.setdefault('joints', m)
            clock.observe(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, node.get_clock().now().nanoseconds)
            names.update(dict.fromkeys(m.name, m.header.stamp))
        node.create_subscription(JointState, '/joint_states', on_joints, qos_profile_sensor_data)
        msg = wait_for('joints', 3.)
        end = time.monotonic() + 1.
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        report.run('robot', '/joint_states publishers', lambda: publisher_result(
            wait_publishers(lambda: node.count_publishers('/joint_states'),
                            lambda t: rclpy.spin_once(node, timeout_sec=t), 3.), '/joint_states', 2 if hardware else 1))
        report.run('robot', '/joint_states fresh', lambda: age_result(max(map(age, names.values()), key=abs) if names else None,
                                                                      0.5, 'joint state', JOINT_FUTURE_S))
        report.run('robot', 'clock', lambda: (WARN, 'not measured, or too far from this PC to correct')
                   if clock.ahead_ns is None else (PASS, f'robot {clock.ahead_s:+.2f} s from this PC; corrected for'))
        if msg:
            from g1_spread_cloth import independent_robot_joints
            urdf = spec['planning']['joint_limits_urdf']
            try:
                required = independent_robot_joints(urdf)
            except Exception:
                required = JOINTS
            hands = HAND_JOINTS['right'] + HAND_JOINTS['left']
            report.run('robot', 'joint names', lambda: joint_result(list(names), required, hands, hands_needed))

        # -- MoveIt
        if need['planning'] or phase == 'safe':
            from moveit_msgs.action import ExecuteTrajectory, MoveGroup
            from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetStateValidity, ApplyPlanningScene
            from rcl_interfaces.srv import GetParameters
            actions = [('/move_action', MoveGroup), ('/execute_trajectory', ExecuteTrajectory)] \
                if need['planning'] else []
            for name, kind in actions:
                client = ActionClient(node, kind, name)
                report.run('moveit', name, lambda c=client: (PASS, 'server up') if c.wait_for_server(timeout_sec=3.)
                           else (FAIL, 'action server unavailable'))
            services = [('/get_planning_scene', GetPlanningScene), ('/check_state_validity', GetStateValidity)]
            if need['planning']:
                services += [('/apply_planning_scene', ApplyPlanningScene), ('/compute_fk', GetPositionFK),
                             ('/move_group/get_parameters', GetParameters)]
            clients = {}
            for name, kind in services:
                clients[name] = node.create_client(kind, name)
                report.run('moveit', name, lambda c=clients[name]: (PASS, 'service up')
                           if c.wait_for_service(timeout_sec=3.) else (FAIL, 'service unavailable'))

            def call(name, request, seconds=5.):
                future = clients[name].call_async(request)
                end = time.monotonic() + seconds
                while not future.done() and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.05)
                if not future.done():
                    raise RuntimeError(name + ' timed out')
                return future.result()

            if need['planning']:
                def controllers():
                    request = GetParameters.Request(names=['moveit_simple_controller_manager.controller_names'])
                    values = call('/move_group/get_parameters', request).values
                    names = list(values[0].string_array_value) if values else []
                    return (PASS, f'{controller} registered') if controller in names \
                        else (FAIL, f'{controller} not in MoveIt controllers {names}')
                report.run('moveit', 'execution controller', controllers)

            from moveit_msgs.msg import PlanningSceneComponents
            scene_holder = {}

            def scene():
                request = GetPlanningScene.Request()
                request.components.components = (PlanningSceneComponents.ROBOT_STATE |
                                                 PlanningSceneComponents.WORLD_OBJECT_NAMES)
                scene_holder['scene'] = call('/get_planning_scene', request).scene
                ids = sorted(o.id for o in scene_holder['scene'].world.collision_objects)
                required = list(spec['required_objects'])
                surface = walk.get('pick', {}).get('surface_object_id')
                if need['pick_config'] and surface:
                    required.append(surface)
                return scene_objects_result(ids, required, sequence_object_ids(spec, walk), phase)
            report.run('scene', 'required collision objects', scene)

            def validity():
                request = GetStateValidity.Request(robot_state=scene_holder['scene'].robot_state)
                response = call('/check_state_validity', request)
                if response.valid:
                    return PASS, 'current state collision-free'
                return FAIL, f'current state in collision {[(c.contact_body_1, c.contact_body_2) for c in response.contacts[:3]]}'
            if 'scene' in scene_holder:
                report.run('scene', 'current state validity', validity)

        # -- controllers the scripts command directly
        from control_msgs.action import FollowJointTrajectory
        safe_action = f'/{controller}/follow_joint_trajectory'
        client = ActionClient(node, FollowJointTrajectory, safe_action)
        report.run('control', 'safe pose arm action', lambda: (PASS, safe_action)
                   if client.wait_for_server(timeout_sec=3.) else (FAIL if phase == 'safe' or hardware else WARN,
                                                                    f'{safe_action} unavailable'))
        for name in HAND_ACTIONS:
            hand = ActionClient(node, FollowJointTrajectory, name)
            report.run('control', name.split('/')[1], lambda h=hand, n=name: (PASS, n)
                       if h.wait_for_server(timeout_sec=3.) else (FAIL if hands_needed else WARN, f'{n} unavailable'))
        if phase != 'safe':
            report.optional = not need['walk']
            topic = walk.get('base_walk', {}).get('topic', '/cmd_vel')
            report.run('control', f'{topic} subscriber (GEAR Sonic)', lambda: (
                (PASS, f'{node.count_subscribers(topic)} subscriber(s)') if node.count_subscribers(topic)
                else (FAIL if hardware else WARN, 'no subscriber: enable GEAR Sonic control first')))

        # -- perception
        if phase != 'safe':      # every phase looks at everything; what it does not need only warns
            report.optional = not need['perception']
            from sensor_msgs.msg import CameraInfo, CompressedImage
            from geometry_msgs.msg import PolygonStamped
            for key, kind in (('color', CompressedImage), ('depth', CompressedImage),
                              ('color_info', CameraInfo), ('depth_info', CameraInfo)):
                node.create_subscription(kind, CAMERA[key], lambda m, k=key: latest.setdefault(k, m),
                                         qos_profile_sensor_data)
            node.create_subscription(PolygonStamped, '/cloth/corners_3d',
                                     lambda m: latest.setdefault('corners', m), 10)
            for key in ('color', 'depth', 'color_info', 'depth_info'):
                m = wait_for(key, 3.)
                report.run('camera', CAMERA[key], lambda m=m, k=key: age_result(
                    age(m.header.stamp) if m else None, 0.5, k))
            depth = latest.get('depth')
            if depth:
                report.run('camera', 'depth format', lambda: depth_format_result(depth.format))
            info = latest.get('color_info')
            if info:
                def tf():
                    import tf2_ros
                    from rclpy.duration import Duration
                    from rclpy.time import Time
                    buffer = tf2_ros.Buffer()
                    tf2_ros.TransformListener(buffer, node)
                    end = time.monotonic() + 3.
                    while time.monotonic() < end:
                        rclpy.spin_once(node, timeout_sec=.05)
                        if buffer.can_transform('pelvis', info.header.frame_id, Time(), Duration(seconds=0)):
                            t = buffer.lookup_transform('pelvis', info.header.frame_id, Time()).transform.translation
                            return PASS, f'pelvis <- {info.header.frame_id} at ({t.x:.2f}, {t.y:.2f}, {t.z:.2f})'
                    return FAIL, f'no TF pelvis <- {info.header.frame_id}'
                report.run('camera', 'TF camera -> pelvis', tf)
            corners = wait_for('corners', 5.)
            if phase in ('fetch', 'spread') and not corners:
                report.run('perception', '/cloth/corners_3d', lambda: unseen_cloth_result(
                    node.count_publishers('/cloth/corners_3d')))
            else:
                report.run('perception', '/cloth/corners_3d fresh', lambda: age_result(
                    age(corners.header.stamp) if corners else None, 1.0, 'corners (perception nodes running?)'))
            if corners and phase not in ('fetch', 'spread'):      # may be anything blue on the way; the run checks it at the stand
                report.run('perception', 'corners -> grasp points', lambda: corners_result(
                    [(q.x, q.y, q.z) for q in corners.polygon.points], corners.header.frame_id, spec, walk))
    finally:
        report.optional = False
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--mode', choices=['simulation', 'hardware'], required=True)
    p.add_argument('--phase', choices=PHASES, default='fetch',
                   help='Everything is checked each time; the phase only decides what is a FAIL and what a WARN')
    p.add_argument('--grasp-mode', choices=['hands', 'attached'])
    p.add_argument('--config', default='config/spread_measured.yaml')
    p.add_argument('--walk', default='config/spread_walk.yaml')
    p.add_argument('--safe-pose', default='config/safe_pose.yaml')
    p.add_argument('--offline', action='store_true', help='Configs and environment only; no ROS graph')
    p.add_argument('--out', type=Path, help='Default results/preflight/<time>-<phase>.json')
    args = p.parse_args()
    report = Report()
    print(f'PREFLIGHT {args.mode} / phase {args.phase} (read only, nothing is commanded)', flush=True)
    spec, walk = offline_checks(report, args, args.phase)
    if args.offline:
        report.add('ros', 'graph checks', SKIP, '--offline')
    else:
        try:
            ros_checks(report, args, args.phase, spec, walk)
        except ImportError as exc:
            report.add('ros', 'ROS Python modules', FAIL, f'{exc} (source the ROS environment)')
    counts, ok = summarize(report.results)
    path = args.out or ROOT / 'results/preflight' / f'{time.strftime("%Y%m%d-%H%M%S")}-{args.phase}.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({'mode': args.mode, 'phase': args.phase, 'grasp_mode': args.grasp_mode,
                                'counts': counts, 'ok': ok, 'results': report.results}, indent=2))
    print(f'\n{"READY" if ok else "NOT READY"}: ' + ', '.join(f'{k} {v}' for k, v in counts.items())
          + f'  (saved {path})', flush=True)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)

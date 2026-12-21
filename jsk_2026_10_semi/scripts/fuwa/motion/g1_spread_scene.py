"""Measured spread geometry. No controller or motion commands."""
import math
import os

from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive

from g1_spread_cloth import PELVIS, table_xy, table_mesh, validate_mock_components, validate_simulation_environment


def validate_mode(mode, env):
    if mode == 'simulation':
        validate_simulation_environment(env)
    elif mode != 'hardware' or env.get('ROS_DOMAIN_ID') != '164' or env.get('ROS_LOCALHOST_ONLY') == '1':
        raise ValueError('Hardware requires domain 164 and the laboratory ROS environment')


def walk_objects(cfg, opt):
    t = cfg['measured_table']
    near = t['near_edge_distance_m']
    yaw = t.get('yaw_rad', 0.)
    legs = CollisionObject()
    legs.id = 'spread_assumed_legs'
    legs.header.frame_id = 'pelvis'
    h = t['table_height_m'] - t['table_thickness_m']
    w, inset = opt['leg_width_m'], opt['leg_inset_m']
    depth = t['table_depth_m']
    widths = [t['table_front_width_m'], t['table_rear_width_m']]
    if not all(math.isfinite(v) for v in (near, yaw, t['table_center_y_m'], w, inset, h)):
        raise ValueError('Non-finite scene geometry')
    beside = 'stand_box' in cfg   # --fetch: the table may be beside or behind the robot
    if (near <= 0 and not beside) or h <= 0 or not 0 < w <= 2*inset < min(depth, *widths):
        raise ValueError('Invalid measured table or legs')
    for dx, width in zip((inset, depth-inset), widths):
        for sign in [-1, 1]:
            pose = Pose()
            pose.orientation.z = math.sin(yaw/2)
            pose.orientation.w = math.cos(yaw/2)
            pose.position.x, pose.position.y = table_xy(t, dx, sign*(width/2-inset))
            pose.position.z = h/2 - t['pelvis_height_m']
            legs.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[w,w,h]))
            legs.primitive_poses.append(pose)
    return [table_mesh(cfg), legs]


def box_object(box):
    """Upright box {'id', 'center', 'size', 'yaw'} in the pelvis frame."""
    # MoveIt reports a single shape with its pose moved into the object pose: write it like that.
    obj, identity = CollisionObject(), Pose()
    obj.id, obj.header.frame_id, obj.operation = box['id'], 'pelvis', CollisionObject.ADD
    identity.orientation.w = 1.
    pose = obj.pose
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in box['center'])
    pose.orientation.z, pose.orientation.w = math.sin(box['yaw']/2), math.cos(box['yaw']/2)
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in box['size']])]
    obj.primitive_poses = [identity]
    return obj


def scene_objects(cfg, opt):
    floor = CollisionObject()
    floor.header.frame_id = 'pelvis'
    floor.id = 'floor'
    pose = Pose()
    pose.orientation.w = 1.
    floor.pose.orientation.w = 1.
    floor.pose.position.z = -cfg['measured_table']['pelvis_height_m'] - .02
    floor.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[5.,5.,.04])]
    floor.primitive_poses = [pose]
    if cfg.get('no_spread_table'):
        objects = [floor]  # pick-only run without --near-m: the spread table is not modelled
    else:
        objects = [floor] + (walk_objects(cfg, opt) if opt else [table_mesh(cfg)])
    if cfg.get('stand_box'):
        objects.append(box_object(cfg['stand_box']))
    if len({o.id for o in objects}) != len(objects):
        raise ValueError('Conflicting collision IDs')
    return objects


def matches(actual, expected, lift):
    if actual is None or actual.header.frame_id not in ('pelvis', 'pelvis_lift_base'):
        return False
    z = lift if actual.header.frame_id == 'pelvis_lift_base' else 0.
    z += expected.pose.position.z
    p, q = actual.pose.position, actual.pose.orientation
    e, r = expected.pose.position, expected.pose.orientation
    if not all(abs(v) < 1e-8 for v in (p.x-e.x, p.y-e.y, p.z-z)):
        return False
    if not any(all(abs(getattr(q, k)-sign*getattr(r, k)) < 1e-8 for k in 'xyzw') for sign in (1, -1)):
        return False
    if actual.planes or actual.subframe_names or actual.meshes != expected.meshes:
        return False
    if actual.primitives != expected.primitives:
        return False
    for key in ('mesh_poses','primitive_poses'):
        a, b = getattr(actual,key), getattr(expected,key)
        if len(a) != len(b):
            return False
        for x, y in zip(a,b):
            if not all(abs(getattr(x.position,k)-getattr(y.position,k)) < 1e-8 for k in 'xyz'):
                return False
            if not any(all(abs(getattr(x.orientation,k)-sign*getattr(y.orientation,k)) < 1e-8
                           for k in 'xyzw') for sign in (1,-1)):
                return False
    return True


def mismatches(scene, objects):
    js = scene.robot_state.joint_state
    lift = dict(zip(js.name, js.position))[PELVIS]
    actual = {o.id:o for o in scene.world.collision_objects}
    return [o.id for o in objects if not matches(actual.get(o.id), o, lift)]


def sync_scene(node, cfg, opt, mode, confirm, quiet=False):
    """Update only named objects in a diff and check the resulting world."""
    validate_mode(mode, os.environ)
    def call(service, topic, req):
        client = node.create_client(service, topic)
        try:
            if not client.wait_for_service(timeout_sec=5.):
                raise RuntimeError(topic + ' unavailable')
            return node.wait(client.call_async(req), 5., topic)
        finally:
            node.destroy_client(client)

    def read():
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                     PlanningSceneComponents.ROBOT_STATE |
                                     PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        return call(GetPlanningScene, '/get_planning_scene', req).scene

    if mode == 'simulation':
        from controller_manager_msgs.srv import ListHardwareComponents
        validate_mock_components(call(ListHardwareComponents, '/controller_manager/list_hardware_components',
                                      ListHardwareComponents.Request()).component)
    elif node.get_parameter('use_sim_time').value:
        raise ValueError('Hardware requires wall clock time')
    expected = scene_objects(cfg, opt)
    before = read()
    changed = mismatches(before, expected)
    if changed:
        if any(a.object.id in changed for a in before.robot_state.attached_collision_objects):
            raise ValueError('Collision ID already attached to robot')
        if not quiet:
            print(f'{mode}: ADD/replace {changed}, table {cfg["measured_table"]}', flush=True)
        if mode == 'hardware' and not confirm('UPDATE HARDWARE SCENE'):
            raise RuntimeError('Scene update cancelled')
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = req.scene.robot_state.is_diff = True
        req.scene.world.collision_objects = [o for o in expected if o.id in changed]
        if not call(ApplyPlanningScene, '/apply_planning_scene', req).success:
            raise RuntimeError('Scene update failed')
    after = read()
    missing = {o.id for o in before.world.collision_objects} - {o.id for o in after.world.collision_objects}
    bad = mismatches(after, expected)
    if bad or missing:
        for item in after.world.collision_objects:
            if item.id in bad:
                print(item.id, item.header.frame_id, item.pose, item.primitive_poses)
        raise RuntimeError(f'Scene readback mismatch {bad}, missing {missing}')
    if not quiet:
        print(f'{mode}: verified {[o.id for o in expected]}', flush=True)
    return expected

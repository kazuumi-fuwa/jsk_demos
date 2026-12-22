#!/usr/bin/env python3
"""A pretend room for the mock MoveIt: walks on /cmd_vel and shows what the head camera would see.

SIMULATION ONLY (refuses the hardware domain). Publishes
  TF map -> world and the head-camera optical frame     so RViz (fixed frame map) shows the robot walking
  /fuwa/mock/markers                                    where table, stand and cloth REALLY are
  the head camera's colour and depth images             boxes only, no robot arms in the picture
  /cloth/corners_3d, /cloth/corners_debug, /grounded_sam2/debug_image
The cloth corners are computed from the known cloth, NOT recognised: this does not test SAM2 or the
corner detector. The table distance IS estimated from the depth image by the real code.
--walk-scale / --turn-scale make the robot walk or turn wrongly.
--physics: MuJoCo simulates the cloth, its contacts and the fingers (cloth_physics.py), and the camera
sees the arms and the draped cloth. Without it the cloth is a flat box that passes through everything.
The white outlines in RViz are where the script believes the table and the stand to be.
"""
import argparse
import json
import math
import multiprocessing
import os
import time

import cv2
import numpy as np

# The robot's head camera at half resolution (camera_info of the 2026 recordings, 640x480). The colour
# image is much narrower than the depth image. Both are drawn from the same place, without distortion.
W, H = 320, 240
K_COLOUR = np.array([[301.4, 0., 163.4], [0., 301.2, 122.4], [0., 0., 1.]])
K_DEPTH = np.array([[193.1, 0., 159.2], [0., 193.1, 119.9], [0., 0., 1.]])
OPTICAL = 'mock_d435_optical_frame'
R_LINK_OPTICAL = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
CLOTH = (235, 130, 40)
GRASP_OFFSET = (.245, 0., 0.)       # wrist -> pads


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def pose(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def drive(state, v, w, dt, side=0.):
    """Planar robot pose after dt seconds of constant velocity (side: to the left)."""
    x, y, a = state
    mid = a + w * dt / 2
    return (x + (v * math.cos(mid) - side * math.sin(mid)) * dt,
            y + (v * math.sin(mid) + side * math.cos(mid)) * dt, a + w * dt)


def furniture(near_mid, yaw, depth, width, height, colour):
    """Table top and four legs as boxes (centre, size, yaw, colour) in the map (floor z = 0)."""
    R, mid = rotz(yaw), np.array([*near_mid, 0.])
    out = [(mid + R @ [depth / 2, 0., height - .015], (depth, width, .03), yaw, colour)]
    for x in (.05, depth - .05):
        for y in (-width / 2 + .05, width / 2 - .05):
            out.append((mid + R @ [x, y, (height - .03) / 2], (.04, .04, height - .03), yaw, colour))
    return out


def render(boxes, T_map_cam, K, floor=(120, 120, 120)):
    """(BGR image, depth in metres along the optical axis) of boxes on a floor."""
    v, u = np.mgrid[0:H, 0:W]
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1)
    rays, origin = rays @ T_map_cam[:3, :3].T, T_map_cam[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = -origin[2] / rays[..., 2]
        depth = np.where(t > 0, t, np.inf)
        image = np.broadcast_to(np.array(floor, float), (H, W, 3)).copy()
        for centre, size, yaw, colour in boxes:
            half = np.array(size) / 2
            corners = centre + np.array(np.meshgrid(*[(-h, h) for h in half])).reshape(3, -1).T @ rotz(yaw).T
            local = (corners - origin) @ T_map_cam[:3, :3]
            part = np.s_[:, :]
            if (local[:, 2] > .05).all():      # only the pixels around the box; everything if it reaches behind
                uv = local @ K.T
                uv = uv[:, :2] / uv[:, 2:]
                (u0, v0), (u1, v1) = np.maximum(uv.min(0) - 1, 0).astype(int), np.maximum(uv.max(0) + 2, 0).astype(int)
                part = np.s_[v0:v1, u0:u1]
            if not depth[part].size:
                continue
            o, d = (origin - centre) @ rotz(yaw), rays[part] @ rotz(yaw)
            a, b = (-half - o) / d, (half - o) / d
            enter, leave = np.minimum(a, b), np.maximum(a, b)
            t0, t1 = enter.max(-1), leave.min(-1)
            hit = (t0 <= t1) & (t0 > .05) & (t0 < depth[part])
            image[part][hit] = np.array(colour, float) * np.array([.65, .8, 1.])[enter[hit].argmax(-1)][:, None]
            depth[part][hit] = t0[hit]
    return image.astype(np.uint8), np.where(np.isfinite(depth), depth, 0.)


def project(points, T_map_cam, K=K_COLOUR):
    """Pixels of map points, and whether each is in front of the camera and inside the image."""
    local = (np.asarray(points) - T_map_cam[:3, 3]) @ T_map_cam[:3, :3]
    uv = local @ K.T
    uv = uv[:, :2] / uv[:, 2:]
    return uv, (local[:, 2] > .05) & (uv >= 0).all(1) & (uv < [W, H]).all(1)


def seen_from(points, T_map_cam, K, depth, tolerance=.03):
    """Which map points the depth image shows, i.e. are not hidden behind a hand."""
    uv, inside = project(points, T_map_cam, K)
    z = ((np.asarray(points) - T_map_cam[:3, 3]) @ T_map_cam[:3, :3])[:, 2]
    out = []
    for (u, v), d, ok in zip(uv, z, inside):
        patch = depth[max(0, int(v) - 1):int(v) + 2, max(0, int(u) - 1):int(u) + 2] if ok else np.empty(0)
        out.append(bool(patch.size and np.abs(patch - d).min() < tolerance))
    return np.array(out)


def outline(vertices, triangles):
    """Edges (pairs of points) of a triangle mesh, without the ones inside a flat face."""
    V, normals = np.asarray(vertices, float), {}
    for tri in triangles:
        n = np.cross(V[tri[1]] - V[tri[0]], V[tri[2]] - V[tri[0]])
        n = n / (np.linalg.norm(n) or 1.)
        for a, b in ((0, 1), (1, 2), (2, 0)):
            key = tuple(sorted((tuple(V[tri[a]].round(5)), tuple(V[tri[b]].round(5)))))
            normals.setdefault(key, []).append(n)
    return [edge for edge, ns in normals.items() if len(ns) < 2 or abs(np.dot(ns[0], ns[1])) < .999]


def box_edges(size):
    half = np.array(size) / 2
    ends = np.array(np.meshgrid(*[(-h, h) for h in half])).reshape(3, -1).T
    return [(a, b) for i, a in enumerate(ends) for b in ends[i + 1:] if np.count_nonzero(a != b) == 1]


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def legs(shared, pelvis_z, walk_scale, turn_scale):
    """Walks on /cmd_vel. In its own process: neither the drawing nor the physics may delay a command.
    shared: x, y, yaw, forward speed, turn speed, sideways speed (read by the room)."""
    import rclpy
    from geometry_msgs.msg import TransformStamped, Twist
    from rclpy.node import Node
    from tf2_ros import TransformBroadcaster

    class Legs(Node):
        def __init__(self):
            super().__init__('mock_legs')
            self.robot, self.command, self.clock_s = (0., 0., 0.), (0., 0., 0.), time.monotonic()
            self.tf = TransformBroadcaster(self)
            self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
            self.create_timer(.01, self.step)

        def on_command(self, msg):
            self.advance()
            self.command = msg.linear.x * walk_scale, msg.angular.z * turn_scale, msg.linear.y * walk_scale

        def advance(self):
            now = time.monotonic()
            self.robot = drive(self.robot, *self.command[:2], now - self.clock_s, self.command[2])
            self.clock_s = now

        def step(self):
            self.advance()
            shared[:] = [*self.robot, *self.command]
            x, y, a = self.robot
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = 'map', 'world'
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, pelvis_z
            t.transform.rotation.z, t.transform.rotation.w = math.sin(a / 2), math.cos(a / 2)
            self.tf.sendTransform(t)

    rclpy.init()
    try:
        rclpy.spin(Legs())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # publishing during shutdown is no error
            raise


def arguments():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--table-near', type=float, default=.96)
    p.add_argument('--table-y', type=float, default=0.)
    p.add_argument('--table-yaw-deg', type=float, default=0.)
    p.add_argument('--cloth-near', type=float, default=.80, help='distance to the near edge of the cloth, to the right of the start')
    p.add_argument('--stand-lateral', type=float, default=0.)
    p.add_argument('--stand-yaw-deg', type=float, default=0.)
    p.add_argument('--pick-style', choices=('scoop', 'top'), default='scoop',
                   help='scoop: a high stand, the near edge of the cloth hangs over its edge (config pick.scoop); '
                        'top: a stand as high as the table, the cloth lies flat')
    p.add_argument('--stand-height', type=float, help='default: from the config')
    p.add_argument('--overhang', type=float, help='with scoop: hanging length of the cloth (default: from the config)')
    p.add_argument('--walk-scale', type=float, default=1., help='walked / commanded distance')
    p.add_argument('--turn-scale', type=float, default=1., help='turned / commanded angle')
    p.add_argument('--depth-noise', type=float, default=.004, help='sigma as a fraction of the depth')
    p.add_argument('--physics', action='store_true', help='simulate the cloth and the fingers with MuJoCo')
    p.add_argument('--grip', choices=('fixed', 'fingers'), default='fixed',
                   help='with --physics: fix the cloth to the closed hands, or hold it by finger friction only')
    p.add_argument('--view', action='store_true', help='with --physics: open the MuJoCo window')
    p.add_argument('--fine', action='store_true',
                   help='with --physics: cloth fine enough for --grip fingers; several times slower than real time')
    p.add_argument('--record', metavar='PATH', help='with --physics: write the motion to PATH.npz and PATH.mjb')
    p.add_argument('--config', default='config/spread_measured.yaml')
    return p.parse_args()


def main():
    args = arguments()
    if os.environ.get('ROS_DOMAIN_ID') in (None, '0', '164') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Simulation only: source tools/setup_environment.bash local first')
    if args.physics:
        os.environ.setdefault('MUJOCO_GL', 'egl')      # camera pictures without a window
    import rclpy
    import yaml
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Point, Point32, PolygonStamped, TransformStamped
    from rclpy.node import Node
    from rclpy.time import Time
    from moveit_msgs.msg import PlanningScene
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
    from std_msgs.msg import ColorRGBA, String
    from tf2_ros import (Buffer, StaticTransformBroadcaster, TransformException, TransformListener)
    from visualization_msgs.msg import Marker, MarkerArray
    m = yaml.safe_load(open(args.config))['measured']
    pick = yaml.safe_load(open('config/spread_walk.yaml'))['pick']
    scoop = args.pick_style == 'scoop'
    if args.stand_height is None:
        args.stand_height = pick['scoop']['stand_height_m'] if scoop else m['table_height_m']
    overhang = 0. if not scoop else pick['scoop']['overhang_m'] if args.overhang is None else args.overhang
    gap = .01 if scoop else -.05      # hanging: 1 cm in front of the edge; flat: 5 cm behind it
    pelvis_z, size, top = m['pelvis_height_m'], m['cloth_width_m'], m['table_height_m']
    length = m['cloth_length_m']
    table_yaw, stand_yaw = math.radians(args.table_yaw_deg), -math.pi / 2 + math.radians(args.stand_yaw_deg)
    table_mid = (args.table_near, args.table_y)
    # Seen from the start, turned right: lateral (left positive) is along +x of the map.
    cloth_mid = np.array([args.stand_lateral, -args.cloth_near])
    ahead = rotz(stand_yaw)[:2, 0]
    room = (furniture(table_mid, table_yaw, m['table_depth_m'], m['table_front_width_m'], top, (60, 110, 160)) +
            furniture(cloth_mid + gap * ahead, stand_yaw, length + .10 - overhang, size + .10, args.stand_height, (90, 150, 90)))

    context = multiprocessing.get_context('spawn')
    shared = context.Array('d', 6)
    physics, k_colour, k_depth = None, K_COLOUR, K_DEPTH
    if args.physics:
        from cloth_physics import ClothPhysics
        camera = {**yaml.safe_load(open('simulation/config/camera_visibility.yaml'))['camera'], 'size': (W, H)}
        # MuJoCo's camera looks through the middle of the picture.
        k_colour, k_depth = (np.array([[f, 0., (W - 1) / 2], [0., f, (H - 1) / 2], [0., 0., 1.]])
                             for f in (K_COLOUR[1, 1], K_DEPTH[1, 1]))
        physics = ClothPhysics(room, cloth_mid + (gap if scoop else 0.) * ahead, stand_yaw, args.stand_height, (length, size),
                               (pick['inset_depth_m'], pick['inset_side_m']), pelvis_z, GRASP_OFFSET,
                               pick['hands']['positions'], shared, args.view, camera,
                               fine=args.fine, overhang=overhang)

    if args.record and physics:
        physics.recording = []

    class World(Node):
        def __init__(self):
            super().__init__('mock_world')
            self.robot, self.cloth = (0., 0., 0.), 'stand'
            if physics:
                self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
            self.bridge, self.rng = CvBridge(), np.random.default_rng(0)
            self.fixed = StaticTransformBroadcaster(self)
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            optical = TransformStamped()
            optical.header.frame_id, optical.child_frame_id = 'd435_link', OPTICAL
            q = optical.transform.rotation
            q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
            self.fixed.sendTransform(optical)
            pub = lambda kind, topic: self.create_publisher(kind, topic, 5)
            base = '/head_camera/d435/'
            self.rgb, self.depth = pub(CompressedImage, base + 'color/image_raw/compressed'), pub(Image, base + 'depth/image_rect_raw')
            self.packed = pub(CompressedImage, base + 'depth/image_rect_raw/compressedDepth')
            self.infos = [pub(CameraInfo, base + f'{k}/camera_info') for k in ('color', 'depth')]
            self.corners, self.debug = pub(PolygonStamped, '/cloth/corners_3d'), pub(Image, '/cloth/corners_debug')
            self.mask, self.markers = pub(Image, '/grounded_sam2/debug_image'), pub(MarkerArray, '/fuwa/mock/markers')
            self.create_subscription(String, '/fuwa/intent/status', self.on_status, 10)
            self.create_subscription(PlanningScene, '/monitored_planning_scene', self.on_scene, 10)
            self.believed, self.belief_lines, self.walked, self.halfway = {}, [], None, False
            self.create_timer(.25, self.look)

        def on_status(self, msg):
            """The cloth changes hands when the operator says so."""
            status = json.loads(msg.data)
            detail, stage = status['detail'], status['stage']
            if status['state'] == 'WALKING':
                # APPROACH stops halfway to measure; the script's table is already at the end of the walk.
                self.halfway = detail.startswith('walking: APPROACH 0')
            if physics:
                physics.say(f'{stage}  {status["state"]}\n{detail}')
                if stage.startswith('GRASP') and ('GRASP CLOTH' in detail or 'held' in detail):
                    physics.fingers(pick['hands']['positions'], pick['hands']['duration_s'])
            before = self.cloth
            if stage == 'HANDOVER' and before == 'stand':
                self.cloth = 'given'      # it is held out to the hands before the operator confirms
                if physics:
                    physics.hand_over()
            for phrase, where in (('CLOTH ATTACHED', 'hands'), ('CLOTH GRASPED', 'hands'), ('HANDS OPEN', 'table'),
                                  ('CLOTH DETACHED', 'gone'), ('OPEN BOTH HANDS', 'gone')):
                if detail == 'accepted: ' + phrase:
                    self.cloth = where
            # The next message can replace the one above before it is sent: also go by the step.
            if self.cloth in ('stand', 'given') and stage.startswith(('PICK_LIFT', 'LIFT')):
                self.cloth = 'hands'
            if self.cloth == 'hands' and stage.startswith(('RAISE', 'WALK_BACK')):
                self.cloth = 'table'
            if physics and self.cloth != before:
                if self.cloth == 'hands' and args.grip == 'fixed':
                    missed = physics.grip(scoop and before == 'stand')
                    if missed:
                        physics.note = 'NO CLOTH in the closed hand: ' + ' and '.join(missed)
                        self.get_logger().error('NO CLOTH in the closed hand: ' + ', '.join(missed))
                elif self.cloth in ('table', 'gone'):
                    physics.release()
                    physics.fingers([0.] * 6, 1.)

        def on_joints(self, msg):
            physics.follow(dict(zip(msg.name, msg.position)))

        def on_scene(self, msg):
            for o in msg.world.collision_objects:
                if o.operation == o.REMOVE:
                    self.believed.pop(o.id, None)
                    continue
                p = o.pose
                T = pose(rotation(p.orientation), [p.position.x, p.position.y, p.position.z])
                lines = []
                for shape, at in [*zip(o.primitives, o.primitive_poses), *zip(o.meshes, o.mesh_poses)]:
                    if hasattr(shape, 'triangles'):
                        edges = outline([[v.x, v.y, v.z] for v in shape.vertices], [t.vertex_indices for t in shape.triangles])
                    elif shape.type == shape.BOX:
                        edges = box_edges(shape.dimensions)
                    else:
                        continue
                    A = T @ pose(rotation(at.orientation), [at.position.x, at.position.y, at.position.z])
                    lines += [A[:3, :3] @ np.array(q) + A[:3, 3] for edge in edges for q in edge]
                if lines and o.id != 'floor':
                    self.believed[o.id] = np.array(lines)

        def update_belief(self):
            """The script moves its table before the robot walks there, and the table is stored relative to
            the robot. Drawn as it is, it would jump ahead and turn with the robot. So: only after a walk."""
            if any(shared[3:]):
                self.walked = time.monotonic()
                return
            first = not self.belief_lines and self.believed and self.walked is None
            if first or (self.walked and not self.halfway and time.monotonic() - self.walked > .3):
                x, y, a = self.robot
                self.belief_lines = [p @ rotz(a).T + [x, y, pelvis_z] for p in self.believed.values()]
                self.walked = None

        def body(self, frame):
            """map <- frame, from the pretend robot pose and the joint-state TF."""
            t = self.buffer.lookup_transform('pelvis', frame, Time()).transform
            x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
            R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                          [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
            local = pose(R, [t.translation.x, t.translation.y, t.translation.z])
            return pose(rotz(self.robot[2]), [*self.robot[:2], pelvis_z]) @ local

        def cloth_boxes(self):
            if self.cloth == 'stand':
                lying = length - overhang
                boxes = [(np.array([*(cloth_mid + ahead * lying / 2), args.stand_height + .003]),
                          (lying, size, .006), stand_yaw, CLOTH)]
                if overhang:
                    boxes.append((np.array([*cloth_mid, args.stand_height - overhang / 2]),
                                  (.006, size, overhang), stand_yaw, CLOTH))
                return boxes
            if self.cloth == 'table':
                mid = np.array(table_mid) + rotz(table_yaw)[:2, 0] * m['table_depth_m'] / 2
                return [(np.array([*mid, top + .003]), (m['table_depth_m'], size, .006), table_yaw, CLOTH)]
            if self.cloth in ('hands', 'given'):
                grips = [self.body(f'{s}_wrist_yaw_link') @ [*GRASP_OFFSET, 1.] for s in ('left', 'right')]
                mid = np.mean(grips, 0)[:3]
                local = rotz(-table_yaw) @ (mid - [*table_mid, 0.])
                over = -.05 < local[0] < m['table_depth_m'] and abs(local[1]) < .5
                bottom = max(mid[2] - length, top + .005 if over else .01)
                return [(np.array([mid[0], mid[1], (mid[2] + bottom) / 2]), (.01, size, max(.01, mid[2] - bottom)),
                         self.robot[2], CLOTH)]
            return []

        def look(self):
            self.robot = tuple(shared[:3])      # one pose for the whole picture
            self.update_belief()
            try:
                T, cloth = self.body(OPTICAL), [] if physics else self.cloth_boxes()
            except TransformException as exc:
                self.get_logger().warn(f'waiting for the robot TF: {exc}', throttle_duration_sec=5)
                return
            if physics:
                if physics.fault:
                    raise RuntimeError(physics.fault)
                image, depth, T = physics.pictures(k_colour[1, 1], k_depth[1, 1])
            else:
                boxes = room + cloth
                image, depth = render(boxes, T, k_colour)[0], render(boxes, T, k_depth)[1]
            stamp = self.get_clock().now().to_msg()

            def head(msg, frame=OPTICAL):
                msg.header.stamp, msg.header.frame_id = stamp, frame
                return msg
            noisy = depth * (1 + args.depth_noise * self.rng.standard_normal(depth.shape))
            mm = np.clip(noisy * 1000, 0, 65535).astype(np.uint16)
            self.depth.publish(head(self.bridge.cv2_to_imgmsg(mm, '16UC1')))
            self.packed.publish(head(CompressedImage(format='16UC1; compressedDepth png',
                                                     data=b'\0' * 12 + cv2.imencode('.png', mm)[1].tobytes())))
            self.rgb.publish(head(CompressedImage(format='bgr8; jpeg compressed bgr8',
                                                  data=cv2.imencode('.jpg', image)[1].tobytes())))
            for publisher, K in zip(self.infos, (k_colour, k_depth)):
                info = CameraInfo(width=W, height=H, distortion_model='plumb_bob', d=[0.] * 5)
                info.k = K.ravel().tolist()
                info.p = [K[0, 0], 0., K[0, 2], 0., 0., K[1, 1], K[1, 2], 0., 0., 0., 1., 0.]
                info.r = np.eye(3).ravel().tolist()
                publisher.publish(head(info))
            mask, debug = image.copy(), image.copy()
            is_cloth = (image[..., 0] > 1.3 * image[..., 1]) & (image[..., 0] > 120)
            mask[is_cloth] = (.5 * mask[is_cloth] + [0, 110, 0]).astype(np.uint8)
            if self.cloth == 'stand':
                if physics:
                    points = physics.corners()
                    uv, seen = project(points, T, k_colour)
                    seen = seen & seen_from(points, T, k_depth, depth)
                else:
                    points = [[*(cloth_mid + rotz(stand_yaw)[:2, :2] @ [x, y * size / 2]), args.stand_height + z]
                              for x, y, z in ((length - overhang, 1, .003), (0., 1, -overhang), (0., -1, -overhang),
                                              (length - overhang, -1, .003))]
                    uv, seen = project(points, T)
                for (u, v), ok in zip(uv, seen):
                    if ok:
                        cv2.circle(debug, (int(u), int(v)), 5, (0, 0, 255), 2)
                if seen.all():
                    x, y, a = self.robot
                    local = [rotz(-a) @ (p - [x, y, pelvis_z]) + self.rng.normal(0, .001, 3) for p in points]
                    msg = head(PolygonStamped(), 'pelvis')
                    msg.polygon.points = [Point32(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in local]
                    self.corners.publish(msg)
            self.mask.publish(head(self.bridge.cv2_to_imgmsg(mask, 'bgr8')))
            self.debug.publish(head(self.bridge.cv2_to_imgmsg(debug, 'bgr8')))
            out = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
            for i, (centre, box, yaw, colour) in enumerate(room + cloth):
                k = head(Marker(ns='mock', id=i, type=Marker.CUBE), 'map')
                k.pose.position.x, k.pose.position.y, k.pose.position.z = map(float, centre)
                k.pose.orientation.z, k.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                k.scale.x, k.scale.y, k.scale.z = map(float, box)
                k.color.b, k.color.g, k.color.r = (float(c) / 255 for c in colour)
                k.color.a = 1.
                out.markers.append(k)
            for ns, kind, points, colour in (
                    ('cloth', Marker.TRIANGLE_LIST, physics.vertices()[physics.triangles().ravel()] if physics else (), CLOTH),
                    ('believed', Marker.LINE_LIST, [p for lines in self.belief_lines for p in lines], (255, 255, 255))):
                if len(points):
                    k = head(Marker(ns=ns, type=kind), 'map')
                    k.pose.orientation.w = 1.
                    k.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in points]
                    k.scale.x = k.scale.y = k.scale.z = 1. if ns == 'cloth' else .008
                    k.color.b, k.color.g, k.color.r = (c / 255 for c in colour)
                    k.color.a = 1.
                    if ns == 'cloth':      # own shading: RViz draws the back of a triangle black
                        tri = np.asarray(points).reshape(-1, 3, 3)
                        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
                        for light in np.repeat(.5 + .5 * np.abs(n @ [.36, .48, .8]), 3):
                            k.colors.append(ColorRGBA(r=CLOTH[2] / 255 * light, g=CLOTH[1] / 255 * light,
                                                      b=CLOTH[0] / 255 * light, a=1.))
                    out.markers.append(k)
            self.markers.publish(out)

    walking = context.Process(target=legs, args=(shared, pelvis_z, args.walk_scale, args.turn_scale), daemon=True)
    walking.start()
    rclpy.init()
    try:
        rclpy.spin(World())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # publishing during shutdown is no error
            raise
    finally:
        if physics:
            physics.stop = True
            time.sleep(.2)
            if args.record:
                physics.save(args.record)


if __name__ == '__main__':
    main()

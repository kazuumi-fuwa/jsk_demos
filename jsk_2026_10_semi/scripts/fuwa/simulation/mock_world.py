#!/usr/bin/env python3
"""A pretend room for the mock MoveIt: walks on /cmd_vel and shows what the head camera would see.

SIMULATION ONLY (refuses the hardware domain). Publishes
  TF map -> world and the head-camera optical frame     so RViz (fixed frame map) shows the robot walking
  /fuwa/mock/markers                                    where table, stand and cloth REALLY are
  the head camera's colour and depth images             boxes only, no robot arms in the picture
  /cloth/corners_3d, /cloth/corners_debug, /grounded_sam2/debug_image
The cloth corners are computed from the known cloth, NOT recognised: this does not test SAM2 or the
corner detector. The table distance IS estimated from the depth image by the real code. The cloth is
a flat box, without physics. --walk-scale / --turn-scale make the robot walk or turn wrongly.
"""
import argparse
import json
import math
import os
import threading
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


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def pose(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def drive(state, v, w, dt):
    """Planar robot pose after dt seconds of constant velocity."""
    x, y, a = state
    mid = a + w * dt / 2
    return x + v * math.cos(mid) * dt, y + v * math.sin(mid) * dt, a + w * dt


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


def run_quietly(executor):
    try:
        executor.spin()
    except Exception:
        import rclpy
        if rclpy.ok():
            raise


def arguments():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--table-near', type=float, default=.96)
    p.add_argument('--table-y', type=float, default=0.)
    p.add_argument('--table-yaw-deg', type=float, default=0.)
    p.add_argument('--cloth-near', type=float, default=.80, help='distance to the cloth, to the right of the start')
    p.add_argument('--stand-lateral', type=float, default=0.)
    p.add_argument('--stand-yaw-deg', type=float, default=0.)
    p.add_argument('--stand-height', type=float, default=.70)
    p.add_argument('--walk-scale', type=float, default=1., help='walked / commanded distance')
    p.add_argument('--turn-scale', type=float, default=1., help='turned / commanded angle')
    p.add_argument('--depth-noise', type=float, default=.004, help='sigma as a fraction of the depth')
    p.add_argument('--config', default='config/spread_measured.yaml')
    return p.parse_args()


def main():
    args = arguments()
    if os.environ.get('ROS_DOMAIN_ID') in (None, '0', '164') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Simulation only: source tools/setup_environment.bash local first')
    import rclpy
    import yaml
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from std_msgs.msg import String
    from tf2_ros import (Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException,
                         TransformListener)
    from visualization_msgs.msg import Marker, MarkerArray
    m = yaml.safe_load(open(args.config))['measured']
    pelvis_z, size, top = m['pelvis_height_m'], m['cloth_width_m'], m['table_height_m']
    length = m['cloth_length_m']
    table_yaw, stand_yaw = math.radians(args.table_yaw_deg), -math.pi / 2 + math.radians(args.stand_yaw_deg)
    table_mid = (args.table_near, args.table_y)
    # Seen from the start, turned right: lateral (left positive) is along +x of the map.
    cloth_mid = np.array([args.stand_lateral, -args.cloth_near])
    ahead = rotz(stand_yaw)[:2, 0]
    room = (furniture(table_mid, table_yaw, m['table_depth_m'], m['table_front_width_m'], top, (60, 110, 160)) +
            furniture(cloth_mid - .05 * ahead, stand_yaw, length + .10, size + .10, args.stand_height, (90, 150, 90)))

    class Legs(Node):
        """Walks. In its own thread: drawing the pictures must not delay the commands."""
        def __init__(self):
            super().__init__('mock_legs')
            self.robot, self.command, self.clock_s = (0., 0., 0.), (0., 0.), time.monotonic()
            self.tf = TransformBroadcaster(self)
            self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
            self.create_timer(.02, self.step)

        def on_command(self, msg):
            self.advance()
            self.command = msg.linear.x * args.walk_scale, msg.angular.z * args.turn_scale

        def advance(self):
            now = time.monotonic()
            self.robot = drive(self.robot, *self.command, now - self.clock_s)
            self.clock_s = now

        def step(self):
            self.advance()
            x, y, a = self.robot
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = 'map', 'world'
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, pelvis_z
            t.transform.rotation.z, t.transform.rotation.w = math.sin(a / 2), math.cos(a / 2)
            self.tf.sendTransform(t)

    class World(Node):
        def __init__(self, legs):
            super().__init__('mock_world')
            self.legs, self.robot, self.cloth = legs, legs.robot, 'stand'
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
            self.create_timer(.25, self.look)

        def on_status(self, msg):
            """The cloth changes hands when the operator says so."""
            status = json.loads(msg.data)
            detail, stage = status['detail'], status['stage']
            for phrase, where in (('CLOTH ATTACHED', 'hands'), ('CLOTH GRASPED', 'hands'), ('HANDS OPEN', 'table'),
                                  ('CLOTH DETACHED', 'gone'), ('OPEN BOTH HANDS', 'gone')):
                if detail == 'accepted: ' + phrase:
                    self.cloth = where
            # The next message can replace the one above before it is sent: also go by the step.
            if self.cloth == 'stand' and stage.startswith(('PICK_LIFT', 'LIFT')):
                self.cloth = 'hands'
            if self.cloth == 'hands' and stage.startswith(('RAISE', 'WALK_BACK')):
                self.cloth = 'table'

        def body(self, frame):
            """map <- frame, from the pretend robot pose and the joint-state TF."""
            t = self.buffer.lookup_transform('pelvis', frame, Time()).transform
            x, y, z, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
            R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                          [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
            local = pose(R, [t.translation.x, t.translation.y, t.translation.z])
            return pose(rotz(self.robot[2]), [*self.robot[:2], pelvis_z]) @ local

        def cloth_box(self):
            if self.cloth == 'stand':
                return (np.array([*(cloth_mid + ahead * length / 2), args.stand_height + .003]),
                        (length, size, .006), stand_yaw, CLOTH)
            if self.cloth == 'table':
                mid = np.array(table_mid) + rotz(table_yaw)[:2, 0] * m['table_depth_m'] / 2
                return np.array([*mid, top + .003]), (m['table_depth_m'], size, .006), table_yaw, CLOTH
            if self.cloth == 'hands':
                grips = [self.body(f'{s}_wrist_yaw_link') @ [.245, 0., 0., 1.] for s in ('left', 'right')]
                mid = np.mean(grips, 0)[:3]
                local = rotz(-table_yaw) @ (mid - [*table_mid, 0.])
                over = -.05 < local[0] < m['table_depth_m'] and abs(local[1]) < .5
                bottom = max(mid[2] - length, top + .005 if over else .01)
                return (np.array([mid[0], mid[1], (mid[2] + bottom) / 2]), (.01, size, max(.01, mid[2] - bottom)),
                        self.robot[2], CLOTH)

        def look(self):
            self.robot = self.legs.robot      # one pose for the whole picture
            try:
                T, cloth = self.body(OPTICAL), self.cloth_box()
            except TransformException as exc:
                self.get_logger().warn(f'waiting for the robot TF: {exc}', throttle_duration_sec=5)
                return
            boxes = room + ([cloth] if cloth else [])
            image, depth = render(boxes, T, K_COLOUR)[0], render(boxes, T, K_DEPTH)[1]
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
            for publisher, K in zip(self.infos, (K_COLOUR, K_DEPTH)):
                info = CameraInfo(width=W, height=H, distortion_model='plumb_bob', d=[0.] * 5)
                info.k = K.ravel().tolist()
                info.p = [K[0, 0], 0., K[0, 2], 0., 0., K[1, 1], K[1, 2], 0., 0., 0., 1., 0.]
                info.r = np.eye(3).ravel().tolist()
                publisher.publish(head(info))
            mask, debug = image.copy(), image.copy()
            is_cloth = (image[..., 0] > 1.6 * image[..., 1]) & (image[..., 0] > 120)
            mask[is_cloth] = (.5 * mask[is_cloth] + [0, 110, 0]).astype(np.uint8)
            if self.cloth == 'stand':
                centre, (l, w, _), yaw, _ = cloth
                points = [centre + rotz(yaw) @ [sx * l / 2, sy * w / 2, 0.] for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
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
            for i, (centre, box, yaw, colour) in enumerate(room + ([cloth] if cloth else [])):
                k = head(Marker(ns='mock', id=i, type=Marker.CUBE), 'map')
                k.pose.position.x, k.pose.position.y, k.pose.position.z = map(float, centre)
                k.pose.orientation.z, k.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                k.scale.x, k.scale.y, k.scale.z = map(float, box)
                k.color.b, k.color.g, k.color.r = (float(c) / 255 for c in colour)
                k.color.a = 1.
                out.markers.append(k)
            self.markers.publish(out)

    rclpy.init()
    legs, walking = Legs(), SingleThreadedExecutor()
    walking.add_node(legs)
    threading.Thread(target=run_quietly, args=(walking,), daemon=True).start()
    try:
        rclpy.spin(World(legs))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # publishing during shutdown is no error
            raise


if __name__ == '__main__':
    main()

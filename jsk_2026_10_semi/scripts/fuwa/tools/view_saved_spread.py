#!/usr/bin/env python3
"""Replay a saved DisplayTrajectory on local RViz; never execute it."""
import argparse
import os
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'motion'))
from g1_spread_cloth import validate_simulation_environment
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import DisplayTrajectory


def replay(directory, speed, once):
    """Animate a private TF tree. Never publish to the controller's joint_states."""
    import json
    import subprocess
    from ament_index_python.packages import get_package_prefix
    import time
    import yaml
    import numpy as np
    from geometry_msgs.msg import TransformStamped, Point
    from sensor_msgs.msg import JointState
    from tf2_ros import TransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray
    from g1_spread_cloth import table_mesh

    if not np.isfinite(speed) or speed <= 0:
        raise ValueError('Expected positive replay speed')
    opt = yaml.safe_load((directory/'config.yaml').read_text())
    spec = yaml.safe_load((directory/'measured.yaml').read_text())
    rows = json.loads((directory/'sequence.json').read_text())
    msg = deserialize_message((directory/'trajectory.cdr').read_bytes(), DisplayTrajectory)
    table = dict(spec['measured'], id=spec['table_collision_id'], near_edge_distance_m=rows[0]['near_m'])
    height = table['pelvis_height_m']
    mesh = table_mesh(dict(frame_id='world', measured_table=table)).meshes[0]
    markers = MarkerArray()
    def marker(kind, color, size, frame='world'):
        m = Marker()
        m.header.frame_id = frame
        m.frame_locked = True
        m.id = len(markers.markers)
        m.type = kind
        m.pose.orientation.w = 1.
        m.color.r, m.color.g, m.color.b, m.color.a = color
        m.scale.x, m.scale.y, m.scale.z = size
        markers.markers.append(m)
        return m

    top = marker(Marker.TRIANGLE_LIST, (.70,.47,.25,1.), (1.,1.,1.))
    top.pose.position.z = height
    # The collision mesh winds inward. Reverse faces only in RViz.
    top.points = [mesh.vertices[i] for tri in mesh.triangles for i in reversed(tri.vertex_indices)]
    h = table['table_height_m'] - table['table_thickness_m']
    inset, w = opt['leg_inset_m'], opt['leg_width_m']
    for dx, width in [(inset,table['table_front_width_m']), (table['table_depth_m']-inset,table['table_rear_width_m'])]:
        for sign in (-1,1):
            leg = marker(Marker.CUBE, (.50,.34,.22,1.), (w,w,h))
            leg.pose.position = Point(x=rows[0]['near_m']+dx,y=sign*(width/2-inset),z=h/2)
    label = marker(Marker.TEXT_VIEW_FACING, (1.,1.,1.,1.), (.06,.06,.06))
    label.pose.position = Point(x=.85,y=0.,z=1.53)
    for side, color in [('left',(.12,.95,.85,1.)),('right',(1.,.58,.13,1.))]:
        dot = marker(Marker.SPHERE, color, (.037,)*3, 'fuwa_replay/'+side+'_wrist_yaw_link')
        dot.pose.position = Point(**dict(zip('xyz',opt['offsets'][side])))
        line = marker(Marker.LINE_STRIP, color, (.005,)*3)
        for row in rows:
            x,y,z = row['grasp_pelvis_m'][side]
            line.points.append(Point(x=x+rows[0]['near_m']-row['near_m'],y=y,z=z+height))
            if row['name']=='FINISH':
                break

    rclpy.init()
    node = rclpy.create_node('saved_g1_walk')
    tf = TransformBroadcaster(node)
    joints = node.create_publisher(JointState, '/fuwa_replay/joint_states', 5)
    scene = node.create_publisher(MarkerArray, '/fuwa_replay/markers', 5)
    base = TransformStamped()
    base.header.frame_id = 'world'
    base.child_frame_id = 'fuwa_replay/pelvis_lift_base'
    base.transform.rotation.w = 1.
    base.transform.translation.z = height
    js = msg.trajectory_start.joint_state
    positions = dict(zip(js.name, js.position))
    model = Path(spec['planning']['joint_limits_urdf']).expanduser()
    executable = Path(get_package_prefix('robot_state_publisher'))/'lib/robot_state_publisher/robot_state_publisher'
    rsp = subprocess.Popen([str(executable),str(model),
                            '--ros-args','-r','__ns:=/fuwa_replay','-p','frame_prefix:=fuwa_replay/'])
    try:
        while rclpy.ok():
            positions.update(zip(msg.trajectory_start.joint_state.name, msg.trajectory_start.joint_state.position))
            previous = rows[0]['near_m']
            for row in rows:
                duration = row.get('duration_s', 2.)
                if 'index' in row:
                    traj = msg.trajectory[row['index']].joint_trajectory
                    times = [p.time_from_start.sec + p.time_from_start.nanosec*1e-9 for p in traj.points]
                    data = np.array([p.positions for p in traj.points]).T
                start = time.monotonic()
                print(row['name'], flush=True)
                while rclpy.ok():
                    if rsp.poll() is not None:
                        raise RuntimeError('Replay TF publisher exited')
                    elapsed = min(duration, (time.monotonic()-start)*speed)
                    if 'index' in row:
                        for joint, values in zip(traj.joint_names, data):
                            positions[joint] = float(np.interp(elapsed,times,values))
                    near = previous + (row['near_m']-previous)*elapsed/duration
                    base.transform.translation.x = rows[0]['near_m']-near
                    base.header.stamp = node.get_clock().now().to_msg()
                    tf.sendTransform(base)
                    frame = JointState()
                    frame.header.stamp = base.header.stamp
                    frame.name, frame.position = list(positions), list(positions.values())
                    joints.publish(frame)
                    label.text = f"{row['name']}    |    base +{base.transform.translation.x:.2f} m"
                    scene.publish(markers)
                    if elapsed >= duration:
                        break
                    rclpy.spin_once(node, timeout_sec=.032)
                previous = row['near_m']
            if once:
                break
    except KeyboardInterrupt:
        pass
    finally:
        rsp.terminate()
        rsp.wait(timeout=5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',help='CDR DisplayTrajectory or saved walk directory')
    p.add_argument('--speed',type=float,default=1.)
    p.add_argument('--once',action='store_true')
    args=p.parse_args();validate_simulation_environment(os.environ)
    if Path(args.input).is_dir():
        return replay(Path(args.input),args.speed,args.once)
    msg=deserialize_message(Path(args.input).read_bytes(),DisplayTrajectory)
    if not msg.trajectory:raise ValueError('No trajectories in file')
    rclpy.init();node=rclpy.create_node('g1_saved_spread_viewer')
    pub=node.create_publisher(DisplayTrajectory,'/display_planned_path',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        pub.publish(msg)
        print(f'Published {len(msg.trajectory)} saved trajectory segments to RViz; Ctrl-C to stop.',flush=True)
        while rclpy.ok():rclpy.spin_once(node,timeout_sec=.2)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()

"""Launch observation-only cloth perception as independent Python processes."""
import math
import os
from pathlib import Path
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parent.parent
DEFAULTS = {
    'model_python': str(Path.home() / 'fuwa/.venv-grounding/bin/python3'),
    'ros_python': '/usr/bin/python3',
    'rgb_topic': '/head_camera/d435/color/image_raw/compressed',
    'depth_topic': '/head_camera/d435/depth/image_rect_raw/compressedDepth',
    'color_info_topic': '/head_camera/d435/color/camera_info',
    'depth_info_topic': '/head_camera/d435/depth/camera_info',
    'depth_scale': '0.0',
    'corner': 'top_right',
    'prompt': 'a tablecloth. a piece of fabric. a cloth.',
    'chunk_size': '4', 'queue_size': '12',
    'marker': 'true', 'corners_3d': 'true', 'use_sim_time': 'false',
}


def start(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in DEFAULTS}
    for key in ('model_python', 'ros_python'):
        path = os.path.expanduser(cfg[key])
        resolved = shutil.which(path)
        if not resolved or not os.path.isfile(resolved) or not os.access(resolved, os.X_OK):
            raise RuntimeError(f'{key}: Python executable not found or not executable: {path}')
        cfg[key] = resolved
    try:
        scale = float(cfg['depth_scale'])
        chunk, queue = int(cfg['chunk_size']), int(cfg['queue_size'])
    except ValueError as exc:
        raise RuntimeError('depth_scale must be a number; chunk_size and queue_size must be integers') from exc
    if not math.isfinite(scale) or scale <= 0:
        raise RuntimeError('Set depth_scale to the positive value verified for the camera driver/SDK')
    if chunk < 2 or queue < chunk:
        raise RuntimeError('Require 2 <= chunk_size <= queue_size')
    if cfg['corner'] not in ('top_left', 'bottom_left', 'bottom_right', 'top_right'):
        raise RuntimeError('Invalid corner: ' + cfg['corner'])
    for key in ('marker', 'corners_3d', 'use_sim_time'):
        if cfg[key].lower() not in ('true', 'false'):
            raise RuntimeError(f'{key} must be true or false')
        cfg[key] = cfg[key].lower()
    ros = ['--ros-args', '-p', 'use_sim_time:=' + cfg['use_sim_time']]
    target_params = []
    for param, key in [('depth_topic', 'depth_topic'), ('color_info_topic', 'color_info_topic'),
                       ('depth_info_topic', 'depth_info_topic'),
                       ('depth_scale_m_per_unit', 'depth_scale'), ('corner', 'corner')]:
        target_params += ['-p', param + ':=' + cfg[key]]
    commands = [
        ('tracking', cfg['model_python'], 'grounded_sam2_tracking_ros.py',
         ['--image-topic', cfg['rgb_topic'], '--prompt', cfg['prompt'],
          '--chunk-size', cfg['chunk_size'], '--queue-size', cfg['queue_size']] + ros),
        ('corners', cfg['ros_python'], 'cloth_corner_node.py', ros),
        ('target', cfg['ros_python'], 'cloth_target_node.py', ros + target_params),
    ]
    if cfg['corners_3d'] == 'true':
        # All four corners in pelvis for motion/cloth_pick_targets.py (two-hand pick).
        corner_params = target_params[:-2]  # same camera inputs, without the single 'corner'
        commands.append(('corners_3d', cfg['ros_python'], 'cloth_corners_3d_node.py', ros + corner_params))
    if cfg['marker'] == 'true':
        commands.append(('marker', cfg['ros_python'], 'cloth_target_marker.py', ros))
    actions = []
    for name, python, script, args in commands:
        process = ExecuteProcess(cmd=[python, '-u', str(ROOT / 'perception' / script)] + args,
                                 name=name, output='screen')
        actions.append(process)
        if name not in ('marker', 'corners_3d'):
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=process,
                on_exit=[EmitEvent(event=Shutdown(reason=f'Required process {name} exited'))])))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value)
                              for name, value in DEFAULTS.items()] + [OpaqueFunction(function=start)])

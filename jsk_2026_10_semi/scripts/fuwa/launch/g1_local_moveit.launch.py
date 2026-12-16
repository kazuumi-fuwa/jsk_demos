"""G1 snapshot model with mock ros2_control, for local-only MoveIt experiments."""
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def setup(context):
    if os.environ.get('ROS_DOMAIN_ID') != '165' or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_STATIC_PEERS'):
        raise RuntimeError('Use ROS_DOMAIN_ID=165, ROS_LOCALHOST_ONLY=1 and no static peers')
    base = Path.home() / 'g1_hardware_data' / 'hardware_snapshot'
    root = ET.parse(base / 'g1.urdf').getroot()
    systems = root.findall('ros2_control')
    if not systems:
        raise RuntimeError('Snapshot contains no ros2_control systems')
    for system in systems:
        hardware = system.find('hardware')
        hardware.clear()
        ET.SubElement(hardware, 'plugin').text = 'mock_components/GenericSystem'
    # The real model has a virtual, state-only pelvis. Give the mock controller
    # an interface so the complete MoveIt trajectory can be replayed locally.
    pelvis = ET.SubElement(systems[0], 'joint', {'name': 'pelvis_height_joint'})
    ET.SubElement(pelvis, 'command_interface', {'name': 'position'})
    ET.SubElement(pelvis, 'state_interface', {'name': 'position'})
    ET.SubElement(pelvis, 'state_interface', {'name': 'velocity'})
    urdf = ET.tostring(root, encoding='unicode')
    semantic = ET.parse(base / 'g1.srdf').getroot()
    original = semantic.find("group[@name='both_arms_with_waist']")
    if original is None: raise RuntimeError('Snapshot missing both_arms_with_waist')
    fixed = ET.SubElement(semantic, 'group', {'name':'both_arms_with_waist_fixed_pelvis'})
    for joint in original.findall('joint'):
        if joint.get('name') != 'pelvis_height_joint': ET.SubElement(fixed,'joint',{'name':joint.get('name')})
    srdf = ET.tostring(semantic,encoding='unicode')
    config = (MoveItConfigsBuilder('g1_29dof', package_name='g1_moveit_config')
              .robot_description(file_path='config/g1_inspire_dfq.urdf.xacro')
              .robot_description_semantic(file_path='config/g1_inspire_dfq.srdf')
              .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
              .to_moveit_configs())
    config.robot_description = {'robot_description': urdf}
    config.robot_description_semantic = {'robot_description_semantic': srdf}
    controllers = config.trajectory_execution['moveit_simple_controller_manager']
    controllers['upper_body_controller']['joints'].insert(0, 'pelvis_height_joint')
    from ament_index_python.packages import get_package_share_directory
    source = Path(get_package_share_directory('g1_hardware')) / 'config/ros2_controllers_inspire_dfq.yaml'
    control = yaml.safe_load(source.read_text())
    control['upper_body_controller']['ros__parameters']['joints'].insert(0, 'pelvis_height_joint')
    control['upper_body_controller']['ros__parameters']['allow_partial_joints_goal'] = True
    # These files contain only generated mock controller settings.
    path = Path(tempfile.mkdtemp(prefix='fuwa_g1_mock_', dir='/tmp')) / 'controllers.yaml'
    path.write_text(yaml.safe_dump(control))
    params = config.to_dict()
    nodes = [
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--frame-id','world','--child-frame-id','pelvis_lift_base']),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[config.robot_description]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[str(path)], remappings=[('/controller_manager/robot_description','/robot_description')]),
        Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster']),
        Node(package='controller_manager', executable='spawner', arguments=['upper_body_controller']),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=[params]),
    ]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d',str(Path(get_package_share_directory('g1_moveit_config'))/'config/moveit.rviz')], parameters=[params], output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('rviz', default_value='true'), OpaqueFunction(function=setup)])

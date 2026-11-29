"""The whole line in one ROS graph: seven arms, one TF tree, mock hardware. (refine pass, 29 Nov)

    ros2 launch motobat_bringup line.launch.py [stations:=s1,s3a,s3b,s3c,s4a,s4b,s5] [jobs:=false] [rviz:=false]

jobs:=true also starts each station's job server (motobat_coordination station_server.py:
/<station>/station_job), which the line controller (line_cycle.py) drives.

Each station runs as its own robot controller would on a real line (one YRC1000 / YRC1000micro per
arm): in its own namespace /<station>, its robot_state_publisher, ros2_control (mock hardware,
joint_trajectory_controller), move_group and planning scene. Nothing is shared but TF: tf2 always
publishes on /tf and /tf_static, so all seven stations' frames hang from one `world`, and every link
name is unique by its prefix (the conveyor appears in five station models with the same pose and
size, so its repeated static transform is identical). One station alone: stations:=s3b.

    station  robot   MoveIt config                                   arm controller
    s1       GP7     motobat_gp7_moveit_config                       placer_arm_controller
    s3a/b/c  HC10DT  motobat_hc10dt_moveit_config (inspector_config)  inspector_arm_controller
    s4a, s5  GP4     motobat_gp4_moveit_config (gp4_config)          s4a_ / s5_arm_controller
    s4b      GP25    motobat_gp25_moveit_config                      welder_arm_controller

Clients address a station by namespace: /s3b/move_action, /s3b/compute_ik, /s3b/joint_states,
/s3b/inspector_arm_controller/follow_joint_trajectory (placer_check.Check(ns='s3b')).

Why not one move_group for all seven: a line's robots have separate controllers and are planned
separately; the layout (task 3.0, layout_check.py) keeps every pair of swept envelopes 0.10 m apart,
so no arm can reach another and each station's planning scene needs only its own equipment.
"""
import os
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

ALL = ('s1', 's3a', 's3b', 's3c', 's4a', 's4b', 's5')


def _share(pkg):
    return Path(get_package_share_directory(pkg))


def station_config(st):
    """(MoveItConfigs, ros2_controllers.yaml path, arm controller name) for one station."""
    if st == 's1':
        pkg = 'motobat_gp7_moveit_config'
        return (MoveItConfigsBuilder('motobat_placer', package_name=pkg).to_moveit_configs(),
                _share(pkg) / 'config/ros2_controllers.yaml', 'placer_arm_controller')
    if st == 's4b':
        pkg = 'motobat_gp25_moveit_config'
        return (MoveItConfigsBuilder('motobat_welder', package_name=pkg).to_moveit_configs(),
                _share(pkg) / 'config/ros2_controllers.yaml', 'welder_arm_controller')
    if st in ('s4a', 's5'):
        sys.path.insert(0, str(_share('motobat_gp4_moveit_config') / 'launch'))
        from gp4_config import config
        return (config(st), _share('motobat_gp4_moveit_config') / 'config/ros2_controllers.yaml', f'{st}_arm_controller')
    if st in ('s3a', 's3b', 's3c'):
        sys.path.insert(0, str(_share('motobat_hc10dt_moveit_config') / 'launch'))
        from inspector_config import config, ros2_controllers
        return config(st), Path(ros2_controllers(st)), 'inspector_arm_controller'
    raise ValueError(f'unknown station {st!r}; one of {ALL}')


def namespaced_params(src, ns):
    """The controllers file with every node key made fully qualified (/ns/node), so the
    parameters reach the controller manager and controllers in this station's namespace."""
    d = yaml.safe_load(Path(src).read_text())
    d = {f'/{ns}/{k}': v for k, v in d.items() if k != 'gz_ros_control'}
    out = Path(os.environ.get('XDG_CACHE_HOME', Path.home() / '.cache')) / 'motobat/line' / f'{ns}_ros2_controllers.yaml'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(d))
    return str(out)


def station_nodes(st):
    mc, controllers, arm = station_config(st)
    desc = {'robot_description': mc.robot_description['robot_description']}
    move_group_params = [mc.to_dict(), {
        'publish_robot_description_semantic': True, 'allow_trajectory_execution': True,
        'capabilities': '', 'disable_capabilities': '',
        'publish_planning_scene': True, 'publish_geometry_updates': True, 'publish_state_updates': True,
        'publish_transforms_updates': True, 'monitor_dynamics': False}]
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=st,
             parameters=[desc], output='log'),
        Node(package='controller_manager', executable='ros2_control_node', namespace=st,
             parameters=[namespaced_params(controllers, st)],
             remappings=[(f'/{st}/controller_manager/robot_description', f'/{st}/robot_description')], output='log'),
        Node(package='controller_manager', executable='spawner', namespace=st,
             arguments=['joint_state_broadcaster', arm, '-c', f'/{st}/controller_manager'], output='log'),
        Node(package='moveit_ros_move_group', executable='move_group', namespace=st,
             parameters=move_group_params, output='log'),
    ]


def _launch(context):
    stations = [s.strip() for s in LaunchConfiguration('stations').perform(context).split(',') if s.strip()]
    nodes = [n for st in stations for n in station_nodes(st)]
    if LaunchConfiguration('jobs').perform(context) == 'true':
        nodes += [Node(package='motobat_coordination', executable='station_server.py', arguments=[st],
                       name=f'{st}_station_server', output='log') for st in stations]
    if LaunchConfiguration('rviz').perform(context) == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', output='log',
                          arguments=['-d', str(_share('motobat_bringup') / 'rviz/line_demo.rviz')]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stations', default_value=','.join(ALL), description='comma-separated subset of ' + ','.join(ALL)),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('jobs', default_value='false', description='also start the station job servers'),
        OpaqueFunction(function=_launch)])

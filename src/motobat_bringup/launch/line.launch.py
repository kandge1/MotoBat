"""The whole line in one ROS graph: seven arms, one TF tree, mock hardware. (refine pass, 29 Nov)

    ros2 launch motobat_bringup line.launch.py [stations:=s1,s1b,s3a,s3b,s3c,s4a,s4b,s5] [jobs:=false] [rviz:=false] [park:=s3a] [module:=data/stations/module_clean]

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
    s1b      (none)  the stack press and side-plate unit: only its job server (jobs:=true)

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

ALL = ('s1', 's1b', 's3a', 's3b', 's3c', 's4a', 's4b', 's5')
NO_ARM = ('s1b',)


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


NAMES = {'s1': 'S1 GP7', 's3a': 'S3a HC10DT', 's3b': 'S3b HC10DT', 's3c': 'S3c HC10DT', 's4a': 'S4a GP4',
         's4b': 'S4b GP25', 's5': 'S5 GP4'}


def rviz_config(stations):
    """line.rviz with one robot model and one planning scene per station started (an unstarted one
    would only show an error). Description names are absolute: the MoveIt display ignores its
    namespace field for them (2 Dec). Written to ~/.cache/motobat/line/line.rviz."""
    import yaml
    cfg = yaml.safe_load((_share('motobat_bringup') / 'rviz/line.rviz').read_text())
    keep = []
    for d in cfg['Visualization Manager']['Displays']:
        if d.get('Class') == 'motobat/station':        # the template entry, one per station
            for st in (s for s in stations if s not in NO_ARM):
                keep.append({'Class': 'rviz_default_plugins/RobotModel', 'Enabled': True, 'Name': NAMES[st],
                             'Alpha': 1, 'Collision Enabled': False, 'Visual Enabled': True,
                             'Description Source': 'Topic', 'Description File': '', 'TF Prefix': '',
                             'Update Interval': 0, 'Value': True,
                             'Description Topic': {'Depth': 5, 'Durability Policy': 'Transient Local',
                                                   'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable',
                                                   'Value': f'/{st}/robot_description'}})
                keep.append({'Class': 'moveit_rviz_plugin/PlanningScene', 'Enabled': True,
                             'Name': f'{NAMES[st]}: parts it placed (planning scene)', 'Value': True,
                             'Move Group Namespace': f'/{st}', 'Robot Description': f'/{st}/robot_description',
                             'Planning Scene Topic': f'/{st}/monitored_planning_scene',
                             'Scene Geometry': {'Scene Alpha': 0.45, 'Scene Color': '50; 230; 50',
                                                'Scene Display Time': 0.01, 'Show Scene Geometry': True},
                             'Scene Robot': {'Show Robot Collision': False, 'Show Robot Visual': False}})
        else:
            keep.append(d)
    cfg['Visualization Manager']['Displays'] = keep
    if len(stations) == 1:                              # one station: start the camera on it, not the whole line
        import re
        text = (_share('motobat_description') / 'urdf/line_layout.xacro').read_text()
        m = re.search(rf'name="{stations[0]}_datum_x"\s+value="([-\d.]+)"', text)
        if m:
            near = stations[0].startswith('s3')         # the laser line on the module is the thing to see there
            cfg['Visualization Manager']['Views']['Current'].update(
                {'Distance': 1.5 if near else 2.6, 'Focal Point': {'X': float(m.group(1)), 'Y': 0.0 if near else -0.2, 'Z': 1.05},
                 'Pitch': 0.55 if near else 0.45, 'Yaw': 1.25})
    out = Path.home() / '.cache/motobat/line/line.rviz'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(cfg, sort_keys=False))
    return str(out)


def _launch(context):
    stations = [s.strip() for s in LaunchConfiguration('stations').perform(context).split(',') if s.strip()]
    nodes = [n for st in stations if st not in NO_ARM for n in station_nodes(st)]
    module = LaunchConfiguration('module').perform(context)
    if LaunchConfiguration('jobs').perform(context) == 'true':
        nodes += [Node(package='motobat_coordination', executable='station_server.py',
                       # S4b aims its welds from S3b's report; started without S3b it uses the taught points
                       # the S3 arms' laser line is drawn on the module that RViz shows
                       arguments=[st] + (['--no-aim'] if st == 's4b' and 's3b' not in stations else [])
                       + (['--module', module] if module and st.startswith('s3') else []),
                       name=f'{st}_station_server', output='log') for st in stations]
    if LaunchConfiguration('rviz').perform(context) == 'true':
        # line.rviz: one robot model and one planning scene (the parts it places) per station, plus
        # line_scene.py's markers: the whole line's equipment and the pallets line_cycle moves.
        # (line_demo.rviz is the Gazebo demo's and shows nothing here: 2 Dec, every station's
        # description is on /<st>/robot_description, not /robot_description.)
        # The planning-scene boxes are drawn half see-through so the module meshes show inside them.
        park = LaunchConfiguration('park').perform(context)
        nodes.append(Node(package='motobat_bringup', executable='line_scene.py', output='log',
                          arguments=(['--stops', park] if park else []) + (['--module', module] if module else [])))
        nodes.append(Node(package='rviz2', executable='rviz2', output='log',
                          arguments=['-d', rviz_config(stations)]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stations', default_value=','.join(ALL), description='comma-separated subset of ' + ','.join(ALL)),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('jobs', default_value='false', description='also start the station job servers'),
        DeclareLaunchArgument('park', default_value='', description='with rviz: park a pallet and module at these stations\' stops (comma list)'),
        DeclareLaunchArgument('module', default_value='', description='with rviz: a defectgen --out folder with vis/ meshes '
                              '(tools/module_meshes.py) drawn on the pallets; empty = a plain box'),
        OpaqueFunction(function=_launch)])

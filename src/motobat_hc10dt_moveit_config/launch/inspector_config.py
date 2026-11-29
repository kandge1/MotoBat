"""The HC10DT MoveIt configuration for one inspection cell. (refine pass, 29 Nov)

    station  prefix  pose                          equipment in its model
    s3       s3_     S3a's (Phase 2's single one)  none: exactly what tasks 2.1-2.9 planned with
    s3a/b/c  s3a_..  that cell's pallet stop        its overhead frame and the conveyor

The package's config files name the s3_ joints and links. For s3a/b/c this writes prefixed copies
(SRDF, joint limits, MoveIt controllers, ros2_control controllers, initial positions) to a cache
folder and builds the MoveIt config from them, the way motobat_gp4_moveit_config keeps one package
for two stations. The SRDF's self-collision pairs come from collisions_updater on the robot alone
(scripts/regen_collision_matrix.sh) and carry over unchanged under a new prefix. The equipment adds
one rule: links bolted to world (the base, the frame, the conveyor) never move relative to each
other, so those pairs are disabled; every moving link stays checked against every fixture. And
MoveIt's execution-duration monitoring is off (the cells are speed-scaled by their SSM supervisor).
"""
import os
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

STATIONS = ('s3', 's3a', 's3b', 's3c')
PKG = 'motobat_hc10dt_moveit_config'
TEMPLATES = ('motobat_inspector.srdf', 'joint_limits.yaml', 'moveit_controllers.yaml',
             'ros2_controllers.yaml', 'initial_positions.yaml')


def _static_links(urdf_xml):
    """Links joined to `world` through fixed joints only."""
    root = ET.fromstring(urdf_xml)
    fixed = {}
    for j in root.findall('joint'):
        if j.get('type') == 'fixed':
            fixed.setdefault(j.find('parent').get('link'), []).append(j.find('child').get('link'))
    out, todo = [], ['world']
    while todo:
        p = todo.pop()
        for c in fixed.get(p, []):
            out.append(c)
            todo.append(c)
    geometric = {l.get('name') for l in root.findall('link') if l.find('collision') is not None}
    return sorted(l for l in out if l in geometric)


def files(station):
    """Paths of this station's config files: the package's own for s3, prefixed copies otherwise."""
    if station not in STATIONS:
        raise ValueError(f'station must be one of {STATIONS}, got {station!r}')
    share = Path(get_package_share_directory(PKG)) / 'config'
    if station == 's3':
        return {name: share / name for name in TEMPLATES}
    out = Path(os.environ.get('XDG_CACHE_HOME', Path.home() / '.cache')) / 'motobat' / PKG / station
    out.mkdir(parents=True, exist_ok=True)
    paths = {}
    for name in TEMPLATES:
        text = re.sub(r'\bs3_', f'{station}_', (share / name).read_text())
        paths[name] = out / name
        paths[name].write_text(text)
    # fixture pairs: from the expanded URDF of this station
    urdf = subprocess.run(['xacro', str(share / 'motobat_inspector.urdf.xacro'), f'station:={station}',
                           f'initial_positions_file:={paths["initial_positions.yaml"]}'],
                          check=True, capture_output=True, text=True).stdout
    static = _static_links(urdf)
    pairs = [f'  <disable_collisions link1="{a}" link2="{b}" reason="Adjacent"/>\n'
             for i, a in enumerate(static) for b in static[i + 1:]]
    srdf = paths['motobat_inspector.srdf'].read_text()
    srdf = srdf.replace('</robot>', '  <!-- Bolted to world, never move relative to each other (inspector_config.py). -->\n'
                        + ''.join(pairs) + '</robot>')
    paths['motobat_inspector.srdf'].write_text(srdf)
    # The line's cells run speed and separation monitoring: the safety unit scales the controller's
    # clock (joint_trajectory_controller ~/speed_scaling_input, motobat_safety ssm_supervisor.py), so a
    # trajectory may take any time up to forever. MoveIt's execution-duration monitor would abort it
    # (1.2 x the planned time + 0.5 s), so it is off here, as UR's MoveIt config does for its scaled JTC.
    mc = paths['moveit_controllers.yaml']
    mc.write_text(mc.read_text() + '\ntrajectory_execution:\n  execution_duration_monitoring: false\n')
    return paths


def config(station='s3'):
    if station == 's3':                         # exactly what the package loaded before (Phase 2)
        return MoveItConfigsBuilder('motobat_inspector', package_name=PKG).to_moveit_configs()
    p = files(station)
    return (MoveItConfigsBuilder('motobat_inspector', package_name=PKG)
            .robot_description(file_path='config/motobat_inspector.urdf.xacro',
                               mappings={'station': station,
                                         'initial_positions_file': str(p['initial_positions.yaml'])})
            .robot_description_semantic(file_path=str(p['motobat_inspector.srdf']))
            .joint_limits(file_path=str(p['joint_limits.yaml']))
            .trajectory_execution(file_path=str(p['moveit_controllers.yaml']))
            .to_moveit_configs())


def ros2_controllers(station='s3'):
    return str(files(station)['ros2_controllers.yaml'])

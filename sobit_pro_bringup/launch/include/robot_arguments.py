"""SOBIT PRO's own launch arguments (modules, sensors, options), shared by every *_minimal launcher.

The arguments common to all robots (robot_name, world_model, spawn pose, enable_viz, ...) come from
sobits_sim_worlds.sim_launch.common_arguments; sim is gz | isaac | real.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument

PACKAGE = 'sobit_pro_bringup'
ROBOT_NAME = 'sobit_pro'
ENABLE_TF_PREFIX = 'true'
ROBOT_COORDS_Z = '0.01'  # spawned just above the floor


def rviz_config(name):
    """enable_viz:=rviz falls back to these (sobits_viz has no sobit_pro config yet)."""
    return os.path.join(get_package_share_directory(PACKAGE), 'rviz', f'{name}.rviz')


def module_arguments(sim):
    args = [
        DeclareLaunchArgument('enable_mobile_base', default_value='true', description='Module: swerve base'),
        DeclareLaunchArgument('enable_arm', default_value='true', description='Module: arm'),
        DeclareLaunchArgument('enable_hand', default_value='true', description='Module: hand (+ hand camera)'),
        DeclareLaunchArgument('enable_head', default_value='true', description='Module: pan-tilt head (+ head camera)'),
        DeclareLaunchArgument('enable_head_cam_color', default_value='true',
                              description='Sensor: head camera color stream'),
        DeclareLaunchArgument('enable_head_cam_depth', default_value='true',
                              description='Sensor: head camera depth stream (+ points)'),
        DeclareLaunchArgument('enable_lidar', default_value='true', description='Sensor: lidar'),
    ]
    if sim in ('gz', 'real'):  # Isaac uses the camera of the robot USD
        args.append(DeclareLaunchArgument('head_cam_type', default_value='xtion',
                                          description='Head camera model: xtion | azure_kinect | femtobolt'))
    if sim == 'isaac':
        args += [DeclareLaunchArgument(f'enable_{cam}_cam_{stream}', default_value='true',
                                       description=f'Sensor: {cam} camera {stream} stream')
                 for cam in ('hand', 'plate') for stream in ('color', 'depth')]
    if sim == 'real':
        args.append(DeclareLaunchArgument('use_serial_urg', default_value='false',
                                          description='Real: URG lidar over serial (mobile base only)'))
    return args


def module_names(sim):
    return [a.name for a in module_arguments(sim)]

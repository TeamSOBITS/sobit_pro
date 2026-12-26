"""SOBIT PRO's own launch arguments (modules, sensors, options) and Isaac Sim hooks, for sim_minimal and real_minimal.

The arguments common to all robots (robot_name, world_model, spawn pose, enable_viz, ...) come from
sobits_sim_worlds.sim_launch.common_arguments; sim is gz | isaac | mujoco | real.
"""
from launch.actions import DeclareLaunchArgument

from sobits_sim_worlds import sim_launch as sl

ROBOT_NAME = 'sobit_pro'
ENABLE_TF_PREFIX = 'true'
ROBOT_COORDS_Z = '0.01'  # spawned just above the floor
EMPTY_WORLD = ('sobit_pro_description', 'worlds/empty_w_physics.sdf')  # its 4 ms physics step
HEAD_CAM_TYPES = ['xtion', 'femtobolt']  # robot.launch.py HEAD_CAM_TYPES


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
        args.append(DeclareLaunchArgument('head_cam_type', default_value='xtion', choices=HEAD_CAM_TYPES,
                                          description='Head camera model: ' + ' | '.join(HEAD_CAM_TYPES)))
    args += [DeclareLaunchArgument(f'enable_{cam}_cam_{stream}', default_value='true',
                                   description=f'Sensor: {cam} camera {stream} stream')
             for cam in ('hand', 'plate') for stream in ('color', 'depth')]
    if sim == 'mujoco':
        args.append(DeclareLaunchArgument(
            'mujoco_plugins_config', default_value='',
            description="mujoco_ros2_control plugins YAML ('' = sobit_pro_bringup/config/mujoco_plugins.yaml)"))
    if sim == 'real':
        args += [
            DeclareLaunchArgument('use_serial_urg', default_value='false',
                                  description='Real: URG lidar over serial (mobile base only)'),
            DeclareLaunchArgument('head_cam_config_file', default_value='',
                                  description='Real: head camera driver parameters YAML '
                                              "('' = sobit_pro_bringup/config/head_camera_<head_cam_type>.yaml)"),
        ]
    return args


# ---------------------------------------------------------------- Isaac Sim (sobits_sim_worlds.sim_launch)

def isaac_graphs_off(context):
    """Sensor graphs of the robot USD for the disabled enable_* flags (names follow the descriptor sensors)."""
    graphs = []
    for cam in ('head', 'hand', 'plate'):
        graphs += sl.camera_graphs(context, f'{cam}_camera', f'enable_{cam}_cam_color', f'enable_{cam}_cam_depth')
    if not sl.is_true(sl.arg(context, 'enable_lidar')):
        graphs.append('ROS2_Lidar_lidar')
    return graphs

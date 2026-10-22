import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name',                 default_value='sobit_pro'),
        DeclareLaunchArgument('robot_id',                   default_value='0'),
        DeclareLaunchArgument('head_camera_name',           default_value='xtion',
                              description='xtion | azure_kinect | femtobolt'),
        DeclareLaunchArgument('world_model',                default_value='rcjo2025_arena',
                              description='empty | wrs | small_house | rcjo2025_arena'),
        DeclareLaunchArgument('robot_coords_x',             default_value='-5.5'),
        DeclareLaunchArgument('robot_coords_y',             default_value='1.5'),
        DeclareLaunchArgument('robot_coords_z',             default_value='0.01'),
        DeclareLaunchArgument('robot_coords_Y',             default_value='0.0'),
        DeclareLaunchArgument('headless',                   default_value='false',
                              description='Run Gazebo in headless mode (--headless-rendering)'),
        DeclareLaunchArgument('enable_rviz',                default_value='true'),
        DeclareLaunchArgument('enable_mb',                  default_value='true'),
        DeclareLaunchArgument('enable_arm',                 default_value='true'),
        DeclareLaunchArgument('enable_hand',                default_value='true'),
        DeclareLaunchArgument('enable_head',                default_value='true'),
        DeclareLaunchArgument('enable_gz_lidar',            default_value='true'),
        DeclareLaunchArgument('enable_gz_head_cam_color',   default_value='true'),
        DeclareLaunchArgument('enable_gz_head_cam_depth',   default_value='true'),
        DeclareLaunchArgument('enable_tf_prefix',           default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])


def _bool(lc, context):
    """Normalize CLI true/True/1 -> 'True', else 'False' for xacro + robot.launch.py."""
    return 'True' if lc.perform(context).lower() in ('true', '1', 'yes') else 'False'


def launch_setup(context, *args, **kwargs):
    robot_name  = LaunchConfiguration('robot_name').perform(context)
    robot_id    = int(LaunchConfiguration('robot_id').perform(context))
    world_model = LaunchConfiguration('world_model').perform(context)
    headless    = _bool(LaunchConfiguration('headless'), context) == 'True'

    if world_model == 'wrs':
        world_file = os.path.join(get_package_share_directory('tmc_wrs_gz_worlds'),
                                  'worlds', 'wrs2020.world.xacro')
    elif world_model == 'small_house':
        world_file = os.path.join(get_package_share_directory('aws_small_house_world'),
                                  'worlds', 'small_house.world')
    elif world_model in ('rcjo2025', 'rcjo2025_arena'):
        world_file = os.path.join(get_package_share_directory('sobits_gazebo_worlds'),
                                  'worlds', 'rcjo2025_arena.world.xacro')
    else:  # 'empty' and anything unknown
        world_file = os.path.join(get_package_share_directory('sobit_pro_description'),
                                  'worlds', 'empty_w_physics.sdf')

    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            "/clock" + "@rosgraph_msgs/msg/Clock" + "[gz.msgs.Clock",
            "/tf"    + "@tf2_msgs/msg/TFMessage"  + "[gz.msgs.Pose_V",
        ],
        output='screen'
    )

    headless_flag = ' --headless-rendering -s' if headless else ''
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ]),
        launch_arguments={'gz_args': f'{headless_flag} -r -v 4 {world_file}'}.items(),
    )

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('sobit_pro_bringup'), 'launch', 'robot.launch.py'])
        ]),
        launch_arguments={
            'robot_name'              : robot_name if robot_id == 0 else f'{robot_name}_{robot_id}',
            'simulator'               : 'gz',
            'head_camera_name'        : LaunchConfiguration('head_camera_name').perform(context),
            'enable_mb'               : _bool(LaunchConfiguration('enable_mb'), context),
            'enable_arm'              : _bool(LaunchConfiguration('enable_arm'), context),
            'enable_hand'             : _bool(LaunchConfiguration('enable_hand'), context),
            'enable_head'             : _bool(LaunchConfiguration('enable_head'), context),
            'robot_coords_x'          : LaunchConfiguration('robot_coords_x').perform(context),
            'robot_coords_y'          : LaunchConfiguration('robot_coords_y').perform(context),
            'robot_coords_z'          : LaunchConfiguration('robot_coords_z').perform(context),
            'robot_coords_Y'          : LaunchConfiguration('robot_coords_Y').perform(context),
            'enable_gz_lidar'         : _bool(LaunchConfiguration('enable_gz_lidar'), context),
            'enable_gz_head_cam_color': _bool(LaunchConfiguration('enable_gz_head_cam_color'), context),
            'enable_gz_head_cam_depth': _bool(LaunchConfiguration('enable_gz_head_cam_depth'), context),
            'enable_tf_prefix'        : _bool(LaunchConfiguration('enable_tf_prefix'), context),
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', PathJoinSubstitution([FindPackageShare('sobit_pro_bringup'), 'rviz', 'gazebo.rviz'])],
        condition=IfCondition(LaunchConfiguration('enable_rviz')),
    )

    return [gz_sim, gz_bridge_node, robot, rviz_node]

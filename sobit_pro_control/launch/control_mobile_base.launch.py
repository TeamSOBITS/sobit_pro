from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    arg_robot_name = DeclareLaunchArgument('robot_name', default_value='sobit_pro')
    arg_use_sim_time  = DeclareLaunchArgument('use_sim_time', default_value='false')

    return LaunchDescription([
        arg_robot_name,
        arg_use_sim_time,
        OpaqueFunction(function = launch_gz),
    ])


def launch_gz(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    if 'enable_gz' in context.launch_configurations:
        print("enable_gz was removed: use use_sim_time:=true|false.")
        exit(1)
    use_sim_time  = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    
    move_base_node = Node(
        package="sobit_pro_control",
        executable="sobit_pro_control_node",
        name="sobit_pro_control",
        namespace=robot_name,
        parameters=[
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    return LaunchDescription([
        move_base_node,
    ])

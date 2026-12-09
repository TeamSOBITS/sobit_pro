import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    arg_robot_name = DeclareLaunchArgument('robot_name', default_value='sobit_pro')
    arg_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')

    arg_dual_servo_twins = DeclareLaunchArgument(
        'dual_servo_twins', default_value='True',
        description='Real robot / unmerged gz model: arm trajectories also drive the twin shoulder/elbow servos')

    return LaunchDescription([
        arg_robot_name,
        arg_use_sim_time,
        arg_dual_servo_twins,
        OpaqueFunction(function = launch_gz),
    ])


def launch_gz(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    if 'enable_gz' in context.launch_configurations:
        print("enable_gz was removed: use use_sim_time:=true|false.")
        exit(1)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    dual_servo_twins = LaunchConfiguration('dual_servo_twins').perform(context).lower() in ('true', '1', 'yes')

    pose_config = os.path.join(
        get_package_share_directory("sobit_pro_library"),
        "config",
        "pose_list.yaml",
    )

    joint_action_server_node = Node(
        package="sobit_pro_library",
        executable="joint_action_server",
        name="joint_action_server",
        namespace=robot_name,
        parameters=[pose_config,
            {"use_sim_time": use_sim_time},
            {"dual_servo_twins": dual_servo_twins},
        ],
        output="screen",
    )

    wheel_action_server_node = Node(
        package="sobit_pro_library",
        executable="wheel_action_server",
        name="wheel_action_server",
        namespace=robot_name,
        parameters=[
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )


    return [
        joint_action_server_node,
        wheel_action_server_node,
    ]
"""SOBIT PRO in Isaac Sim (running on the host with simulation_interfaces): load the world, spawn the robot
USD, play, then robot.launch.py."""
import os

from launch import LaunchDescription
from launch.actions import OpaqueFunction

from sobits_sim_worlds import sim_launch as sl

robot = sl.sibling(__file__, 'robot_arguments.py')


def generate_launch_description():
    return LaunchDescription([
        *sl.common_arguments('isaac', robot.ROBOT_NAME, robot.ENABLE_TF_PREFIX, robot.ROBOT_COORDS_Z),
        *robot.module_arguments('isaac'),
        OpaqueFunction(function=launch_setup),
    ])


def _graphs_off(context):
    """Sensor graphs of the robot USD for the disabled enable_* flags (names follow the descriptor sensors)."""
    graphs = []
    for cam in ('head', 'hand', 'plate'):
        graphs += sl.camera_graphs(context, f'{cam}_camera', f'enable_{cam}_cam_color', f'enable_{cam}_cam_depth')
    if not sl.is_true(sl.arg(context, 'enable_lidar')):
        graphs.append('ROS2_Lidar_lidar')
    return graphs


def launch_setup(context, *args, **kwargs):
    root = sl.asset_root(context, 'usd')
    name = sl.arg(context, 'robot_name')
    robot_usd = sl.arg(context, 'robot_usd') or os.path.join(root, 'usd', 'robots', name, f'{name}.usd')
    ros_side = [sl.robot_launch(context, robot.PACKAGE, 'isaac', robot.module_names('isaac')),
                *sl.viewer(context, robot.ROBOT_NAME, use_sim_time=True, rviz_config=robot.rviz_config('gazebo'))]
    return sl.isaac_actions(context, sl.world_asset(context, root, 'usd'), robot_usd, _graphs_off(context), ros_side)

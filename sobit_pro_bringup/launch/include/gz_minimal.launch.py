"""SOBIT PRO in Gazebo: the world through sobits_sim_worlds world.launch.py, then robot.launch.py."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction

from sobits_sim_worlds import sim_launch as sl

robot = sl.sibling(__file__, 'robot_arguments.py')


def generate_launch_description():
    return LaunchDescription([
        *sl.common_arguments('gz', robot.ROBOT_NAME, robot.ENABLE_TF_PREFIX, robot.ROBOT_COORDS_Z),
        *robot.module_arguments('gz'),
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context, *args, **kwargs):
    # world_model:=empty is SOBIT PRO's own empty world (its physics settings)
    empty = os.path.join(get_package_share_directory('sobit_pro_description'), 'worlds', 'empty_w_physics.sdf')
    return [
        sl.gz_world(context, empty_world=empty),
        sl.gz_clock_tf_bridge(),
        sl.robot_launch(context, robot.PACKAGE, 'gz', robot.module_names('gz')),
        *sl.viewer(context, robot.ROBOT_NAME, use_sim_time=True, rviz_config=robot.rviz_config('gazebo')),
    ]

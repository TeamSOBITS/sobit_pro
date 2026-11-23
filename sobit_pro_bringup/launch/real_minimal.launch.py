"""SOBIT PRO on the real robot: robot.launch.py with the hardware drivers."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction

from sobits_sim_worlds import sim_launch as sl

robot = sl.sibling(__file__, 'include/robot_arguments.py')


def generate_launch_description():
    return LaunchDescription([
        *sl.common_arguments('real', robot.ROBOT_NAME, robot.ENABLE_TF_PREFIX),
        *robot.module_arguments('real'),
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context, *args, **kwargs):
    return [
        sl.robot_launch(context, robot.PACKAGE, 'none', robot.module_names('real')),
        *sl.viewer(context, robot.ROBOT_NAME, use_sim_time=False, rviz_config=robot.rviz_config('real')),
    ]

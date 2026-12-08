"""SOBIT PRO in MuJoCo: world + robot MJCF merged into one scene, run by robot.launch.py's ros2_control
(sobits_sim_worlds.sim_launch.mujoco_minimal)."""
from sobits_sim_worlds import sim_launch as sl


def generate_launch_description():
    return sl.mujoco_minimal(sl.sibling(__file__, 'robot_arguments.py'))

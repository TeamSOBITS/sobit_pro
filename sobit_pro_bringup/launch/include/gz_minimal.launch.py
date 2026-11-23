"""SOBIT PRO in Gazebo: the world through sobits_sim_worlds world.launch.py, then robot.launch.py
(sobits_sim_worlds.sim_launch.gz_minimal)."""
from sobits_sim_worlds import sim_launch as sl


def generate_launch_description():
    return sl.gz_minimal(sl.sibling(__file__, 'robot_arguments.py'))

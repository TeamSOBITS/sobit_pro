"""SOBIT PRO on the real robot: robot.launch.py with the hardware drivers (sobits_sim_worlds.sim_launch)."""
from sobits_sim_worlds import sim_launch as sl


def generate_launch_description():
    return sl.real_minimal(sl.sibling(__file__, 'include/robot_arguments.py'))

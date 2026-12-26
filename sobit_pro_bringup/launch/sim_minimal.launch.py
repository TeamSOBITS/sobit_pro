"""SOBIT PRO in any simulator: simulator:=gz | isaac | mujoco starts it with the robot (--show-args lists the
arguments). Built by sobits_sim_worlds.sim_launch from include/robot_arguments.py."""
from sobits_sim_worlds import sim_launch as sl


def generate_launch_description():
    return sl.sim_minimal(sl.sibling(__file__, 'include/robot_arguments.py'))

"""SOBIT PRO in any simulator: simulator:=<sim> runs launch/include/<sim>_minimal.launch.py with the arguments it
declares (--show-args lists them all). Built by sobits_sim_worlds.sim_launch from include/robot_arguments.py."""
from sobits_sim_worlds import sim_launch as sl


def generate_launch_description():
    return sl.sim_minimal(sl.sibling(__file__, 'include/robot_arguments.py'))

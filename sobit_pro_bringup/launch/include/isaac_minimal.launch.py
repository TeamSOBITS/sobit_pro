"""SOBIT PRO in Isaac Sim (running on the host with simulation_interfaces): load the world, spawn the robot
USD, play, then robot.launch.py (sobits_sim_worlds.sim_launch.isaac_minimal)."""
from sobits_sim_worlds import sim_launch as sl


def _graphs_off(context):
    """Sensor graphs of the robot USD for the disabled enable_* flags (names follow the descriptor sensors)."""
    graphs = []
    for cam in ('head', 'hand', 'plate'):
        graphs += sl.camera_graphs(context, f'{cam}_camera', f'enable_{cam}_cam_color', f'enable_{cam}_cam_depth')
    if not sl.is_true(sl.arg(context, 'enable_lidar')):
        graphs.append('ROS2_Lidar_lidar')
    return graphs


def generate_launch_description():
    return sl.isaac_minimal(sl.sibling(__file__, 'robot_arguments.py'), _graphs_off)

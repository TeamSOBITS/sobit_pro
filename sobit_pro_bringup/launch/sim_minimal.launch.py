import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SIMULATORS = ('gz', 'isaac')

# Union of the <sim>_minimal arguments, forwarded only to the launchers that declare them. An empty value is
# replaced by that launcher's own default (world_model: gz and isaac use rcjo2025_arena)
ARGUMENTS = [
    ('robot_name',                'sobit_pro', 'Robot model (and namespace when robot_id is 0)'),
    ('robot_id',                  '0',         'Non-zero appends _<id> to the namespace (multi-robot)'),
    ('world_model',               '',          'World. gz: empty | wrs | small_house | rcjo2025_arena; isaac: '
                                               'rcjo2025_arena, rcjo2026_arena, rcw2026_arena, empty, ... '
                                               'Empty = the launcher default'),
    ('world_closed',              'false',     'isaac: closed variant of the arena (walls + ceiling + lights)'),
    ('robot_coords_x',            '-5.5',      'Spawn x [m]'),
    ('robot_coords_y',            '1.5',       'Spawn y [m]'),
    ('robot_coords_z',            '0.01',      'Spawn z [m]'),
    ('robot_coords_Y',            '0.0',       'Spawn yaw [rad]'),
    ('headless',                  'false',     'gz: no GUI (headless rendering)'),
    ('asset_root',                '',          'isaac: dir holding usd/. Empty = $SOBITS_SIM_ASSET_ROOT or sobits_gazebo_worlds export/'),
    ('robot_usd',                 '',          'isaac: robot USD. Empty = <asset_root>/usd/robots/<robot_name>/<robot_name>.usd'),
    ('spawn_only',                'false',     'isaac: skip load-world (world already open in the Isaac GUI)'),
    ('wait_timeout',              '120',       'isaac: seconds to wait for the simulation_interfaces services'),
    ('head_camera_name',          'xtion',     'gz: xtion | azure_kinect | femtobolt'),
    ('enable_rviz',               'true',      'gz: start RViz'),
    ('enable_mb',                 'true',      'Module: swerve base'),
    ('enable_arm',                'true',      'Module: arm'),
    ('enable_hand',               'true',      'Module: hand (+ hand camera)'),
    ('enable_head',               'true',      'Module: pan-tilt head (+ head camera)'),
    ('enable_gz_head_cam_color',  'true',      'Sensor: head camera color stream'),
    ('enable_gz_head_cam_depth',  'true',      'Sensor: head camera depth stream (+ points)'),
    ('enable_gz_hand_cam_color',  'true',      'isaac: hand camera color stream'),
    ('enable_gz_hand_cam_depth',  'true',      'isaac: hand camera depth stream (+ points)'),
    ('enable_gz_plate_cam_color', 'true',      'isaac: top-plate camera color stream'),
    ('enable_gz_plate_cam_depth', 'true',      'isaac: top-plate camera depth stream (+ points)'),
    ('enable_gz_lidar',           'true',      'Sensor: lidar'),
    ('enable_tf_prefix',          'true',      'Prefix TF frames with <robot_name>/'),
]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulator', default_value='gz', choices=list(SIMULATORS),
                              description='Simulator to run: gz | isaac'),
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, default, description in ARGUMENTS],
        OpaqueFunction(function=launch_setup),
    ])


def _declared(path, context):
    """{name: default} of the arguments the launch file declares, read from its generate_launch_description()."""
    spec = importlib.util.spec_from_file_location(os.path.basename(path).split('.')[0], path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return {arg.name: ''.join(sub.perform(context) for sub in arg.default_value or [])
            for arg in module.generate_launch_description().get_launch_arguments()}


def launch_setup(context, *args, **kwargs):
    simulator = LaunchConfiguration('simulator').perform(context).strip().lower()
    path = os.path.join(get_package_share_directory('sobit_pro_bringup'),
                        'launch', 'include', f'{simulator}_minimal.launch.py')
    declared = _declared(path, context)
    # The parent context already holds every facade value, so an empty one must be forwarded as the backend default
    forwarded = [(name, LaunchConfiguration(name).perform(context) or declared[name])
                 for name, _, _ in ARGUMENTS if name in declared]
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=forwarded)]

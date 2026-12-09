import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessExit, OnProcessStart

import xacro
import yaml



def _bool(val):
    """Normalize CLI true/True/1 → True, false/False/0 → False."""
    return val.lower() in ('true', '1', 'yes')

def sim_depth_float_topic(raw_topic):
    """Where a simulator publishes its 32FC1 depth (metres): depth/image_raw -> depth/image_float. sobits_sim_worlds'
    sim_depth_to_mm republishes it as 16UC1 millimetres on the descriptor's raw topic, the encoding of the real drivers
    (and the descriptor's)."""
    return raw_topic.replace('_raw', '_float')


def _descriptor_depth_ranges(robot_id):
    """{camera: (min_m, max_m)} of the robot descriptor's depth streams with a range_m"""
    from sobits_robot_descriptor import load
    return {cam.name: tuple(cam.depth.range_m) for cam in load(robot_id).cameras
            if cam.depth and cam.depth.range_m}


def _mujoco_plugin_params(path, robot_name, cameras_on, enable_lidar, frame_prefix):
    """mujoco_plugins.yaml with the enable_* flags applied: the CameraPlugin renders every MJCF
    camera, so disabled ones are only polled; the lidar plugin is dropped without the lidar."""
    with open(path) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    plugins = params['mujoco_plugins']
    for cam, on in cameras_on.items():
        plugins['cameras'][cam]['policy'] = 'streaming' if on else 'polled'
    if not enable_lidar:
        del plugins['lidars']
    for label in plugins.values():
        for sensor in label.values():
            if isinstance(sensor, dict):
                sensor['frame_name'] = frame_prefix + sensor['frame_name']
                # The plugin renders 32FC1 depth: to the float topic, converted to the descriptor's raw topic
                if 'depth_topic' in sensor:
                    sensor['depth_topic'] = sim_depth_float_topic(sensor['depth_topic'])
                # Relative topics would land under /<robot_name>/<label>/
                for key in [k for k in sensor if k.endswith('topic')]:
                    sensor[key] = f'/{robot_name}/{sensor[key]}'
    return params


# Head camera models (one sobit_pro_description/urdf/sensor/camera_head_<type>.urdf.xacro each) and the URDF
# colour optical frame their colour and registered depth images carry
HEAD_CAM_COLOR_FRAMES = {
    'xtion': 'head_camera_rgb_optical_frame',
    'femtobolt': 'head_camera_color_optical_frame',
}
HEAD_CAM_TYPES = tuple(HEAD_CAM_COLOR_FRAMES)
# Depth range of the head cameras the descriptor does not describe (its head_camera is the Xtion's): as the gz sensor
# (gazebo.urdf.xacro), for sim_depth_to_mm
HEAD_CAM_DEPTH_RANGES = {
    'femtobolt': (0.5, 3.86),
}


def generate_launch_description():
    arg_robot_name = DeclareLaunchArgument('robot_name', default_value='sobit_pro')
    arg_head_camera = DeclareLaunchArgument(
        'head_cam_type', default_value='xtion',
        description='Head RGB-D camera model: ' + ' | '.join(HEAD_CAM_TYPES) +
                    '. Selects the URDF camera, the Gazebo sensor and the real driver.')

    arg_head_cam_config_file = DeclareLaunchArgument(
        'head_cam_config_file', default_value='',
        description='Real head camera driver parameters YAML. Empty = config/head_camera_<head_cam_type>.yaml')

    arg_robot_coords_x = DeclareLaunchArgument('robot_coords_x', default_value='0')
    arg_robot_coords_y = DeclareLaunchArgument('robot_coords_y', default_value='0')
    arg_robot_coords_z = DeclareLaunchArgument('robot_coords_z', default_value='0')
    arg_robot_coords_Y = DeclareLaunchArgument('robot_coords_Y', default_value='0')

    arg_simulator = DeclareLaunchArgument(
        'simulator', default_value='none',
        description="none (real hardware) | gz | isaac (started externally) | mujoco")
    arg_mujoco_model = DeclareLaunchArgument(
        'mujoco_model', default_value='',
        description='simulator:=mujoco only: absolute path of the MJCF scene (world + robot)')
    arg_mujoco_headless = DeclareLaunchArgument(
        'mujoco_headless', default_value='false',
        description='simulator:=mujoco only: run without the Simulate window')
    arg_mujoco_plugins_config = DeclareLaunchArgument(
        'mujoco_plugins_config', default_value='',
        description="simulator:=mujoco only: plugins YAML ('' = this package's config/mujoco_plugins.yaml)")
    arg_enable_tf_prefix = DeclareLaunchArgument('enable_tf_prefix', default_value='True')

    arg_enable_mobile_base = DeclareLaunchArgument('enable_mobile_base', default_value='True')
    arg_enable_arm = DeclareLaunchArgument('enable_arm', default_value='True')
    arg_enable_hand = DeclareLaunchArgument('enable_hand', default_value='True')
    arg_enable_head = DeclareLaunchArgument('enable_head', default_value='True')

    arg_enable_lidar = DeclareLaunchArgument('enable_lidar', default_value='True')
    arg_enable_head_cam_color = DeclareLaunchArgument('enable_head_cam_color', default_value='True')
    arg_enable_head_cam_depth = DeclareLaunchArgument('enable_head_cam_depth', default_value='True')

    # Hand (D405) / top-plate (D415) cameras
    arg_enable_hand_cam_color = DeclareLaunchArgument('enable_hand_cam_color', default_value='True')
    arg_enable_hand_cam_depth = DeclareLaunchArgument('enable_hand_cam_depth', default_value='True')
    arg_enable_plate_cam_color = DeclareLaunchArgument('enable_plate_cam_color', default_value='True')
    arg_enable_plate_cam_depth = DeclareLaunchArgument('enable_plate_cam_depth', default_value='True')

    arg_use_serial_urg = DeclareLaunchArgument('use_serial_urg', default_value='False')

    return LaunchDescription([
        arg_robot_name,
        arg_head_camera,
        arg_head_cam_config_file,
        arg_robot_coords_x,
        arg_robot_coords_y,
        arg_robot_coords_z,
        arg_robot_coords_Y,
        arg_simulator,
        arg_mujoco_model,
        arg_mujoco_headless,
        arg_mujoco_plugins_config,
        arg_enable_tf_prefix,
        arg_enable_mobile_base,
        arg_enable_arm,
        arg_enable_hand,
        arg_enable_head,
        arg_enable_lidar,
        arg_enable_head_cam_color,
        arg_enable_head_cam_depth,
        arg_enable_hand_cam_color,
        arg_enable_hand_cam_depth,
        arg_enable_plate_cam_color,
        arg_enable_plate_cam_depth,
        arg_use_serial_urg,
        OpaqueFunction(function = launch_gz),
    ])


def launch_gz(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    head_cam_type = LaunchConfiguration('head_cam_type').perform(context).strip().lower()
    head_cam_config_file = LaunchConfiguration('head_cam_config_file').perform(context)

    robot_coords_x = LaunchConfiguration('robot_coords_x').perform(context)
    robot_coords_y = LaunchConfiguration('robot_coords_y').perform(context)
    robot_coords_z = LaunchConfiguration('robot_coords_z').perform(context)
    robot_coords_Y = LaunchConfiguration('robot_coords_Y').perform(context)

    simulator = LaunchConfiguration('simulator').perform(context).strip().lower()
    enable_tf_prefix = _bool(LaunchConfiguration('enable_tf_prefix').perform(context))

    enable_mobile_base = _bool(LaunchConfiguration('enable_mobile_base').perform(context))
    enable_arm = _bool(LaunchConfiguration('enable_arm').perform(context))
    enable_hand = _bool(LaunchConfiguration('enable_hand').perform(context))
    enable_head = _bool(LaunchConfiguration('enable_head').perform(context))

    enable_lidar = _bool(LaunchConfiguration('enable_lidar').perform(context))
    enable_head_cam_color = _bool(LaunchConfiguration('enable_head_cam_color').perform(context))
    enable_head_cam_depth = _bool(LaunchConfiguration('enable_head_cam_depth').perform(context))
    enable_hand_cam_color = _bool(LaunchConfiguration('enable_hand_cam_color').perform(context))
    enable_hand_cam_depth = _bool(LaunchConfiguration('enable_hand_cam_depth').perform(context))
    enable_plate_cam_color = _bool(LaunchConfiguration('enable_plate_cam_color').perform(context))
    enable_plate_cam_depth = _bool(LaunchConfiguration('enable_plate_cam_depth').perform(context))
    mujoco_model = LaunchConfiguration('mujoco_model').perform(context)
    mujoco_headless = _bool(LaunchConfiguration('mujoco_headless').perform(context))

    use_serial_urg = _bool(LaunchConfiguration('use_serial_urg').perform(context))

    # enable_gz was a second way to pick Gazebo or real hardware; an unknown launch argument is silently ignored,
    # so fail instead of starting something the caller did not ask for
    if 'enable_gz' in context.launch_configurations:
        print("enable_gz was removed: use simulator:=none (real hardware), gz, isaac or mujoco.")
        exit(1)
    if simulator not in ('none', 'gz', 'isaac', 'mujoco'):
        print(f"Unknown simulator '{simulator}'. Use 'none', 'gz', 'isaac' or 'mujoco'.")
        exit(1)
    if head_cam_type not in HEAD_CAM_TYPES:
        print(f"Unknown head_cam_type '{head_cam_type}'. Use one of: {', '.join(HEAD_CAM_TYPES)}.")
        exit(1)
    if simulator == 'mujoco' and not os.path.isfile(mujoco_model):
        print(f"simulator:=mujoco needs mujoco_model:=<scene.xml>; '{mujoco_model}' does not exist.")
        exit(1)
    enable_gz = simulator == 'gz'
    is_sim = simulator in ('gz', 'isaac', 'mujoco')
    isaac = simulator == 'isaac'
    mujoco = simulator == 'mujoco'
    # The Isaac USD and the MuJoCo MJCF are exported from the merged model (no twin servo joints)
    merged = isaac or mujoco
    tf_prefix = robot_name + '/' if enable_tf_prefix else ''
    # Isaac's controller_manager lives in the robot USD and only appears once the sim plays
    spawner_timeout = ['--controller-manager-timeout', '120', '--switch-timeout', '30'] if isaac else []

    robot_description = os.path.join(get_package_share_directory(
        'sobit_pro_description'), 
        'robots',
        'sobit_pro_robot.urdf.xacro'
    )
    xacro_mappings = {
            'enable_mobile_base'   : 'True' if enable_mobile_base else 'False',
            'enable_arm'  : 'True' if enable_arm else 'False',
            'enable_hand' : 'True' if enable_hand else 'False',
            'enable_head' : 'True' if enable_head else 'False',
            # gz_ros2_control in Gazebo only, as on SOBIT HOME and SOBIT LIGHT (Isaac's controller_manager lives in the
            # robot USD; MuJoCo's ros2_control runs on MujocoSystemInterface, enable_mujoco)
            'enable_gz'   : 'True' if enable_gz else 'False',
            'enable_mujoco': 'True' if mujoco else 'False',
            'mujoco_model': mujoco_model,
            'mujoco_headless': 'true' if mujoco_headless else 'false',
            # The Isaac USD / MuJoCo MJCF are exported from the merged model (no twin servo joints), so the TF
            # tree must match
            'merge_dual_servos': 'True' if merged else 'False',
            'robot_name'  : robot_name,
            'head_cam_type': head_cam_type,
            'enable_lidar': 'True' if enable_lidar else 'False',
            'enable_head_cam_color': 'True' if enable_head_cam_color else 'False',
            'enable_head_cam_depth': 'True' if enable_head_cam_depth else 'False',
            'enable_hand_cam_color': 'True' if enable_hand_cam_color else 'False',
            'enable_hand_cam_depth': 'True' if enable_hand_cam_depth else 'False',
            'enable_plate_cam_color': 'True' if enable_plate_cam_color else 'False',
            'enable_plate_cam_depth': 'True' if enable_plate_cam_depth else 'False',
        }
    robot_description_config = xacro.process_file(robot_description, mappings=xacro_mappings)

    # Simulators keep every module: robot_description gets the disabled ones frozen at their home pose (full
    # TF, so their sensors keep their frames) and only the enabled modules' ros2_control joints; Gazebo spawns
    # the full model with the disabled joints held. Sensors follow their own flags.
    robot_description_xml = robot_description_config.toxml()
    gz_spawn_file = None
    if is_sim:
        from sobits_sim_worlds import sim_launch
        full = xacro.process_file(robot_description, mappings=dict(
            xacro_mappings, **{m: 'True' for m in ('enable_mobile_base', 'enable_arm', 'enable_hand', 'enable_head')}
        )).toxml()
        if simulator == 'gz':
            gz_spawn_file = sim_launch.gz_full_model(full, robot_description_xml)
        robot_description_xml = sim_launch.frozen_description(full, robot_description_xml)


    if not use_serial_urg:
        urg_config = os.path.join(get_package_share_directory("sobit_pro_bringup"), "config", "ethernet_urg_node_params.yaml")
    else:
        urg_config = os.path.join(get_package_share_directory("sobit_pro_bringup"), "config", "serial_urg_node_params.yaml")


    if simulator == 'none':
        controller_config = os.path.join(get_package_share_directory(
            'sobit_pro_control'),
            'config',
            'controllers.yaml'
        )
        ros2_control_node = Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace=robot_name,
            parameters=[
                {"robot_description": robot_description_xml}, controller_config],
            output="screen",
        )
        urg_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('urg_node'),
                    'launch',
                    'urg.launch.py'
                ])
            ]),
            launch_arguments={
                "config_file" : urg_config,
                "use_namespace" : "true",
                "namespace" : robot_name,
            }.items()
        )

        if not head_cam_config_file:
            head_cam_config_file = os.path.join(get_package_share_directory('sobit_pro_bringup'), 'config',
                                                f'head_camera_{head_cam_type}.yaml')
        if head_cam_type == 'xtion':
            camera_node = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([os.path.join(
                        get_package_share_directory('sobit_pro_bringup'),
                        'launch',
                        'xtion.launch.py')
                    ])
                ]),
                launch_arguments={
                    'tf_prefix': robot_name,
                    'namespace': 'head_camera',
                    'config_file': head_cam_config_file,
                    'publish_tf': 'false',  # the URDF has the camera frames
                }.items()
            )
        elif head_cam_type == 'femtobolt':
            # Orbbec Femto Bolt. A plain Node instead of femto_bolt.launch.py (no config file, own namespace), on the
            # descriptor's topics: color/, depth/ (registered to colour), depth/points; frame ids from the URDF.
            camera_node = Node(
                package='orbbec_camera',
                executable='orbbec_camera_node',
                name='head_camera',
                namespace=f'{robot_name}/head_camera',
                parameters=[
                    head_cam_config_file,
                    {
                        'camera_name': 'head_camera',
                        **{f'{stream}_optical_frame_id': f'{tf_prefix}head_camera_{stream}_optical_frame'
                           for stream in ('color', 'depth', 'ir')},
                        'enable_color': enable_head_cam_color,
                        'enable_depth': enable_head_cam_depth,
                        'enable_point_cloud': enable_head_cam_depth,
                    },
                ],
                output='screen',
            )
        # Every head camera driver publishes on the descriptor's topics, depth already registered to colour
        aligned_depth_sources = ('depth/image_raw', 'color/camera_info')
        # The driver registers depth onto the colour image itself (depth_registration): name it as the RealSense
        # driver names aligned depth, for consumers that look depth up at a colour pixel.
        head_cam_aligned_depth_relays = [Node(
            package='topic_tools',
            executable='relay',
            name=f'head_camera_aligned_depth_{what}_relay',
            namespace=robot_name,
            parameters=[{
                'input_topic':  f'/{robot_name}/head_camera/{src}',
                'output_topic': f'/{robot_name}/head_camera/aligned_depth_to_color/{dst}',
            }],
            output='log',
        ) for what, src, dst in zip(('image', 'info'), aligned_depth_sources, ('image_raw', 'camera_info'))]

    # Real hand (D405) and top-plate (D415) RealSense cameras on the descriptor's topics (/<robot_name>/<cam>/...: the
    # node name) and URDF frames (<tf_prefix><camera_name>_<stream>_optical_frame, publish_tf off)
    realsense_nodes = []
    if simulator == 'none':
        for cam, frame_name, color_on, depth_on in (
            ('hand_camera',  'hand_camera',      enable_hand_cam_color,  enable_hand_cam_depth),
            ('plate_camera', 'plate_top_camera', enable_plate_cam_color, enable_plate_cam_depth),
        ):
            if not (color_on or depth_on):
                continue
            realsense_nodes.append(Node(
                package='realsense2_camera',
                executable='realsense2_camera_node',
                name=cam,
                namespace=robot_name,
                parameters=[
                    os.path.join(get_package_share_directory('sobit_pro_bringup'), 'config',
                                 f'{cam}_realsense.yaml'),
                    {
                        'camera_name': frame_name,
                        'tf_prefix': tf_prefix,
                        'enable_color': color_on,
                        'enable_depth': depth_on,
                        'align_depth.enable': color_on and depth_on,
                        'pointcloud.enable': depth_on,
                    },
                ],
                # The driver's depth names -> the descriptor's (depth/image_raw + image_transport sub-topics), as on
                # SOBIT HOME and SOBIT LIGHT
                remappings=[*[(f'~/depth/image_rect_raw{t}', f'~/depth/image_raw{t}')
                              for t in ('', '/compressed', '/compressedDepth', '/theora', '/zstd')],
                            ('~/depth/color/points', '~/depth/points')],
                ros_arguments=['--log-level', 'warn'],
                emulate_tty=True,
                output='screen',
            ))

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster',
        namespace=robot_name,
        arguments=[
            'joint_state_broadcaster',
            '-c', 'controller_manager', *spawner_timeout,
            ],
    )

    # joint_trajectory_controller = Node(
    #     package='controller_manager',
    #     executable='spawner',
    #     name='joint_trajectory_controller',
    #     namespace=robot_name,
    #     arguments=[
    #         'joint_trajectory_controller',
    #         '-c', 'controller_manager', '--activate', *spawner_timeout
    #         ],
    # )
    head_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        # name='head_trajectory_controller',
        namespace=robot_name,
        arguments=[
            'head_trajectory_controller',
            '-c', 'controller_manager', '--activate', *spawner_timeout
            ],
    )

    arm_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        # name='arm_trajectory_controller',
        namespace=robot_name,
        arguments=[
            'arm_trajectory_controller',
            '-c', 'controller_manager', '--activate', *spawner_timeout
            ],
    )

    hand_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        # name='hand_trajectory_controller',
        namespace=robot_name,
        arguments=[
            'hand_trajectory_controller',
            '-c', 'controller_manager', '--activate', *spawner_timeout
            ],
    )

    steer_joint_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        name='steer_joint_trajectory_controller',
        namespace=robot_name,
        arguments=[
            'steer_joint_trajectory_controller',
            '-c', 'controller_manager', '--activate', *spawner_timeout
            ],
    )

    velocity_controller = Node(
        package='controller_manager',
        executable='spawner',
        name='velocity_controller',
        namespace=robot_name,
        arguments=[
            'velocity_controller',
            '-c', 'controller_manager', '--activate', *spawner_timeout
            ],
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace=robot_name,
        parameters=[
            *([{"frame_prefix": robot_name + '/'}] if enable_tf_prefix else []),
            {"robot_description": robot_description_xml},
            {"use_sim_time": is_sim},
        ],
        output="screen",
    )

    if enable_gz:
        gz_spawn_entity_node = Node(
            package='ros_gz_sim',
            executable='create',
            namespace=robot_name,
            arguments=[
                '-file', gz_spawn_file or '',
                '-name', robot_name,
                '-x', robot_coords_x,
                '-y', robot_coords_y,
                '-z', robot_coords_z,
                '-Y', robot_coords_Y,
            ],
            output='screen',
        )

        gz_bridge_node = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            namespace=robot_name,
            arguments=[
                        # gz -> ROS: lets the Gazebo GUI "Teleop" plugin (publishing
                        # gz.msgs.Twist on /<robot_name>/cmd_vel) drive the robot
                        # through sobit_pro_control's normal cmd_vel pipeline.
                        "/" + robot_name + "/cmd_vel" + "@geometry_msgs/msg/Twist" + "[gz.msgs.Twist",
                        "/" + robot_name + "/joint_states" + "@sensor_msgs/msg/JointState" + "[gz.msgs.Model",
                    ]
                    # only the sensors that are on (their own enable flags; a disabled module keeps its sensors)
                    + ([
                        "/" + robot_name + "/scan" + "@sensor_msgs/msg/LaserScan" + "[gz.msgs.LaserScan",
                        "/" + robot_name + "/scan/points" + "@sensor_msgs/msg/PointCloud2" + "[gz.msgs.PointCloudPacked",
                    ] if enable_lidar else []),
            output='screen'
        )

        # RGB-D cameras (registered depth, gazebo.urdf.xacro registered_rgbd_camera): the descriptor's topics, stamped
        # with the colour optical frame (one bridge per camera, as override_frame_id applies to a whole bridge)
        gz_camera_bridge_nodes = []
        for cam, color_on, depth_on, raw_depth, frame in (
            ('head_camera',  enable_head_cam_color,  enable_head_cam_depth,  'depth/image_raw',
             HEAD_CAM_COLOR_FRAMES[head_cam_type]),
            ('hand_camera',  enable_hand_cam_color,  enable_hand_cam_depth,  'depth/image_raw',
             'hand_camera_color_optical_frame'),
            ('plate_camera', enable_plate_cam_color, enable_plate_cam_depth, 'depth/image_raw',
             'plate_top_camera_color_optical_frame'),
        ):
            pre = f'/{robot_name}/{cam}/'
            topics = [(gz, ros, kind) for on, gz, ros, kind in (
                (color_on, 'color',             'color/image_raw',   'Image'),
                (color_on, 'camera_info',       'color/camera_info', 'CameraInfo'),
                (depth_on, 'depth/image',       sim_depth_float_topic(raw_depth), 'Image'),
                (depth_on, 'depth/camera_info', 'depth/camera_info', 'CameraInfo'),
            ) if on]
            if not topics:
                continue
            gz_camera_bridge_nodes.append(Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name=f'parameter_bridge_{cam}',
                namespace=robot_name,
                arguments=[f'{pre}{gz}@sensor_msgs/msg/{kind}[gz.msgs.{kind}' for gz, _, kind in topics],
                remappings=[(pre + gz, pre + ros) for gz, ros, _ in topics],
                parameters=[{
                    'use_sim_time': True,
                    'override_frame_id': tf_prefix + frame,
                    **{f'qos_overrides.{pre}{ros}.publisher.reliability': 'best_effort' for _, ros, _ in topics},
                    **{f'qos_overrides.{pre}{ros}.publisher.depth': 1 for _, ros, _ in topics},
                }],
                output='screen',
            ))


    action_server_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('sobit_pro_library'),
                'launch',
                'action_server.launch.py'
            ])
        ]),
        launch_arguments={
            'robot_name': robot_name,
            'use_sim_time': 'True' if is_sim else 'False',
            # The Isaac / MuJoCo models have no twin servo joints, so the arm trajectories must not carry them
            'dual_servo_twins': 'False' if merged else 'True',
        }.items(),
    )

    move_base_node = Node(
        package="sobit_pro_control",
        executable="sobit_pro_control_node",
        name="sobit_pro_control",
        namespace=robot_name,
        parameters=[
            {"use_sim_time": is_sim},
            {"tf_prefix_enable": enable_tf_prefix},
            # The gz model's wheel joint axes make rotation come out opposite to REP-103 (+z should
            # be CCW), so flip angular.z there; Isaac follows the URDF axes like the real robot.
            {"angular_z_sign": -1.0 if simulator == 'gz' else 1.0},
        ],
        output="screen",
    )

    # The descriptor's camera layout. MuJoCo's CameraPlugin and the gz sensors publish colour, depth (32FC1 m on
    # sim_depth_float_topic, in the colour optical frame) and camera_info; the 16UC1 raw depth, depth/points and the
    # compressed transports come from the ROS side.
    sim_cams = [
        # camera,        color flag,             depth flag,             raw depth topic
        ('head_camera',  enable_head_cam_color,  enable_head_cam_depth,  'depth/image_raw'),
        ('hand_camera',  enable_hand_cam_color,  enable_hand_cam_depth,  'depth/image_raw'),
        ('plate_camera', enable_plate_cam_color, enable_plate_cam_depth, 'depth/image_raw'),
    ]
    # Every simulator renders 32FC1 depth in metres on sim_depth_float_topic; sobits_sim_worlds' sim_depth_to_mm
    # republishes it on the descriptor's raw topic as the real drivers publish it, 16UC1 mm with 0 outside the camera's
    # range (the simulators cannot clip depth per camera without clipping colour too), for the point cloud,
    # compressedDepth (its own image_transport publisher; lossless PNG for 16UC1) and aligned_depth_to_color/.
    sim_depth_converters = []
    if is_sim:
        depth_ranges = _descriptor_depth_ranges('sobit_pro')
        if head_cam_type in HEAD_CAM_DEPTH_RANGES:
            depth_ranges['head_camera'] = HEAD_CAM_DEPTH_RANGES[head_cam_type]
        sim_depth_converters = [Node(
            package='sobits_sim_worlds',
            executable='sim_depth_to_mm_node',
            name=f'{cam}_depth_to_mm',
            namespace=robot_name,
            remappings=[
                ('depth_float', f'/{robot_name}/{cam}/{sim_depth_float_topic(raw_depth)}'),
                ('depth',       f'/{robot_name}/{cam}/{raw_depth}'),
            ],
            parameters=[{
                'use_sim_time': True,
                'min_m': float(depth_ranges[cam][0]),
                'max_m': float(depth_ranges[cam][1]),
            }],
            output='log',
        ) for cam, _, depth_on, raw_depth in sim_cams if depth_on]

    # Every simulator renders depth from the colour camera, so raw depth is already on the colour pixel grid
    # (and carries the colour frame): relay it under the name the RealSense driver gives aligned depth, with the
    # colour camera_info, for consumers that look depth up at a colour pixel.
    aligned_depth_relays = []
    if merged or simulator == 'gz':
        for cam, color_on, depth_on, raw_depth in sim_cams:
            if not (color_on and depth_on):
                continue
            for what, src in (('image', raw_depth), ('info', 'color/camera_info')):
                dst = 'aligned_depth_to_color/' + ('image_raw' if what == 'image' else 'camera_info')
                aligned_depth_relays.append(Node(
                    package='topic_tools',
                    executable='relay',
                    name=f'{cam}_aligned_depth_{what}_relay',
                    namespace=robot_name,
                    parameters=[{
                        'use_sim_time': True,
                        'input_topic':  f'/{robot_name}/{cam}/{src}',
                        'output_topic': f'/{robot_name}/{cam}/{dst}',
                    }],
                    output='log',
                ))

    # MuJoCo and gz publish colour, raw depth and camera_info; the rest comes from the ROS side
    mujoco_sensor_nodes = []
    if mujoco or simulator == 'gz':
        for cam, color_on, depth_on, raw_depth in sim_cams:
            if depth_on:
                depth_topic = f'/{robot_name}/{cam}/{raw_depth}'
                if mujoco:  # gz bridges the depth sensor's own camera_info
                    mujoco_sensor_nodes.append(Node(
                        package='topic_tools',
                        executable='relay',
                        name=f'{cam}_depth_info_relay',
                        namespace=robot_name,
                        parameters=[{
                            'use_sim_time': True,
                            'input_topic':  f'/{robot_name}/{cam}/color/camera_info',
                            'output_topic': f'/{robot_name}/{cam}/depth/camera_info',
                        }],
                        output='log',
                    ))
                mujoco_sensor_nodes.append(Node(
                    package='depth_image_proc',
                    executable='point_cloud_xyz_node',
                    name=f'{cam}_point_cloud_xyz',
                    namespace=robot_name,
                    parameters=[{
                        'use_sim_time': True,
                        f'qos_overrides.{depth_topic}.subscription.reliability': 'best_effort',
                        f'qos_overrides./{robot_name}/{cam}/depth/camera_info.subscription.reliability': 'best_effort',
                        f'qos_overrides./{robot_name}/{cam}/depth/points.publisher.reliability': 'best_effort',
                        f'qos_overrides./{robot_name}/{cam}/depth/points.publisher.depth': 1,
                    }],
                    remappings=[
                        ('image_rect',  depth_topic),
                        ('camera_info', f'/{robot_name}/{cam}/depth/camera_info'),
                        ('points',      f'/{robot_name}/{cam}/depth/points'),
                    ],
                    output='screen',
                ))
            if color_on:
                in_topic = f'/{robot_name}/{cam}/color/image_raw'
                mujoco_sensor_nodes.append(Node(
                    package='image_transport',
                    executable='republish',
                    name=f'{cam}_compressed_republisher',
                    namespace=robot_name,
                    remappings=[
                        ('in',             in_topic),
                        ('out/compressed', f'{in_topic}/compressed'),
                    ],
                    parameters=[{
                        'in_transport': 'raw',
                        'out_transport': 'compressed',
                        'use_sim_time': True,
                        f'qos_overrides.{in_topic}.subscription.reliability': 'best_effort',
                        f'qos_overrides.{in_topic}/compressed.publisher.reliability': 'best_effort',
                    }],
                    output='log',
                ))

        # Patched controller_manager hosting MuJoCo (+ Simulate window); publishes /clock
        mujoco_plugins_config = (LaunchConfiguration('mujoco_plugins_config').perform(context)
                                 or os.path.join(get_package_share_directory(
                                     'sobit_pro_bringup'), 'config', 'mujoco_plugins.yaml'))
        mujoco_control_node = Node(
            package='mujoco_ros2_control',
            executable='ros2_control_node',
            name='controller_manager',
            namespace=robot_name,
            parameters=[
                os.path.join(get_package_share_directory('sobit_pro_control'), 'config', 'controllers_merged.yaml'),
                {'use_sim_time': True},
                _mujoco_plugin_params(
                    mujoco_plugins_config,
                    robot_name,
                    {cam: (color_on or depth_on) for cam, color_on, depth_on, _ in sim_cams},
                    enable_lidar,
                    tf_prefix),
            ],
            remappings=[
                ('controller_manager/robot_description', 'robot_description'),
            ],
            output='both',
            on_exit=Shutdown(),
        )

    # Only the controllers of enabled modules (the hand is on the arm)
    module_controllers = [c for c, on in ((head_trajectory_controller, enable_head),
                                          (arm_trajectory_controller, enable_arm),
                                          (hand_trajectory_controller, enable_arm and enable_hand),
                                          (steer_joint_trajectory_controller, enable_mobile_base),
                                          (velocity_controller, enable_mobile_base)) if on]

    if isaac:
        # The robot USD's OmniGraphs publish cameras, lidar, /clock and host controller_manager;
        # spawners start directly and wait for it to appear after play.
        return [
            robot_state_publisher_node,
            joint_state_broadcaster,
            *[RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=action,
                )
            ) for action in [
                *module_controllers,
                move_base_node,
                action_server_launch,
            ]],
            *sim_depth_converters,
            *aligned_depth_relays,
        ]

    if mujoco:
        # Serialize startup so the controller_manager doesn't race robot_state_publisher for
        # 'robot_description' and the spawners don't pile up.
        return [
            robot_state_publisher_node,
            RegisterEventHandler(
                event_handler=OnProcessStart(
                    target_action=robot_state_publisher_node,
                    on_start=[mujoco_control_node],
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessStart(
                    target_action=mujoco_control_node,
                    on_start=[joint_state_broadcaster],
                )
            ),
            *[RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=action,
                )
            ) for action in [
                *module_controllers,
                move_base_node,
                action_server_launch,
            ]],
            *sim_depth_converters,
            *mujoco_sensor_nodes,
            *aligned_depth_relays,
        ]

    if simulator == 'none':
        return [
            ros2_control_node,
            joint_state_broadcaster,
            *module_controllers,
            robot_state_publisher_node,
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=move_base_node,
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=action_server_launch,
                )
            ),
            *([urg_node] if enable_lidar else []),
            *([camera_node] if (enable_head_cam_color or enable_head_cam_depth) else []),
            *(head_cam_aligned_depth_relays if enable_head_cam_color and enable_head_cam_depth else []),
            *realsense_nodes,
        ]

    else:
        return [
            gz_spawn_entity_node,
            gz_bridge_node,
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=gz_spawn_entity_node,
                    on_exit=joint_state_broadcaster,
                )
            ),
            *[RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=controller,
                )
            ) for controller in module_controllers],
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=move_base_node,
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=action_server_launch,
                )
            ),
            robot_state_publisher_node,
            *gz_camera_bridge_nodes,
            *sim_depth_converters,
            *mujoco_sensor_nodes,
            *aligned_depth_relays,
        ]

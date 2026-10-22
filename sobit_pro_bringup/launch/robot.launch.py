import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessExit

import xacro


def generate_launch_description():
    arg_robot_name = DeclareLaunchArgument('robot_name', default_value='sobit_pro')
    arg_head_camera = DeclareLaunchArgument('head_camera_name', default_value='xtion')

    arg_robot_coords_x = DeclareLaunchArgument('robot_coords_x', default_value='0')
    arg_robot_coords_y = DeclareLaunchArgument('robot_coords_y', default_value='0')
    arg_robot_coords_z = DeclareLaunchArgument('robot_coords_z', default_value='0')
    arg_robot_coords_Y = DeclareLaunchArgument('robot_coords_Y', default_value='0')

    arg_enable_gz = DeclareLaunchArgument(
        'enable_gz', default_value='False',
        description='Gazebo (True) or real hardware (False). Superseded by simulator when that is set.')
    arg_simulator = DeclareLaunchArgument(
        'simulator', default_value='',
        description="'' (derive from enable_gz) | none (real hardware) | gz | isaac (started externally)")
    arg_enable_tf_prefix = DeclareLaunchArgument('enable_tf_prefix', default_value='True')

    arg_enable_mb = DeclareLaunchArgument('enable_mb', default_value='True')
    arg_enable_arm = DeclareLaunchArgument('enable_arm', default_value='True')
    arg_enable_hand = DeclareLaunchArgument('enable_hand', default_value='True')
    arg_enable_head = DeclareLaunchArgument('enable_head', default_value='True')

    arg_enable_gz_lidar = DeclareLaunchArgument('enable_gz_lidar', default_value='True')
    arg_enable_gz_head_cam_color = DeclareLaunchArgument('enable_gz_head_cam_color', default_value='True')
    arg_enable_gz_head_cam_depth = DeclareLaunchArgument('enable_gz_head_cam_depth', default_value='True')

    arg_enable_gz_hand_cam_depth = DeclareLaunchArgument('enable_gz_hand_cam_depth', default_value='True')
    arg_enable_gz_plate_cam_depth = DeclareLaunchArgument('enable_gz_plate_cam_depth', default_value='True')

    arg_use_serial_urg = DeclareLaunchArgument('use_serial_urg', default_value='False')

    return LaunchDescription([
        arg_robot_name,
        arg_head_camera,
        arg_robot_coords_x,
        arg_robot_coords_y,
        arg_robot_coords_z,
        arg_robot_coords_Y,
        arg_enable_gz,
        arg_simulator,
        arg_enable_tf_prefix,
        arg_enable_mb,
        arg_enable_arm,
        arg_enable_hand,
        arg_enable_head,
        arg_enable_gz_lidar,
        arg_enable_gz_head_cam_color,
        arg_enable_gz_head_cam_depth,
        arg_enable_gz_hand_cam_depth,
        arg_enable_gz_plate_cam_depth,
        arg_use_serial_urg,
        OpaqueFunction(function = launch_gz),
    ])


def launch_gz(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    head_camera_name = LaunchConfiguration('head_camera_name').perform(context)

    robot_coords_x = LaunchConfiguration('robot_coords_x').perform(context)
    robot_coords_y = LaunchConfiguration('robot_coords_y').perform(context)
    robot_coords_z = LaunchConfiguration('robot_coords_z').perform(context)
    robot_coords_Y = LaunchConfiguration('robot_coords_Y').perform(context)

    enable_gz = LaunchConfiguration('enable_gz').perform(context)
    simulator = LaunchConfiguration('simulator').perform(context).strip().lower()
    enable_tf_prefix = LaunchConfiguration('enable_tf_prefix').perform(context).lower() in ('true', '1', 'yes')

    enable_mb = LaunchConfiguration('enable_mb').perform(context)
    enable_arm = LaunchConfiguration('enable_arm').perform(context)
    enable_hand = LaunchConfiguration('enable_hand').perform(context)
    enable_head = LaunchConfiguration('enable_head').perform(context)

    enable_gz_lidar = LaunchConfiguration('enable_gz_lidar').perform(context)
    enable_gz_head_cam_color = LaunchConfiguration('enable_gz_head_cam_color').perform(context)
    enable_gz_head_cam_depth = LaunchConfiguration('enable_gz_head_cam_depth').perform(context)

    enable_gz_hand_cam_depth = LaunchConfiguration('enable_gz_hand_cam_depth').perform(context).lower() in ('true', '1', 'yes')
    enable_gz_plate_cam_depth = LaunchConfiguration('enable_gz_plate_cam_depth').perform(context).lower() in ('true', '1', 'yes')

    use_serial_urg = LaunchConfiguration('use_serial_urg').perform(context)

    if not simulator:
        simulator = 'gz' if enable_gz == 'True' else 'none'
    elif simulator not in ('none', 'gz', 'isaac'):
        print(f"Unknown simulator '{simulator}'. Use 'none', 'gz' or 'isaac'.")
        exit(1)
    enable_gz = 'True' if simulator == 'gz' else 'False'
    is_sim = simulator in ('gz', 'isaac')
    isaac = simulator == 'isaac'
    # Isaac's controller_manager lives in the robot USD and only appears once the sim plays
    spawner_timeout = ['--controller-manager-timeout', '120', '--switch-timeout', '30'] if isaac else []

    robot_description = os.path.join(get_package_share_directory(
        'sobit_pro_description'), 
        'robots',
        'sobit_pro_robot.urdf.xacro'
    )
    robot_description_config = xacro.process_file(
        robot_description,
        mappings={
            'enable_mb'   : enable_mb,
            'enable_arm'  : enable_arm,
            'enable_hand' : enable_hand,
            'enable_head' : enable_head,
            # The Isaac USD is exported from the merged model (no twin servo joints), so the TF tree must match
            'enable_gz'   : 'True' if is_sim else 'False',
            'merge_dual_servos': 'True' if isaac else 'False',
            'robot_name'  : robot_name,
            'head_camera_name': head_camera_name,
            'enable_gz_lidar': enable_gz_lidar,
            'enable_gz_head_cam_color': enable_gz_head_cam_color,
            'enable_gz_head_cam_depth': enable_gz_head_cam_depth,
        })


    if (use_serial_urg == 'False'):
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
                {"robot_description": robot_description_config.toxml()}, controller_config],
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

        if (head_camera_name == "xtion"):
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
                }.items()
            )
        elif (head_camera_name == "azure_kinect"):
            camera_node = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([os.path.join(
                        get_package_share_directory('sobit_pro_bringup'),
                        'launch',
                        'azure_kinect.launch.py')
                    ])
                ]),
                launch_arguments={
                    'namespace': robot_name,
                }.items()
            )
        elif (head_camera_name == "femtobolt"): # TODO
            camera_node = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([os.path.join(
                        get_package_share_directory('sobit_pro_bringup'),
                        'launch',
                        'femtobolt.launch.py')
                    ])
                ]),
                launch_arguments={
                    'namespace': robot_name,
                }.items()
            )
        else:
            camera_node = None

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
            {"robot_description": robot_description_config.toxml()},
            {"use_sim_time": is_sim},
        ],
        output="screen",
    )

    if enable_gz == 'True':
        gz_spawn_entity_node = Node(
            package='ros_gz_sim',
            executable='create',
            namespace=robot_name,
            arguments=[
                '-topic', '/' + robot_name + '/robot_description',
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
                        "/" + robot_name + "/head_camera/camera_info" + "@sensor_msgs/msg/CameraInfo" + "[gz.msgs.CameraInfo",
                        "/" + robot_name + "/head_camera/color" + "@sensor_msgs/msg/Image" + "[gz.msgs.Image",
                        "/" + robot_name + "/head_camera/depth" + "@sensor_msgs/msg/Image" + "[gz.msgs.Image",
                        "/" + robot_name + "/head_camera/depth/points" + "@sensor_msgs/msg/PointCloud2" + "[gz.msgs.PointCloudPacked",
                        # "/" + robot_name + "/hand_camera/camera_info" + "@sensor_msgs/msg/CameraInfo" + "[gz.msgs.CameraInfo",
                        # "/" + robot_name + "/hand_camera/color" + "@sensor_msgs/msg/Image" + "[gz.msgs.Image",
                        # "/" + robot_name + "/hand_camera/depth" + "@sensor_msgs/msg/Image" + "[gz.msgs.Image",
                        # "/" + robot_name + "/hand_camera/depth/points" + "@sensor_msgs/msg/PointCloud2" + "[gz.msgs.PointCloudPacked",
                        "/" + robot_name + "/scan" + "@sensor_msgs/msg/LaserScan" + "[gz.msgs.LaserScan",

                        "/" + robot_name + "/scan/points" + "@sensor_msgs/msg/PointCloud2" + "[gz.msgs.PointCloudPacked",
                        # "/" + robot_name + "/imu" + "@sensor_msgs/msg/Imu" + "[gz.msgs.IMU",
                    ],
            output='screen'
        )


    library_server_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('sobit_pro_library'),
                'launch',
                'library_server.launch.py'
            ])
        ]),
        launch_arguments={
            'robot_name': robot_name,
            'enable_gz': 'True' if is_sim else 'False',
            # The Isaac model has no twin servo joints, so the arm trajectories must not carry them
            'dual_servo_twins': 'False' if isaac else 'True',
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

    # Isaac publishes raw depth only; the compressedDepth transport comes from the ROS side
    depth_compressed_nodes = []
    for cam, on, raw_topic in [
        ('head_camera',  enable_gz_head_cam_depth == 'True', 'depth/image_raw'),
        ('hand_camera',  enable_gz_hand_cam_depth, 'depth/image_rect_raw'),
        ('plate_camera', enable_gz_plate_cam_depth, 'depth/image_rect_raw'),
    ]:
        if not on:
            continue
        in_topic = f'/{robot_name}/{cam}/{raw_topic}'
        depth_compressed_nodes.append(Node(
            package='image_transport',
            executable='republish',
            name=f'{cam}_depth_compressed_republisher',
            namespace=robot_name,
            remappings=[
                ('in',                  in_topic),
                ('out/compressedDepth', f'{in_topic}/compressedDepth'),
            ],
            parameters=[{
                # image_transport 5.x ignores positional transports
                'in_transport': 'raw',
                'out_transport': 'compressedDepth',
                'use_sim_time': True,
                f'qos_overrides.{in_topic}.subscription.reliability': 'best_effort',
                f'qos_overrides.{in_topic}/compressedDepth.publisher.reliability': 'best_effort',
                f'qos_overrides.{in_topic}/compressedDepth.publisher.depth': 1,
            }],
            output='log',
        ))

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
                head_trajectory_controller,
                arm_trajectory_controller,
                hand_trajectory_controller,
                steer_joint_trajectory_controller,
                velocity_controller,
                move_base_node,
                library_server_launch,
            ]],
            *depth_compressed_nodes,
        ]

    if simulator == 'none':
        return [
            ros2_control_node,
            joint_state_broadcaster,
            # joint_trajectory_controller,
            head_trajectory_controller,
            arm_trajectory_controller,
            hand_trajectory_controller,
            steer_joint_trajectory_controller,
            velocity_controller,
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
                    on_exit=library_server_launch,
                )
            ),
            urg_node,
            camera_node,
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
            # RegisterEventHandler(
            #     event_handler=OnProcessExit(
            #         target_action=joint_state_broadcaster,
            #         on_exit=joint_trajectory_controller,
            #     )
            # ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=head_trajectory_controller,
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=arm_trajectory_controller,
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=hand_trajectory_controller,
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=steer_joint_trajectory_controller,
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=velocity_controller,
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=move_base_node,
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster,
                    on_exit=library_server_launch,
                )
            ),
            robot_state_publisher_node,
        ]

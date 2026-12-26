#!/usr/bin/env python3

# Copyright (c) 2020-2023, Michael Ferguson
# All rights reserved.
#
# Software License Agreement (BSD License 2.0)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import launch
import launch_ros.actions
import launch_ros.descriptions
from launch.substitutions import LaunchConfiguration, ThisLaunchFileDir, PathJoinSubstitution
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os




def generate_launch_description():

    namespace_param_name = "namespace"
    namespace = LaunchConfiguration(namespace_param_name)
    namespace_launch_arg = DeclareLaunchArgument(namespace_param_name, default_value='head_camera')

    tf_prefix_param_name = "tf_prefix"
    tf_prefix = LaunchConfiguration(tf_prefix_param_name)
    tf_prefix_launch_arg = DeclareLaunchArgument(tf_prefix_param_name, default_value='sobit_pro')

    config_file = LaunchConfiguration('config_file')
    config_file_launch_arg = DeclareLaunchArgument(
        'config_file',
        default_value=os.path.join(get_package_share_directory('sobit_pro_bringup'), 'config', 'head_camera_xtion.yaml'),
        description='OpenNI2Driver parameters YAML (the frame ids are set here)')

    # openni2_camera's tfs.launch.py: <ns>_link -> <ns>_{rgb,depth}_frame -> <ns>_{rgb,depth}_optical_frame. With the
    # robot's URDF (robot.launch.py) the optical frames already have URDF parents and <ns>_link hangs off the rgb
    # optical frame, so these transforms gave the optical frames two parents and closed a loop (invalid TF tree
    # whenever they arrived last). Only for the camera on its own.
    publish_tf = LaunchConfiguration('publish_tf')
    publish_tf_launch_arg = DeclareLaunchArgument(
        'publish_tf', default_value='true',
        description="Publish the camera's own TF (openni2_camera tfs.launch.py); false when a URDF provides it")

    container = launch_ros.actions.ComposableNodeContainer(
            name='container',
            namespace=[tf_prefix, "/", namespace],
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                # Driver
                launch_ros.descriptions.ComposableNode(
                    package='openni2_camera',
                    plugin='openni2_wrapper::OpenNI2Driver',
                    name='driver',
                    namespace=[tf_prefix, "/", namespace],
                    parameters=[config_file,
                                {'rgb_frame_id': [tf_prefix, "/", namespace,"_rgb_optical_frame"]},
                                {'depth_frame_id': [tf_prefix, "/", namespace,"_depth_optical_frame"]},
                                {'ir_frame_id': [tf_prefix, "/", namespace,"_ir_optical_frame"]},],
                    # On the descriptor's topics, like the simulators and the other head cameras: color/,
                    # depth/image_raw (16UC1 mm, registered to colour by depth_registration, so in the rgb optical
                    # frame with the colour camera_info). image_transport names each camera_info and compressed
                    # topic after the remapped image. The driver's float depth (depth/image) would also take
                    # depth/camera_info, so it moves to depth_float/.
                    remappings=[('rgb/image_raw', 'color/image_raw'),
                                ('depth_raw/image', 'depth/image_raw'),
                                ('depth/image', 'depth_float/image')],
                ),
                # Create XYZRGB point cloud
                launch_ros.descriptions.ComposableNode(
                    package='depth_image_proc',
                    plugin='depth_image_proc::PointCloudXyzrgbNode',
                    name='points_xyzrgb',
                    namespace=[tf_prefix, "/", namespace],
                    parameters=[{'queue_size': 10}],
                    remappings=[('rgb/image_rect_color', 'color/image_raw'),
                                ('rgb/camera_info', 'color/camera_info'),
                                ('depth_registered/image_rect', 'depth/image_raw'),
                                ('points', 'depth/points'), ],
                ),
            ],
            output='screen',
    )

    tfs = IncludeLaunchDescription(
        # PythonLaunchDescriptionSource(PathJoinSubstitution(["/opt/ros/humble/share/openni2_camera/launch", "tfs.launch.py"])),
        PythonLaunchDescriptionSource(PathJoinSubstitution([os.path.join(get_package_share_directory('openni2_camera'), 'launch', 'tfs.launch.py')])),
        launch_arguments={namespace_param_name: namespace, tf_prefix_param_name: tf_prefix}.items(),
        condition=IfCondition(publish_tf),
    )

    return launch.LaunchDescription([
        namespace_launch_arg,
        tf_prefix_launch_arg,
        config_file_launch_arg,
        publish_tf_launch_arg,
        container,
        tfs,
    ])

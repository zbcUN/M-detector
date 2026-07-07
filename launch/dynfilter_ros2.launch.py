import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    points_topic_arg = DeclareLaunchArgument(
        'points_topic', default_value='/cloud_registered_body',
        description='Input PointCloud2 topic')
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic', default_value='/aft_mapped_to_init',
        description='Input odometry topic')
    frame_id_arg = DeclareLaunchArgument(
        'frame_id', default_value='camera_init',
        description='Output frame id for point clouds')

    node = Node(
        package='m_detector',
        executable='dynfilter_ros2',
        name='dynfilter_odom_ros2',
        output='screen',
        parameters=[{
            'dyn_obj.points_topic': LaunchConfiguration('points_topic'),
            'dyn_obj.odom_topic': LaunchConfiguration('odom_topic'),
            'dyn_obj.frame_id': LaunchConfiguration('frame_id'),
            'dyn_obj.out_file': '',
            'dyn_obj.out_file_origin': '',
        }]
    )

    return LaunchDescription([
        points_topic_arg,
        odom_topic_arg,
        frame_id_arg,
        node,
    ])

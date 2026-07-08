import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_mid360_params():
    int_params = {
        'buffer_size', 'points_num_perframe', 'max_depth_map_num', 'max_pixel_points',
        'dataset', 'checkneighbor_range', 'occluded_map_thr1', 'occluded_times_thr2',
        'occluding_times_thr3', 'laserCloudSteadObj_accu_limit', 'cluster_extend_pixel',
        'cluster_min_pixel_number', 'point_index',
    }
    bool_params = {
        'stop_object_detect', 'case1_interp_en', 'case2_interp_en', 'case3_interp_en',
        'dyn_filter_en', 'debug_publish', 'cluster_coupled', 'cluster_future',
        'cluster_debug_en',
    }
    string_params = {
        'points_topic', 'odom_topic', 'frame_id', 'pc_topic', 'time_file',
        'time_breakdown_file', 'cluster_out_file',
    }

    config_path = os.path.join(
        get_package_share_directory('m_detector'),
        'config',
        'mid360',
        'mid360.yaml',
    )
    with open(config_path, 'r', encoding='utf-8') as config_file:
        dyn_obj = yaml.safe_load(config_file).get('dyn_obj', {})

    params = {}
    for key, value in dyn_obj.items():
        param_name = f'dyn_obj.{key}'
        if key in string_params:
            params[param_name] = str(value)
        elif key in bool_params:
            params[param_name] = bool(value)
        elif key in int_params:
            params[param_name] = int(value)
        elif isinstance(value, int):
            params[param_name] = float(value)
        else:
            params[param_name] = value
    return params


def generate_launch_description():
    points_topic_arg = DeclareLaunchArgument(
        'points_topic', default_value='/cloud_undistort_imu',
        description='Input PointCloud2 topic')
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic', default_value='/odom_imu_at_scan',
        description='Input odometry topic')
    frame_id_arg = DeclareLaunchArgument(
        'frame_id', default_value='camera_init',
        description='Output frame id for point clouds')

    node_params = _load_mid360_params()
    node_params.update({
        'dyn_obj.points_topic': LaunchConfiguration('points_topic'),
        'dyn_obj.odom_topic': LaunchConfiguration('odom_topic'),
        'dyn_obj.frame_id': LaunchConfiguration('frame_id'),
        'dyn_obj.out_file': '',
        'dyn_obj.out_file_origin': '',
    })

    node = Node(
        package='m_detector',
        executable='dynfilter_ros2',
        name='dynfilter_odom_ros2',
        output='screen',
        parameters=[node_params],
    )

    return LaunchDescription([
        points_topic_arg,
        odom_topic_arg,
        frame_id_arg,
        node,
    ])

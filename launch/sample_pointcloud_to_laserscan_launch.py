from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
import math


def _height_range(prefix, minimum, maximum):
    """Read optional bounds independently, including a partially set pair."""
    lower = float(os.getenv(prefix + '_DEPTH_MIN_HEIGHT') or minimum)
    upper = float(os.getenv(prefix + '_DEPTH_MAX_HEIGHT') or maximum)
    if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
        raise ValueError(f'{prefix} depth height range must be finite with min < max')
    return lower, upper


back_depth_min_height, back_depth_max_height = _height_range('BACK', -0.35, 1.0)
front_depth_min_height, front_depth_max_height = _height_range('FRONT', -0.35, 1.0)
left_depth_min_height, left_depth_max_height = _height_range('LEFT', -0.35, 1.5)
right_depth_min_height, right_depth_max_height = _height_range('RIGHT', -0.35, 1.5)
front_up_depth_min_height, front_up_depth_max_height = _height_range('FRONT_UP', -0.35, 1.0)
front_down_depth_min_height, front_down_depth_max_height = _height_range('FRONT_DOWN', -0.35, 1.0)

front_camera = [{
        'target_frame': 'base_link',
        'transform_tolerance': 0.01,
        'min_height': front_depth_min_height,
        'max_height': front_depth_max_height,
        'angle_min': -0.614,
        'angle_max': 0.614,
        'angle_increment': 0.00766,
        'scan_time': 0.3333,
        'range_min': 0.2,
        'range_max': 10.0,
        'use_inf': True,
        'inf_epsilon': 1.0
    }]

front_up_camera = [dict(front_camera[0], min_height=front_up_depth_min_height,
                        max_height=front_up_depth_max_height)]
front_down_camera = [dict(front_camera[0], min_height=front_down_depth_min_height,
                          max_height=front_down_depth_max_height)]

right_camera = [{
        'target_frame': 'base_link',
        'transform_tolerance': 0.01,
        'min_height': right_depth_min_height,
        'max_height': right_depth_max_height,
        'angle_min': -0.614,
        'angle_max': 0.614,
        'angle_increment': 0.00766,
        'scan_time': 0.3333,
        'range_min': 0.2,
        'range_max': 10.0,
        'use_inf': True,
        'inf_epsilon': 1.0
    }]

back_camera = [{
        'target_frame': 'base_link',
        'transform_tolerance': 0.01,
        'min_height': back_depth_min_height,
        'max_height': back_depth_max_height,
        'angle_min': -0.614,
        'angle_max': 0.614,
        'angle_increment': 0.00766,
        'scan_time': 0.3333,
        'range_min': 0.2,
        'range_max': 10.0,
        'use_inf': True,
        'inf_epsilon': 1.0
    }]

left_camera = [{
        'target_frame': 'base_link',
        'transform_tolerance': 0.01,
        'min_height': left_depth_min_height,
        'max_height': left_depth_max_height,
        'angle_min': -0.614,
        'angle_max': 0.614,
        'angle_increment': 0.00766,
        'scan_time': 0.3333,
        'range_min': 0.2,
        'range_max': 10.0,
        'use_inf': True,
        'inf_epsilon': 1.0
    }]

laser_3d_to_2d = [{
        'target_frame': 'base_link',
        'transform_tolerance': 0.2,
        'min_height': 0.3,
        'max_height': 1.5,
        'angle_min': -3.14,
        'angle_max': 3.14,
        'angle_increment': 0.00766,
        'scan_time': 0.3333,
        'range_min': 0.2,
        'range_max': 15.0,
        'use_inf': True,
        'inf_epsilon': 1.0
    }]


node_front = Node(
    package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
    remappings=[('cloud_in', 'camera1/depth/points'),
                ('scan', 'point_scan_front')],
    parameters=front_camera,
    name='pointcloud_to_laserscan_front'
    )

node_front_up = Node(
    package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
    remappings=[('cloud_in', 'camera1/depth/points'), ('scan', 'point_scan_front_up')],
    parameters=front_up_camera,
    name='pointcloud_to_laserscan_front_up'
    )

node_front_down = Node(
    package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
    remappings=[('cloud_in', 'camera2/depth/points'), ('scan', 'point_scan_front_down')],
    parameters=front_down_camera,
    name='pointcloud_to_laserscan_front_down'
    )

node_right = Node(
    package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
    remappings=[('cloud_in', 'camera2/depth/points'),
                ('scan', 'point_scan_right')],
    parameters=right_camera,
    name='pointcloud_to_laserscan_right'
    )

node_back = Node(
    package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
    remappings=[('cloud_in', 'camera3/depth/points'),
                ('scan', 'point_scan_back')],
    parameters=back_camera,
    name='pointcloud_to_laserscan_back'
    )

node_left = Node(
    package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
    remappings=[('cloud_in', 'camera4/depth/points'),
                ('scan', 'point_scan_left')],
    parameters=left_camera,
    name='pointcloud_to_laserscan_left'
    )

node_3d_to_2d_laserscan = Node(
    package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
    remappings=[('cloud_in', '/vanjee/lidar'),
                # ('scan', 'point_scan_left')
                ],
    parameters=laser_3d_to_2d,
    name='node_3d_to_2d_laserscan'
    )



def _default_camera_layout():
    count = os.getenv('DABAI_DCW_NUMBER', '').strip()
    if count in ('3', '4'):
        return count
    try:
        return '4' if int(os.getenv('GEMINI335_NUM', '0') or '0') > 0 else 'none'
    except ValueError:
        return 'none'


def _select_nodes(context):
    layout = LaunchConfiguration('camera_layout').perform(context)
    cameras = {
        'none': [],
        '3': [node_front_up, node_front_down, node_back],
        '4': [node_front, node_right, node_back, node_left],
    }
    return [*cameras[layout], node_3d_to_2d_laserscan]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_layout', default_value=_default_camera_layout(), choices=['none', '3', '4'],
            description='Depth camera layout: none, front-up/front-down/back, or front/right/back/left'),
        OpaqueFunction(function=_select_nodes),
    ])

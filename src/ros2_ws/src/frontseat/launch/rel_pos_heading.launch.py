"""Launch dual GPS + production moving-base RTK for the nav stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition, UnlessCondition
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch


def get_gps_node_launcher(gps_params, node_name, fix_topic, rover=False, condition=None):
    remappings = [
        (f'/{node_name}/fix', fix_topic),
        ('fix', fix_topic),
    ]
    if rover:
        remappings.extend([
            (f'/{node_name}/navrelposned', '/navrelposned'),
            ('navrelposned', '/navrelposned'),
            (f'/{node_name}/navheading', '/navheading'),
            ('navheading', '/navheading'),
        ])

    return Node(
        package='ublox_gps',
        executable='ublox_gps_node',
        name=node_name,
        output='screen',
        parameters=[gps_params],
        remappings=remappings,
        condition=condition,
    )


def generate_launch_description():
    use_mock_gps = LaunchConfiguration('use_mock_gps')
    real_gps = UnlessCondition(use_mock_gps)

    pkg_share = get_package_share_directory('frontseat')
    config_dir = os.path.join(pkg_share, 'config')
    ublox_config_dir = os.path.join(config_dir, 'ublox_gps')
    tf_config = os.path.join(config_dir, 'tf', 'blueboat_extrinsics.yaml')

    gps_rover = get_gps_node_launcher(
        os.path.join(ublox_config_dir, 'rover.yaml'),
        node_name='ublox_gps_rover',
        fix_topic='/fix/rover',
        rover=True,
        condition=real_gps,
    )
    gps_base = get_gps_node_launcher(
        os.path.join(ublox_config_dir, 'base.yaml'),
        node_name='ublox_gps_base',
        fix_topic='/fix/base',
        rover=False,
        condition=real_gps,
    )
    mock_gps = Node(
        package='frontseat',
        executable='mock_dual_gps',
        name='mock_dual_gps',
        output='screen',
        condition=IfCondition(use_mock_gps),
    )

    static_tf = Node(
        package='frontseat',
        executable='static_tf_broadcaster',
        name='static_tf_broadcaster',
        output='screen',
        parameters=[{'config_path': tf_config}],
    )

    filtering_config = os.path.join(config_dir, 'heading', 'filtering.yaml')

    rel_pos_heading = Node(
        package='frontseat',
        executable='rel_pos_heading',
        name='rel_pos_heading',
        output='screen',
        parameters=[filtering_config],
        remappings=[
            ('/fix/center', '/sensors/gps/gps/fix'),
            ('/baseline/heading', '/sensors/imu/imu/data'),
            ('/baseline/heading/deg', '/heading/deg'),
        ],
    )

    heading_ekf = Node(
        package='frontseat',
        executable='heading_ekf',
        name='heading_ekf',
        output='screen',
        parameters=[filtering_config],
        remappings=[
            ('/baseline/heading', '/sensors/imu/imu/data'),
            ('/baseline/heading/deg', '/heading/deg'),
        ],
    )

    gps_map_odom = Node(
        package='frontseat',
        executable='gps_map_odom',
        name='gps_map_odom',
        output='screen',
        parameters=[{
            'gps_topic': '/sensors/gps/gps/fix',
            'heading_topic': '/sensors/imu/imu/data',
            'map_frame': 'map',
            'base_frame': 'base_link',
            'odom_topic': '/odom',
            'publish_tf': True,
            'min_fix_status': 0,
            'flatten_z': True,
            'recent_path_max_points': 150,
            'recent_path_topic': '/gps/center/recent_path',
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_gps',
            default_value='false',
            description='Publish synthetic rover, base, and NAV-RELPOSNED instead of u-blox.',
        ),
        gps_rover,
        gps_base,
        mock_gps,
        static_tf,
        rel_pos_heading,
        heading_ekf,
        gps_map_odom,
        RegisterEventHandler(
            condition=real_gps,
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=gps_rover,
                on_exit=[EmitEvent(event=Shutdown())],
            ),
        ),
        RegisterEventHandler(
            condition=real_gps,
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=gps_base,
                on_exit=[EmitEvent(event=Shutdown())],
            ),
        ),
    ])

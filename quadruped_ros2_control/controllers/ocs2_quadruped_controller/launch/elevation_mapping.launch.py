import os
import sys
import yaml
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, ComposableNodeContainer, SetRemap
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def launch_setup(context, *args, **kwargs):
    # Get the package share directory for controllers
    pkg_legged_controllers = get_package_share_directory('ocs2_quadruped_controller')
    use_sim_time = LaunchConfiguration('use_sim_time')
    parameter_file = LaunchConfiguration('parameter_file')

    parameters = [parameter_file, {'use_sim_time': use_sim_time}]
    simulation = []
    if context.launch_configurations['d430_sim'] == 'true':
        profile = os.path.join(get_package_share_directory('elevation_mapping'),
                               'config', 'sensor_processors', 'realsense_d430.yaml')
        with open(profile) as stream:
            sensor = yaml.safe_load(stream)['sensor_processor']['ros__parameters']
        parameters.append({'depth_camera': {'topic': '/d430/depth/points',
                                            'sensor_processor': sensor}})
        simulation.append(ExecuteProcess(
            cmd=[sys.executable, os.path.join(pkg_legged_controllers, 'launch', 'd430_cloud.py'),
                 profile, context.launch_configurations.get('seed') or '144'], output='screen'))

    # Elevation mapping node
    elevation_mapping = Node(
        package='elevation_mapping',
        executable='elevation_mapping',
        name='elevation_mapping',
        parameters=parameters,
        output='screen',
        # arguments=['--ros-args', '--log-level', 'elevation_mapping:=debug']
    )

    # Include convex_plane_decomposition.launch
    convex_plane_decomposition_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('convex_plane_decomposition_ros'),
                'launch',
                'convex_plane_decomposition.launch.py'  # Assuming Python launch file
            ])
        ),
        launch_arguments={
            'parameter_file': os.path.join(pkg_legged_controllers, 'config', 'convex_plane_decomposition.yaml')
        }.items()
    )
    if context.launch_configurations.get('controlled_terrain') == 'true':
        convex_plane_decomposition_launch = GroupAction([
            SetRemap(src='/planar_terrain', dst='/planar_terrain_source'), convex_plane_decomposition_launch])
    #---------------------------------------------------------------------------------
    # Static transform publisher (map to odom)
    odom_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_tf_publisher',
        arguments=['0', '0', '0', '0', '0', '0', '1', 'map', 'odom'],
        output='screen'
    )
    world2map_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world2map_tf_publisher',
        arguments=['0', '0', '0', '0', '0', '0', '1', 'world', 'map'],
        output='screen'
    )
    #---------------------------------------------------------------------------------
    
    return [
        *simulation,
        elevation_mapping,
        convex_plane_decomposition_launch,
        odom_tf_publisher,
        world2map_tf_publisher,
    ]

def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument('d430_sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('seed', default_value=''),
        DeclareLaunchArgument('controlled_terrain', default_value='false'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock'
        ),
        DeclareLaunchArgument(
            'parameter_file',
            default_value=os.path.join(
                get_package_share_directory('ocs2_quadruped_controller'),
                'config',
                'elevation_mapping.yaml',
            ),
            description='Elevation mapping parameter file'
        ),

        OpaqueFunction(function=launch_setup)
    ])
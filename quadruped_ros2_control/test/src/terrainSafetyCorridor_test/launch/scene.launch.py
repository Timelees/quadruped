from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
from pathlib import Path


def generate_launch_description():
    package = get_package_share_directory('terrain_safety_corridor_test')
    robot = get_package_share_directory('cyberdog_description')
    fixtures = Path(get_package_share_directory('minvo_test')) / 'config'
    for source in (Path.cwd() / 'src/minvo_test/config', Path.cwd() / 'minvo_test/config',
                   Path.cwd() / 'quadruped_ros2_control/test/src/minvo_test/config'):
        if (source / 'single.yaml').exists():
            fixtures = source
            break
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='bar'),
        DeclareLaunchArgument('scene_config_dir', default_value=str(fixtures)),
        DeclareLaunchArgument('fixed_frame', default_value='odom', description='Use map for flat baseline'),
        DeclareLaunchArgument('task', default_value=os.path.join(robot, 'config', 'ocs2', 'task.info')),
        DeclareLaunchArgument('gait', default_value=os.path.join(robot, 'config', 'ocs2', 'gait.info')),
        DeclareLaunchArgument('output', default_value='/tmp/terrain_corridor_swing'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='terrain_safety_corridor_test', executable='terrain_corridor_test',
             arguments=['--scene', LaunchConfiguration('scene'), '--task', LaunchConfiguration('task'),
                        '--gait', LaunchConfiguration('gait'), '--scene-config-dir', LaunchConfiguration('scene_config_dir'), '--output', LaunchConfiguration('output'), '--publish'], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(package, 'config', 'scene.rviz'), '-f', LaunchConfiguration('fixed_frame')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

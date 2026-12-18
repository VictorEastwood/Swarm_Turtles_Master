"""Start the Master with one fresh database shared by the recorder and solver."""

from datetime import datetime
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('swarm_robot_bringup'))
    run = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    params = [LaunchConfiguration('config'), {'db_path': LaunchConfiguration('db_path')}]
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(share / 'config' / 'fleet.yaml')),
        DeclareLaunchArgument('master_domain', default_value='30'),
        DeclareLaunchArgument('db_path', default_value=str(
            Path.cwd() / 'log' / 'master' / run / 'logger.db')),
        DeclareLaunchArgument('gui', default_value='true'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('master_domain')),
        Node(package='data_logger', executable='continuous_logger_node',
             parameters=params, output='screen', on_exit=Shutdown(reason='Recorder exited')),
        Node(package='relative_localization', executable='initial_relative_pose_solver_node',
             parameters=params, output='screen', on_exit=Shutdown(reason='Solver exited')),
        Node(package='robot_front_end', executable='live_global_trajectory_node',
             parameters=[LaunchConfiguration('config')], output='screen',
             condition=IfCondition(LaunchConfiguration('gui'))),
    ])

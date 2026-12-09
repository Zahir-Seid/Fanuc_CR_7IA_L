import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('fanuc_cr7ia_l_bringup')

    sim = LaunchConfiguration('sim')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    dry_run = LaunchConfiguration('dry_run')
    period = LaunchConfiguration('period')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sim.launch.py')
        ),
        condition=IfCondition(sim),
        launch_arguments={
            'use_sim_time': 'true',
            'headless': headless,
            'use_rviz': use_rviz,
        }.items(),
    )

    feeder = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='board_feeder.py',
        output='screen',
        parameters=[{'period': period}],
    )
    inspection = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='inspection_node.py',
        output='screen',
    )
    decision = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='decision_node.py',
        output='screen',
    )
    sorting = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='sorting_manager.py',
        output='screen',
        parameters=[{'dry_run': dry_run}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true',
                              description='Start Gazebo + MoveIt'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='Log the routing without moving the arm'),
        DeclareLaunchArgument('period', default_value='30.0',
                              description='Seconds between fed boards'),
        LogInfo(msg='PCB pipeline: feeder -> inspection -> decision -> sorting manager'),
        simulation,
        feeder,
        inspection,
        decision,
        sorting,
    ])

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('fanuc_cr7ia_l_bringup')

    bin_name = LaunchConfiguration('bin')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'headless': headless,
            'use_rviz': use_rviz,
        }.items(),
    )

    demo = TimerAction(
        period=12.0,
        actions=[
            Node(
                package='fanuc_cr7ia_l_demo',
                executable='pick_place_demo.py',
                output='screen',
                arguments=['--bin', bin_name],
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('bin', default_value='accept',
                              description='Destination bin: accept, reject or review'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without the GUI'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start RViz2 with the MoveIt panel'),
        simulation,
        demo,
    ])

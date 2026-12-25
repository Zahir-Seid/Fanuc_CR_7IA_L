import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('fanuc_cr7ia_l_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'fanuc_cr7ia_l.urdf.xacro')

    use_sim = LaunchConfiguration('use_sim')
    robot_description = ParameterValue(
        Command(['xacro "', xacro_file, '" use_sim:=', use_sim]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='Use simulation clock'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim,
            }],
        ),
    ])

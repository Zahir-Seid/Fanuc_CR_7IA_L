import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _prepend(path, value):
    """Return `value` followed by the current environment entry `path`."""
    current = os.environ.get(path, '')
    return value + (':' + current if current else '')


def generate_launch_description():
    description_share = get_package_share_directory('fanuc_cr7ia_l_description')
    gazebo_share = get_package_share_directory('fanuc_cr7ia_l_gazebo')

    xacro_file = os.path.join(description_share, 'urdf', 'fanuc_cr7ia_l.urdf.xacro')
    default_world = os.path.join(gazebo_share, 'world', 'empty.sdf')
    rviz_file = os.path.join(description_share, 'rviz', 'display.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    headless = LaunchConfiguration('headless')
    world = LaunchConfiguration('world')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    robot_description = ParameterValue(
        Command(['xacro "', xacro_file, '" use_sim:=true']),
        value_type=str,
    )

    # `package://` URIs resolve from the install share directory; plugins from
    # the ros_gz / gz_ros2_control install lib directories.
    gz_resource_path = _prepend(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(description_share) + ':' + os.path.dirname(gazebo_share),
    )
    gz_plugin_path = _prepend('GZ_SIM_SYSTEM_PLUGIN_PATH', '/opt/ros/jazzy/lib')

    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '4', world],
        output='screen',
        condition=UnlessCondition(headless),
    )
    # Headless still runs the server (and therefore physics + controllers).
    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '-v', '4', world],
        output='screen',
        condition=IfCondition(headless),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run the Gazebo server without the GUI'),
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Gazebo world SDF file'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.127',
                              description='Mounting surface is z = -0.127'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),

        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_resource_path),
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', gz_plugin_path),

        gz_gui,
        gz_server,

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        ),

        # Spawn `base_link` 127 mm above the ground: that is the mounting
        # surface, which sits at z = -0.127 m in the base_link frame.
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    arguments=[
                        '-topic', 'robot_description',
                        '-name', 'fanuc_cr7ia_l',
                        '-x', spawn_x, '-y', spawn_y, '-z', spawn_z,
                        '-Y', spawn_yaw,
                    ],
                    output='screen',
                    parameters=[{'use_sim_time': use_sim_time}],
                ),
            ],
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen',
        ),

        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=['joint_state_broadcaster',
                               '--controller-manager', '/controller_manager'],
                    output='screen',
                    parameters=[{'use_sim_time': use_sim_time}],
                ),
            ],
        ),
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=['joint_trajectory_controller',
                               '--controller-manager', '/controller_manager'],
                    output='screen',
                    parameters=[{'use_sim_time': use_sim_time}],
                ),
            ],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            condition=IfCondition(use_rviz),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])

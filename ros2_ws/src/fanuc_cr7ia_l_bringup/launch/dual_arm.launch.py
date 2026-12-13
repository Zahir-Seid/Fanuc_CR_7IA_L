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
    current = os.environ.get(path, '')
    return value + (':' + current if current else '')


def _robot_actions(namespace, model_name, x, y, yaw, delay):
    """Description publisher, spawn and controller loaders for one arm."""
    description_share = get_package_share_directory('fanuc_cr7ia_l_description')
    xacro_file = os.path.join(description_share, 'urdf',
                              'fanuc_cr7ia_l.urdf.xacro')
    use_sim_time = LaunchConfiguration('use_sim_time')

    controllers_yaml = os.path.join(
        description_share, 'config', 'ros2_controllers_dual.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=true ros_namespace:=',
                 namespace, ' controllers_yaml:=', controllers_yaml]),
        value_type=str,
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', f'/{namespace}/robot_description',
            '-name', model_name,
            '-x', str(x), '-y', str(y), '-z', '0.127', '-Y', str(yaw),
        ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    def spawner(controller, period):
        return TimerAction(
            period=period,
            actions=[Node(
                package='controller_manager',
                executable='spawner',
                arguments=[controller,
                           '--controller-manager',
                           f'/{namespace}/controller_manager'],
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )],
        )

    return TimerAction(period=delay, actions=[rsp, spawn]), [
        spawner('joint_state_broadcaster', delay + 4.0),
        spawner('joint_trajectory_controller', delay + 6.0),
    ]


def generate_launch_description():
    gazebo_share = get_package_share_directory('fanuc_cr7ia_l_gazebo')
    description_share = get_package_share_directory('fanuc_cr7ia_l_description')

    world_file = os.path.join(gazebo_share, 'world', 'factory.sdf')
    headless = LaunchConfiguration('headless')

    gz_resource_path = _prepend(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(description_share) + ':' + os.path.dirname(gazebo_share),
    )
    gz_plugin_path = _prepend('GZ_SIM_SYSTEM_PLUGIN_PATH', '/opt/ros/jazzy/lib')

    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '4', world_file],
        output='screen',
        condition=UnlessCondition(headless),
    )
    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '-v', '4', world_file],
        output='screen',
        condition=IfCondition(headless),
    )

    a_actions, a_spawners = _robot_actions('a', 'robot_a', 0.35, -0.45, 0.0, 3.0)
    b_actions, b_spawners = _robot_actions('b', 'robot_b', 0.35, 0.45, 3.14159, 3.0)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_resource_path),
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', gz_plugin_path),
        gz_gui,
        gz_server,
        a_actions,
        b_actions,
        *a_spawners,
        *b_spawners,
    ])

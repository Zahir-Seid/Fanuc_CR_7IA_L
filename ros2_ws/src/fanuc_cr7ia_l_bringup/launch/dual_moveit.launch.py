import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    bringup_share = get_package_share_directory('fanuc_cr7ia_l_bringup')
    moveit_config = MoveItConfigsBuilder(
        'fanuc_cr7ia_l', package_name='fanuc_cr7ia_l_moveit_config'
    ).to_moveit_configs()

    dual_arm = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'dual_arm.launch.py')
        ),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'use_sim_time': 'true',
        }.items(),
    )

    # One move_group per arm. TF, joint states and the controller action are
    # namespaced, so the two planning scenes are independent.
    move_groups = [
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            namespace=ns,
            output='screen',
            parameters=[moveit_config.to_dict(),
                        {'use_sim_time': True,
                         'trajectory_execution.allowed_start_tolerance': 0.05}],
        )
        for ns in ('a', 'b')
    ]

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        dual_arm,
        *move_groups,
    ])

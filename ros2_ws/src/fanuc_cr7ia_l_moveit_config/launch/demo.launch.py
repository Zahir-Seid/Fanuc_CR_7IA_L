import os

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        'fanuc_cr7ia_l', package_name='fanuc_cr7ia_l_moveit_config'
    ).to_moveit_configs()

    description_share = get_package_share_directory('fanuc_cr7ia_l_description')
    rviz_config = os.path.join(description_share, 'rviz', 'display.rviz')

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict()],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[moveit_config.robot_description],
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[moveit_config.robot_description],
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[moveit_config.to_dict()],
    )

    return LaunchDescription([
        static_tf,
        robot_state_publisher,
        joint_state_publisher,
        move_group,
        rviz,
    ])

from moveit_configs_utils import MoveItConfigsBuilder
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        'fanuc_cr7ia_l', package_name='fanuc_cr7ia_l_moveit_config'
    ).to_moveit_configs()

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the simulation clock'),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            parameters=[moveit_config.to_dict(),
                        {'use_sim_time': use_sim_time,
                         # Gazebo's position control starts a move slightly
                         # off the planned state; the default 0.01 rad is
                         # too tight.
                         'trajectory_execution.allowed_start_tolerance': 0.05}],
        ),
    ])

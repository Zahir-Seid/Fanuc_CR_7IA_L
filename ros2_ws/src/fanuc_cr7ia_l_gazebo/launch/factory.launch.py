import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory('fanuc_cr7ia_l_gazebo')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': os.path.join(gazebo_share, 'world', 'factory.sdf'),
            # Arm beside the infeed belt, facing it.
            'spawn_x': '0.35',
            'spawn_y': '-0.45',
            'spawn_z': '0.127',
            'spawn_yaw': '0.0',
            'headless': headless,
            'use_rviz': use_rviz,
        }.items(),
    )

    # Inspection camera on the belt stop point.
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
        output='screen',
    )

    # Board pose (gz -> ROS) and belt velocity command (ROS -> gz).
    board_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            *[f'/model/{v}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose'
              for v in ('board_ok', 'board_missing_pad', 'board_bridge')],
            *[f'/model/{v}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
              for v in ('board_ok', 'board_missing_pad', 'board_bridge')],
        ],
        output='screen',
    )

    inspection = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='inspection_node.py',
        output='screen',
        parameters=[{
            'board_id': 'factory-board',
            'image_topic': '/camera/image',
            # Rendered frames are smoother than photos.
            'sharpness_scale': 20.0,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        simulation,
        camera_bridge,
        board_bridge,
        inspection,
    ])

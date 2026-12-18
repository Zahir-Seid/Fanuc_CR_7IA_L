import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('fanuc_cr7ia_l_bringup')
    gazebo_share = get_package_share_directory('fanuc_cr7ia_l_gazebo')
    moveit_share = get_package_share_directory('fanuc_cr7ia_l_moveit_config')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    cycles = LaunchConfiguration('cycles')

    # One arm in the factory world, acting as the sorter.
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': os.path.join(gazebo_share, 'world', 'factory.sdf'),
            'spawn_x': '0.85',
            'spawn_y': '1.0',
            'spawn_z': '0.127',
            'spawn_yaw': '0.0',
            'headless': headless,
            'use_rviz': use_rviz,
        }.items(),
    )
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_share, 'launch', 'move_group.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
        output='screen',
    )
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
            'sharpness_scale': 20.0,
        }],
    )
    decision = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='decision_node.py',
        output='screen',
    )
    cell = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='cell_manager.py',
        output='screen',
        parameters=[{'cycles': cycles}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('cycles', default_value='0',
                              description='0 = run forever'),
        simulation,
        move_group,
        camera_bridge,
        board_bridge,
        inspection,
        decision,
        cell,
    ])

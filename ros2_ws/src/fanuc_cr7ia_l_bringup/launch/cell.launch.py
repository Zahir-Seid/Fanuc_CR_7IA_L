import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('fanuc_cr7ia_l_bringup')

    headless = LaunchConfiguration('headless')
    cycles = LaunchConfiguration('cycles')
    variants = LaunchConfiguration('variants')

    # Two arms in the factory world, each with its own MoveIt instance.
    dual = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'dual_moveit.launch.py')
        ),
        launch_arguments={'headless': headless}.items(),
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
        parameters=[{'cycles': cycles, 'board_variants': variants}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('cycles', default_value='0',
                              description='0 = run forever'),
        DeclareLaunchArgument(
            'variants',
            default_value='board_ok,board_missing_pad,board_bridge',
            description='Comma-separated board variants, cycled per board'),
        dual,
        camera_bridge,
        board_bridge,
        inspection,
        decision,
        cell,
    ])

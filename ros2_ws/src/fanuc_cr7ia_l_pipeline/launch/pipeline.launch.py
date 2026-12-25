import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory('fanuc_cr7ia_l_bringup')

    sim = LaunchConfiguration('sim')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    dry_run = LaunchConfiguration('dry_run')
    period = LaunchConfiguration('period')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sim.launch.py')
        ),
        condition=IfCondition(sim),
        launch_arguments={
            'use_sim_time': 'true',
            'headless': headless,
            'use_rviz': use_rviz,
        }.items(),
    )

    feeder = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='board_feeder.py',
        output='screen',
        parameters=[{'period': period}],
    )
    inspection = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='inspection_node.py',
        output='screen',
        # launch runs shlex.split on the prefix, so quote a path that may
        # contain spaces (external drives, WSL mounts).
        prefix=PythonExpression([
            "('\"' + '", LaunchConfiguration('inspection_python'),
            "' + '\"') if '", LaunchConfiguration('inspection_python'),
            "' else ''"]),
        parameters=[{
            'backend': ParameterValue(
                LaunchConfiguration('inspection_backend'), value_type=str),
            'model_path': ParameterValue(
                LaunchConfiguration('inspection_model'), value_type=str),
            'thresholds_path': ParameterValue(
                LaunchConfiguration('inspection_thresholds'), value_type=str),
            'imgsz': ParameterValue(
                LaunchConfiguration('inspection_imgsz'), value_type=int),
            'device': ParameterValue(
                LaunchConfiguration('inspection_device'), value_type=str),
        }],
    )
    decision = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='decision_node.py',
        output='screen',
        parameters=[{
            'min_confidence': ParameterValue(
                LaunchConfiguration('decision_min_confidence'),
                value_type=float),
        }],
    )
    sorting = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='sorting_manager.py',
        output='screen',
        parameters=[{'dry_run': dry_run}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true',
                              description='Start Gazebo + MoveIt'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='Log the routing without moving the arm'),
        DeclareLaunchArgument('period', default_value='30.0',
                              description='Seconds between fed boards'),
        DeclareLaunchArgument(
            'inspection_backend', default_value='opencv',
            description='Inspection backend: opencv, resnet or yolo'),
        DeclareLaunchArgument(
            'inspection_model', default_value='',
            description='Model weights for resnet/yolo backends'),
        DeclareLaunchArgument(
            'inspection_thresholds', default_value='',
            description='YOLO per-class thresholds JSON'),
        DeclareLaunchArgument(
            'inspection_imgsz', default_value='640',
            description='YOLO inference image size'),
        DeclareLaunchArgument(
            'inspection_device', default_value='',
            description='Ultralytics device (e.g. 0 for GPU); empty = auto'),
        DeclareLaunchArgument(
            'inspection_python', default_value='',
            description='Interpreter prefix for inspection_node, e.g. '
                        '$PWD/Local/.venv/bin/python for yolo/resnet'),
        DeclareLaunchArgument(
            'decision_min_confidence', default_value='0.6',
            description='Confidence below this is routed to review; use 0 '
                        'with YOLO thresholds_path so they are not overridden'),
        LogInfo(msg='PCB pipeline: feeder -> inspection -> decision -> sorting manager'),
        simulation,
        feeder,
        inspection,
        decision,
        sorting,
    ])

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory('fanuc_cr7ia_l_bringup')
    gazebo_share = get_package_share_directory('fanuc_cr7ia_l_gazebo')
    moveit_share = get_package_share_directory('fanuc_cr7ia_l_moveit_config')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    cycles = LaunchConfiguration('cycles')
    inspection_view = LaunchConfiguration('inspection_view')
    inspection_source = LaunchConfiguration('inspection_source')
    dataset_dir = LaunchConfiguration('dataset_dir')
    dataset_shuffle = LaunchConfiguration('dataset_shuffle')

    dataset_source = PythonExpression([
        "'", inspection_source, "' == 'dataset'"])
    source_image_topic = ParameterValue(PythonExpression([
        "'/inspection/source/image' if '", inspection_source,
        "' == 'dataset' else '/camera/image'"]), value_type=str)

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
        arguments=[
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            # Annotated camera view back into Gazebo for ImageDisplay.
            '/inspection/image_annotated@sensor_msgs/msg/Image]gz.msgs.Image',
        ],
        output='screen',
    )
    inspection_viewer = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='inspection_viewer.py',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", inspection_view, "' != 'off' and '", headless,
            "' != 'true'",
        ])),
        parameters=[{
            'image_topic': source_image_topic,
            'result_topic': '/pcb/inspection_result',
            'status_topic': '/cell/board_at_stop',
            'output_topic': '/inspection/image_annotated',
            'annotate': ParameterValue(
                PythonExpression([
                    "'", inspection_view, "' == 'annotated'",
                ]), value_type=bool),
            'require_status': ParameterValue(True, value_type=bool),
            'match_board_id': ParameterValue(
                PythonExpression(["'", inspection_source, "' == 'dataset'"]),
                value_type=bool),
            'decision_min_confidence': ParameterValue(
                LaunchConfiguration('decision_min_confidence'),
                value_type=float),
            'result_delay': ParameterValue(
                LaunchConfiguration('result_delay'), value_type=float),
        }],
    )
    dataset_feeder = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='dataset_feeder.py',
        output='screen',
        condition=IfCondition(dataset_source),
        parameters=[{
            'dataset_dir': ParameterValue(dataset_dir, value_type=str),
            'shuffle': ParameterValue(dataset_shuffle, value_type=bool),
            'status_topic': '/cell/board_at_stop',
        }],
    )
    # Board poses (gz -> ROS). cell_manager drives the belt and parks boards
    # directly over gz-transport (set_pose service and vacuum topics).
    board_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            *[f'/model/{v}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose'
              for v in ('board_ok', 'board_missing_pad', 'board_bridge')],
        ],
        output='screen',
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
            'board_id': ParameterValue(PythonExpression([
                "'' if '", inspection_source,
                "' == 'dataset' else 'factory-board'"]), value_type=str),
            'board_id_from_header': ParameterValue(
                PythonExpression(["'", inspection_source, "' == 'dataset'"]),
                value_type=bool),
            'image_topic': source_image_topic,
            'sharpness_scale': 20.0,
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
    cell = Node(
        package='fanuc_cr7ia_l_pipeline',
        executable='cell_manager.py',
        output='screen',
        parameters=[{
            'cycles': cycles,
            'board_variants': LaunchConfiguration('variants'),
            'inspection_hold': ParameterValue(
                LaunchConfiguration('inspection_hold'), value_type=float),
            'result_visible': ParameterValue(
                LaunchConfiguration('result_visible'), value_type=float),
            'decision_timeout': ParameterValue(
                LaunchConfiguration('decision_timeout'), value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('cycles', default_value='0',
                              description='0 = run forever'),
        DeclareLaunchArgument(
            'variants', default_value='board_ok,board_missing_pad,board_bridge',
            description='Comma-separated board variants cycled per run'),
        DeclareLaunchArgument(
            'inspection_hold', default_value='10.0',
            description='Minimum seconds the inspection result stays shown '
                        'while the board waits at the camera stop'),
        DeclareLaunchArgument(
            'result_delay', default_value='5.0',
            description='Seconds the PCB image is shown before the verdict '
                        'appears in the inspection panel'),
        DeclareLaunchArgument(
            'result_visible', default_value='4.0',
            description='Minimum seconds the verdict stays on the panel after '
                        'the decision (covers slow CPU inference)'),
        DeclareLaunchArgument(
            'decision_timeout', default_value='120.0',
            description='Seconds to wait for the inspection decision'),
        DeclareLaunchArgument(
            'inspection_view', default_value='annotated',
            description='Gazebo camera panel: annotated, raw or off'),
        DeclareLaunchArgument(
            'inspection_source', default_value='sim',
            description='Inspection image source: sim camera or dataset'),
        DeclareLaunchArgument(
            'dataset_dir', default_value='',
            description='Real PCB image directory for inspection_source:=dataset'),
        DeclareLaunchArgument(
            'dataset_shuffle', default_value='false',
            description='Shuffle dataset image order deterministically'),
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
        simulation,
        move_group,
        camera_bridge,
        inspection_viewer,
        dataset_feeder,
        board_bridge,
        inspection,
        decision,
        cell,
    ])

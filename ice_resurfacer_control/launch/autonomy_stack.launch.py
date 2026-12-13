import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    default_params_file = os.path.join(
        get_package_share_directory('ice_resurfacer_control'),
        'config',
        'mission_params.yaml',
    )

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock (/clock) across all autonomy nodes',
    )

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to centralized mission & site parameters YAML',
    )

    sim_time_dict = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}
    node_params = [params_file, sim_time_dict]

    # 1. Drive Bridge (Translates Twist to TwistStamped with Ackermann R_min guard)
    bridge_node = Node(
        package='ice_resurfacer_control',
        executable='drive_bridge_node',
        name='drive_bridge',
        parameters=node_params,
        output='log',
    )

    # 2. Conditioner Manager (Blade, augers, proportional water valve & tanks)
    conditioner_node = Node(
        package='ice_resurfacer_control',
        executable='conditioner_node',
        name='conditioner_manager',
        parameters=node_params,
        output='screen',
    )

    # 3. Master Autonomy Orchestrator (Mission State Machine)
    autonomy_node = Node(
        package='ice_resurfacer_control',
        executable='autonomy_node',
        name='Zamboni_AI',
        parameters=node_params,
        output='screen',
    )

    # 4. LiDAR Safety Monitor (Direction-aware curved corridor + static-map subtraction)
    safety_node = Node(
        package='ice_resurfacer_control',
        executable='obstacle_detection_node',
        name='obstacle_detection',
        parameters=node_params,
        output='screen',
    )

    # 5. Front + Rear LiDAR Merger
    scan_merger_node = Node(
        package='ice_resurfacer_control',
        executable='scan_merger',
        name='scan_merger',
        parameters=[sim_time_dict],
        output='screen',
    )

    # 6. Gazebo Camera Bridge
    camera_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        parameters=[sim_time_dict],
        output='screen',
    )

    # 7. YOLOv8 Vision Safety Layer
    vision_layer_node = Node(
        package='ice_resurfacer_control',
        executable='vision_node',
        name='yolo_vision',
        parameters=node_params,
        output='screen',
    )

    # 8. Localization & Path-Tracking Evaluator
    position_error_node = Node(
        package='ice_resurfacer_control',
        executable='position_error',
        name='position_error',
        parameters=node_params,
        output='screen',
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_params_file,
        bridge_node,
        conditioner_node,
        autonomy_node,
        safety_node,
        camera_bridge_node,
        vision_layer_node,
        scan_merger_node,
        position_error_node,
    ])

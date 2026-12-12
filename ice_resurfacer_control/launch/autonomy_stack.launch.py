from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock (/clock) across all autonomy nodes'
    )

    sim_time_param = [{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}]

    # 1. The Bridge (Translates Twist to TwistStamped)
    bridge_node = Node(
        package='ice_resurfacer_control',
        executable='drive_bridge_node',
        name='drive_bridge',
        parameters=sim_time_param,
        output='log' # Keeps the terminal clean, logs to a background file
    )

    # 2. The Conditioner (Handles hardware processes)
    conditioner_node = Node(
        package='ice_resurfacer_control',
        executable='conditioner_node',
        name='conditioner_manager',
        parameters=sim_time_param,
        output='screen' # Prints INFO logs to the terminal
    )

    # 3. The Master Node (Mission Control)
    autonomy_node = Node(
        package='ice_resurfacer_control',
        executable='autonomy_node',
        name='Zamboni_AI',
        parameters=sim_time_param,
        output='screen' # Prints your Phase tracking to the terminal
    )

    safety_node = Node(
        package='ice_resurfacer_control', 
        executable='obstacle_detection_node', 
        name='obstacle_detection',
        parameters=sim_time_param,
        output='screen' 
    )

    scan_merger_node = Node(
        package='ice_resurfacer_control',
        executable='scan_merger',
        name='scan_merger',
        parameters=sim_time_param,
        output='screen'
    )

    camera_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'
        ],
        parameters=sim_time_param,
        output='screen'
    )

    vision_layer_node = Node(
        package='ice_resurfacer_control',
        executable='vision_node',
        name='yolo_vision',
        parameters=sim_time_param,
        output='screen'
    )

    position_error_node = Node(
        package='ice_resurfacer_control',
        executable='position_error',
        name='position_error',
        parameters=sim_time_param,
        output='screen'
    )

    return LaunchDescription([
        declare_use_sim_time,
        bridge_node,
        conditioner_node,
        autonomy_node,
        safety_node,
        camera_bridge_node,
        vision_layer_node,
        scan_merger_node,
        position_error_node
    ])
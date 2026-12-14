import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # PATHS
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_ice_gazebo = get_package_share_directory('ice_resurfacer_gazebo')
    pkg_ice_description = get_package_share_directory('ice_resurfacer_description')
    pkg_ice_nav = get_package_share_directory('ice_resurfacer_nav') 
    gazebo_resource_path = os.path.dirname(pkg_ice_description)

    if 'GZ_SIM_RESOURCE_PATH' in os.environ:
        os.environ['GZ_SIM_RESOURCE_PATH'] += os.path.pathsep + gazebo_resource_path
    else:
        os.environ['GZ_SIM_RESOURCE_PATH'] = gazebo_resource_path

    clean_gui = LaunchConfiguration('clean_gui')
    declare_clean_gui = DeclareLaunchArgument(
        'clean_gui',
        default_value='true',
        description='Use minimal uncluttered Gazebo GUI config (set false for full editor toolbar)',
    )

    world_file = os.path.join(pkg_ice_gazebo, 'worlds', 'icehall_260622.sdf')
    gui_config_file = os.path.join(pkg_ice_gazebo, 'config', 'demo_gui.config')
    gz_args_expr = PythonExpression([
        "'-r --gui-config " + gui_config_file + " " + world_file + "' if '",
        clean_gui,
        "'.lower() == 'true' else '-r " + world_file + "'",
    ])

    # GAZEBO SIMULATION
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args_expr}.items(),
    )

    # Preset elevated wide follow camera offset for Gazebo CameraTracking
    # (applies whenever you right-click ice_resurfacer -> Follow)
    set_gazebo_follow_offset = TimerAction(
        period=6.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'gz', 'service',
                    '-s', '/gui/follow/offset',
                    '--reqtype', 'gz.msgs.Vector3d',
                    '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '5000',
                    '--req', 'x: -10.0, y: 0.0, z: 10.0',
                ],
                output='screen',
            )
        ],
    )

    # ROBOT DESCRIPTION
    xacro_file = os.path.join(pkg_ice_description, 'urdf', 'ice_resurfacer4.urdf.xacro')
    robot_desc = Command(['xacro ', xacro_file])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]
    )

    # SPAWN THE ROBOT
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'ice_resurfacer',
            '-z', '0.1',
            '-y', '-10.25',
            '-x', '-34.5'
        ],
        output='screen'
    ) 

    # spawn_entity = Node(
    #     package='ros_gz_sim',
    #     executable='create',
    #     arguments=[
    #         '-topic', 'robot_description',
    #         '-name', 'ice_resurfacer',
    #         '-x', '-24.9185', 
    #         '-y', '-5.5665', 
    #         '-z', '1.4',       # Dropped to 0.1m so it doesn't slam into the ice from 1.5m
    #         '-R', '0.0',       # Roll
    #         '-P', '0.0',       # Pitch
    #         '-Y', '-1.918'     # Yaw (Calculated from your quaternion)
    #     ],
    #     output='screen'
    # )



    # SENSOR BRIDGE (Clock, Lidar, IMU)
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='sensor_parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', 
            '/scan_front@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/scan_rear@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan', 
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'
        ],
        output='screen'
    )

    # ODOMETRY BRIDGE
    gz_odom_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='odom_parameter_bridge',
        arguments=['/model/ice_resurfacer/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
        remappings=[('/model/ice_resurfacer/odometry', '/ground_truth_pose')],
        output='screen'
    )

    # tf_base_footprint = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint']
    # )
    
    # STATIC TF BRIDGE
    # tf_map_odom = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     arguments=['-34.5', '-10.25', '0', '0', '0', '0', 'map', 'odom'] 
    # )

    # MAP SERVER
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[
            {'yaml_filename': os.path.join(pkg_ice_nav, 'maps', 'rink_map_2cm.yaml')},
            {'use_sim_time': True}  # <-- Add this line
        ]
    )
    
    lifecycle_manager_map = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},   
            {'node_names': ['map_server', 'amcl']}]
    )

    # CONTROLLER SPAWNERS
    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    ackermann_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ackermann_steering_controller", "--controller-manager", "/controller_manager"],
    )

    conditioner_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["conditioner_controller"],
        output="screen",
    )

    # EKF NODE
    ekf_config_path = os.path.join(
        pkg_ice_description,
        'config',
        'ekf.yaml'
    )

    start_ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path, {'use_sim_time': True}]
    )

    # NAV2 BRINGUP
    nav2_params_path = os.path.join(
        pkg_ice_nav,
        'config',
        'nav2_params.yaml'
    )

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[nav2_params_path]
    )
    
    start_nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': nav2_params_path
        }.items()
    )

    return LaunchDescription([
        declare_clean_gui,
        gazebo,
        set_gazebo_follow_offset,
        robot_state_publisher,
        spawn_entity,
        sensor_bridge,
        gz_odom_bridge,      
        #tf_map_odom,         
        map_server,          
        lifecycle_manager_map, 
        diff_drive_spawner,  
        ackermann_spawner,
        conditioner_spawner,    
        start_ekf_node,
        start_nav2_cmd,
        amcl_node
        # tf_base_footprint
        #static_transform_publisher
    ])
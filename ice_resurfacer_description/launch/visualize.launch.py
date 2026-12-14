import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('ice_resurfacer_description')

    demo = LaunchConfiguration('demo')
    declare_demo = DeclareLaunchArgument(
        'demo',
        default_value='false',
        description='Launch clean demo.rviz layout instead of fullstack.rviz',
    )

    fullstack_cfg = os.path.join(pkg_share, 'rviz', 'fullstack.rviz')
    demo_cfg = os.path.join(pkg_share, 'rviz', 'demo.rviz')
    config_file = PythonExpression([
        "'" + demo_cfg + "' if '",
        demo,
        "'.lower() == 'true' else '" + fullstack_cfg + "'",
    ])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=['-d', config_file],
    )

    return LaunchDescription([
        declare_demo,
        rviz,
    ])
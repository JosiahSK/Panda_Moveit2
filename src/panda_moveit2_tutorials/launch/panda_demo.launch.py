from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the official Panda MoveIt 2 demo (move_group, RViz, robot_state_publisher, controllers)."""

    rviz_tutorial_arg = DeclareLaunchArgument(
        'rviz_tutorial',
        default_value='False',
        description='Use empty RViz config if True, full MotionPlanning config if False',
    )

    ros2_control_hardware_type_arg = DeclareLaunchArgument(
        'ros2_control_hardware_type',
        default_value='mock_components',
        description='ROS 2 control hardware interface type [mock_components, isaac]',
    )

    panda_demo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('moveit_resources_panda_moveit_config'),
                'launch',
                'demo.launch.py',
            ])
        ),
        launch_arguments={
            'rviz_tutorial': LaunchConfiguration('rviz_tutorial'),
            'ros2_control_hardware_type': LaunchConfiguration('ros2_control_hardware_type'),
        }.items(),
    )

    return LaunchDescription([
        rviz_tutorial_arg,
        ros2_control_hardware_type_arg,
        panda_demo_launch,
    ])

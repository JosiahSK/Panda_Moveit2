from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """
    Launch the Franka Panda MoveIt 2 Pick & Place tutorial.

    Supports both:
    - Single-command launch (default `start_demo:=true`): starts `panda_demo.launch.py`,
      waits until controllers and `/move_action` are ready, then starts `pick_and_place`.
    - Two-terminal launch (`start_demo:=false`): attaches to an already running
      `panda_demo.launch.py`, verifies readiness, and runs `pick_and_place`.
    """

    start_demo_arg = DeclareLaunchArgument(
        'start_demo',
        default_value='true',
        description='Also start panda_demo.launch.py (RViz + move_group + ros2_control)',
    )
    rviz_tutorial_arg = DeclareLaunchArgument(
        'rviz_tutorial',
        default_value='False',
        description='Use empty RViz config if True, full MotionPlanning config if False',
    )
    hardware_type_arg = DeclareLaunchArgument(
        'ros2_control_hardware_type',
        default_value='mock_components',
        description='ROS 2 control hardware interface type [mock_components, isaac]',
    )
    wait_timeout_arg = DeclareLaunchArgument(
        'wait_timeout',
        default_value='45.0',
        description='Maximum seconds to wait for MoveIt and Panda controllers to become active',
    )

    panda_demo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('panda_moveit2_tutorials'),
                'launch',
                'panda_demo.launch.py',
            ])
        ),
        condition=IfCondition(LaunchConfiguration('start_demo')),
        launch_arguments={
            'rviz_tutorial': LaunchConfiguration('rviz_tutorial'),
            'ros2_control_hardware_type': LaunchConfiguration('ros2_control_hardware_type'),
        }.items(),
    )

    wait_ready_node = Node(
        package='panda_moveit2_tutorials',
        executable='wait_for_moveit',
        name='wait_for_moveit',
        output='screen',
        arguments=['--timeout', LaunchConfiguration('wait_timeout')],
    )

    pick_and_place_node = Node(
        package='panda_moveit2_tutorials',
        executable='pick_and_place',
        name='pick_and_place',
        output='screen',
    )

    def _launch_after_ready(event, _context):
        if event.returncode != 0:
            return [
                LogInfo(msg='[ERROR] Panda MoveIt demo did not become ready; aborting pick_and_place.'),
                Shutdown(reason='MoveIt readiness check failed'),
            ]
        return [pick_and_place_node]

    start_after_ready = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_ready_node,
            on_exit=_launch_after_ready,
        )
    )

    return LaunchDescription([
        start_demo_arg,
        rviz_tutorial_arg,
        hardware_type_arg,
        wait_timeout_arg,
        panda_demo_launch,
        wait_ready_node,
        start_after_ready,
    ])

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():

    package_name = 'pick_and_place_description'

    package_path = get_package_share_directory(package_name)

    urdf_file = os.path.join(
        package_path, 'urdf', 'robot.urdf'
    )

    world_file = os.path.join(
        package_path, 'worlds', 'empty.world'
    )

    controllers_file = os.path.join(
        package_path, 'config', 'controllers.yaml'
    )

    with open(urdf_file, 'r', encoding='utf-8') as file:
        robot_description = file.read()

    robot_description = robot_description.replace(
        '/home/maria-magdy/ros2_ws_lab3/install/pick_and_place_description/share/pick_and_place_description/config/controllers.yaml',
        controllers_file,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'-r {world_file}'
        }.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'pick_and_place_arm',
            '-x', '0',
            '-y', '0',
            '-z', '0'
        ],
        output='screen'
    )
    spawn_gripper_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )
    spawn_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    spawn_arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_robot,

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_robot,
                on_exit=[spawn_joint_state_broadcaster]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_joint_state_broadcaster,
                on_exit=[spawn_arm_controller]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_arm_controller,
                on_exit=[spawn_gripper_controller]
            )
        )
    ])
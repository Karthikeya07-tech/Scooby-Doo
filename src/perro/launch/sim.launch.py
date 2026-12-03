import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    UnsetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    perro_share = get_package_share_directory('perro')
    gazebo_share = get_package_share_directory('ros_gz_sim')
    model_path = os.path.join(perro_share, 'urdf', 'perro.urdf.xacro')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items(),
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/model/perro/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {
                'robot_description': ParameterValue(
                    Command(['xacro ', model_path]), value_type=str
                ),
                'use_sim_time': True,
            }
        ],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic',
            'robot_description',
            '-name',
            'perro',
            '-z',
            '0.20',
        ],
        output='screen',
    )

    spawn_controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'forward_position_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '120',
        ],
        output='screen',
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'gz_args',
                default_value='-r -v 3 empty.sdf',
                description='Arguments passed to Gazebo Sim.',
            ),
            SetEnvironmentVariable(
                name='GZ_SIM_RESOURCE_PATH',
                value=[
                    os.path.dirname(perro_share),
                    os.pathsep,
                    EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
                ],
            ),
            # Avoid loading incompatible GTK libraries inherited from Snap VS Code.
            UnsetEnvironmentVariable(name='GTK_PATH'),
            UnsetEnvironmentVariable(name='GTK_EXE_PREFIX'),
            UnsetEnvironmentVariable(name='GTK_MODULES'),
            UnsetEnvironmentVariable(name='GTK3_MODULES'),
            UnsetEnvironmentVariable(name='GDK_PIXBUF_MODULEDIR'),
            UnsetEnvironmentVariable(name='GDK_PIXBUF_MODULE_FILE'),
            UnsetEnvironmentVariable(name='GTK_IM_MODULE_FILE'),
            gazebo,
            clock_bridge,
            robot_state_publisher,
            spawn_robot,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_robot,
                    on_exit=[spawn_controllers],
                )
            ),
        ]
    )

# Brings up the FR3 plus the trocar-referenced twist controller.
#
#   ros2 launch laparo_twist_controller laparo_twist.launch.py robot_ip:=172.16.0.3
#
# The trocar frame is captured the moment the controller activates, so have the
# instrument already inserted 10 cm into the trocar before launching.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_nodes(context):
    namespace = LaunchConfiguration('namespace').perform(context)
    controllers_yaml = LaunchConfiguration('controllers_yaml').perform(context)

    franka = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare('franka_bringup'), 'launch', 'franka.launch.py']
                )
            ]
        ),
        launch_arguments={
            'robot_type': 'fr3',
            'arm_prefix': LaunchConfiguration('arm_prefix').perform(context),
            'namespace': namespace,
            'robot_ip': LaunchConfiguration('robot_ip').perform(context),
            'load_gripper': 'false',
            'use_fake_hardware': LaunchConfiguration('use_fake_hardware').perform(context),
            'controllers_yaml': controllers_yaml,
        }.items(),
    )

    spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        arguments=['laparo_twist_controller', '--controller-manager-timeout', '30'],
        output='screen',
    )

    return [franka, spawner]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'robot_ip',
                default_value='172.16.0.3',
                description='Hostname or IP address of the FR3 (left arm).',
            ),
            DeclareLaunchArgument(
                'arm_prefix',
                default_value='',
                description='Prefix for the arm hardware interfaces. Must match the controller.',
            ),
            DeclareLaunchArgument(
                'namespace', default_value='', description='ROS namespace for the robot.'
            ),
            DeclareLaunchArgument(
                'use_fake_hardware',
                default_value='false',
                description='Run against mock hardware instead of the real arm.',
            ),
            DeclareLaunchArgument(
                'controllers_yaml',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare('laparo_twist_controller'),
                        'config',
                        'laparo_controllers.yaml',
                    ]
                ),
                description='Override the controller manager configuration file.',
            ),
            OpaqueFunction(function=generate_nodes),
        ]
    )

# SINGLE-ARM bring-up in joint velocity mode.
#
#   ros2 launch laparo_twist_controller laparo_joint.launch.py                 # left arm only
#   ros2 launch laparo_twist_controller laparo_joint.launch.py arms:=right
#   ros2 launch laparo_twist_controller laparo_joint.launch.py teleop:=false   # arm only
#
# SINCE 2026-08-15 THIS IS NOT "THE JOINT-VELOCITY LAUNCH" ANY MORE.
# laparo_dual.launch.py defaults to the joint-velocity controller, so for both
# arms just use that. What this file is still good for is the SINGLE-ARM case:
# `arms` defaults to `left`, and the controller is pinned explicitly rather than
# inherited, so working on one instrument does not depend on what the default
# happens to be that week.
#
#   both arms, joint velocity   ros2 launch ... laparo_dual.launch.py
#   one arm,   joint velocity   ros2 launch ... laparo_joint.launch.py
#   rollback to Cartesian       ros2 launch ... laparo_cartesian.launch.py
#
# It is laparo_dual.launch.py with arguments pre-set rather than a second copy of
# it, so the bring-ups cannot drift apart in the parts that have nothing to do
# with the IK (robot IPs, namespaces, the world TF, the jaw nodes).
#
# The task control law -- gains, filters, braking, roll budget, governor -- is
# the SAME as the Cartesian controller's, and config/laparo_joint_teleop.yaml
# carries the same values as config/laparo_teleop.yaml. Change one, change both.
#
# use_fake_hardware is NOT supported: the IK needs the robot_model and
# robot_state interfaces and mock hardware does not export them. The launch
# refuses rather than failing at controller activation.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

_PASS_THROUGH = ('arms', 'left_robot_ip', 'right_robot_ip', 'controllers_yaml',
                 'teleop', 'jaws', 'publish_world_tf')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'arms', default_value='left',
            description="Which arms to bring up: 'left', 'right' or 'left,right'. Defaults to "
                        "the gripper arm alone, which is what is currently rigged.",
        ),
        DeclareLaunchArgument('left_robot_ip', default_value='172.16.0.3',
                              description='FR3 carrying the gripper.'),
        DeclareLaunchArgument('right_robot_ip', default_value='172.16.0.2',
                              description='FR3 carrying the cutter.'),
        DeclareLaunchArgument(
            'controllers_yaml',
            default_value=PathJoinSubstitution([
                FindPackageShare('laparo_twist_controller'),
                'config', 'laparo_joint_teleop.yaml']),
            description='Controller manager configuration. Must declare '
                        'laparo_joint_velocity_controller and carry its parameter block.',
        ),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='Also start a touch_teleop_node per arm.'),
        DeclareLaunchArgument('jaws', default_value='true',
                              description='Also start a jaw_touch_node per arm.'),
        DeclareLaunchArgument('publish_world_tf', default_value='true',
                              description='Publish world -> <arm>_fr3_link0. Visualisation only.'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('laparo_twist_controller'),
                                      'launch', 'laparo_dual.launch.py'])
            ]),
            launch_arguments=(
                [('controller', 'laparo_joint_velocity_controller'),
                 ('use_fake_hardware', 'false')]
                + [(name, LaunchConfiguration(name)) for name in _PASS_THROUGH]
            ),
        ),
    ])

# Bring-up on the OLDER Cartesian-velocity controller.
#
#   ros2 launch laparo_twist_controller laparo_cartesian.launch.py
#   ros2 launch laparo_twist_controller laparo_cartesian.launch.py arms:=left
#
# This is what `laparo_dual.launch.py` did by default before 2026-08-15. It is
# kept as one command, not as a set of arguments to remember, because it is the
# ROLLBACK: if the joint-velocity controller misbehaves on the rig, this is the
# way back to the configuration that has hardware history behind it, and nobody
# should have to reconstruct two argument values under time pressure.
#
# What you give up by coming back here: the redundant degree of freedom. In
# Cartesian velocity mode the firmware pins the elbow at whatever it was when
# control started (LAPARO_CONTROL_HANDOFF.md 6b), so joints drift toward their
# stops over a session and the joint-limit governor fades the command out when
# they arrive. It prevents; it cannot recover. Everything else -- the RCM servo,
# the gains, the filters, the roll budget, the teleop -- is identical, because
# the joint-velocity controller was built as a transcription of this one.
#
# The teleop and park scripts default to the joint-velocity controller's node
# name now, so this file passes `--controller` explicitly to both.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

_PASS_THROUGH = ('arms', 'left_robot_ip', 'right_robot_ip', 'teleop', 'jaws',
                 'publish_world_tf', 'use_fake_hardware')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'arms', default_value='left,right',
            description="Which arms to bring up: 'left', 'right' or 'left,right'.",
        ),
        DeclareLaunchArgument('left_robot_ip', default_value='172.16.0.3',
                              description='FR3 carrying the gripper.'),
        DeclareLaunchArgument('right_robot_ip', default_value='172.16.0.2',
                              description='FR3 carrying the cutter.'),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='Also start a touch_teleop_node per arm.'),
        DeclareLaunchArgument('jaws', default_value='true',
                              description='Also start a jaw_touch_node per arm.'),
        DeclareLaunchArgument('publish_world_tf', default_value='true',
                              description='Publish world -> <arm>_fr3_link0. Visualisation only.'),
        DeclareLaunchArgument(
            'use_fake_hardware', default_value='false',
            description='Mock hardware. Supported here (unlike the joint-velocity bring-up), '
                        'though the joint-limit governor still needs the real robot_model / '
                        'robot_state interfaces that mock does not export.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('laparo_twist_controller'),
                                      'launch', 'laparo_dual.launch.py'])
            ]),
            launch_arguments=(
                [('controller', 'laparo_twist_controller'),
                 ('controllers_yaml',
                  PathJoinSubstitution([FindPackageShare('laparo_twist_controller'),
                                        'config', 'laparo_teleop.yaml']))]
                + [(name, LaunchConfiguration(name)) for name in _PASS_THROUGH]
            ),
        ),
    ])

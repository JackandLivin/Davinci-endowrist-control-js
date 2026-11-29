# Bimanual bring-up: both FR3s, both trocar controllers, both Touch styluses,
# both instrument servos.
#
#   ros2 launch laparo_twist_controller laparo_dual.launch.py
#   ros2 launch laparo_twist_controller laparo_dual.launch.py arms:=left    # one arm
#   ros2 launch laparo_twist_controller laparo_dual.launch.py teleop:=false # arms only
#
# WHICH CONTROLLER (changed 2026-08-15)
# -------------------------------------
# The default is now `laparo_joint_velocity_controller`, which writes the seven
# joint velocities and solves the IK in the controller. That is what makes the
# redundant degree of freedom steerable -- manipulability, elbow-up, and joints
# that keep away from their stops. The Cartesian-velocity controller this file
# used to spawn is still here and still works; the elbow is simply frozen in
# that mode (LAPARO_CONTROL_HANDOFF.md 6b). To go back:
#
#   ros2 launch laparo_twist_controller laparo_cartesian.launch.py
#
# `controller` and `controllers_yaml` must agree, and generate_nodes() refuses
# the run if they do not -- a mismatch otherwise activates cleanly and silently
# drops every tuned parameter back to its C++ default.
#
# BEFORE LAUNCHING: both instruments must already be inserted ~10 cm into their
# trocars. Each controller freezes its own trocar frame the moment it activates,
# from wherever that arm's tip happens to be.
#
# Structure
# ---------
# One franka.launch.py per arm, each in its own ROS namespace, so the two arms
# are independent processes: a reflex on one does not take the other down. Each
# gets its own controller_manager running its own 1 kHz loop.
#
# The namespace and the arm prefix are deliberately THE SAME STRING ("left" /
# "right"). The prefix disambiguates hardware interface and TF names inside the
# shared graph (left_fr3_link0, left_vx/cartesian_velocity, ...); the namespace
# disambiguates nodes, topics and services. They must agree because the
# controller reaches franka's parameter services by a relative name — see the
# INVARIANT note in config/laparo_teleop.yaml.
#
# What each arm is
# ----------------
#   left   172.16.0.3   gripper   flange->tip 517 mm   NE_T_EE z -0.317
#   right  172.16.0.2   cutter    flange->tip 517 mm   NE_T_EE z -0.317
#
# Both tools measure 517 mm since the 2026-09-03 instrument swap. That is a fact
# about the hardware on the bench today, NOT a rule: replace one and they diverge
# again, so the values stay per-arm. They live in config/laparo_teleop.yaml, keyed
# by namespace, not here.

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Per-arm facts that are not control parameters. Everything the control law
# needs is in the YAML; this table is only about which physical thing is where.
#
# `shm` is the touch_bridge block, and it is the ONLY thing deciding which
# stylus flies which arm — not the cables, not the USB ports, not the device
# names. If the arms come up swapped, that is the knob (see
# Rosota-Simulator/tools/which_touch.py).
#
# `servo_key` indexes Actuated_Laparo/servo_control/devices.json, which holds
# each instrument's board serial number and its measured jaw travel. The two
# travels do not overlap (gripper 269-301 deg, cutter 223-246 deg), which is
# what lets the jaw node refuse a swapped board instead of driving one
# instrument onto the other's hard stop.
ARMS = {
    'left': dict(
        robot_ip='172.16.0.3',
        shm='touch_bridge',
        servo_key='left',
        # Simulator cell (Rosota-Simulator/SURGICAL_CELL.md "Layout"): two FR3
        # bases 0.90 m apart along X, symmetric about X = 0, on the base line
        # y = -0.343, both yawed +90 deg. Table top IS the base plane, z = 0.
        base_xyz='-0.45 -0.343 0.0',
        base_rpy='0 0 1.5707963',
    ),
    'right': dict(
        robot_ip='172.16.0.2',
        shm='touch_bridge_right',
        servo_key='right',
        base_xyz='0.45 -0.343 0.0',
        base_rpy='0 0 1.5707963',
    ),
}


def generate_nodes(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    requested = [a.strip() for a in get('arms').split(',') if a.strip()]
    unknown = [a for a in requested if a not in ARMS]
    if unknown:
        raise RuntimeError(
            f"arms:={get('arms')!r} names {unknown}, but this rig has "
            f"{sorted(ARMS)}. One arm is spelled 'arms:=left'.")
    if not requested:
        raise RuntimeError("arms:= is empty; give at least one of " + str(sorted(ARMS)))

    controllers_yaml = get('controllers_yaml')
    controller = get('controller')
    use_fake_hardware = get('use_fake_hardware')
    want_teleop = get('teleop').lower() == 'true'
    want_jaws = get('jaws').lower() == 'true'
    want_world_tf = get('publish_world_tf').lower() == 'true'

    if use_fake_hardware.lower() == 'true' and controller == 'laparo_joint_velocity_controller':
        raise RuntimeError(
            "laparo_joint_velocity_controller solves the IK itself, so it needs the "
            "robot_model / robot_state interfaces. Mock hardware does not export them, "
            "so use_fake_hardware:=true cannot work with it.")

    # The controller and the YAML have to agree. They are separate arguments, so
    # changing one and forgetting the other is easy -- and it fails QUIETLY: the
    # spawner finds the controller type declared, activates it, and every tuned
    # parameter silently falls back to its C++ default because the file has no
    # block under that node name. That is a differently-tuned arm, not an error
    # message. Refuse instead.
    try:
        with open(controllers_yaml, encoding='utf-8') as handle:
            yaml_text = handle.read()
    except OSError as error:
        raise RuntimeError(f"cannot read controllers_yaml {controllers_yaml!r}: {error}") from error
    if f'{controller}:' not in yaml_text:
        raise RuntimeError(
            f"controllers_yaml {controllers_yaml!r} has no parameter block for "
            f"controller:={controller!r}. Every tuned value would fall back to its C++ "
            f"default without saying so. Pair laparo_joint_velocity_controller with "
            f"config/laparo_joint_teleop.yaml, laparo_twist_controller with "
            f"config/laparo_teleop.yaml.")

    stagger = float(get('stagger') or 0.0)
    controller_delay = float(get('controller_delay') or 0.0)
    pin_cores = [c.strip() for c in (get('pin_cores') or '').split(',') if c.strip()]

    actions = []
    for idx, arm in enumerate(requested):
        cfg = ARMS[arm]
        ip = get(f'{arm}_robot_ip') or cfg['robot_ip']
        # Everything for THIS arm is collected here first, then either appended
        # directly or wrapped in a TimerAction -- see `stagger` below.
        per_arm = []

        # ⭐ CPU AFFINITY. This box boots with isolcpus=6,7, which takes those
        # cores OUT of the general scheduler: without this, both arms' 1 kHz FCI
        # loops land on the shared P-cores or the E-cores at 8-15, beside the
        # browser. `taskset -c 6 ros2 launch ...` cannot express "left on 6,
        # right on 7" from one command, so the affinity is applied per arm after
        # the node exists. See scripts/pin_control_node.py.
        if pin_cores:
            per_arm.append(
                Node(
                    package='laparo_twist_controller',
                    executable='pin_control_node.py',
                    name=f'pin_{arm}',
                    arguments=['--namespace', arm,
                               '--cpu', pin_cores[idx % len(pin_cores)]],
                    output='screen',
                )
            )

        per_arm.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution(
                        [FindPackageShare('franka_bringup'), 'launch', 'franka.launch.py'])
                ]),
                launch_arguments={
                    'robot_type': 'fr3',
                    # namespace == arm_prefix. See the module docstring.
                    'arm_prefix': arm,
                    'namespace': arm,
                    'robot_ip': ip,
                    'load_gripper': 'false',
                    'use_fake_hardware': use_fake_hardware,
                    'controllers_yaml': controllers_yaml,
                }.items(),
            )
        )
        # ⚠ DELAYED ON PURPOSE, and this is the fix for the dual-arm launch.
        #
        # Activating this controller claims the joint-velocity command
        # interfaces, which makes franka_hardware start a `Move`. From that
        # instant the FCI wants a command every 1 ms with tight jitter. Spawned
        # immediately, it starts DURING the launch's own busiest moment -- two
        # xacro parses, two robot_state_publishers, eight spawners -- and the
        # robot answers with `communication_constraints_violation`, which drops
        # the hardware and takes the state interfaces with it. The observed
        # failure is then reported as "State interface 'left_fr3/robot_state'
        # does not exist", which is the consequence, not the cause.
        #
        # Waiting lets the broadcasters come up and the startup burst finish
        # before any motion generator exists. 0 restores the old behaviour.
        spawn_controller = Node(
            package='controller_manager',
            executable='spawner',
            namespace=arm,
            arguments=[controller, '--controller-manager-timeout', '60'],
            output='screen',
        )
        per_arm.append(
            TimerAction(period=controller_delay, actions=[spawn_controller])
            if controller_delay > 0.0 else spawn_controller
        )

        if want_world_tf:
            # VISUALISATION ONLY. Nothing in the control law reads this: each
            # arm servos entirely in its own base frame and captures its own
            # trocar there, so a wrong number here misdraws rviz and cannot
            # misdrive a robot. It exists so both arms hang off one `world` and
            # the 0.90 m separation is visible.
            per_arm.append(
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name=f'{arm}_base_tf',
                    arguments=(cfg['base_xyz'].split() + cfg['base_rpy'].split()
                               + ['world', f'{arm}_fr3_link0']),
                    output='log',
                )
            )

        if want_teleop:
            per_arm.append(
                Node(
                    package='laparo_twist_controller',
                    executable='touch_teleop_node.py',
                    name='touch_teleop',
                    namespace=arm,
                    # The teleop builds its topic names from the controller name,
                    # so it has to be told which one was spawned.
                    arguments=['--arm', arm, '--controller', controller],
                    output='screen',
                )
            )

        if want_jaws:
            # jaw_topic_command opens ~/jaw_command so latency_excite.py can drive
            # the jaws with a sine instead of the white button's on/off. It also
            # lets the node start with no stylus at all, which a swept-sine run
            # has. Off by default: this servo closes on tissue, and a topic is
            # reachable by anything on the graph.
            # How far the white button opens THIS arm's jaws. jaw_button_open, when it is
            # given, is for both jaws as before. Left empty (the default since 2026-11-27),
            # each arm takes its own jaw_button_open_<arm>: the two servos leave the jaws
            # shut over different first parts of their travel (left about 46 %, right
            # about 30 %), so one fraction cannot open both jaws to the same angle.
            button_open = (get('jaw_button_open').strip()
                           or get(f'jaw_button_open_{arm}').strip())
            if not button_open:
                raise RuntimeError(
                    f"no button opening for the {arm} jaws: give jaw_button_open:=<fraction> "
                    f"or jaw_button_open_{arm}:=<fraction> (0 < fraction <= 1)")
            jaw_args = ['--arm', cfg['servo_key'],
                        '--feedback-rate', get('jaw_feedback_rate'),
                        # The jaws run on the travel calibration's own measured
                        # extremes. jaw_margin holds off each end in DEGREES (0 =
                        # straight through), jaw_backoff is how far a stall retreats
                        # before the travel limit is set there. Exposed here rather
                        # than left to the node's defaults so a session can change
                        # them without editing code.
                        '--jaw-range', get('jaw_range'),
                        '--jaw-margin', get('jaw_margin'),
                        '--jaw-backoff', get('jaw_backoff'),
                        # What the white button does: how far it opens, and how
                        # long a press or a release takes along half a cosine.
                        '--button-open', button_open,
                        '--button-ease', get('jaw_button_ease')]
            if get('jaw_topic_command').lower() == 'true':
                jaw_args.append('--allow-topic-command')
            per_arm.append(
                Node(
                    package='laparo_twist_controller',
                    executable='jaw_touch_node.py',
                    name='jaw_touch',
                    namespace=arm,
                    arguments=jaw_args,
                    output='screen',
                )
            )

        # ⭐ STAGGER. Two arms brought up together double the startup burst and
        # put both 1 kHz loops into it at once. Starting the second arm after
        # the first has settled is what the two-terminal recipe achieves by
        # hand (`FR3_workstation_setup_MUST_READ.md` §5.2, "두 팔 = 별도
        # 프로세스"); this reproduces it from a single command. 0 disables it.
        offset = stagger * idx
        actions.append(TimerAction(period=offset, actions=per_arm)
                       if offset > 0.0 else per_arm)

    # TimerAction wants a flat action list; a nested list is not one.
    flat = []
    for a in actions:
        flat.extend(a) if isinstance(a, list) else flat.append(a)
    return flat


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'arms',
            default_value='left,right',
            description="Which arms to bring up: 'left', 'right' or 'left,right'.",
        ),
        DeclareLaunchArgument(
            'left_robot_ip', default_value='172.16.0.3',
            description='FR3 carrying the gripper.',
        ),
        DeclareLaunchArgument(
            'right_robot_ip', default_value='172.16.0.2',
            description='FR3 carrying the cutter.',
        ),
        DeclareLaunchArgument(
            'controllers_yaml',
            default_value=PathJoinSubstitution([
                FindPackageShare('laparo_twist_controller'), 'config',
                'laparo_joint_teleop.yaml']),
            description='Controller manager configuration. Must declare `controller` and carry '
                        'the /left and /right blocks. Pair laparo_joint_teleop.yaml with '
                        'laparo_joint_velocity_controller (the default) and laparo_teleop.yaml '
                        'with laparo_twist_controller -- a mismatch spawns a controller whose '
                        'parameter block is not in the file, so it silently runs on C++ defaults.',
        ),
        DeclareLaunchArgument(
            'controller', default_value='laparo_joint_velocity_controller',
            description="Which controller to spawn per arm. Default since 2026-08-15 is "
                        "'laparo_joint_velocity_controller': it writes the seven joint "
                        "velocities and solves the IK here, which is what makes the elbow "
                        "steerable. 'laparo_twist_controller' is the older Cartesian-velocity "
                        "one that leaves the IK to the firmware -- it still works, but the "
                        "elbow is frozen there. Switching this ALSO needs the matching "
                        "controllers_yaml; laparo_cartesian.launch.py sets both.",
        ),
        DeclareLaunchArgument(
            'use_fake_hardware', default_value='false',
            description='Mock hardware. Note the joint-limit governor needs the real '
                        'robot_model/robot_state interfaces, which mock does not export.',
        ),
        DeclareLaunchArgument(
            'teleop', default_value='true',
            description='Also start a touch_teleop_node per arm.',
        ),
        DeclareLaunchArgument(
            'jaws', default_value='true',
            description='Also start a jaw_touch_node per arm (white button -> open).',
        ),
        DeclareLaunchArgument(
            'jaw_topic_command', default_value='false',
            description='Let ~/jaw_command drive the jaws as a CONTINUOUS open '
                        'fraction, not just the white button on/off. Needed for '
                        "latency_excite.py's swept-sine jaw segments, and it also lets "
                        'the jaw node run with no stylus present. The white button is '
                        'OR-ed on the opening side, so it can always release the jaws '
                        'and can never be overridden into closing them.',
        ),
        DeclareLaunchArgument(
            'jaw_range', default_value='0,1',
            description="MIN,MAX open fraction actually sent to the jaw servos. "
                        "Full travel by default: the endpoints now come from "
                        "servo_calib_<tool>.json's measured extremes, so shortening "
                        "the reach belongs in jaw_margin (degrees), not in a "
                        "fraction here. Kept for a swept-sine run needing a "
                        "sub-range."),
        DeclareLaunchArgument(
            'jaw_margin', default_value='0.0',
            description="Degrees held off EACH measured extreme before the jaws are "
                        "commanded there. 0 sends the measured travel straight "
                        "through, overriding the margin recorded in "
                        "servo_calib_<tool>.json -- that margin stays in the file "
                        "for the GUI. Raise it if the open end parks on its stop."),
        DeclareLaunchArgument(
            'jaw_backoff', default_value='1.0',
            description="Degrees the jaws retreat from a stall before the travel "
                        "limit is set there. A stall no longer cuts torque: it "
                        "limits travel that way and keeps the grip, so a jam costs "
                        "aperture rather than the episode. 0 freezes them exactly "
                        "where they stopped, which leaves the servo loaded."),
        DeclareLaunchArgument(
            'jaw_button_open', default_value='',
            description="How far the held white button opens BOTH jaws, as a fraction "
                        "of each servo's travel (1.0 = fully, as it was until "
                        "2026-11-20; 0.5 was the default until 2026-11-27 and opened "
                        "the gripper to 8 degrees and the cutter to 30). Empty, the "
                        "default: each jaw takes jaw_button_open_left / "
                        "jaw_button_open_right. The opening a policy or the console "
                        "sends on ~/jaw_command is not limited by any of them."),
        DeclareLaunchArgument(
            'jaw_button_open_left', default_value='0.542',
            description="The left gripper's own button opening, used when "
                        "jaw_button_open is empty. 0.542 of the servo's travel is "
                        "15.6 degrees between the jaws: what the rollout console's "
                        "jaw table calls open (40, by rollout/config/jaw_curve/"
                        "rig_20261126_v2.json), which is how far the jaws are open "
                        "in the recordings the policies are trained on. Below 0.46 "
                        "these jaws stay shut."),
        DeclareLaunchArgument(
            'jaw_button_open_right', default_value='0.408',
            description="The right cutter's own button opening, used when "
                        "jaw_button_open is empty. 0.408 of the servo's travel is "
                        "16.4 degrees between the blades (the console's table "
                        "opening, as for the left). Below 0.30 these blades stay "
                        "shut."),
        DeclareLaunchArgument(
            'jaw_button_ease', default_value='0.6',
            description="Seconds a press or a release of the white button takes. The "
                        "jaw command goes from where it is to where the button puts "
                        "it along half a cosine, without a jump in speed at either "
                        "end. 0 = the constant-rate ramp it was until 2026-11-20 "
                        "(the whole travel in 0.4 s). Commands on ~/jaw_command are "
                        "not shaped."),
        DeclareLaunchArgument(
            'jaw_feedback_rate', default_value='15.0',
            description='Servo feedback poll rate [Hz]. It is also the sample rate of '
                        '~/jaw_measured, so it is the resolution limit on any jaw '
                        'latency measurement -- use 40 for a latency session.',
        ),
        DeclareLaunchArgument(
            'stagger', default_value='8.0',
            description="Seconds to wait before bringing up the SECOND arm. Two arms "
                        "started together double the launch's startup burst -- two "
                        "xacro parses, two robot_state_publishers, eight spawners -- "
                        "and both 1 kHz FCI loops start inside it, which the robot "
                        "answers with communication_constraints_violation. The "
                        "two-terminal recipe in FR3_workstation_setup_MUST_READ.md "
                        "§5.2 avoids this by hand; this does it from one command. "
                        "0 disables (the pre-2026-09-03 behaviour).",
        ),
        DeclareLaunchArgument(
            'controller_delay', default_value='4.0',
            description='Seconds to wait, per arm, before spawning `controller`. '
                        'Activating it starts a Move and the FCI immediately wants '
                        '1 kHz; this keeps that out of the startup burst. 0 disables.',
        ),
        DeclareLaunchArgument(
            'pin_cores', default_value='6,7',
            description="CPU per arm for the ros2_control_node, in the order `arms` "
                        "lists them. This box boots with isolcpus=6,7, so those cores "
                        "are OUT of the general scheduler and nothing lands there "
                        "unless it is placed there explicitly -- see "
                        "scripts/pin_control_node.py. Empty string disables pinning.",
        ),
        DeclareLaunchArgument(
            'publish_world_tf', default_value='true',
            description='Publish world -> <arm>_fr3_link0 so both arms share one TF tree. '
                        'Visualisation only.',
        ),
        OpaqueFunction(function=generate_nodes),
    ])

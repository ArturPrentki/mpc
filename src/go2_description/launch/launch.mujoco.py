import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    package_description = context.launch_configurations['pkg_description']
    pkg_path = os.path.join(get_package_share_directory(package_description))

    # Launch arguments win; otherwise the UNITREE_NETWORK_INTERFACE /
    # UNITREE_DOMAIN environment variables (domain 0 = real robot, 1 = Mujoco).
    env_domain = os.environ.get('UNITREE_DOMAIN', '1').strip()
    real_arg = context.launch_configurations['real_robot'].strip().lower()
    real_robot = real_arg == 'true' if real_arg else env_domain == '0'
    # External CV7 IMU (topic from the robot's Jetson) instead of the built-in one
    external_imu = context.launch_configurations['external_imu'].lower() == 'true'
    if external_imu and not real_robot:
        raise RuntimeError("external_imu:=true is for the real robot (real_robot:=true)")
    env_interface = os.environ.get('UNITREE_NETWORK_INTERFACE', '').strip()
    network_interface = (
        context.launch_configurations['network_interface'].strip()
        or (env_interface if real_robot else '')
        or 'lo')
    if real_robot and network_interface == 'lo':
        raise RuntimeError(
            "Real robot needs the Ethernet port wired to the Go2: set "
            "network_interface:=<port> or UNITREE_NETWORK_INTERFACE (see 'ip a', "
            "the port with a 192.168.123.x address)")
    print(f"[go2 launch] {'REAL ROBOT' if real_robot else 'Mujoco'}: "
          f"network_interface={network_interface}, "
          f"domain={'0' if real_robot else '1'}, "
          f"require_sport_mode_off={'true' if real_robot else 'false'}, "
          f"imu={'external CV7 (/imu/data_raw)' if external_imu else 'built-in'}")

    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(
        xacro_file,
        mappings={
            'network_interface': network_interface,
            'domain': '0' if real_robot else '1',
            'require_sport_mode_off': 'true' if real_robot else 'false',
        },
    ).toxml()

    config_dir = os.path.join(pkg_path, 'config')
    # Real robot: go2_controllers_real.yaml overrides a few parameters of
    # go2_controllers.yaml (IMU calibration, command timeout, ...)
    param_files = [os.path.join(config_dir, 'go2_controllers.yaml')]
    if real_robot:
        param_files.append(os.path.join(config_dir, 'go2_controllers_real.yaml'))
    if external_imu:
        param_files.append(os.path.join(config_dir, 'go2_controllers_cv7.yaml'))

    # RL policy on top of the MPC (docs/rl_residual.md) or instead of it
    # (rl_mode:=wbc, docs/rl_wbc.md)
    rl_mode = context.launch_configurations['rl_mode'].strip()
    if rl_mode not in ('residual', 'wbc'):
        raise RuntimeError(f"rl_mode must be residual or wbc, not '{rl_mode}'")
    rl_policy = context.launch_configurations['rl_policy'].strip()
    if rl_mode == 'wbc' and not rl_policy:
        raise RuntimeError("rl_mode:=wbc needs rl_policy:=<policy.onnx>")
    if rl_policy:
        rl_policy = os.path.abspath(os.path.expanduser(rl_policy))
        if not os.path.isfile(rl_policy):
            raise RuntimeError(f"rl_policy not found: {rl_policy}")
        scale_arg = context.launch_configurations['rl_residual_scale'].strip()
        # Real robot: start with the policy off (residual: plain MPC, wbc:
        # built-in trot without the MPC) unless a scale is given, then raise it
        # with `ros2 param set /whole_body_controller rl.residual_scale X`
        scale = float(scale_arg) if scale_arg else (0.0 if real_robot else 1.0)
        param_files.append(os.path.join(
            config_dir, 'go2_controllers_rl_wbc.yaml' if rl_mode == 'wbc'
            else 'go2_controllers_rl.yaml'))
        overlay = tempfile.NamedTemporaryFile(
            'w', prefix='go2_rl_', suffix='.yaml', delete=False)
        overlay.write(
            "whole_body_controller:\n  ros__parameters:\n    rl:\n"
            f"      enabled: true\n      policy_path: \"{rl_policy}\"\n"
            f"      residual_scale: {scale}\n")
        overlay.close()
        param_files.append(overlay.name)
        print(f"[go2 launch] RL policy {rl_policy}, mode={rl_mode}, residual_scale={scale}")
    param_file_args = []
    for f in param_files:
        param_file_args += ["--param-file", f]

    rviz_config_file = os.path.join(get_package_share_directory(package_description), "config", "visualize_urdf.rviz")

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen',
        arguments=["-d", rviz_config_file]
    )

    # some difference to be tested
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {
                'publish_frequency': 20.0,
                'use_tf_static': True,
                'robot_description': robot_description,
                'ignore_timestamp': True
            }
        ],
    )
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=param_files,
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="both",
    )

    joint_state_publisher = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    state_estimator = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "state_estimator",
            "-c","/controller_manager",
            *param_file_args,
        ]
    )
    stand_up_controler = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "stand_up",
            "-c","/controller_manager",
            *param_file_args,
        ]
    )

    whole_body_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "whole_body_controller",
            "-c", "/controller_manager",
            *param_file_args,
            "--inactive"
        ]
    )

    nodes = [rviz] if context.launch_configurations['rviz'].lower() == 'true' else []
    return nodes + [
        controller_manager,
        robot_state_publisher,
        joint_state_publisher,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_publisher,
                on_exit=[state_estimator],
            )
        ),

        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=state_estimator,
                on_exit=[stand_up_controler, whole_body_controller],
            )
        ),
    ]


def generate_launch_description():
    pkg_description = DeclareLaunchArgument(
        'pkg_description',
        default_value='go2_description',
        description='package for robot description'
    )

    return LaunchDescription([
        pkg_description,
        DeclareLaunchArgument(
            'real_robot', default_value='',
            description='true: real Go2 (domain 0; run release_sport_mode first). '
                        'Default: true if UNITREE_DOMAIN=0, else false'),
        DeclareLaunchArgument(
            'network_interface', default_value='',
            description='Ethernet port wired to the Go2. '
                        'Default: UNITREE_NETWORK_INTERFACE, else lo'),
        DeclareLaunchArgument(
            'external_imu', default_value='false',
            description='true: use the external CV7 IMU (/imu/data_raw from '
                        'the Jetson) instead of the built-in one (real robot)'),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument(
            'rl_policy', default_value='',
            description='ONNX policy (rl/scripts/play.py exports it). '
                        'Empty: plain MPC'),
        DeclareLaunchArgument(
            'rl_mode', default_value='residual',
            description='What rl_policy was trained for. residual: corrects '
                        'the MPC, wbc: replaces the MPC (RL + WBC)'),
        DeclareLaunchArgument(
            'rl_residual_scale', default_value='',
            description='0..1, scales the policy output. Default: 1 in '
                        'Mujoco, 0 on the real robot (raise at run time)'),
        OpaqueFunction(function=launch_setup),
    ])
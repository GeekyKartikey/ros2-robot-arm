"""Run the anchored reference arm in the Fortress server."""

from pathlib import Path
import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml


# Keep commanded waypoints inside the model's physical stops.
HARD_STOP_CLEARANCE_RAD = 0.02


def write_controller_config(urdf, template, destination, workcell=False):
    config = yaml.safe_load(template.read_text())
    trajectory = config["arm_trajectory_controller"]["ros__parameters"]
    limits = {joint.attrib["name"]: joint.find("limit") for joint in ET.fromstring(urdf).findall("joint")}
    trajectory["position_bounds"] = {
        name: [
            float(limits[name].attrib["lower"]) + HARD_STOP_CLEARANCE_RAD,
            float(limits[name].attrib["upper"]) - HARD_STOP_CLEARANCE_RAD,
        ]
        for name in trajectory["joints"]
    }
    if workcell:
        kind = "joint_trajectory_controller/JointTrajectoryController"
        config["controller_manager"]["ros__parameters"]["hand_controller"] = {"type": kind}
        config["hand_controller"] = {"ros__parameters": {
            "joints": ["left_slide", "right_slide"],
            "command_interfaces": ["position"], "state_interfaces": ["position", "velocity"],
            "constraints": {"goal_time": 1.0, "stopped_velocity_tolerance": 0.01,
                            "left_slide": {"goal": 0.001}, "right_slide": {"goal": 0.001}},
        }}
    destination.write_text(yaml.safe_dump(config))
    return trajectory['position_bounds'], limits


def generate_launch_description():
    return arm_launch(workcell=False)


def arm_launch(workcell):
    description = Path(get_package_share_directory("robot_arm_description"))
    bringup = Path(get_package_share_directory("robot_arm_bringup"))
    control = Path(get_package_share_directory("robot_arm_control"))
    plugin = Path(get_package_prefix("gz_ros2_control")) / "lib/libign_ros2_control-system.so"
    config_directory = tempfile.TemporaryDirectory(prefix="reference-arm-sim-")
    controller_config = Path(config_directory.name) / "controllers.yaml"
    urdf = xacro.process_file(
        str(description / "urdf/reference_arm_sim.urdf.xacro"),
        mappings={
            "workcell": "true" if workcell else "false",
            "mass_scale": "1.0" if workcell else "0.25",
            "controller_config": str(controller_config),
            "control_plugin": str(plugin),
        },
    ).toxml()
    bounds, limits = write_controller_config(urdf, control / "config/reference_arm_sim.yaml", controller_config, workcell)

    def start_teleop(context):
        if workcell:
            if IfCondition(LaunchConfiguration('teleop')).evaluate(context):
                raise ValueError("The workcell uses a single motion client. Start the manual arm for jogging.")
            return []
        selectable_pairs = IfCondition(LaunchConfiguration('joy_pairs')).evaluate(context)
        base_pair = IfCondition(LaunchConfiguration('joy_base_pair')).evaluate(context)
        if selectable_pairs and base_pair:
            raise ValueError('Choose either the fixed base/shoulder pair or selectable modes')
        paired = selectable_pairs or base_pair
        joint = LaunchConfiguration('joy_joint').perform(context)
        if joint not in bounds:
            raise ValueError(f'Unknown joystick joint {joint!r}. Choose from {", ".join(bounds)}')
        lower, upper = bounds[joint]
        serial_port = LaunchConfiguration('stm32_joy_port').perform(context)
        actions = []
        remappings = [('~/joint_trajectory', '/arm_trajectory_controller/joint_trajectory')]
        if serial_port:
            actions.append(Node(
                package='robot_arm_control', executable='stm32_joystick_bridge',
                parameters=[{
                    'port': serial_port,
                    'invalidate_legacy_neutral': paired,
                    'baud_rate': ParameterValue(LaunchConfiguration('stm32_joy_baud'), value_type=int),
                    'axis_0': ParameterValue(LaunchConfiguration('stm32_joy_axis_0'), value_type=int),
                    'axis_1': ParameterValue(LaunchConfiguration('stm32_joy_axis_1'), value_type=int),
                    'timeout_ms': ParameterValue(LaunchConfiguration('stm32_joy_timeout_ms'), value_type=int),
                }],
                remappings=[('joy', 'stm32_joy')],
                output='screen',
            ))
            remappings.append(('joy', 'stm32_joy'))

        joystick_parameters = {
            'joint': joint, 'lower_rad': lower, 'upper_rad': upper,
            'physical_lower_rad': float(limits[joint].attrib['lower']),
            'physical_upper_rad': float(limits[joint].attrib['upper']),
            'max_rate_rad_s': float(limits[joint].attrib['velocity']),
            'axis': ParameterValue(LaunchConfiguration('joy_axis'), value_type=int),
            'deadman_button': ParameterValue(LaunchConfiguration('joy_deadman_button'), value_type=int),
            'scale_rad_s': ParameterValue(LaunchConfiguration('joy_scale'), value_type=float),
            'input_timeout_s': ParameterValue(LaunchConfiguration('joy_timeout'), value_type=float),
        }
        if paired:
            joystick_parameters['paired'] = True
            joystick_parameters['fixed_pair'] = base_pair
            for name, (inside_lower, inside_upper) in bounds.items():
                joint_limit = limits[name].attrib
                joystick_parameters[f'limits.{name}'] = [
                    inside_lower, inside_upper, float(joint_limit['lower']),
                    float(joint_limit['upper']), float(joint_limit['velocity']),
                ]
        actions.append(Node(
            package='robot_arm_teleop', executable='sim_joystick',
            parameters=[joystick_parameters],
            remappings=remappings,
            output='screen',
        ))
        return actions

    extra = []
    if workcell:
        planning = yaml.safe_load((bringup / 'config/planning.yaml').read_text())
        planning.update({
            'use_sim_time': True,
            'robot_description': ParameterValue(urdf, value_type=str),
            'robot_description_semantic': ParameterValue(
                (bringup / 'config/workcell.srdf').read_text(), value_type=str),
        })
        # Keep the Humble controller plugin resident while rclcpp releases callback groups.
        manager = Path(get_package_prefix('moveit_simple_controller_manager')) / 'lib/libmoveit_simple_controller_manager.so'
        extra.append(Node(package='moveit_ros_move_group', executable='move_group',
                          additional_env={'LD_PRELOAD': str(manager)},
                          output='screen', parameters=[planning]))
    world = 'workcell.sdf' if workcell else 'phase2a.sdf'
    view_args = []
    if workcell:
        view_args = ['--gui-config', str(bringup / 'config/workcell.gui')]
    elif os.getenv('ARM_DESK_DIR'):
        view_args = ['--gui-config', str(Path(os.environ['ARM_DESK_DIR']) / 'gui.config')]
    server = ExecuteProcess(
        cmd=["ign", "gazebo", "-s", "-r", str(bringup / "worlds" / world)],
        output="screen",
    )
    # Attach to the running server only after the arm and controllers are ready.
    viewer = ExecuteProcess(
        cmd=["ign", "gazebo", "-g", *view_args],
        condition=IfCondition(LaunchConfiguration("gui")),
        output="screen",
    )
    publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{"robot_description": ParameterValue(urdf, value_type=str), "use_sim_time": True}],
        output="screen",
    )
    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/world/phase2a/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"],
        remappings=[("/world/phase2a/clock", "/clock")],
        output="screen",
    )
    spawn = Node(
        package="ros_gz_sim", executable="create",
        arguments=["-world", "phase2a", "-topic", "/robot_description", "-name", "reference_arm", "-x", "0" if workcell else "2"],
        output="screen",
    )
    controllers = Node(
        package="controller_manager", executable="spawner",
        arguments=[
            "joint_state_broadcaster", "arm_trajectory_controller",
            *(["hand_controller"] if workcell else []),
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "15",
        ],
        output="screen",
    )

    def continue_or_shutdown(event, context, label, next_action=None):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason=f"{label} exited with {event.returncode}"))]
        return [next_action] if next_action is not None else []

    def clean_controller_config(_event, _context):
        config_directory.cleanup()
        return []

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"],
                              description="Open the Fortress viewer after controller startup"),
        DeclareLaunchArgument('teleop', default_value='false', description='Enable Fortress joystick input'),
        DeclareLaunchArgument('joy_pairs', default_value='false', description='Enable three selectable X/Y joint pairs'),
        DeclareLaunchArgument('joy_base_pair', default_value='false',
                              description='Fix X and Y to joint_1 and joint_2'),
        DeclareLaunchArgument('joy_joint', default_value='joint_1', description='Joint controlled by the axis'),
        DeclareLaunchArgument('joy_axis', default_value='0', description='Zero-based axis index'),
        DeclareLaunchArgument('joy_deadman_button', default_value='0', description='Zero-based button index'),
        DeclareLaunchArgument('joy_scale', default_value='0.4', description='Full-stick command rate in rad/s'),
        DeclareLaunchArgument('joy_timeout', default_value='0.25', description='Joy receipt timeout in seconds'),
        DeclareLaunchArgument('stm32_joy_port', default_value='', description='Optional STM32 joystick serial device'),
        DeclareLaunchArgument('stm32_joy_baud', default_value='115200', description='STM32 joystick baud rate'),
        DeclareLaunchArgument('stm32_joy_axis_0', default_value='1', description='Joy axis 0 from signed STM32 axis 1 or 2'),
        DeclareLaunchArgument('stm32_joy_axis_1', default_value='2', description='Joy axis 1 from signed STM32 axis 1 or 2'),
        DeclareLaunchArgument('stm32_joy_timeout_ms', default_value='250', description='STM32 sample timeout in milliseconds'),
        RegisterEventHandler(OnShutdown(on_shutdown=clean_controller_config)),
        RegisterEventHandler(OnProcessExit(
            target_action=server,
            on_exit=[EmitEvent(event=Shutdown(reason="Gazebo server exited"))],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=lambda event, context: continue_or_shutdown(event, context, "Robot spawn", controllers),
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=controllers,
            on_exit=lambda event, context: continue_or_shutdown(event, context, "Controller spawner", viewer),
        )),
        publisher, clock, server, spawn, *extra,
        OpaqueFunction(function=start_teleop, condition=IfCondition(LaunchConfiguration('teleop'))),
    ])

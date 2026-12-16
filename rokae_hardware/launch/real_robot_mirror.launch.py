"""Mirror a real ROKAE arm in RViz, read-only.

For an arm that something else (HMI, another PC) is controlling. Starts:
  robot_status_monitor   polls the arm with read-only SDK queries -> /real_joint_states
  robot_state_publisher  turns those joint angles into TF for the robot model
  rviz2                  shows the model

No ros2_control, MoveIt or controller is started, and nothing is ever sent to the arm: it is never
switched to real-time mode or powered on.

    ros2 launch rokae_hardware real_robot_mirror.launch.py robot_ip:=<controller IP> [robot_type:=CR12] [dof:=6]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    robot_ip = LaunchConfiguration("robot_ip").perform(context)
    robot_type = LaunchConfiguration("robot_type").perform(context)
    dof = int(LaunchConfiguration("dof").perform(context))
    rate_hz = float(LaunchConfiguration("rate_hz").perform(context))
    use_rviz = LaunchConfiguration("rviz").perform(context).lower() in ("1", "true", "yes")

    if not robot_ip:
        raise RuntimeError("robot_ip is required, e.g. robot_ip:=<controller IP>")

    monitor_params = {"robot_ip": robot_ip, "dof": dof, "rate_hz": rate_hz,
                      "joint_states_topic": "/real_joint_states"}
    monitor = Node(package="rokae_hardware", executable="robot_status_monitor",
                   name="robot_status_monitor", output="screen", parameters=[monitor_params])

    description_share = get_package_share_directory("rokae_description")
    # use_fake_hardware only picks the (unused here) ros2_control plugin; it keeps robot_ip out of the URDF.
    robot_description = ParameterValue(
        Command(["xacro ", os.path.join(description_share, "urdf", "xMate.urdf.xacro"),
                 " robot_type:=", robot_type, " use_fake_hardware:=true"]),
        value_type=str,
    )
    robot_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        remappings=[("joint_states", "/real_joint_states")],
        output="screen",
    )

    actions = [monitor, robot_state_publisher]
    if use_rviz:
        rviz_config = os.path.join(get_package_share_directory("rokae_hardware"), "config",
                                   "real_robot_mirror.rviz")
        actions.append(Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_config],
                            output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", default_value="", description="Robot controller IP."),
        DeclareLaunchArgument("robot_type", default_value="CR12", description="Model for the URDF."),
        DeclareLaunchArgument("dof", default_value="6", description="6, or 7 for xMateErProRobot models."),
        DeclareLaunchArgument("rate_hz", default_value="10.0", description="Polling rate."),
        DeclareLaunchArgument("rviz", default_value="true", description="Start RViz."),
        OpaqueFunction(function=launch_setup),
    ])
